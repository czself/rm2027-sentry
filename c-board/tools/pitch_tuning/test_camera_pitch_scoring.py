#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""camera_pitch_tune.score_step 的最小离线回归。

覆盖：
  * 正常正/负阶跃；
  * 峰值未到目标（目标 +5、峰值 +4.4、最终 +3.7）→ 超调必须为 0；
  * 录波末尾单帧才进容差带 → 稳定时间 unconfirmed、不能 PASS；
  * settle_hold 为亚毫秒正数时，末尾帧同样不能算“已保持”（不取整成 0 ms）；
  * 合成全程 armed=0 帧 → 不能作为整定依据。

运行：python3 tools/pitch_tuning/test_camera_pitch_scoring.py
"""

import argparse
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera_pitch_tune as cpt  # noqa: E402

CFG = argparse.Namespace(settle_tol=0.2, settle_time=0.8,
                         overshoot=0.15, settle_hold=0.3, window=2.0)


def mk(now_ms, armed, pitch, current=-100.0, rate=0.0, bench=1):
    v = [0.0] * 22
    v[0] = float(now_ms)
    v[1] = float(armed)
    v[7] = float(pitch)
    v[9] = float(rate)
    v[11] = 0.45
    v[12], v[13], v[14] = 15.0, 0.0, 0.15
    v[15], v[16], v[17] = 10.0, 12.0, 0.0
    v[18] = float(current)
    v[19] = 22.0
    v[21] = float(bench)
    return cpt.Frame(now_ms / 1000.0, tuple(v))


def first_order(base, target, tau, seconds=2.0, dt=0.02):
    frames = []
    t = 0.0
    while t < seconds:
        pitch = target - (target - base) * math.exp(-t / tau)
        frames.append(mk(int(round(t * 1000.0)), 1, pitch))
        t += dt
    return frames


class ScoringCases(unittest.TestCase):
    def test_positive_step_normal(self):
        m, why = cpt.score_step(first_order(0.0, 5.0, 0.1), 0.0, 5.0, CFG)
        self.assertIsNotNone(m, why)
        assert m is not None
        self.assertEqual(0.0, m["overshoot"])
        self.assertTrue(m["settle_confirmed"])
        self.assertLessEqual(m["settle"], CFG.settle_time)
        self.assertTrue(m["pass"])

    def test_negative_step_symmetric(self):
        m, why = cpt.score_step(first_order(0.0, -5.0, 0.1), 0.0, -5.0, CFG)
        self.assertIsNotNone(m, why)
        assert m is not None
        self.assertEqual(0.0, m["overshoot"])
        self.assertTrue(m["settle_confirmed"])
        self.assertTrue(m["pass"])

    def test_peak_below_target_has_zero_overshoot(self):
        frames = []
        t = 0.0
        while t < 2.0:
            # 0.4s 内冲到 4.4°，之后回落到 3.7°，峰值始终低于 +5°
            if t < 0.4:
                pitch = 4.4 * (t / 0.4)
            else:
                pitch = 4.4 - 0.7 * min(1.0, (t - 0.4) / 0.3)
            frames.append(mk(int(round(t * 1000.0)), 1, pitch))
            t += 0.02
        m, why = cpt.score_step(frames, 0.0, 5.0, CFG)
        self.assertIsNotNone(m, why)
        assert m is not None
        self.assertEqual(0.0, m["overshoot"])
        self.assertFalse(m["pass"])          # 稳态误差 -1.3°，不能 PASS
        self.assertGreater(float(m["steady"]), 1.0)

    def test_last_frame_in_band_is_unconfirmed(self):
        frames = []
        t = 0.0
        while t < 2.0:
            pitch = 5.0 if t >= 1.98 else 0.0
            frames.append(mk(int(round(t * 1000.0)), 1, pitch))
            t += 0.02
        m, why = cpt.score_step(frames, 0.0, 5.0, CFG)
        self.assertIsNotNone(m, why)
        assert m is not None
        self.assertFalse(m["settle_confirmed"])
        self.assertIn("稳定保持不足", str(m["settle_reason"]))
        self.assertFalse(m["pass"])

    def test_time_gap_duplicate_or_rollback_rejected(self):
        base = first_order(0.0, 5.0, 0.1)
        cases = {
            "gap": base[:50] + [
                cpt.Frame(f.t + 0.2, (f.v[0] + 200.0,) + f.v[1:])
                for f in base[50:]],
            "duplicate": base[:50] + [
                cpt.Frame(base[50].t, (base[49].v[0],) + base[50].v[1:])]
                + base[51:],
            "rollback": base[:50] + [
                cpt.Frame(base[50].t, (base[49].v[0] - 20.0,) + base[50].v[1:])]
                + base[51:],
        }
        for name, frames in cases.items():
            with self.subTest(name=name):
                m, why = cpt.score_step(frames, 0.0, 5.0, CFG)
                self.assertIsNone(m)
                self.assertIn("时间", why)

    def test_invalid_settle_hold_rejected(self):
        base = first_order(0.0, 5.0, 0.1)
        for hold in (0.0, -0.1, float("nan"), float("inf")):
            with self.subTest(hold=hold):
                cfg = argparse.Namespace(settle_tol=0.2, settle_time=0.8,
                                         overshoot=0.15, settle_hold=hold,
                                         window=2.0)
                m, why = cpt.score_step(base, 0.0, 5.0, cfg)
                self.assertIsNone(m)
                self.assertIn("settle_hold", why)

    def test_submillisecond_hold_with_last_frame_is_unconfirmed(self):
        frames = []
        t = 0.0
        while t < 2.0:
            pitch = 5.0 if t >= 1.98 else 0.0
            frames.append(mk(int(round(t * 1000.0)), 1, pitch))
            t += 0.02
        # 0.0001 s 的正保持时长：整数毫秒取整会变成 0，旧实现会误判为已确认。
        cfg = argparse.Namespace(settle_tol=0.2, settle_time=0.8,
                                 overshoot=0.15, settle_hold=0.0001,
                                 window=2.0)
        m, why = cpt.score_step(frames, 0.0, 5.0, cfg)
        self.assertIsNotNone(m, why)
        assert m is not None
        self.assertFalse(m["settle_confirmed"])
        self.assertIn("稳定保持不足", str(m["settle_reason"]))
        self.assertFalse(m["pass"])

    def test_unarmed_synthetic_is_rejected(self):
        frames = [mk(i * 20, 0, 26.7) for i in range(50)]
        m, why = cpt.score_step(frames, 26.7, 31.7, CFG)
        self.assertIsNone(m)
        self.assertIn("armed", why)


if __name__ == "__main__":
    unittest.main(verbosity=2)