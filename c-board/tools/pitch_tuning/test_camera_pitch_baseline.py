#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""假串口回归：相机云台台架 PB 指令、回读确认与中止条件。

覆盖（对应 plan.md）：
  * 阶跃/重复发送/HOLD 一律带 "PB " 前缀，没有裸命令；
  * 发送前核对新鲜遥测、使能、视觉跟随、初始角和目标范围；
  * 发送前已存在的旧帧（板端 now_ms 不更新）不能确认；
  * 板端不回读匹配目标/不进入 ACTIVE 时不记录成功；
  * 失帧后立即停止续发；
  * 重复/回拨/断档的板端时间不更新新鲜度，也不能确认指令；
  * ACTIVE 期间超过 80 ms 的断档立即中止本次运动，下一帧不续跑；
  * 确认路径复用同一套有限值/阈值边界判断；
  * 回基准须实测角与参考角都返回，固定等待只作最低观察时间；
  * NaN 角速度与非有限值不得放行，角速度/姿态阈值边界与固件一致；
  * "PB HOLD"（仍使能）与 SA 下位撤销使能（armed=0）含义不同；
  * 回基准同样使用回读和中止检查。

运行：python3 tools/pitch_tuning/test_camera_pitch_baseline.py
"""

import argparse
import contextlib
import io
import os
import struct
import sys
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera_pitch_tune as cpt  # noqa: E402

TAIL = cpt.TAIL

CFG = argparse.Namespace(settle_tol=0.2, settle_time=0.8, overshoot=0.15,
                         settle_hold=0.3, window=0.5)


def frame_bytes(now_ms, armed=1, following=0, pitch=1.0, goal=1.0,
                bench=1, rate=0.0, ref=None):
    v = [0.0] * 22
    v[0] = float(now_ms)
    v[1] = float(armed)
    v[2] = float(following)
    v[5] = float(goal)
    v[6] = float(pitch if ref is None else ref)
    v[7] = float(pitch)
    v[9] = float(rate)
    v[11] = 0.45
    v[12], v[13], v[14] = 15.0, 0.0, 0.15
    v[15], v[16], v[17] = 10.0, 12.0, 0.0
    v[18] = -100.0
    v[19] = 22.0
    v[21] = float(bench)
    return struct.pack("<22f", *v) + TAIL


def make_frame(now_ms=1000, armed=1, following=0, pitch=1.0, goal=1.0,
               bench=1, rate=0.0, ref=None):
    v = [0.0] * 22
    v[0] = float(now_ms)
    v[1] = float(armed)
    v[2] = float(following)
    v[5] = float(goal)
    v[6] = float(pitch if ref is None else ref)
    v[7] = float(pitch)
    v[9] = float(rate)
    v[11] = 0.45
    v[12], v[13], v[14] = 15.0, 0.0, 0.15
    v[15], v[16], v[17] = 10.0, 12.0, 0.0
    v[18] = -100.0
    v[19] = 22.0
    v[21] = float(bench)
    return cpt.Frame(now_ms / 1000.0, tuple(v))


class FakeSerial:
    """按写入自动更新板端状态的假串口，每 20 ms 读取一帧遥测。"""

    def __init__(self, now_ms=1000, armed=1, following=0, pitch=1.0,
                 bench=0, goal=None, ref=None, emit_ms=20):
        self.writes = []
        self.now_ms = now_ms
        self.armed = armed
        self.following = following
        self.pitch = pitch
        self.ref = pitch if ref is None else ref
        self.bench = bench
        self.goal = pitch if goal is None else goal
        self.rate = 0.0
        self.base_goal = self.goal
        self.seen_goals = []
        self.emit_ms = emit_ms
        self.next_emit = 0.0
        self.frozen: bytes | None = None
        self.manual = []
        self.silent = False
        self.ignore_bench = False
        self.disarm_on_return = False
        self.ref_stuck = False
        self.gap_once = 0
        self.gap_after_goal: float | None = None

    def write(self, data):
        line = data.decode().rstrip("\n")
        self.writes.append(line)
        if not line.startswith("PB ") or self.ignore_bench:
            return len(data)
        payload = line[3:]
        if payload == "HOLD":
            if self.bench == 1:
                self.bench = 2
            return len(data)
        new_goal = int(payload) / 1000.0
        self.goal = new_goal
        if self.bench != 2:
            self.bench = 1
        if (self.disarm_on_return
                and abs(new_goal - self.base_goal) < 1e-6
                and any(abs(g - self.base_goal) > 1e-6 for g in self.seen_goals)):
            self.armed = 0
        if (self.gap_after_goal is not None
                and abs(new_goal - self.gap_after_goal) < 1e-6):
            self.gap_once = 300
        self.seen_goals.append(new_goal)
        return len(data)

    def read(self, _n):
        if self.manual:
            return self.manual.pop(0)
        if self.frozen is not None:
            time.sleep(0.002)
            return self.frozen
        if self.silent:
            time.sleep(0.002)
            return b""
        now = time.monotonic()
        if now < self.next_emit:
            time.sleep(0.001)
            return b""
        self.next_emit = now + self.emit_ms / 1000.0
        self.now_ms += self.emit_ms
        if self.gap_once:
            self.now_ms += self.gap_once
            self.gap_once = 0
        # 参考角 0.06°/帧 逼近 goal；实测角跟随参考（与固件行为一致）
        if not self.ref_stuck:
            self.ref += max(-0.06, min(0.06, self.goal - self.ref))
        self.pitch += 0.5 * (self.ref - self.pitch)
        return frame_bytes(self.now_ms, armed=self.armed,
                           following=self.following, pitch=self.pitch,
                           goal=self.goal, bench=self.bench, rate=self.rate,
                           ref=self.ref)

    def reset_input_buffer(self):
        pass

    def flush(self):
        pass

    def close(self):
        pass


def make_link(fake):
    return cpt.Link(None, ser=fake)


def prime(link, seconds=0.3):
    end = time.monotonic() + seconds
    while link.last is None and time.monotonic() < end:
        link._pump()
        time.sleep(0.002)
    assert link.last is not None


class ProtocolCases(unittest.TestCase):
    def test_bench_command_encoding(self):
        self.assertEqual("PB 2000", cpt.bench_command(2.0))
        self.assertEqual("PB -1500", cpt.bench_command(-1.5))
        self.assertEqual("PB 0", cpt.bench_command(0.0))
        self.assertEqual("PB HOLD", cpt.bench_command(None))

    def test_trial_sends_only_pb_and_confirms(self):
        fake = FakeSerial(pitch=1.0)
        link = make_link(fake)
        prime(link)
        m, why = cpt.trial(link, 1.0, CFG)
        self.assertIsNotNone(m, why)
        self.assertTrue(fake.writes)
        for line in fake.writes:
            self.assertTrue(line.startswith("PB "), "裸命令: %r" % line)
        self.assertEqual("PB 1000", fake.writes[0])
        self.assertIn("PB 2000", fake.writes)       # 阶跃目标
        self.assertIn("PB 2000", fake.writes[1:])   # 重复发送保持 ACTIVE
        self.assertEqual("PB 1000", fake.writes[-1])  # 回基准

    def test_stale_frame_cannot_confirm_readback(self):
        fake = FakeSerial(bench=0, goal=1.0, pitch=1.0)
        link = make_link(fake)
        prime(link)
        assert link.last is not None
        sent_ms = link.last["now_ms"]
        # goal/ACTIVE 都对，但板端 now_ms 不前进：属于发送前的旧帧
        fake.frozen = frame_bytes(sent_ms, armed=1, goal=2.0, bench=1, pitch=1.0)
        fr, err = cpt.send_and_confirm(link, 2.0, timeout=0.15)
        self.assertIsNone(fr)
        self.assertIn("回读", err)
        self.assertEqual(["PB 2000"], fake.writes)

    def test_target_not_read_back_stops(self):
        fake = FakeSerial(bench=1, goal=1.0, pitch=1.0)
        fake.ignore_bench = True
        link = make_link(fake)
        prime(link)
        fr, err = cpt.send_and_confirm(link, 2.0, timeout=0.1)
        self.assertIsNone(fr)
        self.assertIn("未回读", err)

    def test_not_active_stops(self):
        fake = FakeSerial(bench=0, goal=1.0, pitch=1.0)
        fake.ignore_bench = True
        link = make_link(fake)
        prime(link)
        fr, err = cpt.send_and_confirm(link, 2.0, timeout=0.1)
        self.assertIsNone(fr)
        self.assertIn("ACTIVE", err)

    def test_frame_loss_stops_resending(self):
        fake = FakeSerial(bench=1, goal=2.0, pitch=1.0)
        link = make_link(fake)
        prime(link)
        fake.silent = True
        frames, err = cpt.keep_active(link, 2.0, seconds=0.6)
        self.assertEqual([], frames)
        self.assertIn("失帧", err)
        sent = len(fake.writes)
        time.sleep(0.2)
        self.assertEqual(sent, len(fake.writes), "中止后仍在续发")

    def test_hold_keeps_armed_but_disarm_is_different(self):
        out = io.StringIO()
        # ACTIVE -> PB HOLD，确认仍 armed=1、bench=HOLD
        fake = FakeSerial(bench=1, goal=1.0, pitch=1.0)
        link = make_link(fake)
        prime(link)
        with contextlib.redirect_stdout(out):
            self.assertTrue(cpt.hold(link))
        self.assertEqual(["PB HOLD"], fake.writes)
        # 已断使能：不是 HOLD，不发任何指令
        fake2 = FakeSerial(armed=0, bench=0, goal=1.0, pitch=1.0)
        link2 = make_link(fake2)
        prime(link2)
        with contextlib.redirect_stdout(out):
            self.assertFalse(cpt.hold(link2))
        self.assertEqual([], fake2.writes)
        # 已在 HOLD：不重复发送
        fake3 = FakeSerial(bench=2, goal=1.0, pitch=1.0)
        link3 = make_link(fake3)
        prime(link3)
        with contextlib.redirect_stdout(out):
            self.assertTrue(cpt.hold(link3))
        self.assertEqual([], fake3.writes)
        # OFF：固件忽略 HOLD，不发送
        fake4 = FakeSerial(bench=0, goal=1.0, pitch=1.0)
        link4 = make_link(fake4)
        prime(link4)
        with contextlib.redirect_stdout(out):
            self.assertFalse(cpt.hold(link4))
        self.assertEqual([], fake4.writes)

    def test_no_send_before_preflight_checks(self):
        # 未使能
        fake = FakeSerial(armed=0, bench=0, goal=1.0, pitch=1.0)
        link = make_link(fake)
        prime(link)
        m, why = cpt.trial(link, 1.0, CFG)
        self.assertIsNone(m)
        self.assertIn("arm", why)
        self.assertEqual([], fake.writes)
        # 目标超限：先验范围，再发送（基准角仍在进入窗口内）
        fake2 = FakeSerial(armed=1, bench=0, goal=1.0, pitch=1.0)
        link2 = make_link(fake2)
        prime(link2)
        m, why = cpt.trial(link2, 4.5, CFG)
        self.assertIsNone(m)
        self.assertIn("±5", why)
        self.assertEqual([], fake2.writes)
        # 视觉跟随中：固件会忽略 bench 指令
        fake3 = FakeSerial(armed=1, bench=0, goal=1.0, pitch=1.0, following=1)
        link3 = make_link(fake3)
        prime(link3)
        m, why = cpt.trial(link3, 1.0, CFG)
        self.assertIsNone(m)
        self.assertIn("跟随", why)
        self.assertEqual([], fake3.writes)

    def test_return_to_base_uses_same_checks(self):
        fake = FakeSerial(pitch=1.0, bench=0, goal=1.0)
        fake.disarm_on_return = True
        link = make_link(fake)
        prime(link)
        m, why = cpt.trial(link, 1.0, CFG)
        self.assertIsNone(m)
        self.assertIn("回基准", why)
        self.assertIn("掉使能", why)

    def test_duplicate_board_time_does_not_refresh(self):
        fake = FakeSerial(bench=1, goal=1.0, pitch=1.0)
        link = make_link(fake)
        prime(link)
        assert link.last is not None
        accepted = link.last["now_ms"]
        # 板端时间不前进的重复帧，主机到达时间再新也不能更新新鲜度
        fake.frozen = frame_bytes(int(accepted), armed=1, bench=1, goal=2.0,
                                  pitch=1.0)
        link.capture(0.3)
        assert link.last is not None
        self.assertEqual(accepted, link.last["now_ms"])
        self.assertGreater(time.monotonic() - link.last.t, 0.25)
        before = len(fake.writes)
        fr, why = cpt.send_and_confirm(link, 2.0, timeout=0.1)
        self.assertIsNone(fr)
        self.assertIn("新鲜", why)
        self.assertEqual(before, len(fake.writes))

    def test_nan_rate_rejected(self):
        self.assertIn("非有限", cpt.state_error(make_frame(rate=float("nan"))))
        fake = FakeSerial()
        link = make_link(fake)

        def fb(ms, rate=0.0):
            return frame_bytes(ms, armed=1, bench=1, goal=1.0, pitch=1.0,
                               rate=rate)

        fake.manual = [fb(1000), fb(1020), fb(1040)]
        while fake.manual:
            link._pump()
        assert link.last is not None
        accepted = link.last["now_ms"]
        self.assertEqual(1020.0, accepted)
        # NaN 角速度帧在分帧层被丢弃，不能成为最新帧
        fake.manual = [fb(1060, rate=float("nan")), fb(1080)]
        while fake.manual:
            link._pump()
        assert link.last is not None
        self.assertEqual(accepted, link.last["now_ms"])

    def test_guard_boundaries_match_firmware(self):
        self.assertEqual("", cpt.state_error(make_frame(rate=14.9)))
        self.assertIn("角速度", cpt.state_error(make_frame(rate=15.0)))
        self.assertIn("角速度", cpt.state_error(make_frame(rate=-15.0)))
        self.assertEqual("", cpt.state_error(make_frame(pitch=6.4)))
        self.assertIn("姿态", cpt.state_error(make_frame(pitch=6.5)))

    def test_gap_board_time_not_accepted(self):
        fake = FakeSerial()
        link = make_link(fake)

        def fb(ms):
            return frame_bytes(ms, armed=1, bench=1, goal=1.0, pitch=1.0)

        fake.manual = [fb(1000), fb(1020), fb(1040)]
        while fake.manual:
            link._pump()
        assert link.last is not None
        self.assertEqual(1020.0, link.last["now_ms"])
        fake.manual = [fb(1240)]
        link._pump()
        assert link.last is not None
        self.assertEqual(1040.0, link.last["now_ms"])
        fake.manual = [fb(1260)]
        link._pump()
        self.assertIsNone(link.last)  # 200 ms 断档帧被拒，且清空旧帧
        self.assertEqual(1, link.gap_count)
        fake.manual = [fb(1280)]
        link._pump()
        assert link.last is not None
        self.assertEqual(1260.0, link.last["now_ms"])  # 断档后重新对齐

    def test_confirmation_uses_shared_guard_boundary(self):
        fake = FakeSerial(bench=1, goal=1.0, pitch=1.0)
        link = make_link(fake)
        prime(link)
        fake.rate = 15.0
        fr, err = cpt.send_and_confirm(link, 2.0, timeout=0.1)
        self.assertIsNone(fr)
        self.assertIn("角速度", err)      # 恰好等于阈值也拒绝
        fake.rate = 14.9
        link.capture(0.06)               # 先让 14.9°/s 的新帧成为最新帧
        fr, err = cpt.send_and_confirm(link, 2.0, timeout=0.2)
        self.assertIsNotNone(fr, err)

    def test_gap_during_active_aborts_resending(self):
        fake = FakeSerial(bench=1, goal=2.0, pitch=1.0)
        link = make_link(fake)
        prime(link)
        fake.gap_once = 300
        _, err = cpt.keep_active(link, 2.0, seconds=0.6)
        self.assertIn("断档", err)
        self.assertIsNone(link.last)      # 断档后不保留旧帧
        sent = len(fake.writes)
        time.sleep(0.2)
        self.assertEqual(sent, len(fake.writes), "断档后仍在续发")

    def test_gap_aborts_current_trial(self):
        fake = FakeSerial(bench=0, pitch=1.0, goal=1.0)
        fake.gap_after_goal = 2.0
        link = make_link(fake)
        prime(link)
        m, why = cpt.trial(link, 1.0, CFG)
        self.assertIsNone(m)
        self.assertIn("断档", why)
        # 断档后不再回基准，也不开始下一次运动
        self.assertEqual("PB 2000", fake.writes[-1])

    def test_return_to_base_requires_ref_and_pitch(self):
        fake = FakeSerial(bench=1, goal=2.0, pitch=2.0, ref=2.0)
        link = make_link(fake)
        prime(link)
        fake.ref_stuck = True
        with mock.patch.object(cpt, "RETURN_BASE_TIMEOUT_S", 0.3), \
                mock.patch.object(cpt, "RETURN_BASE_MIN_S", 0.05):
            err = cpt.keep_base(link, 1.0)
        self.assertIn("回基准未确认", err)
        self.assertIn("ref=", err)
        self.assertIn("pitch=", err)


if __name__ == "__main__":
    unittest.main(verbosity=2)