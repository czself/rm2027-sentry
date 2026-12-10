#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pitch 阶梯递增自动调参。

流程（按操作者要求）：
  1. 用 PG 把 Pitch 参考设到当前角，确认“已经瞄准”（轴在基准角稳定）；
  2. 从小到大逐步加大目标角（正反两个方向，直到软限位）：
       * 检查这一步是否“快速、精准、无超调”地到达；
       * 通过 -> 继续加大；
       * 不通过 -> 停下来调 PA/PS（降 Kp/加 Kd 或补 Ki），再重试同一幅度；
       * 重试仍不通过 -> 停止递增并报告。
  3. 只动 Pitch 角度环/速度环，不动 Yaw。
  4. 退出时 PGR 释放 PG，按 --apply-best 保留最佳或恢复基线。

只依赖现有 54 通道遥测和 PA/PS/PG/PGR 命令。
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
from dataclasses import replace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import auto_tune as at  # noqa: E402


def preflight(link):
    fs = link.capture(1.0)
    if len(fs) < 20:
        raise RuntimeError("遥测帧太少：检查 UART6/DAP 串口")
    for f in fs[-20:]:
        if (int(f["safety"]) != 2 or int(f["stop"]) != 0
                or int(f["rc"]) != 1):
            raise RuntimeError("未就绪：safety=%d stop=%d rc=%d（SA 上拨、遥控在线）"
                               % (int(f["safety"]), int(f["stop"]), int(f["rc"])))
    f = link.last
    if abs(f["opcmd"]) > 0.05 or abs(f["ry"]) > 0.05:
        raise RuntimeError("摇杆需要回中（opcmd=%.2f ry=%.2f）"
                           % (f["opcmd"], f["ry"]))
    print("当前:", at.describe(f), flush=True)
    return f


def pg_set(link, target, timeout=0.8):
    return at.send_expect(link, "PG %.4f" % target,
                          lambda f: abs(f["target"] - target) < 0.3,
                          timeout=timeout, retries=2)


def aim_base(link, base):
    if pg_set(link, base) is None:
        return False
    at.wait_quiet(link, 6.0)
    fs = link.capture(0.4)
    if not fs:
        return False
    f = fs[-1]
    print("  基准: target=%.2f angle=%.2f err=%+.2f I=%.0f"
          % (f["target"], f["angle"], f["err"], f["spd_i"]), flush=True)
    return abs(f["angle"] - base) < 0.6


def trial(link, base_angle, target, cfg):
    if pg_set(link, target) is None:
        return None
    resp = link.capture(cfg.window_s)
    if len(resp) < 20:
        return None
    for f in resp:
        if (int(f["safety"]) != 2 or int(f["stop"]) != 0
                or int(f["rc"]) != 1):
            raise at.SafetyAbort("安全状态变化")
        if abs(f["err"]) > cfg.max_error:
            raise at.SafetyAbort("角度误差越限 %.1f" % f["err"])
        if abs(f["cur"]) > cfg.max_current:
            raise at.SafetyAbort("电流越限 %.0f" % f["cur"])
    step = target - base_angle
    direction = 1.0 if step > 0 else -1.0
    ang = [f["angle"] for f in resp]
    err = [f["err"] for f in resp]
    cur = [f["cur"] for f in resp]
    it = [f["spd_i"] for f in resp]
    final = sum(ang[-12:]) / 12.0
    steady = target - final
    peak = max(direction * (a - base_angle) for a in ang)
    final_disp = direction * (final - base_angle)
    overshoot = max(0.0, peak - final_disp) / max(1e-6, abs(step))
    moved = max(abs(a - base_angle) for a in ang)
    settle = cfg.window_s
    for i in range(len(err)):
        if all(abs(err[j]) < 0.2 for j in range(i, len(err))):
            settle = resp[i].t - resp[0].t
            break
    prev = 0
    osc = 0
    for e in err[int(0.15 * len(err)):]:
        s = 1 if e > 0.1 else (-1 if e < -0.1 else 0)
        if s and prev and s != prev:
            osc += 1
        if s:
            prev = s
    sat = sum(1 for v in it if abs(v) >= 4999.0) / len(it)
    m = dict(step=step, steady=steady, overshoot=overshoot, settle=settle,
             osc=osc, moved=moved, sat=sat,
             max_cur=max(abs(c) for c in cur))
    ok = (abs(steady) <= cfg.settle_tol
          and settle <= cfg.settle_time
          and overshoot <= cfg.overshoot
          and osc <= 2
          and moved >= 0.6 * abs(step))
    m["pass"] = ok
    print("  %+5.1f° -> steady=%+.2f ovs=%3.0f%% settle=%.2fs osc=%d "
          "moved=%.2f sat=%2.0f%% %s"
          % (step, steady, 100.0 * overshoot, settle, osc, moved,
             100.0 * sat, "PASS" if ok else "FAIL"), flush=True)
    return m


def tune(g, m, cfg):
    g = replace(g)
    if m is None:
        g.angle_kp = max(20.0, round(g.angle_kp * 0.9, 3))
        why = "数据缺失，先降 Kp"
    elif m["overshoot"] > cfg.overshoot or m["osc"] > 2:
        g.angle_kp = max(20.0, round(g.angle_kp * 0.8, 3))
        g.angle_kd = min(5.0, round(g.angle_kd + 0.25, 3))
        why = "超调/振荡 -> Kp↓ Kd↑"
    elif m["settle"] > cfg.settle_time:
        g.angle_kp = min(300.0, round(g.angle_kp * 1.15, 3))
        why = "偏慢 -> Kp↑"
    elif abs(m["steady"]) > cfg.settle_tol and m["sat"] > 0.5:
        g.speed_ki = min(60.0, round(g.speed_ki + 3.0, 3))
        why = "积分饱和/静差 -> Ki↑"
    else:
        g.angle_kp = min(300.0, round(g.angle_kp * 1.1, 3))
        why = "微调 Kp↑"
    print("  调参: %s -> A=%.2f/%.2f/%.2f S=%.2f/%.2f/%.2f"
          % (why, g.angle_kp, g.angle_ki, g.angle_kd,
             g.speed_kp, g.speed_ki, g.speed_kd), flush=True)
    return g


def run(link, cfg):
    f = preflight(link)
    base = cfg.base if cfg.base is not None else f["angle"]
    base = max(-21.0, min(18.0, base))
    gains = at.Gains.from_frame(f)
    best = replace(gains)
    print("基准角 %.2f  初始: %s | %s"
          % (base, gains.angle_cmd(), gains.speed_cmd()), flush=True)
    print("判据: |稳态|<=%.2f°, 稳定<=%.2fs, 超调<=%.0f%%, 过零<=2, moved>=60%%"
          % (cfg.settle_tol, cfg.settle_time, 100.0 * cfg.overshoot),
          flush=True)
    if not cfg.yes:
        input("按回车开始阶梯递增调参，Ctrl-C 退出: ")
    if not aim_base(link, base):
        raise RuntimeError("基准角无法稳定（静摩擦卡滞？）")

    amps = [float(x) for x in cfg.amps.split(",") if x.strip()]
    trials = []
    stop = False
    try:
        for A in amps:
            if stop or at.STOP:
                break
            for sign in (1.0, -1.0):
                target = base + sign * A
                if target < -22.0 or target > 19.0:
                    continue
                if not aim_base(link, base):
                    print("  基准无法保持，停止", flush=True)
                    stop = True
                    break
                m = trial(link, base, target, cfg)
                rec = {"A": A, "sign": sign, "target": target,
                       "metrics": m, "gains": gains.__dict__.copy(),
                       "retries": 0}
                if m is not None and m["pass"]:
                    best = replace(gains)
                else:
                    for k in range(cfg.retries):
                        gains = tune(gains, m, cfg)
                        if not at.apply_gains(link, gains, cfg):
                            print("  增益回显失败", flush=True)
                            break
                        if not aim_base(link, base):
                            print("  换参后基准不稳", flush=True)
                            break
                        m = trial(link, base, target, cfg)
                        rec["retries"] = k + 1
                        rec["metrics"] = m
                        rec["gains"] = gains.__dict__.copy()
                        if m is not None and m["pass"]:
                            best = replace(gains)
                            break
                    if m is None or not m["pass"]:
                        print("  幅度 %+0.1f° 重试后仍不通过，停止递增"
                              % (sign * A), flush=True)
                        stop = True
                        break
                trials.append(rec)
                aim_base(link, base)
                if at.STOP:
                    stop = True
                    break
    finally:
        at.STOP = False  # 允许恢复命令等待回读
        try:
            link.send("PGR")
            link.send("PGR")
        except Exception:
            pass
        target_g = best if cfg.apply_best else at.Gains.from_frame(f)
        try:
            ok_a = at.send_expect(
                link, target_g.angle_cmd(),
                lambda fr: abs(fr["akp"] - target_g.angle_kp) < 1e-3
                and abs(fr["aki"] - target_g.angle_ki) < 1e-3
                and abs(fr["akd"] - target_g.angle_kd) < 1e-3, retries=3)
            ok_s = at.send_expect(
                link, target_g.speed_cmd(),
                lambda fr: abs(fr["skp"] - target_g.speed_kp) < 1e-3
                and abs(fr["ski"] - target_g.speed_ki) < 1e-3
                and abs(fr["skd"] - target_g.speed_kd) < 1e-3, retries=3)
            if not (ok_a and ok_s):
                print("警告：增益回显未确认，请断电重启恢复默认值。", flush=True)
        except Exception as exc:
            print("恢复参数异常:", exc, flush=True)

        outdir = cfg.outdir or ("pitch_step_%s"
                                % __import__("time").strftime("%Y%m%d_%H%M%S"))
        os.makedirs(outdir, exist_ok=True)
        out = os.path.join(outdir, "report.json")
        try:
            with open(out, "w", encoding="utf-8") as fh:
                json.dump({"base": base, "initial_gains": f and
                           at.Gains.from_frame(f).__dict__,
                           "best_gains": best.__dict__,
                           "trials": trials, "amps": amps,
                           "criteria": {"settle_tol": cfg.settle_tol,
                                        "settle_time": cfg.settle_time,
                                        "overshoot": cfg.overshoot}},
                          fh, ensure_ascii=False, indent=2)
            print("报告:", out, flush=True)
        except Exception as exc:
            print("保存报告失败:", exc, flush=True)
        print("最终参数（%s）:" % ("最佳" if cfg.apply_best else "基线"), flush=True)
        print("  " + target_g.angle_cmd(), flush=True)
        print("  " + target_g.speed_cmd(), flush=True)


def parse_args():
    ap = argparse.ArgumentParser(description="Pitch 阶梯递增自动调参（PG 参考）")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--base", type=float, default=None,
                    help="基准角（默认取启动时实际角）")
    ap.add_argument("--amps",
                    default="0.5,1,2,3,4,5,6,8,10,12,15,18,22,26,30,35",
                    help="递增的目标角幅度列表（deg）")
    ap.add_argument("--window", dest="window_s", type=float, default=2.0)
    ap.add_argument("--settle-tol", type=float, default=0.25)
    ap.add_argument("--settle-time", type=float, default=0.8)
    ap.add_argument("--overshoot", type=float, default=0.15)
    ap.add_argument("--retries", type=int, default=4)
    ap.add_argument("--settle-timeout", type=float, default=6.0)
    ap.add_argument("--max-error", type=float, default=50.0)
    ap.add_argument("--max-current", type=float, default=15000.0)
    ap.add_argument("--yes", action="store_true")
    ap.add_argument("--apply-best", action="store_true",
                    help="结束时保留最佳增益（默认恢复基线）")
    ap.add_argument("--outdir", default=None)
    a = ap.parse_args()
    if a.retries < 0:
        ap.error("--retries 不能为负")
    return a


def main():
    cfg = parse_args()
    at.STOP = False
    signal.signal(signal.SIGINT, at._on_sigint)
    link = None
    try:
        link = at.Link(cfg.port)
        run(link, cfg)
        return 0
    except at.SafetyAbort as exc:
        print("\n[安全中止]", exc, flush=True)
        return 3
    except RuntimeError as exc:
        print("\n[就绪检查失败]", exc, flush=True)
        return 2
    finally:
        if link is not None:
            link.close()


if __name__ == "__main__":
    sys.exit(main())