#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pitch 在线自动调参（C-board / RM2027，台架专用）。

观测 UART6 的 54 通道 JustFloat 遥测（50 Hz），用现有 PA/PS/PR/PT 命令
闭环调 Pitch PID。

激励：现有固件没有“直接设 Pitch 目标”的命令。唯一能自动产生参考阶跃的
途径是视觉 trim：AUTO_AIM（SB 中位）+ 视觉目标有效（TRACKING=1）时，
`PT <deg>` 会让锁存的视觉参考平移 trim 增量。脚本先用小阶跃验证；目标
不动就拒绝继续，并提示原因。

算法：坐标下降。每个候选值做一次阶跃，代价
    J = 1.2*IAE + 1.5*|稳态误差| + 1.0*超调 + 0.3*调节时间 + 0.15*电流
        (+0.5 若速度积分长时间饱和)
均按实际阶跃归一化，并扣除阶跃前基线。轴没动、参考不稳、安全状态变化
的试验判无效。

安全：仅 safety=ACTIVE / stop=0 / 遥控在线 / SB=中位时发命令；候选增益有
保守上下限；试验中越限立即中止；退出（含 Ctrl-C）恢复启动时的增益和 trim。
增益只写 RAM，断电恢复 robot_config.h 默认值。

用法：
    python3 auto_tune.py --monitor
    python3 auto_tune.py --check --yes
    python3 auto_tune.py --auto --yes --params speed_ki,angle_kp,speed_kp,angle_kd
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import struct
import sys
import time
from dataclasses import dataclass, replace

try:
    import serial
except ImportError:  # pragma: no cover
    sys.exit("需要 pyserial: pip install pyserial")

TAIL = b"\x00\x00\x80\x7f"
NCH = 54
FRAME_LEN = NCH * 4 + 4

CH = {
    "sys": 0, "mode": 1, "opcmd": 2, "target": 3, "angle": 4, "err": 5,
    "gyro": 6, "ang_p": 7, "ang_i": 8, "ang_d": 9, "ang_out": 10, "ang_lim": 11,
    "spd_ref": 12, "spd_fdb": 13, "spd_err": 14, "spd_p": 15, "spd_i": 16,
    "spd_d": 17, "spd_out": 18, "spd_lim": 19, "cur": 20, "enc": 21, "ff": 22,
    "yaw_off": 23,
    "akp": 31, "aki": 32, "akd": 33, "skp": 34, "ski": 35, "skd": 36,
    "ptr": 37, "ytr": 38,
    "rc": 39, "rcd": 40, "failsafe": 41, "framelost": 42, "swmask": 43,
    "sa": 44, "sb": 45, "enreq": 46, "stop": 47, "safety": 48, "reason": 49,
    "lx": 50, "ly": 51, "rx": 52, "ry": 53,
}

PARAM_BOUNDS = {
    "angle_kp": (20.0, 300.0), "angle_ki": (0.0, 20.0), "angle_kd": (0.0, 5.0),
    "speed_kp": (3.0, 60.0), "speed_ki": (0.0, 60.0), "speed_kd": (0.0, 3.0),
}
MACRO = {
    "angle_kp": "PITCH_ANGLE_KP", "angle_ki": "PITCH_ANGLE_KI",
    "angle_kd": "PITCH_ANGLE_KD", "speed_kp": "PITCH_SPEED_KP",
    "speed_ki": "PITCH_SPEED_KI", "speed_kd": "PITCH_SPEED_KD",
}

STOP = False


def _on_sigint(*_args):
    global STOP
    _ = _args  # 仅用于匹配 signal 回调签名
    STOP = True
    print("\n[中断] 正在恢复参数...", flush=True)


class SafetyAbort(RuntimeError):
    pass


class Frame:
    __slots__ = ("t", "v")

    def __init__(self, t, v):
        self.t = t
        self.v = v

    def __getitem__(self, k):
        return self.v[CH[k] if isinstance(k, str) else k]


def val(f, k):
    return f[k]


def avg(fs, k):
    return sum(f[k] for f in fs) / len(fs) if fs else 0.0


def plausible(v):
    return (0.0 <= v[48] <= 3.0 and v[47] in (0.0, 1.0)
            and v[39] in (0.0, 1.0) and v[45] in (0.0, 1.0, 2.0, 3.0)
            and -2000.0 < v[4] < 2000.0 and -100.0 < v[3] < 100.0)


class Link:
    def __init__(self, port, baud=115200):
        self.ser = serial.Serial(port, baud, timeout=0.02)
        self.ser.reset_input_buffer()
        self.buf = bytearray()
        self.last = None
        self.last_sys = None
        self.last_cmd = 0.0

    def _pump(self):
        chunk = self.ser.read(8192)
        if chunk:
            self.buf += chunk
        out = []
        while True:
            i = self.buf.find(TAIL)
            if i < 0:
                if len(self.buf) > FRAME_LEN:
                    del self.buf[:-FRAME_LEN]
                break
            end = i + 4
            if end < FRAME_LEN:
                del self.buf[:end]
                continue
            raw = bytes(self.buf[end - FRAME_LEN:end])
            del self.buf[:end]
            v = struct.unpack("<%df" % NCH, raw[:-4])
            if not plausible(v):
                continue
            if self.last_sys is not None and v[0] < self.last_sys - 1000.0:
                continue
            self.last_sys = v[0]
            fr = Frame(time.monotonic(), v)
            out.append(fr)
            self.last = fr
        return out

    def capture(self, seconds):
        end = time.monotonic() + seconds
        out = []
        while time.monotonic() < end and not STOP:
            got = self._pump()
            out += got
            if not got:
                time.sleep(0.002)
        return out

    def wait(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not STOP:
            got = self._pump()
            for fr in got:
                if pred(fr):
                    return fr
            if not got:
                time.sleep(0.002)
        return None

    def send(self, cmd):
        dt = time.monotonic() - self.last_cmd
        if dt < 0.15:
            time.sleep(0.15 - dt)
        self.ser.write((cmd + "\r\n").encode())
        self.ser.flush()
        self.last_cmd = time.monotonic()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


@dataclass
class Gains:
    angle_kp: float
    angle_ki: float
    angle_kd: float
    speed_kp: float
    speed_ki: float
    speed_kd: float

    @classmethod
    def from_frame(cls, f):
        return cls(f["akp"], f["aki"], f["akd"], f["skp"], f["ski"], f["skd"])

    def angle_cmd(self):
        return "PA %.6g %.6g %.6g" % (self.angle_kp, self.angle_ki, self.angle_kd)

    def speed_cmd(self):
        return "PS %.6g %.6g %.6g" % (self.speed_kp, self.speed_ki, self.speed_kd)

    def config_snippet(self):
        return "\n".join(
            "#define %-16s %gf" % (MACRO[k], getattr(self, k))
            for k in MACRO
        )


@dataclass
class Trial:
    valid: bool
    reason: str = ""
    step: float = 0.0
    cost: float = math.inf
    iae: float = 0.0
    steady: float = 0.0
    overshoot: float = 0.0
    settle: float = 1.0
    effort: float = 0.0
    sat: float = 0.0
    moved: float = 0.0

    @classmethod
    def invalid(cls, reason):
        return cls(False, reason=reason)

    def line(self):
        if not self.valid:
            return "invalid: %s" % self.reason
        return ("J=%.3f IAE=%.3f steady=%+.3f ovs=%.3f settle=%.2f "
                "eff=%.3f sat=%2.0f%% moved=%.2f step=%+.2f" % (
                    self.cost, self.iae, self.steady, self.overshoot,
                    self.settle, self.effort, 100.0 * self.sat,
                    self.moved, self.step))


def _check_frames(frames, cfg):
    for f in frames:
        if (int(f["safety"]) != 2 or int(f["stop"]) != 0
                or int(f["rc"]) != 1):
            raise SafetyAbort("安全状态变化: safety=%d stop=%d rc=%d" % (
                int(f["safety"]), int(f["stop"]), int(f["rc"])))
        if abs(f["err"]) > cfg.max_error:
            raise SafetyAbort("角度误差越限 %.1f deg" % f["err"])
        if abs(f["gyro"]) > cfg.max_gyro:
            raise SafetyAbort("角速度越限 %.0f deg/s" % f["gyro"])
        if abs(f["cur"]) > cfg.max_current:
            raise SafetyAbort("电流越限 %.0f" % f["cur"])


def send_expect(link, cmd, pred, timeout=0.8, retries=2):
    """Send a command and wait for its echo, resending on loss.

    The firmware keeps only one pending command line; two lines that arrive
    within one 20 ms telemetry cycle can overwrite each other. The host
    therefore spaces commands and retries when the echo is missing."""
    for _ in range(retries + 1):
        link.send(cmd)
        fr = link.wait(pred, timeout)
        if fr is not None:
            return fr
        time.sleep(0.15)
    return None


def _restore_trim(link, base_trim):
    send_expect(link, "PT %.4f" % base_trim,
                lambda f: abs(f["ptr"] - base_trim) < 0.05)


def wait_quiet(link, timeout=4.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end and not STOP:
        fs = link.capture(0.6)
        if len(fs) < 10:
            continue
        angles = [f["angle"] for f in fs]
        gyro = max(abs(f["gyro"]) for f in fs)
        if max(angles) - min(angles) < 0.08 and gyro < 8.0:
            return True
    return False


def run_trim_trial(link, base_trim, amplitude, cfg):
    if STOP:
        return Trial.invalid("interrupted")
    pre = link.capture(cfg.pre_s)
    if len(pre) < 8:
        return Trial.invalid("telemetry missing (pre)")
    _check_frames(pre, cfg)
    tgt = [f["target"] for f in pre]
    if max(tgt) - min(tgt) > cfg.stable_tol:
        return Trial.invalid("target unstable %.2f deg" % (max(tgt) - min(tgt)))
    tgt0 = sum(tgt) / len(tgt)
    ang0 = avg(pre, "angle")
    err0 = avg(pre, "err")
    if not (-21.0 < tgt0 < 19.0):
        return Trial.invalid("target %.1f near soft limit" % tgt0)
    new_trim = base_trim + amplitude
    if abs(new_trim) > 9.5:
        return Trial.invalid("trim %.1f out of range" % new_trim)

    echo = send_expect(link, "PT %.4f" % new_trim,
                       lambda f: abs(f["ptr"] - new_trim) < 0.05)
    if echo is None:
        _restore_trim(link, base_trim)
        return Trial.invalid("PT not echoed (command rejected?)")

    stepf = link.wait(
        lambda f: abs(f["target"] - tgt0) > max(0.4, 0.5 * abs(amplitude)),
        cfg.step_timeout)
    if stepf is None:
        _restore_trim(link, base_trim)
        link.capture(cfg.reset_s)
        return Trial.invalid("no reference step: vision TRACKING=0?")

    resp = link.capture(cfg.window_s)
    _restore_trim(link, base_trim)
    link.capture(cfg.reset_s)
    _check_frames(resp, cfg)
    if len(resp) < 10:
        return Trial.invalid("telemetry missing (response)")

    tgtf = avg(resp[-6:], "target")
    step = tgtf - tgt0
    if abs(step) < 0.5 * abs(amplitude):
        return Trial.invalid("reference step too small %.2f" % step)
    angles = [f["angle"] for f in resp]
    errs = [f["err"] - err0 for f in resp]
    moved = max(abs(a - ang0) for a in angles)
    if moved < 0.25 * abs(step):
        return Trial.invalid("axis did not move (stiction) moved=%.2f" % moved)

    amp = abs(step)
    iae = sum(abs(e) for e in errs) / len(errs) / amp
    steady = sum(errs[-6:]) / 6.0 / amp
    direction = 1.0 if step > 0.0 else -1.0
    peak = max(direction * (a - ang0) for a in angles)
    final = direction * (sum(angles[-6:]) / 6.0 - ang0)
    overshoot = max(0.0, peak - final) / amp
    settle = 1.0
    for i in range(len(errs)):
        if all(abs(errs[j]) < 0.15 * amp for j in range(i, len(errs))):
            settle = (resp[i].t - resp[0].t) / cfg.window_s
            break
    effort = sum(abs(f["cur"]) for f in resp) / len(resp) / 10000.0
    sat = sum(1 for f in resp if abs(f["spd_i"]) >= 4999.0) / len(resp)
    cost = (1.2 * iae + 1.5 * abs(steady) + 1.0 * overshoot
            + 0.3 * settle + 0.15 * effort)
    if sat > 0.5:
        cost += 0.5
    return Trial(True, "", step, cost, iae, steady, overshoot, settle,
                 effort, sat, moved)


def apply_gains(link, g, cfg):
    f = link.last
    if f is None:
        return False
    cur = Gains.from_frame(f)
    changed = False
    if (abs(cur.angle_kp - g.angle_kp) > 1e-6
            or abs(cur.angle_ki - g.angle_ki) > 1e-6
            or abs(cur.angle_kd - g.angle_kd) > 1e-6):
        ok = send_expect(
            link, g.angle_cmd(),
            lambda fr: abs(fr["akp"] - g.angle_kp) < 1e-3
            and abs(fr["aki"] - g.angle_ki) < 1e-3
            and abs(fr["akd"] - g.angle_kd) < 1e-3)
        if ok is None:
            return False
        changed = True
    if (abs(cur.speed_kp - g.speed_kp) > 1e-6
            or abs(cur.speed_ki - g.speed_ki) > 1e-6
            or abs(cur.speed_kd - g.speed_kd) > 1e-6):
        ok = send_expect(
            link, g.speed_cmd(),
            lambda fr: abs(fr["skp"] - g.speed_kp) < 1e-3
            and abs(fr["ski"] - g.speed_ki) < 1e-3
            and abs(fr["skd"] - g.speed_kd) < 1e-3)
        if ok is None:
            return False
        changed = True
    if changed:
        wait_quiet(link, cfg.settle_timeout)
    return True


def evaluate(link, gains, cfg, base_trim):
    if not apply_gains(link, gains, cfg):
        return math.inf, "gain echo failed", []
    wait_quiet(link, cfg.settle_timeout)
    trials = []
    for i in range(cfg.trials):
        amp = cfg.amplitude if (i % 2 == 0) else -cfg.amplitude
        tr = run_trim_trial(link, base_trim, amp, cfg)
        trials.append(tr)
        if STOP:
            break
        time.sleep(cfg.between_s)
    valid = [t for t in trials if t.valid]
    if not valid:
        reason = trials[0].reason if trials else "no trial"
        return math.inf, reason, trials
    cost = sum(t.cost for t in valid) / len(valid)
    return cost, "", trials


def candidates(param, cur):
    lo, hi = PARAM_BOUNDS[param]
    if cur <= 1e-9:
        vals = [0.0, 1.0, 2.0, 5.0]
    else:
        vals = [cur * 0.6, cur * 0.8, cur, cur * 1.25, cur * 1.6]
    out = []
    for v in vals:
        v = round(max(lo, min(hi, v)), 3)
        if v not in out:
            out.append(v)
    return out


def send_gains(link, g):
    link.send(g.angle_cmd())
    link.send(g.speed_cmd())


def preflight(link, require_auto_aim=True):
    fs = link.capture(1.2)
    if len(fs) < 20:
        raise RuntimeError("遥测帧太少：检查 UART6 连接、115200 波特率和固件遥测开关")
    f = link.last
    for fr in fs[-20:]:
        if (int(fr["safety"]) != 2 or int(fr["stop"]) != 0
                or int(fr["rc"]) != 1):
            raise RuntimeError(
                "未就绪：safety=%d stop=%d rc=%d（需要 ACTIVE/0/1，SA 上拨并确认遥控在线）"
                % (int(fr["safety"]), int(fr["stop"]), int(fr["rc"])))
    if require_auto_aim:
        sb = int(f["sb"])
        if sb != 2:
            raise RuntimeError("当前 SB=%d，请把 SB 拨到中位（AUTO_AIM）再运行" % sb)
        if not (-21.0 < f["target"] < 19.0):
            raise RuntimeError("目标角 %.1f 太靠近软限位，请把 Pitch 放到行程中段"
                               % f["target"])
        trim = f["ptr"]
        if send_expect(link, "PT %.4f" % trim,
                       lambda fr: abs(fr["ptr"] - trim) < 0.05) is None:
            raise RuntimeError("PT 命令没有回读：检查 UART6 下行或固件命令解析")
    return f


def describe(f):
    return ("t=%.1fs safety=%d stop=%d rc=%d SB=%d | target=%7.2f angle=%7.2f "
            "err=%+5.2f I=%6.0f out=%6.0f cur=%5.0f | A=%.3g/%.3g/%.3g "
            "S=%.3g/%.3g/%.3g trim=%.2f" % (
                f["sys"] / 1000.0, int(f["safety"]), int(f["stop"]),
                int(f["rc"]), int(f["sb"]), f["target"], f["angle"], f["err"],
                f["spd_i"], f["spd_out"], f["cur"], f["akp"], f["aki"],
                f["akd"], f["skp"], f["ski"], f["skd"], f["ptr"]))


def monitor(link):
    print("监控中（只读），Ctrl-C 退出", flush=True)
    while not STOP:
        fs = link.capture(0.5)
        if not fs:
            print("无遥测", flush=True)
            continue
        print(describe(fs[-1]), flush=True)


def check(link, cfg):
    f = preflight(link, True)
    print("当前:", describe(f), flush=True)
    if not cfg.yes:
        input("即将发送一次 PT %+.1f deg 激励，按回车继续，Ctrl-C 取消: "
              % cfg.amplitude)
    base_trim = f["ptr"]
    try:
        tr = run_trim_trial(link, base_trim, cfg.amplitude, cfg)
    finally:
        _restore_trim(link, base_trim)
    print("结果:", tr.line(), flush=True)
    if not tr.valid:
        if "no reference step" in tr.reason:
            print("提示：PT 没有改变保持目标。需要 SB 中位 + 视觉在线且 "
                  "TRACKING=1 + 目标静止。", flush=True)
            print("      若视觉暂时不可用，可在固件里加一条直接设 Pitch "
                  "参考的 PG 命令，摆脱对视觉的依赖。", flush=True)
        return 2
    return 0


def auto_tune(link, cfg):
    f = preflight(link, True)
    base = Gains.from_frame(f)
    base_trim = f["ptr"]
    print("基线:", base.angle_cmd(), "|", base.speed_cmd(), flush=True)
    print("参数: %s  振幅: %.1f deg  试验数/候选: %d"
          % (",".join(cfg.params), cfg.amplitude, cfg.trials), flush=True)
    if not cfg.yes:
        input("按回车开始自动调参，Ctrl-C 取消: ")

    records = []
    best = base
    best_cost = math.inf
    completed = False
    try:
        cost, reason, trs = evaluate(link, base, cfg, base_trim)
        best_cost = cost
        if math.isfinite(cost):
            print("基线: J=%.3f" % cost, flush=True)
        else:
            print("基线无效:", reason, flush=True)
        for tr in trs:
            print("   ", tr.line(), flush=True)
        records.append({"param": "baseline", "value": None, "cost": cost,
                        "valid": math.isfinite(cost),
                        "trials": [t.line() for t in trs]})
        if not math.isfinite(cost):
            print("基线阶跃就无效，停止调参。请先看 --check 的提示。", flush=True)
            return 2

        for p in cfg.params:
            cur = getattr(best, p)
            cur_cost = best_cost
            best_val, best_val_cost = cur, cur_cost
            for v in candidates(p, cur):
                if abs(v - cur) < 1e-6 or STOP:
                    continue
                g = replace(best, **{p: v})
                c, why, trs = evaluate(link, g, cfg, base_trim)
                ok = math.isfinite(c)
                print("%-9s = %-8g -> %s" % (
                    p, v, ("J=%.3f" % c) if ok else ("invalid: " + why)),
                    flush=True)
                for tr in trs:
                    print("    ", tr.line(), flush=True)
                records.append({"param": p, "value": v, "cost": c,
                                "valid": ok, "reason": why,
                                "trials": [t.line() for t in trs]})
                if ok and c < best_val_cost:
                    best_val, best_val_cost = v, c
            setattr(best, p, best_val)
            best_cost = best_val_cost
            print("==> %-9s = %.4g  (J=%.3f)" % (p, best_val, best_cost),
                  flush=True)
            if STOP:
                break
        completed = not STOP
    finally:
        try:
            target = best if (cfg.apply_best and completed) else base
            send_gains(link, target)
            fs = link.capture(0.4)
            fr = fs[-1] if fs else link.last
            ok = fr is not None and (
                abs(fr["akp"] - target.angle_kp) < 1e-3
                and abs(fr["aki"] - target.angle_ki) < 1e-3
                and abs(fr["akd"] - target.angle_kd) < 1e-3
                and abs(fr["skp"] - target.speed_kp) < 1e-3
                and abs(fr["ski"] - target.speed_ki) < 1e-3
                and abs(fr["skd"] - target.speed_kd) < 1e-3)
            if not ok:
                print("警告：增益回显未确认，请断电重启恢复默认值。", flush=True)
            _restore_trim(link, base_trim)
        except Exception as exc:
            print("恢复参数异常:", exc, flush=True)
        out = cfg.out or ("pitch_auto_tune_%s.json"
                          % time.strftime("%Y%m%d_%H%M%S"))
        try:
            with open(out, "w", encoding="utf-8") as fh:
                json.dump({"port": cfg.port, "base_gains": base.__dict__,
                           "best_gains": best.__dict__, "base_trim": base_trim,
                           "amplitude": cfg.amplitude, "params": cfg.params,
                           "records": records, "completed": completed},
                          fh, ensure_ascii=False, indent=2)
            print("报告:", out, flush=True)
        except Exception as exc:
            print("保存报告失败:", exc, flush=True)
        print("最终参数（%s）:" % ("已应用" if (cfg.apply_best and completed)
                                  else "已恢复基线"), flush=True)
        print("  " + best.angle_cmd(), flush=True)
        print("  " + best.speed_cmd(), flush=True)
        print("robot_config.h:", flush=True)
        for line in best.config_snippet().splitlines():
            print("  " + line, flush=True)
    return 0


def parse_args():
    ap = argparse.ArgumentParser(
        description="Pitch 在线自动调参（台架专用，需要视觉 TRACKING=1）")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--monitor", action="store_true", help="只读监控")
    ap.add_argument("--check", action="store_true", help="就绪 + 激励验证")
    ap.add_argument("--auto", action="store_true", help="自动调参")
    ap.add_argument("--amplitude", type=float, default=2.0,
                    help="PT 阶跃幅值，deg（1~4）")
    ap.add_argument("--pre", dest="pre_s", type=float, default=0.5)
    ap.add_argument("--window", dest="window_s", type=float, default=2.5)
    ap.add_argument("--reset", dest="reset_s", type=float, default=0.6)
    ap.add_argument("--between", dest="between_s", type=float, default=0.3)
    ap.add_argument("--settle-timeout", type=float, default=4.0)
    ap.add_argument("--step-timeout", type=float, default=1.5)
    ap.add_argument("--stable-tol", type=float, default=0.15)
    ap.add_argument("--trials", type=int, default=1,
                    help="每个候选的阶跃次数（>1 时正负交替）")
    ap.add_argument("--params", default="speed_ki,angle_kp,speed_kp,angle_kd")
    ap.add_argument("--yes", action="store_true", help="跳过确认提示")
    ap.add_argument("--apply-best", action="store_true",
                    help="结束时保留最佳增益（默认恢复基线）")
    ap.add_argument("--out", default=None, help="JSON 报告路径")
    ap.add_argument("--max-error", type=float, default=20.0)
    ap.add_argument("--max-gyro", type=float, default=400.0)
    ap.add_argument("--max-current", type=float, default=15000.0)
    a = ap.parse_args()
    a.params = [p.strip() for p in a.params.split(",") if p.strip()]
    for p in a.params:
        if p not in PARAM_BOUNDS:
            ap.error("未知参数 %s（可选: %s）" % (p, ", ".join(PARAM_BOUNDS)))
    if not (a.monitor or a.check or a.auto):
        ap.print_help()
        sys.exit(1)
    if not 0.5 <= a.amplitude <= 8.0:
        ap.error("--amplitude 必须在 0.5~8 deg")
    return a


def main():
    global STOP
    cfg = parse_args()
    signal.signal(signal.SIGINT, _on_sigint)
    link = Link(cfg.port)
    try:
        if cfg.monitor:
            monitor(link)
            return 0
        if cfg.check:
            return check(link, cfg)
        if cfg.auto:
            return auto_tune(link, cfg)
    except SafetyAbort as exc:
        print("\n[安全中止]", exc, flush=True)
        print("请检查机器人状态（SA/遥控/云台）后再试。", flush=True)
        return 3
    except RuntimeError as exc:
        print("\n[就绪检查失败]", exc, flush=True)
        return 2
    finally:
        link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())