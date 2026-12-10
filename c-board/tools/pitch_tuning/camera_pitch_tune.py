#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""独立相机俯仰云台（camera_pitch_gimbal 固件）在线调试脚本。

固件接口（tests/firmware/basic/camera_pitch_gimbal）：
  * 22 通道 JustFloat 遥测，UART6 115200；
  * 调参命令（必须 armed=0）：
        CV <gain>            视觉增益（0..1.0）
        PA <kp> <ki> <kd>    角度环（上限 80/10/2）
        PS <kp> <ki> <kd>    速度环（上限 40/50/0.5）
  * arm 顺序（脚本无法代替遥控）：
        SA 下位 -> 把 Pitch 放到 |pitch|<=5° -> SA 上拨 -> armed=1
  * 阶跃（armed=1 且 bench_state != HOLD）：必须带 "PB " 前缀的 ASCII
    毫度，如 "PB 2000"=2.000°；"PB HOLD" 回当前角保持。
    不带前缀的裸数字会被固件当成无效调参行，本脚本不会发送。
  * 参考以 BENCH_REFERENCE_STEP_DEG=0.06°/周期逼近 goal；
        bench 命令超过 350 ms 未刷新会转 HOLD，所以采集期间脚本每 150 ms
        重发同一目标（仍带 PB 前缀）以保持 ACTIVE。
  * 限幅：|目标|<=5°，|pitch|<6.5°，|rate|<15°/s；
        从 OFF 进入 ACTIVE 还要求 |pitch|<=2°、未在视觉跟随中。
  * 每条 bench 指令发出后，只有收到板端更新的 22 路遥测（now_ms 晚于
    发送前最后一帧）、bench_state=ACTIVE 且 goal 回读等于目标才算成功；
    回读缺失、掉使能、退出 ACTIVE、姿态/角速度越界、板端时间断档
    （>80 ms）时立即停止续发，下一帧不会继续本次运动。
  * 回基准除 goal 回读外，还要确认参考角与实测角都已返回基准；
    0.5 s 只作为最低观察时间，超时 3 s。
  * "PB HOLD"（仍使能）与 SA 下位撤销使能（armed=0）含义不同。

用法：
    # 只读监控状态
    python3 camera_pitch_tune.py --monitor

    # 就绪/arm 检查
    python3 camera_pitch_tune.py --check

    # 设置角度环（必须在 armed=0 时）
    python3 camera_pitch_tune.py --set-pa 15 0 0.15

    # 单个阶跃（2°），只观察，不改参数
    python3 camera_pitch_tune.py --step 2 --window 2

    # 扫描 ±1..±5，输出超调/稳定时间/稳态误差
    python3 camera_pitch_tune.py --sweep --out /tmp/camera_pitch_angle.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time

import camera_pitch_capture as capture

try:
    import serial
except ImportError:  # pragma: no cover
    sys.exit("需要 pyserial")

TAIL = b"\x00\x00\x80\x7f"
NCH = 22

# 与 tests/firmware/basic/camera_pitch_gimbal/main.c 的台架保护保持一致。
BENCH_CMD_PREFIX = "PB "
BENCH_GOAL_TOL_DEG = 0.05
TARGET_LIMIT_DEG = 5.0
ENTRY_PITCH_LIMIT_DEG = 2.0
PITCH_GUARD_DEG = 6.5
RATE_GUARD_DEG_S = 15.0
FRAME_FRESH_S = 0.25
READBACK_TIMEOUT_S = 0.5
ACTIVE_RESEND_S = 0.15
RETURN_BASE_MIN_S = 0.5
RETURN_BASE_TIMEOUT_S = 3.0
RETURN_REF_TOL_DEG = 0.1
RETURN_PITCH_TOL_DEG = 0.2

NAMES = {
    0: "now_ms", 1: "armed", 2: "following", 3: "cam_seq", 4: "cam_err",
    5: "goal", 6: "ref", 7: "pitch", 8: "spd_ref", 9: "rate", 10: "final_out",
    11: "visual_gain", 12: "akp", 13: "aki", 14: "akd",
    15: "skp", 16: "ski", 17: "skd",
    18: "current", 19: "temp", 20: "total_angle", 21: "bench_state",
}
CH = {v: k for k, v in NAMES.items()}


class Frame:
    __slots__ = ("t", "v")

    def __init__(self, t, v):
        self.t = t
        self.v = v

    def __getitem__(self, k):
        return self.v[CH[k] if isinstance(k, str) else k]


def plausible(v):
    return (0.0 <= v[0] < 1e9
            and v[1] in (0.0, 1.0)
            and v[21] in (0.0, 1.0, 2.0)
            and 0.0 <= v[12] <= 80.0 and 0.0 <= v[13] <= 10.0 and 0.0 <= v[14] <= 2.0
            and 0.0 <= v[15] <= 40.0 and 0.0 <= v[16] <= 50.0 and 0.0 <= v[17] <= 0.5
            and -90.0 < v[7] < 90.0
            and -40000.0 < v[18] < 40000.0
            and -20.0 < v[19] < 120.0
            and abs(v[4]) < 180.0
            and 0.0 <= v[11] <= 1.2)


class Link:
    def __init__(self, port, baud=115200, ser=None):
        self.ser = ser if ser is not None else serial.Serial(port, baud, timeout=0.02)
        self.ser.reset_input_buffer()
        # 复用 camera_pitch_capture 的精确分帧：按尾标记切帧、校验 22 路、
        # 全通道有限值，丢弃重复/回拨的板端时间。
        self.decoder = capture.FrameDecoder()
        self.last = None
        self.last_sys = None
        self.gap_count = 0
        self.last_cmd = 0.0

    def _pump(self):
        chunk = self.ser.read(8192)
        if not chunk:
            return []
        out = []
        now = time.monotonic()
        for v in self.decoder.feed(chunk):
            # 台架动作路径只接受 22 路、有限数值和合法状态。
            if len(v) != NCH or not plausible(v):
                continue
            ms = v[0]
            if self.last_sys is not None:
                dt = ms - self.last_sys
                if dt <= 0.0:
                    continue  # 重复/回拨：不更新新鲜度，也不能确认指令
                if dt > capture.MAX_GAP_MS:
                    # 断档：本帧作废并让进行中的台架动作立即中止；
                    # 空闲监视仍可用后续连续帧重新对齐。
                    self.gap_count += 1
                    self.last_sys = ms
                    self.last = None
                    continue
            self.last_sys = ms
            fr = Frame(now, v)
            out.append(fr)
            self.last = fr
        return out

    def capture(self, seconds):
        end = time.monotonic() + seconds
        out = []
        while time.monotonic() < end:
            got = self._pump()
            out += got
            if not got:
                time.sleep(0.002)
        return out

    def wait(self, pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            got = self._pump()
            for fr in got:
                if pred(fr):
                    return fr
            if not got:
                time.sleep(0.002)
        return None

    def send(self, line, spacing=0.06):
        dt = time.monotonic() - self.last_cmd
        if dt < spacing:
            time.sleep(spacing - dt)
        self.ser.write((line + "\n").encode())
        self.ser.flush()
        self.last_cmd = time.monotonic()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def describe(f):
    return ("t=%.1fs armed=%d bench=%d following=%d | goal=%+6.2f ref=%+6.2f "
            "pitch=%+6.2f cam_err=%+6.2f | out=%.0f cur=%.0f temp=%.0f | "
            "A=%.3g/%.3g/%.3g S=%.3g/%.3g/%.3g"
            % (f["now_ms"] / 1000.0, int(f["armed"]), int(f["bench_state"]),
               int(f["following"]), f["goal"], f["ref"], f["pitch"],
               f["cam_err"], f["final_out"], f["current"], f["temp"],
               f["akp"], f["aki"], f["akd"], f["skp"], f["ski"], f["skd"]))


def preflight(link):
    fs = link.capture(1.0)
    if len(fs) < 15:
        raise RuntimeError("22 通道遥测不足：检查独立固件是否在跑、DAP UART6 接线")
    f = link.last
    print("当前:", describe(f), flush=True)
    return f


def wait_armed(link, timeout=60.0):
    def ready(fr):
        return int(fr["armed"]) == 1

    fr = link.wait(ready, timeout)
    if fr is not None:
        print("已 arm:", describe(fr), flush=True)
    return fr


def set_gains(link, loop, values):
    f = link.last
    if int(f["armed"]) != 0 and int(f["bench_state"]) == 0:
        raise RuntimeError("armed 且非 bench：先进入 bench 或 SA 下位")
    if loop == "angle":
        kp, ki, kd = values
        cmd = "PA %.3f %.3f %.3f" % (kp, ki, kd)
        pred = lambda fr: (abs(fr["akp"] - kp) < 1e-3
                           and abs(fr["aki"] - ki) < 1e-3
                           and abs(fr["akd"] - kd) < 1e-3)
    elif loop == "speed":
        kp, ki, kd = values
        cmd = "PS %.3f %.3f %.3f" % (kp, ki, kd)
        pred = lambda fr: (abs(fr["skp"] - kp) < 1e-3
                           and abs(fr["ski"] - ki) < 1e-3
                           and abs(fr["skd"] - kd) < 1e-3)
    else:
        gain = values[0]
        cmd = "CV %.3f" % gain
        pred = lambda fr: abs(fr["visual_gain"] - gain) < 1e-3
    link.send(cmd)
    fr = link.wait(pred, 1.0)
    print("  %s -> %s" % (cmd, "OK" if fr is not None else "未回读"),
          flush=True)
    return fr is not None


def bench_command(deg):
    """台架指令编码：一律带 "PB " 前缀；deg=None 表示 HOLD。"""
    if deg is None:
        return BENCH_CMD_PREFIX + "HOLD"
    return BENCH_CMD_PREFIX + "%d" % int(round(deg * 1000.0))


def fresh_frame(link, max_age=FRAME_FRESH_S):
    f = link.last
    if f is None:
        return None, "无遥测"
    if time.monotonic() - f.t > max_age:
        return None, "遥测不新鲜（最后帧 %.2fs 前）" % (time.monotonic() - f.t)
    return f, ""


def state_error(fr, require_active=True):
    """台架期间的硬性中止条件；返回空串表示可以继续。"""
    pitch = fr["pitch"]
    rate = fr["rate"]
    goal = fr["goal"]
    if not (math.isfinite(pitch) and math.isfinite(rate) and math.isfinite(goal)):
        return "姿态/角速度/目标回读含非有限值"
    if int(fr["armed"]) != 1:
        return "掉使能（armed=0，与 HOLD 不同）"
    if require_active and int(fr["bench_state"]) != 1:
        if int(fr["bench_state"]) == 2:
            return "退出 ACTIVE：板端已转 HOLD"
        return "未进入 ACTIVE"
    # 与固件一致：严格小于才算健康，恰好到阈值即越界。
    if abs(pitch) >= PITCH_GUARD_DEG:
        return "姿态越界 %.2f°" % pitch
    if abs(rate) >= RATE_GUARD_DEG_S:
        return "角速度越界 %.1f°/s" % rate
    return ""


def send_and_confirm(link, deg, timeout=READBACK_TIMEOUT_S):
    """发送一条 PB 指令，等板端更新的 ACTIVE + 目标回读。

    只认发送之后新产生的帧（板端 now_ms 晚于发送前最后一帧），旧帧
    即使 goal 匹配也不算确认。
    """
    f, err = fresh_frame(link)
    if f is None:
        return None, err
    err = state_error(f, require_active=False)
    if err:
        return None, err
    sent_ms = f["now_ms"]
    gaps = link.gap_count
    link.send(bench_command(deg), spacing=0.0)
    saw_active = False
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        got = link._pump()
        if link.gap_count != gaps:
            return None, "板端时间断档（>%.0f ms），停止发送" % capture.MAX_GAP_MS
        for fr in got:
            if fr["now_ms"] <= sent_ms:
                continue  # 旧帧不能确认
            if int(fr["armed"]) != 1:
                return None, "掉使能（armed=0，与 HOLD 不同）"
            if int(fr["bench_state"]) == 2:
                return None, "退出 ACTIVE：板端已转 HOLD"
            if int(fr["bench_state"]) != 1:
                continue  # 板端还没处理到这条指令，继续等
            saw_active = True
            # 确认路径复用同一套边界判断（非有限值、>= 阈值均拒绝）。
            err = state_error(fr)
            if err:
                return None, err
            if abs(fr["goal"] - deg) <= BENCH_GOAL_TOL_DEG:
                return fr, ""
        if not got:
            time.sleep(0.002)
    detail = ("目标未回读（%.2fs 内无匹配的新帧）" % timeout if saw_active
              else "未进入 ACTIVE（%.2fs 内无更新的 ACTIVE 回读）" % timeout)
    return None, detail


def keep_active(link, deg, seconds):
    """保持 ACTIVE 并按 PB 编码续发；任一中止条件出现立即停止续发。

    返回 (frames, error)；error 非空表示已中止且不再发送。
    """
    frames = []
    end = time.monotonic() + seconds
    last_send = time.monotonic()
    last_frame = last_send
    gaps = link.gap_count
    while time.monotonic() < end:
        now = time.monotonic()
        if now - last_frame > FRAME_FRESH_S:
            return frames, "失帧：%.2fs 无新遥测，停止续发" % (now - last_frame)
        got = link._pump()
        if link.gap_count != gaps:
            return frames, "板端时间断档（>%.0f ms），停止续发" % capture.MAX_GAP_MS
        for fr in got:
            err = state_error(fr)
            if err:
                return frames, err
            if abs(fr["goal"] - deg) > BENCH_GOAL_TOL_DEG:
                return frames, "回读目标不匹配（%.2f° != %.2f°），停止续发" % (
                    fr["goal"], deg)
            if frames and fr["now_ms"] <= frames[-1]["now_ms"]:
                continue  # 重复/回拨的板端时间不进入评分
            frames.append(fr)
            last_frame = now
        if now - last_send >= ACTIVE_RESEND_S:
            link.send(bench_command(deg), spacing=0.0)
            last_send = now
        if not got:
            time.sleep(0.002)
    return frames, ""


def keep_base(link, base, min_s=RETURN_BASE_MIN_S,
              timeout_s=RETURN_BASE_TIMEOUT_S):
    """回基准：确认参考角与实测角都返回 base。

    固定的 min_s 只作为最低观察时间；未返回则持续续发到 timeout_s。
    """
    _, err = send_and_confirm(link, base)
    if err:
        return err
    start = time.monotonic()
    last_send = start
    last_frame = start
    gaps = link.gap_count
    while time.monotonic() - start < timeout_s:
        now = time.monotonic()
        if link.gap_count != gaps:
            return "板端时间断档（>%.0f ms），停止续发" % capture.MAX_GAP_MS
        if now - last_frame > FRAME_FRESH_S:
            return "失帧：%.2fs 无新遥测，停止续发" % (now - last_frame)
        if now - last_send >= ACTIVE_RESEND_S:
            link.send(bench_command(base), spacing=0.0)
            last_send = now
        got = link._pump()
        for fr in got:
            err = state_error(fr)
            if err:
                return err
            if abs(fr["goal"] - base) > BENCH_GOAL_TOL_DEG:
                return "回读目标不匹配（%.2f° != %.2f°）" % (fr["goal"], base)
            last_frame = now
            if (now - start >= min_s
                    and abs(fr["ref"] - base) <= RETURN_REF_TOL_DEG
                    and abs(fr["pitch"] - base) <= RETURN_PITCH_TOL_DEG):
                return ""
        if not got:
            time.sleep(0.002)
    last = link.last
    tail = ("ref=%+.2f pitch=%+.2f" % (last["ref"], last["pitch"])
            if last is not None else "无遥测")
    return "回基准未确认（%s，%.1fs 超时）" % (tail, timeout_s)


def score_step(frames, base, target, cfg, require_armed=True):
    """纯离线评分：帧 -> 超调/稳定时间/稳态误差等。

    - 超调按“相对命令目标的有向越界”计算：目标 +5、峰值 +4.4、最终 +3.7
      时超调为 0（旧实现按峰值相对最终值，会误报 14%）。
    - 稳定时间用板端 now_ms；要求连续进容差带，并在录波内至少保持
      cfg.settle_hold 秒。末尾才进带记为 unconfirmed，本试验不能 PASS。
    """
    if frames is None or len(frames) < 20:
        return None, "帧太少"
    if require_armed and any(int(fr["armed"]) != 1 for fr in frames):
        return None, "采集过程中未保持 armed=1"
    if not (math.isfinite(cfg.settle_hold) and cfg.settle_hold > 0.0):
        return None, "settle_hold 必须为有限正数"
    # 复用 camera_pitch_capture.py 的采样间隔上限：大间隙、重复或回拨的
    # 板端时间都不能当作“连续保持”。
    for prev, current in zip(frames, frames[1:]):
        dt = current["now_ms"] - prev["now_ms"]
        if not (0.0 < dt <= capture.MAX_GAP_MS):
            return None, "板端时间重复/回拨/断档（dt=%.0f ms）" % dt
    step = target - base
    if abs(step) < 1e-6:
        return None, "阶跃为零"
    direction = 1.0 if step > 0 else -1.0
    amp = abs(step)
    pitches = [fr["pitch"] for fr in frames]
    now = [fr["now_ms"] for fr in frames]
    final = sum(pitches[-8:]) / 8.0
    steady = target - final
    peak_disp = max(direction * (p - base) for p in pitches)
    overshoot = max(0.0, peak_disp - amp) / amp
    moved = max(abs(p - base) for p in pitches)
    hold_s = float(cfg.settle_hold)
    settle = cfg.window
    settle_confirmed = False
    settle_reason = "未进入容差带"
    for i in range(len(frames)):
        if all(abs(frames[j]["pitch"] - target) <= cfg.settle_tol
               for j in range(i, len(frames))):
            # 直接用板端经过秒数比较，避免整数毫秒取整把亚毫秒的保持时长变成 0。
            if (now[-1] - now[i]) / 1000.0 >= hold_s:
                settle = (now[i] - now[0]) / 1000.0
                settle_confirmed = True
                settle_reason = ""
            else:
                settle_reason = ("稳定保持不足 %.2fs（录波末尾才进带）"
                                 % cfg.settle_hold)
            break
    prev = 0
    osc = 0
    for fr in frames[int(0.15 * len(frames)):]:
        e = target - fr["pitch"]
        s = 1 if e > 0.1 else (-1 if e < -0.1 else 0)
        if s and prev and s != prev:
            osc += 1
        if s:
            prev = s
    m = dict(offset=step, step=step, base=base, target=target,
             final=final, steady=steady, overshoot=overshoot,
             settle=settle, settle_confirmed=settle_confirmed,
             settle_reason=settle_reason, osc=osc, moved=moved,
             max_current=max(abs(fr["current"]) for fr in frames),
             max_output=max(abs(fr["final_out"]) for fr in frames),
             ref_final=sum(fr["ref"] for fr in frames[-8:]) / 8.0)
    m["pass"] = (settle_confirmed
                 and abs(steady) <= cfg.settle_tol
                 and settle <= cfg.settle_time
                 and overshoot <= cfg.overshoot
                 and osc <= 2
                 and moved >= 0.6 * amp)
    return m, ""


def trial(link, offset, cfg):
    # 第一次发送前：新鲜遥测、使能、跟随状态、初始角和目标范围先全部核对。
    f, err = fresh_frame(link)
    if f is None:
        return None, err
    if int(f["armed"]) != 1:
        return None, "未 arm"
    if int(f["bench_state"]) == 2:
        return None, "bench 处于 HOLD：需要 SA 下位再上拨重新 arm"
    if int(f["bench_state"]) == 0:
        if int(f["following"]) != 0:
            return None, "视觉跟随中：固件会忽略 bench 指令，先停视觉"
        if abs(f["pitch"]) > ENTRY_PITCH_LIMIT_DEG:
            return None, "初始角 %.2f° 超出 bench 进入窗口 ±%.1f°" % (
                f["pitch"], ENTRY_PITCH_LIMIT_DEG)
    base = f["pitch"]
    target = base + offset
    if abs(target) > TARGET_LIMIT_DEG:
        return None, "目标 %.2f 超过 ±5°" % target
    lo = max(-12.0, base - 8.0) + 1.0
    hi = min(12.0, base + 8.0) - 1.0
    if not lo <= target <= hi:
        return None, "目标 %.2f° 超出参考窗口 [%.1f, %.1f]" % (target, lo, hi)

    _, err = send_and_confirm(link, base)
    if err:
        return None, "进入 ACTIVE 失败：" + err
    _, err = send_and_confirm(link, target)
    if err:
        return None, "阶跃指令未确认：" + err
    frames, err = keep_active(link, target, cfg.window)
    if err:
        return None, "采集中止：" + err
    err = keep_base(link, base)
    if err:
        return None, "回基准中止：" + err
    if len(frames) < 20:
        return None, "帧太少"
    return score_step(frames, base, target, cfg)


def print_metrics(m):
    if m is None:
        return
    settle_txt = ("%.2fs" % m["settle"]) if m.get("settle_confirmed") \
        else "unconfirmed"
    print("  %+4.1f° -> final=%+6.2f steady=%+.2f ovs=%3.0f%% settle=%s "
          "osc=%d moved=%.2f cur=%.0f %s"
          % (m["offset"], m["final"], m["steady"], 100.0 * m["overshoot"],
             settle_txt, m["osc"], m["moved"], m["max_current"],
             "PASS" if m["pass"] else "FAIL"), flush=True)


def hold(link):
    """发 "PB HOLD"（仅 ACTIVE 时有效）。

    HOLD 保持位置但仍使能（armed=1、bench_state=2）；SA 下位撤销使能
    （armed=0）是操作员动作，二者含义不同，脚本不会把断使能当 HOLD。
    """
    if link is None:
        return False
    f = link.last
    if f is None:
        print("无遥测，跳过 HOLD", flush=True)
        return False
    if int(f["armed"]) != 1:
        print("已断使能（armed=0）：撤销使能，不是 HOLD；不发指令", flush=True)
        return False
    if int(f["bench_state"]) == 2:
        print("已在 HOLD（armed=1）", flush=True)
        return True
    if int(f["bench_state"]) != 1:
        print("bench 未 ACTIVE（OFF）：固件会忽略 HOLD；不发指令", flush=True)
        return False
    link.send(bench_command(None), spacing=0.0)
    fr = link.wait(lambda fr: int(fr["armed"]) == 1 and int(fr["bench_state"]) == 2,
                   0.6)
    if fr is None:
        print("HOLD 未回读", flush=True)
        return False
    print("HOLD 已确认（armed=1，bench=HOLD）；请 SA 下位断使能", flush=True)
    return True


def arm_or_wait(link, cfg):
    f = link.last
    if int(f["armed"]) == 1:
        return f
    if int(f["bench_state"]) == 2:
        raise RuntimeError("bench 在 HOLD：先 SA 下位，再重新 arm")
    print("等待 arm：SA 下位 -> 将 Pitch 放到 |pitch|<=5° -> SA 上拨",
          flush=True)
    return wait_armed(link, cfg.arm_timeout)


def aborted(why):
    """该 trial 失败是否意味着台架必须整体停下（不能继续下一次运动）。"""
    return any(token in why for token in
               ("HOLD", "使能", "断档", "失帧", "越界", "回基准", "未确认", "停止"))


def save_report(cfg, base, results):
    out = cfg.out or ("/tmp/camera_pitch_angle_%s.json"
                      % time.strftime("%Y%m%d_%H%M%S"))
    data = {"base": base, "offsets": [m["offset"] for m in results],
            "results": results}
    try:
        with open(out, "w", encoding="utf-8") as fh:
            json.dump(data, fh, ensure_ascii=False, indent=2)
        print("报告:", out, flush=True)
    except Exception as exc:
        print("保存报告失败:", exc, flush=True)
    if results:
        passed = sum(1 for m in results if m["pass"])
        worst_o = max(results, key=lambda m: m["overshoot"])
        worst_s = max(results, key=lambda m: m["settle"])
        print("汇总: %d/%d PASS；最大超调 %+0.1f° %.0f%%；最大稳定时间 %+0.1f° %.2fs"
              % (passed, len(results), worst_o["offset"],
                 100.0 * worst_o["overshoot"], worst_s["offset"],
                 worst_s["settle"]), flush=True)
        tips = []
        if worst_o["overshoot"] > cfg.overshoot:
            tips.append("超调偏大：降 PA Kp 或加 Kd")
        if worst_s["settle"] > cfg.settle_time:
            tips.append("偏慢：升 PA Kp")
        if any(abs(m["steady"]) > cfg.settle_tol for m in results):
            tips.append("稳态误差偏大：看速度环 Ki / 静摩擦")
        if tips:
            print("建议:", "；".join(tips), flush=True)


def run_sweep(link, cfg):
    f = preflight(link)
    if not cfg.yes:
        input("将执行 ±1..±4° 阶跃并记录，按回车开始，Ctrl-C 取消: ")
    f = arm_or_wait(link, cfg)
    if f is None:
        raise RuntimeError("未在 %.0f s 内 arm" % cfg.arm_timeout)
    base = f["pitch"]
    print("基准角 %.2f°（阶跃围绕此角，目标需满足 |target|<=5°）" % base,
          flush=True)
    offsets = [x for x in (-1, 1, -2, 2, -3, 3, -4, 4, -5, 5)
               if abs(base + x) <= 5.0]
    results = []
    try:
        for off in offsets:
            m, why = trial(link, off, cfg)
            if m is None:
                print("  %+4.1f°: %s" % (off, why), flush=True)
                if aborted(why):
                    break
                continue
            print_metrics(m)
            results.append(m)
    finally:
        hold(link)
        save_report(cfg, base, results)
    return 0


def run_step(link, cfg):
    f = preflight(link)
    if not cfg.yes:
        input("将执行 %.1f° 阶跃，按回车开始，Ctrl-C 取消: " % cfg.step)
    f = arm_or_wait(link, cfg)
    if f is None:
        raise RuntimeError("未在 %.0f s 内 arm" % cfg.arm_timeout)
    base = f["pitch"]
    print("基准角 %.2f°，目标 %.2f°" % (base, base + cfg.step), flush=True)
    m = None
    try:
        m, why = trial(link, cfg.step, cfg)
        if m is None:
            print("失败:", why, flush=True)
        else:
            print_metrics(m)
    finally:
        hold(link)
        save_report(cfg, base, [m] if m else [])
    return 0


def run_set(link, loop, values):
    f = preflight(link)
    if int(f["armed"]) != 0 and int(f["bench_state"]) == 0:
        raise RuntimeError("调参需要 armed=0 或 bench ACTIVE：请先进入 bench / SA 下位")
    set_gains(link, loop, values)
    print("下次 arm 后生效；当前 %s" % describe(link.last), flush=True)
    return 0


def run_auto(link, cfg):
    f = preflight(link)
    if not cfg.yes:
        input("将自动扫描角度环 Kp/Kd（每组做 ±2/±4° 阶跃），按回车开始: ")
    f = arm_or_wait(link, cfg)
    if f is None:
        raise RuntimeError("未在 %.0f s 内 arm" % cfg.arm_timeout)
    base = f["pitch"]
    print("基准角 %.2f°，自动调角度环：Kp=%s Kd=%s"
          % (base, cfg.kp_grid, cfg.kd_grid), flush=True)
    _, err = send_and_confirm(link, base)
    if err:
        raise RuntimeError("进入 ACTIVE 失败：" + err)
    best = None
    records = []
    try:
        for kd in cfg.kd_grid:
            for kp in cfg.kp_grid:
                if not set_gains(link, "angle", (kp, 0.0, kd)):
                    continue
                err = keep_base(link, base)
                if err:
                    raise RuntimeError("bench 中止：" + err)
                costs = []
                results = []
                for off in (2.0, -2.0, 4.0, -4.0):
                    if abs(base + off) > 5.0:
                        continue
                    m, why = trial(link, off, cfg)
                    if m is None:
                        print("  kp=%.1f kd=%.2f %+0.1f: %s"
                              % (kp, kd, off, why), flush=True)
                        if aborted(why):
                            raise RuntimeError("bench 中止：" + why)
                        costs.append(20.0)
                        continue
                    print_metrics(m)
                    results.append(m)
                    c = (float(m["overshoot"]) / max(1e-6, cfg.overshoot)
                         + float(m["settle"]) / max(1e-6, cfg.settle_time)
                         + abs(float(m["steady"])) / max(1e-6, cfg.settle_tol))
                    if not m["pass"]:
                        c += 2.0
                    costs.append(c)
                if not costs:
                    continue
                cost = sum(costs) / len(costs)
                print("==> kp=%.1f kd=%.2f cost=%.2f" % (kp, kd, cost),
                      flush=True)
                records.append({"kp": kp, "kd": kd, "cost": cost,
                                "results": results})
                if best is None or cost < best["cost"]:
                    best = records[-1]
        if best is not None:
            set_gains(link, "angle", (best["kp"], 0.0, best["kd"]))
            print("最佳: Kp=%.2f Kd=%.2f cost=%.2f"
                  % (best["kp"], best["kd"], best["cost"]), flush=True)
        else:
            print("没有有效候选", flush=True)
    finally:
        hold(link)
        out = cfg.out or ("/tmp/camera_pitch_auto_%s.json"
                          % time.strftime("%Y%m%d_%H%M%S"))
        try:
            with open(out, "w", encoding="utf-8") as fh:
                json.dump({"base": base, "best": best, "records": records},
                          fh, ensure_ascii=False, indent=2)
            print("报告:", out, flush=True)
        except Exception as exc:
            print("保存失败:", exc, flush=True)
    return 0


def run_monitor(link):
    print("监控中（只读），Ctrl-C 退出", flush=True)
    try:
        while True:
            fs = link.capture(0.5)
            if not fs:
                print("无遥测", flush=True)
                continue
            print(describe(fs[-1]), flush=True)
    except KeyboardInterrupt:
        return 0


def run_check(link):
    f = preflight(link)
    if int(f["armed"]) == 0:
        print("未 arm。arm 步骤：SA 下位 -> |pitch|<=5° -> SA 上拨", flush=True)
    if int(f["bench_state"]) == 2:
        print("bench 在 HOLD：先 SA 下位再重新 arm", flush=True)
    if abs(f["pitch"]) > 5.0:
        print("当前 pitch %.2f° 超出 ±5°，无法 arm" % f["pitch"], flush=True)
    return 0


def parse_args():
    ap = argparse.ArgumentParser(
        description="独立 camera_pitch_gimbal 固件 22 通道在线调试")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--monitor", action="store_true")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--set-pa", nargs=3, type=float, metavar=("KP", "KI", "KD"))
    ap.add_argument("--set-ps", nargs=3, type=float, metavar=("KP", "KI", "KD"))
    ap.add_argument("--set-cv", type=float)
    ap.add_argument("--hold", action="store_true")
    ap.add_argument("--step", type=float, default=None)
    ap.add_argument("--sweep", action="store_true")
    ap.add_argument("--auto", action="store_true")
    ap.add_argument("--kp-grid", default="5,10,20,30,40")
    ap.add_argument("--kd-grid", default="0,0.1,0.3,0.5")
    ap.add_argument("--window", type=float, default=2.0)
    ap.add_argument("--settle-tol", type=float, default=0.2)
    ap.add_argument("--settle-time", type=float, default=0.8)
    ap.add_argument("--settle-hold", type=float, default=0.3,
                    help="进带后需连续保持的时长（s），不足则判 unconfirmed")
    ap.add_argument("--overshoot", type=float, default=0.15)
    ap.add_argument("--arm-timeout", type=float, default=60.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--yes", action="store_true")
    a = ap.parse_args()
    if not (a.monitor or a.check or a.sweep or a.hold or a.auto
            or a.step is not None or a.set_pa or a.set_ps
            or a.set_cv is not None):
        ap.print_help()
        sys.exit(1)
    try:
        a.kp_grid = [float(x) for x in a.kp_grid.split(",") if x.strip()]
        a.kd_grid = [float(x) for x in a.kd_grid.split(",") if x.strip()]
    except ValueError:
        ap.error("--kp-grid/--kd-grid 必须是逗号分隔的数字")
    return a


def main():
    cfg = parse_args()
    if cfg.set_pa and not (0 <= cfg.set_pa[0] <= 80
                           and 0 <= cfg.set_pa[1] <= 10
                           and 0 <= cfg.set_pa[2] <= 2):
        sys.exit("PA 上限 80/10/2")
    if cfg.set_ps and not (0 <= cfg.set_ps[0] <= 40
                           and 0 <= cfg.set_ps[1] <= 50
                           and 0 <= cfg.set_ps[2] <= 0.5):
        sys.exit("PS 上限 40/50/0.5")
    link = None
    try:
        link = Link(cfg.port)
        if cfg.monitor:
            return run_monitor(link)
        if cfg.check:
            return run_check(link)
        if cfg.set_pa:
            return run_set(link, "angle", cfg.set_pa)
        if cfg.set_ps:
            return run_set(link, "speed", cfg.set_ps)
        if cfg.set_cv is not None:
            return run_set(link, "visual", (cfg.set_cv,))
        if cfg.hold:
            preflight(link)
            hold(link)
            return 0
        if cfg.step is not None:
            return run_step(link, cfg)
        if cfg.sweep:
            return run_sweep(link, cfg)
        if cfg.auto:
            return run_auto(link, cfg)
        return 1
    except KeyboardInterrupt:
        print("\n[中断]", flush=True)
        try:
            if link is not None:
                hold(link)
        except Exception:
            pass
        return 130
    except RuntimeError as exc:
        print("\n[未就绪]", exc, flush=True)
        return 2
    finally:
        if link is not None:
            link.close()


if __name__ == "__main__":
    sys.exit(main())