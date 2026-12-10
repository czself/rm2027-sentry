#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Pitch 在线奖励驱动调参（人给激励，脚本打分并调参）。

工作方式（和你的操作对应）：
  * 你在 SB 下位用摇杆调 Pitch 位置，再切到中位自瞄；每次目标角变化只要
    超过 --min-step，脚本就切出一个“试验段”：
        基线段（变化前） + 响应段（变化后 --window 秒）
  * 脚本按奖励函数给这一段打分，累计 --batch 段后比较当前参数与历史最佳：
        更好 -> 接受；更差 -> 回退到最佳
    然后提出下一个候选参数（轮流改一个增益，乘性扰动），继续等你操作。
  * 全程只改 PA/PS 增益，不发任何运动指令；退出恢复基线（或 --apply-best）。

奖励函数（越高越好）：
    J = w_E*E + w_O*O + w_T*T + w_V*V     默认 0.45 / 0.25 / 0.20 / 0.10
    reward = -J + 惩罚
  其中（全部归一化到可比较尺度）：
    E = 平均跟踪误差 / |阶跃|
    O = 最大超调 / |阶跃|
    T = 调节时间 / 响应窗口
    V = 控制输出逐帧变化 / v_scale（抑制抖动）
  惩罚：
    -0.5   速度积分饱和 > 40%（憋积分/发热）
    -3.0   轴几乎没动（moved < 20% 阶跃，静摩擦卡住）
    -0.1   振荡过零次数超过 3 后，每多一次
    -0.2   响应窗口内目标仍在移动（斜坡，不是干净阶跃）
    -1.0   峰值电流超过 --max-current
  无效段（不计分）：参考不稳、安全状态变化、响应帧太少、阶跃太小、
  阶跃超限（> --max-step）、机械滑脱（超调 > --slip-o 或实际移动远超阶跃）。

搜索：ε-greedy + 分阶段坐标搜索
  * 默认阶段：speed_kp -> speed_ki -> speed_kd -> angle_kp -> angle_kd
  * 每次以 ε 概率随机探索一个参数，否则按当前阶段乘性扰动
  * 连续 --plateau 次拒绝后进入下一阶段；接受放大、拒绝缩小扰动范围
  * 历史最优参数始终保存；默认退出恢复基线，--apply-best 保留最佳
  * 每段响应写 CSV，参数/奖励/轨迹都可回溯

前提：
  * ROBOT_TUNING_TELEMETRY_ENABLE=1，UART6 115200 8N1
  * 遥控在线、SA 上拨；SB 上/中/下都可以（脚本只看目标角变化）
  * 增益只写 RAM，断电恢复 robot_config.h 默认值

用法：
    python3 online_rl.py --yes --batch 2 --window 2.5
    python3 online_rl.py --yes --params speed_ki,angle_kp --batch 3

    # 脚本自己用 PG 发阶跃，不需要遥控器（需要带 PG 的台架固件）
    python3 online_rl.py --yes --excite pg --batch 2 --min-step 1.0 --max-step 6

PG 模式：
  * 启动时把当前目标角作为基准，按 base -> base+A -> base -> base-A 循环，
    每个 PG 命令发送两次（固件命令缓冲只有单槽）；
  * A 默认 2.5°，卡滞时自动加到 4°，机械滑脱时自动降到 1.5°；
  * 摇杆回中，任何摇杆输入都会取消 PG（固件行为）；退出时发 PGR。
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import random
import signal
import sys
import time
from dataclasses import dataclass, field, replace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import auto_tune as at  # noqa: E402  复用遥测/命令/增益工具


@dataclass
class Episode:
    valid: bool
    reason: str = ""
    step: float = 0.0
    reward: float = 0.0
    iae: float = 0.0
    steady: float = 0.0
    overshoot: float = 0.0
    settle: float = 1.0
    effort: float = 0.0
    sat: float = 0.0
    moved: float = 0.0
    osc: int = 0
    ramp: bool = False
    t_start: float = 0.0
    v_jitter: float = 0.0
    J: float = 0.0
    max_cur: float = 0.0
    trace: list = field(default_factory=list, repr=False)

    def line(self):
        if not self.valid:
            return "无效: %s" % self.reason
        return ("step=%+.2f E=%.3f O=%.3f T=%.2f V=%.3f J=%.3f "
                "steady=%+.3f sat=%2.0f%% moved=%.2f osc=%d%s reward=%+.3f"
                % (self.step, self.iae, self.overshoot, self.settle,
                   self.v_jitter, self.J, self.steady, 100.0 * self.sat,
                   self.moved, self.osc, " ramp" if self.ramp else "",
                   self.reward))


class StepWatcher:
    """Split the continuous stream into target-step episodes."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()
        self.last_ep_t = -1e9
        self.stable_tgt = None

    def reset(self):
        self.hist = []
        self.mode = "idle"
        self.base = []
        self.resp = []
        self.step_t0 = 0.0
        self.tgt0 = 0.0
        self.ang0 = 0.0
        self.err0 = 0.0

    def feed(self, frames):
        out = []
        for f in frames:
            t = f.t
            self.hist.append(f)
            while self.hist and t - self.hist[0].t > self.cfg.pre_s + 0.6:
                self.hist.pop(0)
            if self.mode == "idle":
                recent = [h for h in self.hist if h.t < t and t - h.t <= 0.25]
                if recent:
                    vals = [h["target"] for h in recent]
                    if max(vals) - min(vals) < 0.08:
                        self.stable_tgt = sum(vals) / len(vals)
                if (self.stable_tgt is not None
                        and t - self.last_ep_t > self.cfg.min_interval
                        and abs(f["target"] - self.stable_tgt) > self.cfg.min_step):
                    base = [h for h in self.hist if h.t < t
                            and t - h.t <= self.cfg.pre_s]
                    if len(base) >= 5:
                        self.base = base
                        self.tgt0 = sum(h["target"] for h in base) / len(base)
                        self.ang0 = sum(h["angle"] for h in base) / len(base)
                        self.err0 = sum(h["err"] for h in base) / len(base)
                        self.step_t0 = t
                        self.resp = [f]
                        self.mode = "resp"
            else:
                self.resp.append(f)
                if t - self.step_t0 >= self.cfg.window_s:
                    out.append(self._finish())
                    self.mode = "idle"
                    self.last_ep_t = t
                    self.stable_tgt = None
                    self.hist = [h for h in self.hist if t - h.t <= 0.3]
        return out

    def _finish(self):
        resp = self.resp
        if len(resp) < 10:
            return Episode(False, "响应帧太少")
        for f in resp:
            if (int(f["safety"]) != 2 or int(f["stop"]) != 0
                    or int(f["rc"]) != 1):
                return Episode(False, "安全状态变化")
        tgtf = sum(f["target"] for f in resp[-6:]) / 6.0
        step = tgtf - self.tgt0
        amp = abs(step)
        if amp < 0.5 * self.cfg.min_step:
            return Episode(False, "阶跃太小 %.2f" % step)
        if amp > self.cfg.max_step:
            return Episode(False, "阶跃超限 %.1f deg" % step)
        angles = [f["angle"] for f in resp]
        errs = [f["err"] - self.err0 for f in resp]
        moved = max(abs(a - self.ang0) for a in angles)
        iae = sum(abs(e) for e in errs) / len(errs) / amp
        steady = sum(errs[-6:]) / 6.0 / amp
        direction = 1.0 if step > 0 else -1.0
        peak = max(direction * (a - self.ang0) for a in angles)
        final = direction * (sum(angles[-6:]) / 6.0 - self.ang0)
        overshoot = max(0.0, peak - final) / amp
        if (overshoot > self.cfg.slip_o
                or moved > 2.0 * amp + 2.0):
            return Episode(False, "机械滑脱 moved=%.1f O=%.1f"
                           % (moved, overshoot))
        settle = 1.0
        for i in range(len(errs)):
            if all(abs(errs[j]) < 0.15 * amp for j in range(i, len(errs))):
                settle = (resp[i].t - resp[0].t) / self.cfg.window_s
                break
        effort = sum(abs(f["cur"]) for f in resp) / len(resp) / 10000.0
        sat = sum(1 for f in resp if abs(f["spd_i"]) >= 4999.0) / len(resp)
        max_cur = max(abs(f["cur"]) for f in resp)
        after = [f["target"] for f in resp if f.t - resp[0].t > 0.3]
        ramp = bool(after) and (max(after) - min(after) > 0.2)
        prev = 0
        osc = 0
        for e in errs[int(0.15 * len(errs)):]:
            sign = 1 if e > 0.05 * amp else (-1 if e < -0.05 * amp else 0)
            if sign and prev and sign != prev:
                osc += 1
            if sign:
                prev = sign
        outs = [f["spd_out"] for f in resp]
        dv = sum(abs(outs[i] - outs[i - 1]) for i in range(1, len(outs)))
        v_jitter = dv / max(1, len(outs) - 1) / max(1.0, self.cfg.v_scale)
        J = (self.cfg.w_e * iae + self.cfg.w_o * overshoot
             + self.cfg.w_t * settle + self.cfg.w_v * v_jitter)
        penalty = 0.0
        if sat > 0.4:
            penalty -= 0.5
        if moved < 0.2 * amp:
            penalty -= 3.0
        if osc > 3:
            penalty -= 0.1 * (osc - 3)
        if ramp:
            penalty -= 0.2
        if max_cur > self.cfg.max_current:
            penalty -= 1.0
        reward = -J + penalty
        trace = [[f.t - resp[0].t, f["target"], f["angle"], f["err"],
                  f["spd_out"], f["spd_i"], f["cur"], f["spd_ref"]]
                 for f in resp]
        return Episode(valid=True, step=step, reward=reward, iae=iae,
                       steady=steady, overshoot=overshoot, settle=settle,
                       effort=effort, sat=sat, moved=moved, osc=osc,
                       ramp=ramp, t_start=resp[0].t, v_jitter=v_jitter,
                       J=J, max_cur=max_cur, trace=trace)


class OnlineTuner:
    """ε-greedy + staged hill climbing.

    * 每个阶段只扰动一个参数（默认先速度环，再角度环）；
    * ε 概率随机探索任意参数，其余按当前阶段乘性扰动；
    * 连续 plateau 次拒绝后进入下一阶段；
    * 接受时放大扰动、拒绝时缩小扰动（自适应搜索范围）；
    * 历史最优参数始终保存，退回/退出都用它。"""

    def __init__(self, cfg, base):
        self.cfg = cfg
        self.base = replace(base)
        self.cand = replace(base)
        self.best = None
        self.best_reward = -1e9
        self.cand_rewards = []
        self.cand_signs = []
        self.stage = 0
        self.stage_rejects = 0
        self.step_scale = cfg.step_scale
        self.rng = random.Random(cfg.seed)
        self.episodes = 0
        self.accepted = 0

    def stage_name(self):
        return self.cfg.params[self.stage]

    def on_episode(self, reward, step):
        self.cand_rewards.append(reward)
        self.cand_signs.append(1 if step > 0 else -1)
        self.episodes += 1
        if len(self.cand_rewards) < self.cfg.batch:
            return None
        both = 1 in self.cand_signs and -1 in self.cand_signs
        if self.cfg.require_both and not both:
            if len(self.cand_rewards) < 2 * self.cfg.batch:
                print("   ⚠ 本组只有%s方向，请再做一个%s方向"
                      % ("+" if self.cand_signs[-1] > 0 else "-",
                         "-" if self.cand_signs[-1] > 0 else "+"), flush=True)
                return None
            print("   ⚠ 仍然单方向，按当前数据评估（建议补另一方向）",
                  flush=True)
        mean = sum(self.cand_rewards) / len(self.cand_rewards)
        if self.best is None:
            self.best = replace(self.cand)
            self.best_reward = mean
            decision = "baseline"
        elif mean > self.best_reward + 1e-9:
            self.best = replace(self.cand)
            self.best_reward = mean
            self.accepted += 1
            self.stage_rejects = 0
            self.step_scale = min(self.cfg.step_scale, self.step_scale * 1.05)
            decision = "ACCEPT"
        else:
            self.cand = replace(self.best)
            self.stage_rejects += 1
            self.step_scale = max(self.cfg.min_step_scale,
                                  self.step_scale * 0.88)
            if (self.stage_rejects >= self.cfg.plateau
                    and len(self.cfg.params) > 1):
                self.stage = (self.stage + 1) % len(self.cfg.params)
                self.stage_rejects = 0
                print("   阶段切换 -> %s" % self.stage_name(), flush=True)
            decision = "REJECT"
        new, param, mode = self._propose(self.best)
        self.cand = new
        self.cand_rewards = []
        self.cand_signs = []
        return decision, mean, new, param, self.best_reward, mode

    def _propose(self, g):
        explore = self.rng.random() < self.cfg.epsilon
        if explore:
            p = self.rng.choice(self.cfg.params)
            span = 0.5
            mode = "explore"
        else:
            p = self.cfg.params[self.stage]
            span = self.step_scale
            mode = "exploit"
        for _ in range(30):
            cur = getattr(g, p)
            lo, hi = at.PARAM_BOUNDS[p]
            if cur <= 1e-9:
                v = self.rng.choice([1.0, 2.0, 5.0])
            else:
                v = cur * math.exp(self.rng.uniform(-span, span))
            v = round(max(lo, min(hi, v)), 3)
            if abs(v - cur) > 1e-6:
                return replace(g, **{p: v}), p, mode
            p = self.rng.choice(self.cfg.params)
        return replace(g), self.cfg.params[0], "none"


def preflight(link):
    fs = link.capture(1.2)
    if len(fs) < 20:
        raise RuntimeError("遥测帧太少：检查 UART6、115200 和固件遥测开关")
    for f in fs[-20:]:
        if (int(f["safety"]) != 2 or int(f["stop"]) != 0
                or int(f["rc"]) != 1):
            raise RuntimeError(
                "未就绪：safety=%d stop=%d rc=%d（需要 ACTIVE/0/1，SA 上拨）"
                % (int(f["safety"]), int(f["stop"]), int(f["rc"])))
    print("当前:", at.describe(link.last), flush=True)
    return link.last


def force_apply(link, g, retries=3):
    """Restore gains even after SIGINT: temporarily clear STOP so the echo
    wait works, retry both PID groups, and restore the flag afterwards."""
    saved = at.STOP
    at.STOP = False
    try:
        ok_a = at.send_expect(
            link, g.angle_cmd(),
            lambda f: abs(f["akp"] - g.angle_kp) < 1e-3
            and abs(f["aki"] - g.angle_ki) < 1e-3
            and abs(f["akd"] - g.angle_kd) < 1e-3, retries=retries)
        ok_s = at.send_expect(
            link, g.speed_cmd(),
            lambda f: abs(f["skp"] - g.speed_kp) < 1e-3
            and abs(f["ski"] - g.speed_ki) < 1e-3
            and abs(f["skd"] - g.speed_kd) < 1e-3, retries=retries)
        return bool(ok_a and ok_s)
    finally:
        at.STOP = saved


def pg_take_control(link, target, retries=3):
    """Send PG twice per attempt (the firmware has a single pending command
    slot) and confirm the hold target follows."""
    for _ in range(retries):
        link.send("PG %.4f" % target)
        link.send("PG %.4f" % target)
        fr = link.wait(lambda x: abs(x["target"] - target) < 0.3, 0.8)
        if fr is not None:
            return True
    return False


def online_tune(link, cfg):
    f = preflight(link)
    base = at.Gains.from_frame(f)
    outdir = cfg.outdir or ("pitch_online_%s" % time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(outdir, exist_ok=True)
    summary_fh = open(os.path.join(outdir, "episodes.csv"), "w",
                      newline="", encoding="utf-8")
    summary = csv.writer(summary_fh)
    summary.writerow(["ep", "t_start", "step", "E", "O", "T", "V", "J",
                      "reward", "steady", "sat", "moved", "osc", "ramp",
                      "max_cur", "valid", "reason", "akp", "aki", "akd",
                      "skp", "ski", "skd"])
    batch_fh = open(os.path.join(outdir, "batches.csv"), "w",
                    newline="", encoding="utf-8")
    batches = csv.writer(batch_fh)
    batches.writerow(["decision", "mean", "best", "param", "value", "mode",
                      "stage", "epsilon", "step_scale", "akp", "aki", "akd",
                      "skp", "ski", "skd"])

    print("基线:", base.angle_cmd(), "|", base.speed_cmd(), flush=True)
    print("奖励: J=%.2fE+%.2fO+%.2fT+%.2fV, reward=-J+惩罚"
          % (cfg.w_e, cfg.w_o, cfg.w_t, cfg.w_v), flush=True)
    print("惩罚: 积分饱和-0.5 / 轴没动-3.0 / 振荡-0.1*n / 斜坡-0.2 / 超流-1.0",
          flush=True)
    print("搜索: params=%s batch=%d epsilon=%.2f plateau=%d both=%s"
          % (",".join(cfg.params), cfg.batch, cfg.epsilon, cfg.plateau,
             cfg.require_both), flush=True)
    print("记录目录:", outdir, flush=True)
    if not cfg.yes:
        if cfg.excite == "pg":
            input("按回车开始；脚本会自动发 PG 阶跃，请勿触碰摇杆，"
                  "Ctrl-C 退出: ")
        else:
            input("按回车开始；之后用 SB/摇杆制造阶跃，Ctrl-C 退出: ")

    pg_base = None
    pg_amp = cfg.pg_amplitude
    pg_phase = 0
    pg_next = 0.0
    pg_pending = None
    pg_deadline = 0.0
    if cfg.excite == "pg":
        cur = link.capture(0.4)
        cur = cur[-1] if cur else link.last
        pg_base = (cfg.pg_base if cfg.pg_base is not None
                   else cur["target"])
        if abs(cur["opcmd"]) > 0.05 or abs(cur["ry"]) > 0.05:
            raise RuntimeError(
                "PG 模式要求遥控摇杆回中（opcmd=%.2f ry=%.2f）"
                % (cur["opcmd"], cur["ry"]))
        if not (-20.0 < pg_base < 17.0):
            raise RuntimeError("PG 模式要求目标角在 -20..17 deg，当前 %.1f"
                               % pg_base)
        if not pg_take_control(link, pg_base):
            link.send("PGR")
            link.send("PGR")
            raise RuntimeError("PG 命令没有生效：固件是否包含 PG？")
        at.wait_quiet(link, 8.0)
        pg_next = time.monotonic() + 0.6
        print("PG 自动激励: base=%.2f deg, amp=%.2f deg, period=%.1fs"
              % (pg_base, pg_amp, cfg.pg_period), flush=True)

    tuner = OnlineTuner(cfg, base)
    watcher = StepWatcher(cfg)
    episodes = []
    changes = []
    last_frame = time.monotonic()
    try:
        while not at.STOP:
            frames = link.capture(0.2)
            if not frames:
                if time.monotonic() - last_frame > 6.0:
                    print("遥测中断 >6s，停止", flush=True)
                    break
                continue
            last_frame = time.monotonic()
            for fr in frames[-5:]:
                if (int(fr["safety"]) != 2 or int(fr["stop"]) != 0
                        or int(fr["rc"]) != 1):
                    raise at.SafetyAbort(
                        "安全状态变化: safety=%d stop=%d rc=%d"
                        % (int(fr["safety"]), int(fr["stop"]), int(fr["rc"])))
            now = time.monotonic()
            if cfg.excite == "pg":
                if now >= pg_next:
                    rel = (0.0, pg_amp, 0.0, -pg_amp)
                    pg_phase = (pg_phase + 1) % 4
                    pg_target = (pg_base or 0.0) + rel[pg_phase]
                    link.send("PG %.4f" % pg_target)
                    link.send("PG %.4f" % pg_target)
                    pg_pending = pg_target
                    pg_deadline = now + 0.8
                    pg_next = now + cfg.pg_period
                elif (pg_pending is not None and now > pg_deadline
                      and link.last is not None
                      and abs(link.last["target"] - pg_pending) > 0.25):
                    link.send("PG %.4f" % pg_pending)
                    link.send("PG %.4f" % pg_pending)
                    pg_deadline = now + 0.8
            for ep in watcher.feed(frames):
                episodes.append(ep)
                idx = len(episodes)
                gains = tuner.cand
                print("ep#%d %s" % (idx, ep.line()), flush=True)
                if cfg.excite == "pg":
                    if not ep.valid and "机械滑脱" in ep.reason:
                        pg_amp = max(1.5, pg_amp - 0.5)
                        print("   PG 幅度 -> %.1f deg（滑脱）" % pg_amp,
                              flush=True)
                    elif (ep.valid and abs(ep.step) > 1e-6
                          and ep.moved < 0.2 * abs(ep.step)):
                        pg_amp = min(4.0, pg_amp + 0.5)
                        print("   PG 幅度 -> %.1f deg（卡滞）" % pg_amp,
                              flush=True)
                if ep.valid and ep.trace:
                    with open(os.path.join(outdir, "ep_%03d.csv" % idx),
                              "w", newline="", encoding="utf-8") as fh:
                        w = csv.writer(fh)
                        w.writerow(["t_rel", "target", "angle", "err",
                                    "spd_out", "spd_i", "cur", "spd_ref"])
                        w.writerows(ep.trace)
                summary.writerow([
                    idx, "%.4f" % ep.t_start, "%.4f" % ep.step,
                    "%.4f" % ep.iae, "%.4f" % ep.overshoot,
                    "%.4f" % ep.settle, "%.4f" % ep.v_jitter,
                    "%.4f" % ep.J, "%.4f" % ep.reward, "%.4f" % ep.steady,
                    "%.4f" % ep.sat, "%.4f" % ep.moved, ep.osc,
                    int(ep.ramp), "%.0f" % ep.max_cur, int(ep.valid),
                    ep.reason, gains.angle_kp, gains.angle_ki,
                    gains.angle_kd, gains.speed_kp, gains.speed_ki,
                    gains.speed_kd])
                summary_fh.flush()
                if not ep.valid:
                    continue
                out = tuner.on_episode(ep.reward, ep.step)
                if out is None:
                    print("   batch %d/%d signs=%s"
                          % (len(tuner.cand_rewards), cfg.batch,
                             "".join("+" if s > 0 else "-"
                                     for s in tuner.cand_signs)),
                          flush=True)
                    continue
                decision, mean, new, param, best, mode = out
                print("batch: mean=%+.3f %s best=%+.3f stage=%s eps=%.2f "
                      "scale=%.2f" % (mean, decision, best,
                                      tuner.stage_name(), cfg.epsilon,
                                      tuner.step_scale), flush=True)
                print("  下一个候选: %s -> %.4g (%s)"
                      % (param, getattr(new, param), mode), flush=True)
                batches.writerow([
                    decision, "%.4f" % mean, "%.4f" % best, param,
                    "%.4f" % getattr(new, param), mode, tuner.stage_name(),
                    "%.2f" % cfg.epsilon, "%.3f" % tuner.step_scale,
                    new.angle_kp, new.angle_ki, new.angle_kd,
                    new.speed_kp, new.speed_ki, new.speed_kd])
                batch_fh.flush()
                if not at.apply_gains(link, new, cfg):
                    print("  警告：增益回显未确认，保持当前值", flush=True)
                watcher.reset()
                changes.append({"decision": decision, "mean": mean,
                                "param": param, "value": getattr(new, param),
                                "mode": mode, "stage": tuner.stage_name(),
                                "step_scale": tuner.step_scale,
                                "gains": new.__dict__})
    finally:
        if cfg.excite == "pg":
            try:
                link.send("PGR")
                link.send("PGR")
            except Exception:
                pass
        target = tuner.best if (cfg.apply_best and tuner.best) else base
        try:
            if not force_apply(link, target):
                print("警告：增益回显未确认，请断电重启恢复默认值。", flush=True)
        except Exception as exc:
            print("恢复参数异常:", exc, flush=True)
        summary_fh.close()
        batch_fh.close()
        out = cfg.out or os.path.join(outdir, "report.json")
        try:
            episodes_json = [{k: v for k, v in e.__dict__.items()
                              if k != "trace"} for e in episodes]
            with open(out, "w", encoding="utf-8") as fh:
                json.dump({"port": cfg.port, "outdir": outdir,
                           "base_gains": base.__dict__,
                           "best_gains": tuner.best.__dict__
                           if tuner.best else None,
                           "best_reward": tuner.best_reward,
                           "episodes": episodes_json, "changes": changes,
                           "excite": cfg.excite, "pg_base": pg_base,
                           "pg_amplitude": pg_amp,
                           "params": cfg.params, "batch": cfg.batch,
                           "weights": {"E": cfg.w_e, "O": cfg.w_o,
                                       "T": cfg.w_t, "V": cfg.w_v},
                           "epsilon": cfg.epsilon, "plateau": cfg.plateau},
                          fh, ensure_ascii=False, indent=2)
            print("报告:", out, flush=True)
        except Exception as exc:
            print("保存报告失败:", exc, flush=True)
        print("最终参数（%s）:" % ("已应用最佳" if (cfg.apply_best and tuner.best)
                                  else "已恢复基线"), flush=True)
        show = tuner.best if (cfg.apply_best and tuner.best) else base
        print("  " + show.angle_cmd(), flush=True)
        print("  " + show.speed_cmd(), flush=True)
        print("robot_config.h:", flush=True)
        for line in show.config_snippet().splitlines():
            print("  " + line, flush=True)


def parse_args():
    ap = argparse.ArgumentParser(
        description="Pitch 在线奖励驱动调参（人给 SB/摇杆激励，脚本打分调参）")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--batch", type=int, default=2,
                    help="每个候选参数累计多少个有效试验后再比较")
    ap.add_argument("--excite", choices=["manual", "pg"], default="manual",
                    help="manual=操作手制造阶跃；pg=脚本用 PG 命令自动阶跃")
    ap.add_argument("--pg-base", type=float, default=None,
                    help="PG 模式基准角（默认取启动时目标角）")
    ap.add_argument("--pg-amplitude", type=float, default=2.5,
                    help="PG 自动阶跃幅值（deg）")
    ap.add_argument("--pg-period", type=float, default=4.5,
                    help="PG 自动阶跃间隔（s）")
    ap.add_argument("--min-step", type=float, default=0.5,
                    help="目标角变化超过该值才切一个试验段（deg）")
    ap.add_argument("--max-step", type=float, default=8.0,
                    help="目标角变化超过该值视为误操作，不计分（deg）")
    ap.add_argument("--slip-o", type=float, default=3.0,
                    help="超调超过该值判为机械滑脱，不计分")
    ap.add_argument("--min-interval", type=float, default=1.5,
                    help="两次试验段的最小间隔（s）")
    ap.add_argument("--window", dest="window_s", type=float, default=2.5)
    ap.add_argument("--pre", dest="pre_s", type=float, default=0.3)
    ap.add_argument("--settle-timeout", type=float, default=6.0,
                    help="换参数后等待轴安静的最长时间（s）")
    ap.add_argument("--params",
                    default="speed_kp,speed_ki,speed_kd,angle_kp,angle_kd",
                    help="阶段顺序，逗号分隔")
    ap.add_argument("--w-e", dest="w_e", type=float, default=0.45)
    ap.add_argument("--w-o", dest="w_o", type=float, default=0.25)
    ap.add_argument("--w-t", dest="w_t", type=float, default=0.20)
    ap.add_argument("--w-v", dest="w_v", type=float, default=0.10)
    ap.add_argument("--v-scale", type=float, default=2000.0,
                    help="控制输出变化归一化尺度")
    ap.add_argument("--epsilon", type=float, default=0.2,
                    help="ε-greedy 探索概率")
    ap.add_argument("--step-scale", type=float, default=0.35,
                    help="乘性扰动初始范围（log 空间）")
    ap.add_argument("--min-step-scale", type=float, default=0.08)
    ap.add_argument("--plateau", type=int, default=2,
                    help="连续拒绝多少次后切换阶段")
    ap.add_argument("--require-both", dest="require_both",
                    action=argparse.BooleanOptionalAction, default=True,
                    help="每组试验要求正反两个方向")
    ap.add_argument("--max-current", type=float, default=15000.0,
                    help="单段峰值电流超过该值扣分")
    ap.add_argument("--outdir", default=None,
                    help="CSV/JSON 记录目录（默认按时间命名）")
    ap.add_argument("--yes", action="store_true", help="跳过确认提示")
    ap.add_argument("--apply-best", action="store_true",
                    help="退出时保留最佳参数（默认恢复基线）")
    ap.add_argument("--out", default=None)
    ap.add_argument("--seed", type=int, default=None)
    a = ap.parse_args()
    a.params = [p.strip() for p in a.params.split(",") if p.strip()]
    for p in a.params:
        if p not in at.PARAM_BOUNDS:
            ap.error("未知参数 %s（可选: %s）"
                     % (p, ", ".join(at.PARAM_BOUNDS)))
    if a.batch < 1:
        ap.error("--batch 必须 >= 1")
    if a.excite == "pg" and not 1.0 <= a.pg_amplitude <= 5.0:
        ap.error("--pg-amplitude 必须在 1~5 deg")
    return a


def main():
    cfg = parse_args()
    at.STOP = False
    signal.signal(signal.SIGINT, at._on_sigint)
    link = None
    try:
        link = at.Link(cfg.port)
        online_tune(link, cfg)
        return 0
    except at.SafetyAbort as exc:
        print("\n[安全中止]", exc, flush=True)
        print("请检查机器人状态后再试。", flush=True)
        return 3
    except RuntimeError as exc:
        print("\n[就绪检查失败]", exc, flush=True)
        return 2
    finally:
        if link is not None:
            link.close()


if __name__ == "__main__":
    sys.exit(main())