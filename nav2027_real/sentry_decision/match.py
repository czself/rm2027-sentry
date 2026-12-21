"""State across decisions. k is elapsed monotonic time in tenths of a second.
External cancellation is required until the previous action reaches a terminal state.
"""

from collections import deque
from dataclasses import dataclass, replace
from math import ceil

from .policy import Obs, damage_risk, decide, duration_gate, enter, scored

GO = {
    "ENTER_A",
    "ENTER_B",
    "ADJUST_ONCE",
    "TRY_ALT_ONCE",
    "CHANGE_IN_ZONE",
    "HOME_1",
    "HOME_2",
    "SHELTER_IN_ZONE",
    "SAVE_ONE_WAY",
    "HOME_ADJUST",
    "RESCUE_ONCE",
}
PRE = {0: "IDLE", 1: "PREP", 2: "CHECK", 3: "COUNTDOWN", 5: "FINISHED"}
LOCAL = {
    "ADJUST_ONCE": 15,
    "TRY_ALT_ONCE": 40,
    "CHANGE_IN_ZONE": 40,
    "HOME_ADJUST": 20,
    "SHELTER_IN_ZONE": 30,
}
STOP = {"STOP_SAFE", "RECOVER", "WAIT_FAULT", "STOP_DEAD", "STOP_MATCH", "CANCEL_AND_WAIT"}
HOLD = {"HOLD", "HOLD_ALERT", "HOLD_TEMP", "HOLD_END", "WAIT_RELEASE", "WAIT_ON_CARD", "HOLD_UNKNOWN"}


@dataclass(frozen=True, slots=True)
class Sample:
    obs: Obs
    stage: int = 4
    kind: int = 4
    robot: int = 7
    side_matches: bool = True
    new_round: bool = False  # 已由多帧与场次证据确认，不能由时间跳变生成
    fresh_start: bool = False  # 见证本局正常首发；不要求收到恰好 300 s 的那帧
    result: int | None = None  # 已校验属于本局；0 为平局
    disqual: bool = False
    match_ban: bool = False
    hw_restart: bool = False
    clock_expired: bool = False
    card_seq: int = 0
    event_seq: int = 0
    ammo: int | None = 750
    buffer: float | None = 60
    new_fault: bool = False
    independent_clear: tuple = ()  # 指定阻塞点连续清空，不能用另一条路的进度代替
    feedback_tag: tuple | None = None  # 可用已校验的目标回执；提供时必须完全匹配
    local_done: bool = False
    local_failed: bool = False
    local_canceled: bool = False
    route_progress: bool = True
    revived: bool = False  # 两个调度周期内见证战亡并复活
    life_gap: bool = False  # 两路生命证据都断过，可能漏过战亡
    stable_active: bool = True  # 新鲜连续证据满足开赛/恢复条件
    new_refuge: bool = False  # 新避险位置已经独立验证
    snapshot_synced: bool = True
    awaiting_arrival: bool = False


@dataclass(frozen=True, slots=True)
class Choice:
    action: str
    objective: str
    resource: str
    pace: str
    target: str
    issued: bool
    tag: tuple


class RefMatch:
    def __init__(self):
        self.series_ban = False
        self.epoch = 0
        self.sent = 0
        self.cancelled = 0
        self.rejected = 0
        self.move = ""
        self.new_match()

    def new_match(self):
        if self.move:
            self.cancelled += 1
        self.epoch += 1
        self.closed = False
        self.death = False
        self.leaving_home = False
        self.life = 1
        self.boot = 1
        self.n = 0
        self.frozen_until = -1
        self.red = False
        self.flagged = False
        self.unknown = True
        self.first = True
        self.must_home = False
        self.returning = False
        self.relief = False
        self.departed = False
        self.spent = False
        self.rescue = False
        self.early = False
        self.end_release = 0
        self.end_sample = -1
        self.move = ""
        self.local_deadline = -1
        self.last_switch = -100
        self.correction = False
        self.switched = False
        self.home_try = False
        self.home_dwell = None
        self.home_block = False
        self.latest_hp = None
        self.restart_at = deque()
        self.failed_targets = set()
        self.entry_stall = 0
        self.one_way = False
        self.one_arrived = False
        self.refuge_used = False
        self.home_verified = False
        self.hits = deque()
        self.dodge_failed = False
        self.last_card_seq = -1
        self.reset_cards()

    def reset_cards(self):
        self.zone_yes = self.zone_no = self.home_yes = self.home_no = 0
        self.home_yes_at = -1
        self.recovered_at_home = False

    def tag(self):
        return (self.epoch, self.life, self.boot, self.n)

    def result_valid(self, tag):
        good = tag == self.tag() and bool(self.move) and not self.closed
        if not good:
            self.rejected += 1
        return good

    def age_reset(self, k):
        self.boot += 1
        self.unknown = True
        self.latest_hp = None
        self.hits.clear()
        self.reset_cards()
        self.rescue = False
        self.one_way = self.one_arrived = False
        self.leaving_home = False
        self.home_verified = False
        self.home_dwell = None
        self.frozen_until = k + 20
        self.restart_at.append(k)
        while self.restart_at and k - self.restart_at[0] > 100:
            self.restart_at.popleft()
        if len(self.restart_at) >= 3:
            self.flagged = True

    def pre(self, k, s):
        o = s.obs
        if s.match_ban:
            self.series_ban = True
        if s.new_round and s.stage in (1, 2, 3) and o.clock_ok and s.kind == 4:
            self.new_match()
        if self.series_ban:
            return "DISQUALIFIED"
        if s.result is not None or s.disqual or (s.stage == 5 and o.clock_ok):
            self.closed = True
        if o.red_card:
            self.red = True
        if self.closed:
            return "FINISHED"
        if self.red:
            return "RED_LOCK"
        # 先消费设备与生命事件。时钟丢失不能吞掉同拍的 HP=0 或设备重启。
        if s.hw_restart or s.new_fault:
            self.age_reset(k)
        if s.life_gap:
            self.unknown = True
            self.one_way = self.one_arrived = False
            self.rescue = False
            self.home_verified = False
            self.reset_cards()
            self.hits.clear()
            self.latest_hp = None
            self.leaving_home = False
        running = o.clock_ok and s.kind == 4 and s.stage == 4
        if running and (o.time_left <= 0 or (o.score_ok and min(o.us, o.them) <= 0)):
            self.closed = True
            return "FINISHED"
        if not running and o.clock_ok and s.stage != 4:
            self.reset_cards()
            self.hits.clear()
            self.latest_hp = None
            return PRE.get(s.stage, "STOP_SAFE")
        if (not self.first or running) and ((o.hp_ok and o.hp <= 0) or o.killed):
            if not self.death:
                self.latest_hp = None
                self.hits.clear()
                self.reset_cards()
                self.death = True
                self.returning = self.rescue = self.departed = self.relief = False
                self.one_way = self.one_arrived = False
                self.leaving_home = False
                self.home_verified = False
                self.refuge_used = False
                self.correction = self.switched = False
            return "STOP_DEAD"
        if (self.death or s.revived) and o.hp_ok and o.hp > 0:
            self.latest_hp = None
            self.hits.clear()
            self.returning = self.rescue = self.departed = self.relief = False
            self.one_way = self.one_arrived = False
            self.leaving_home = self.home_verified = False
            self.correction = self.switched = self.refuge_used = False
            self.life += 1
            # A navigation failure belongs to the previous life. Any blockage
            # still seen by the lidar remains independently active in Engine.
            self.failed_targets.clear()
            self.dodge_failed = False
            self.entry_stall = 0
            self.death = False
            self.unknown = False
            self.must_home = True
            self.reset_cards()
            self.home_block = self.home_try = False
            self.home_dwell = None
            self.frozen_until = max(self.frozen_until, k + 5)
        if (
            not all(
                (
                    running,
                    o.time_left <= 300,
                    not s.clock_expired,
                    s.robot in (7, 107),
                    s.side_matches,
                    o.hp_ok,
                    o.power,
                    o.localized,
                    o.nav_ok,
                    o.input_server_ok,
                    s.snapshot_synced,
                )
            )
            or o.safety_stop
            or o.fault
        ):
            self.latest_hp = None
            self.hits.clear()
            self.reset_cards()
            self.home_dwell = None
            self.entry_stall = 0
            self.frozen_until = max(self.frozen_until, k + 5)
            return "STOP_SAFE"
        if self.first:
            self.first = False
            self.unknown = (not s.fresh_start or self.boot > 1 or s.life_gap) and not self.must_home
        if self.flagged:
            return "WAIT_FAULT"
        if k < self.frozen_until or not s.stable_active:
            return "RECOVER"
        return None

    def observe(self, k, s):
        o = s.obs
        if not o.card_ok:
            self.reset_cards()
            self.home_dwell = None
        elif s.card_seq > self.last_card_seq:
            self.last_card_seq = s.card_seq
            self.zone_yes = self.zone_yes + 1 if o.card and o.at_zone else 0
            self.zone_no = self.zone_no + 1 if not o.card and o.at_zone else 0
            self.home_yes = self.home_yes + 1 if o.home_card and o.at_home else 0
            self.home_no = self.home_no + 1 if not o.home_card and o.at_home else 0
            if self.home_yes == 2:
                self.home_yes_at = k
        if not (o.at_home and self.home_yes and o.card_ok and o.home_card):
            self.recovered_at_home = False
        elif self.latest_hp is not None and o.hp > self.latest_hp:
            self.recovered_at_home = True
        if not o.at_home:
            self.home_yes = self.home_no = 0
            if self.leaving_home:
                self.leaving_home = False
                self.home_verified = False
                self.home_try = self.home_block = False
                self.home_dwell = None
        if s.new_refuge and not self.move:
            self.refuge_used = False
        self.failed_targets.difference_update(s.independent_clear)
        if not o.at_zone:
            self.zone_yes = self.zone_no = 0
        # 核卡区内继续累计独立帧，未确认有卡前仍按在途处理。
        if s.awaiting_arrival:
            if self.move in ("ENTER_A", "ENTER_B") and o.at_zone and self.zone_yes < 2:
                o = replace(o, at_zone=False)
            elif self.move in ("HOME_1", "HOME_2") and o.at_home and self.home_yes < 2:
                o = replace(o, at_home=False)
        if self.latest_hp is not None and o.hp < self.latest_hp and not o.noncombat and o.damage_ok:
            self.hits.append((k, self.latest_hp - o.hp))
        self.latest_hp = o.hp
        while self.hits and self.hits[0][0] <= k - 30:
            self.hits.popleft()
        d3 = sum(d for _, d in self.hits)
        d1 = sum(d for t, d in self.hits if t > k - 10)
        rep = len(self.hits) >= 2 and self.hits[-1][0] - self.hits[0][0] >= 4
        if self.home_yes >= 2 and o.card_ok and o.at_home:
            self.must_home = self.unknown = False
        if o.at_home and o.card_ok:
            if self.home_dwell is None:
                self.home_dwell = k
        else:
            self.home_dwell = None
        waiting = 0 if self.home_dwell is None else k - self.home_dwell
        if o.at_home and self.home_yes >= 2 and o.hp >= 400 and o.card_ok and not self.home_verified:
            self.returning = self.departed = self.rescue = self.spent = self.relief = False
            self.correction = self.switched = False
            self.home_verified = True
            self.home_try = self.home_block = False
            self.home_dwell = None
            self.failed_targets.difference_update(("HOME_1", "HOME_2"))
        if o.at_zone and self.zone_yes >= 2:
            self.failed_targets.difference_update(("ENTER_A", "ENTER_B"))
        if self.move in ("ENTER_A", "ENTER_B", "HOME_1", "HOME_2") and s.local_failed:
            self.failed_targets.add(self.move)
        if s.event_seq > self.end_sample and scored(o):
            self.end_sample = s.event_seq
            if duration_gate(o) <= o.cycle + o.goal_extra:
                self.early = True
                self.end_release = 0
            elif self.early:
                self.end_release += 1
                if self.end_release >= 2:
                    self.early = False
        if not scored(o):
            self.end_release = 0
        if self.rescue and o.at_zone:
            self.rescue = False
            self.returning = False
            self.departed = False
        if self.returning and not o.at_zone:
            self.departed = True
        if (
            self.switched
            and not self.dodge_failed
            and self.zone_yes >= 2
            and k - self.last_switch >= 50
            and (not self.hits or self.hits[0][0] > self.last_switch)
        ):
            self.switched = False
        confirmed = self.zone_yes >= 2
        home_confirmed = self.home_yes >= 2
        if confirmed and not self.move:
            self.correction = False
        if self.leaving_home and o.at_home:
            # 补给结束后穿过卡缝不重新反拉。若又受重创则允许重新补给。
            if o.hp <= o.reserve or self.must_home or self.unknown:
                self.leaving_home = False
                self.home_verified = False
                self.home_dwell = k
            else:
                o = replace(o, at_home=False, home_card=False)
        s_stale = self.early and self.end_release == 1
        return replace(
            o,
            card=confirmed,
            home_card=home_confirmed,
            early_home_exit=o.early_home_exit and self.recovered_at_home and not d3,
            missing_confirmed=self.zone_no >= 2,
            adjust_ok=o.adjust_ok and not self.correction,
            home_retry=not self.home_try,
            home_timeout=(
                (o.home_timeout or waiting >= 20) and self.home_no >= 2
                if not home_confirmed
                else o.home_timeout or k - self.home_yes_at >= 60
            ),
            d1=d1,
            d3=d3,
            repeated=rep,
            enemy_lock=o.enemy_lock and self.move not in ("CHANGE_IN_ZONE", "TRY_ALT_ONCE"),
            unknown_life=self.unknown,
            needs_home=self.must_home,
            committed=self.returning,
            departed=self.departed,
            rescue_used=self.spent,
            rescue_in_flight=self.rescue,
            retain_end=self.early,
            owner_observed_twice=o.owner_observed_twice and not s_stale,
            switch_clear=o.switch_clear and not self.switched and k - self.last_switch >= 50,
            refuge=o.refuge and not self.refuge_used,
            enter_a=o.enter_a and "ENTER_A" not in self.failed_targets,
            enter_b=o.enter_b and "ENTER_B" not in self.failed_targets,
            route1=o.route1 and "HOME_1" not in self.failed_targets,
            route2=o.route2 and "HOME_2" not in self.failed_targets,
        )

    def navigation(self, k, s, o, cmd):
        # 短动作持续到反馈、失效或预算耗尽。回补/断电/急险可打断普通换点。
        previous = self.move
        if cmd in STOP:
            return cmd
        if self.one_way:
            if s.local_done or s.local_failed or o.at_home or (self.one_arrived):
                self.one_arrived = True
            if self.one_arrived or not o.safer or not (o.route1 or o.route2):
                return "WAIT_SAFE"
            if previous == "SAVE_ONE_WAY" and not s.route_progress:
                self.entry_stall += 1
                if self.entry_stall >= 20:
                    self.one_arrived = True
                    return "WAIT_SAFE"
            else:
                self.entry_stall = 0
            return "SAVE_ONE_WAY"
        if previous in LOCAL:
            expired = k >= self.local_deadline
            _, urgent_hp, danger = damage_risk(o)
            acute = urgent_hp or danger
            if previous in ("CHANGE_IN_ZONE", "TRY_ALT_ONCE"):
                valid = (
                    o.at_zone
                    and o.alt_ok
                    and o.fresh_exit
                    and o.shield_ok
                    and o.hp - o.alt_cost > o.alt_reserve
                    and not acute
                    and duration_gate(o) > 1
                )
            elif previous == "SHELTER_IN_ZONE":
                valid = s.obs.refuge and o.at_zone and not self.refuge_used
            elif previous == "HOME_ADJUST":
                valid = o.at_home and not self.home_block
            else:
                valid = o.at_zone and s.obs.adjust_ok and not acute and duration_gate(o) > 0
            urgent = cmd in ("HOME_1", "HOME_2", "SAVE_ONE_WAY", "SHELTER_IN_ZONE") and cmd != previous
            arrived = (
                s.local_done
                or (previous in ("ADJUST_ONCE", "TRY_ALT_ONCE") and o.card)
                or (previous == "HOME_ADJUST" and o.home_card)
            )
            if valid and not (urgent or expired or arrived or s.local_failed or not o.card_ok):
                return previous
            if previous in ("CHANGE_IN_ZONE", "TRY_ALT_ONCE"):
                self.last_switch = k
                if (s.local_failed or expired) and not arrived:
                    self.dodge_failed = True
            if (s.local_failed or expired) and previous == "HOME_ADJUST" and not o.home_card:
                self.home_block = True
                return "WAIT_FAULT"
            if previous == "SHELTER_IN_ZONE":
                self.refuge_used = True
                if cmd == "SHELTER_IN_ZONE":
                    return "WAIT_ON_CARD" if o.card else "WAIT_SAFE"
            if previous == cmd:
                return "WAIT_SAFE"
        if self.home_block and o.at_home and not o.home_card:
            return "WAIT_FAULT"
        if self.move in ("ENTER_A", "ENTER_B", "HOME_1", "HOME_2"):
            available = {
                "ENTER_A": o.enter_a,
                "ENTER_B": o.enter_b,
                "HOME_1": o.route1,
                "HOME_2": o.route2,
            }
            if not available[self.move] and not s.local_done:
                self.failed_targets.add(self.move)
        going_to_zone = previous in ("ENTER_A", "ENTER_B") and not o.at_zone
        going_home = previous in ("HOME_1", "HOME_2") and not o.at_home
        if going_to_zone or going_home:
            self.entry_stall = self.entry_stall + 1 if not s.route_progress else 0
            if self.entry_stall >= 20:
                self.entry_stall = 0
                self.failed_targets.add(previous)
                return "CANCEL_AND_WAIT"
        else:
            self.entry_stall = 0
        if cmd in self.failed_targets:
            return "WAIT_SAFE"
        # 有效的进中路径不因两条路线耗时的小幅波动反复切换。
        if previous in ("ENTER_A", "ENTER_B") and cmd in ("ENTER_A", "ENTER_B"):
            if previous == "ENTER_A" and cmd == "ENTER_B" and o.prefer_b:
                # A confirmed teammate at centre changes the preferred entry.
                # The old UUID still has to terminate before a new goal.
                return cmd
            keep = enter(
                replace(
                    o,
                    enter_a=o.enter_a and previous == "ENTER_A",
                    enter_b=o.enter_b and previous == "ENTER_B",
                )
            )
            if keep == previous:
                return keep
        if previous == "HOME_2" and cmd == "HOME_1" and o.route2:
            return "HOME_2"
        return cmd

    def tick(self, k, s):
        o = s.obs
        if (
            (s.local_done or s.local_failed or s.local_canceled)
            and (s.feedback_tag is not None or s.local_canceled)
            and not self.result_valid(s.feedback_tag)
        ):
            s = replace(s, local_done=False, local_failed=False, local_canceled=False)
        # 新位置只重新累计该位置的受损趋势。实际血量不做任何上调。
        if (
            self.move in ("SHELTER_IN_ZONE", "CHANGE_IN_ZONE", "TRY_ALT_ONCE")
            and s.local_done
            and not s.local_failed
        ):
            self.hits.clear()
        if self.move == "SHELTER_IN_ZONE" and s.local_done:
            self.last_switch = k
        if self.move in ("CHANGE_IN_ZONE", "TRY_ALT_ONCE") and s.local_failed:
            self.dodge_failed = True
        if s.independent_clear and "LOCAL" in s.independent_clear:
            self.dodge_failed = False
        intent = self.pre(k, s)
        # 序号是上游解回绕、去重后的本局单调序号。禁行期间的帧不计入恢复后的两帧。
        if intent is not None or s.life_gap or not o.card_ok:
            self.last_card_seq = max(self.last_card_seq, s.card_seq)
        start_rescue = False
        if intent is None:
            o = self.observe(k, s)
            if self.relief:
                # Only the discretionary return may be recalled, and only
                # while still contributing on the card. Never recall a revive.
                _, urgent, danger = damage_risk(o)
                if self.departed or self.must_home or self.unknown or urgent or danger:
                    self.relief = False
                elif o.at_zone and o.card and o.card_ok and o.center_released and scored(o):
                    self.relief = self.returning = False
                    o = replace(o, committed=False)
            cmd = decide(o)
            # A terminal cancellation can arrive between two timer ticks.
            # Retire its tag now, without marking the route as impassable.
            if s.local_canceled and cmd not in STOP:
                self.entry_stall = 0
                cmd = "CANCEL_AND_WAIT"
            if cmd == "RESCUE_ONCE":
                # 折返是一次状态转换，落地保持同一个入口目标。
                start_rescue = True
                cmd = enter(o)
            intent = self.navigation(k, s, o, cmd)
        # 任何时候只保留一个意图。对不同方向先发取消请求，此模型假设下一拍确认；
        # 外部取消未确认时须持续给 old_goal=True，禁止发后续目标。
        if self.move and self.move != intent:
            if self.move == "SHELTER_IN_ZONE":
                self.refuge_used = True
            self.cancelled += 1
            self.n += 1
            self.move = ""
            if intent in GO:
                intent = "CANCEL_AND_WAIT"
        issue = False
        if intent in GO and intent != self.move:
            issue = True
            self.n += 1
            self.sent += 1
            self.move = intent
            self.entry_stall = 0
            if intent in LOCAL:
                ticks = LOCAL[intent]
                if intent == "ADJUST_ONCE":
                    # Keep the budget fixed for this goal, including settling.
                    ticks = max(ticks, ceil(o.adjust_s * 10) + 5)
                self.local_deadline = k + ticks
            if intent in ("HOME_1", "HOME_2"):
                if not self.returning:
                    _, urgent, danger = damage_risk(o)
                    self.relief = (
                        o.enemy_lock
                        and o.at_zone
                        and not (urgent or danger or self.must_home or self.unknown)
                    )
                self.returning = True
                self.rescue = False
                if not o.at_zone:
                    self.departed = True
            if s.obs.at_home and intent in ("ENTER_A", "ENTER_B"):
                self.leaving_home = True
                self.returning = self.departed = self.rescue = self.spent = False
                self.correction = self.switched = False
                self.home_verified = True
            if intent == "SAVE_ONE_WAY":
                self.one_way = True
                self.one_arrived = False
            if start_rescue and intent in ("ENTER_A", "ENTER_B"):
                self.spent = True
                self.returning = False
                self.rescue = True
            if intent in ("CHANGE_IN_ZONE", "TRY_ALT_ONCE"):
                self.switched = True
                self.last_switch = k
            if intent == "ADJUST_ONCE":
                self.correction = True
            if intent == "HOME_ADJUST":
                self.home_try = True
                self.home_dwell = k
        if intent in ("RESCUE_ONCE", "ENTER_A", "ENTER_B") and self.rescue:
            goal = "REJOIN"
        elif intent in ("HOME_1", "HOME_2", "HEAL", "CHECK_HOME", "HOME_ADJUST"):
            goal = "RECOVER_HP"
        elif intent in GO:
            goal = "TRANSIT"
        elif intent not in HOLD:
            goal = "NO_TRANSLATION"
        elif intent == "HOLD_UNKNOWN" or not scored(o) or not o.card_ok or not o.card:
            goal = "VERIFY"
        elif o.owner == 1:
            goal = "KEEP"
        elif o.owner == 0:
            goal = "DENY" if o.enemy_active else "TAKE"
        else:
            goal = "OBSERVE" if o.enemy_active else "NEUTRALIZE"
        ammo = "UNKNOWN" if s.ammo is None else ("EMPTY" if s.ammo <= 0 else "AVAILABLE")
        pace = (
            "STOP"
            if not self.move
            else ("CAUTIOUS" if s.buffer is None or s.buffer <= 15 or intent in LOCAL else "NORMAL")
        )
        return Choice(intent, goal, ammo, pace, self.move, issue, self.tag())
