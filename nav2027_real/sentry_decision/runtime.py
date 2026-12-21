"""The only referee/pose -> match-policy adapter. No ROS or serial imports."""

import math
from dataclasses import dataclass, replace

from .arena import XY, Arena, nearest
from .field import Situation, View, assess, leaving_improves_result
from .match import LOCAL, Choice, RefMatch, Sample
from .navigation import NavResult
from .policy import Obs, duration_gate
from .referee import RefereeSnapshot
from .tactics import Tactics, plan


@dataclass(frozen=True, slots=True)
class World:
    """One coherent sample. Missing external motion permits default to false."""

    position: XY | None = None
    localized: bool = False
    navigation_ok: bool = False
    stopped: bool = False  # collision, override, routing or watchdog veto
    old_goal: bool = False
    controller_restart: bool = False
    blocked: frozenset[str] = frozenset()
    feedback: NavResult | None = None
    remaining_m: float | None = None
    reason: str = ""
    view: View = View()
    route_observed: bool = True


@dataclass(frozen=True, slots=True)
class Decision:
    choice: Choice
    point: XY | None
    reserve_hp: float
    cycle_s: float
    reason: str
    field: Situation
    engagement: str
    tactics: Tactics


def obstacles(arena, p, echoes, correction=None):
    """Conservative near-field veto. Missing or occluded returns do not prove passage.

    echoes are base-independent map XY points. Nav2 still owns dynamic replanning
    and the downstream collision monitor remains active.
    """
    blockers = set()
    paths = {
        "ENTER_A": arena.path(p, arena.A),
        "ENTER_B": arena.path(p, arena.B),
        "HOME_1": arena.path(p, arena.home),
        "HOME_2": arena.path(p, arena.home, 1),
    }
    if correction is None:
        correction = arena.card_correction(p)
    if correction is not None and arena.central(p):
        paths["ADJUST_ONCE"] = (p, correction)
    for name, path in paths.items():
        if not path:
            continue
        count = 0
        for q in echoes:
            if math.dist(p, q) > 1.35:
                continue
            if nearest(q, path)[0] <= arena.clearance_m:
                count += 1
                if count >= 3:
                    blockers.add(name)
                    break
    return frozenset(blockers)


class Engine:
    """One instance per process. The referee supplies new-round evidence."""

    def __init__(self, arena: Arena):
        self.arena = arena
        self.match = RefMatch()
        self.round_id = None
        self.last_tick = -math.inf
        self.reset_history()

    def reset_history(self):
        self.in_zone = False
        self.in_home = False
        self.witnessed = False
        self.station = None
        self.destination = None
        self.last_event = -1
        self.owner_state = None
        self.owner_frames = 0
        self.last_activations = None
        self.board_stable = False
        self.off_card_since = None
        self.alive_roles = ()
        self.near_center = ()
        self.center_roles = ()
        self.last_allies = -1
        self.cover_frames = 0
        self.covered = False
        self.last_good_board = None
        self.changed_at = -math.inf
        self.last_life = None
        self.lost_status = False
        self.status_gaps = 0
        self.last_distance = None
        self.last_location = None
        self.first_conflict = None
        self.join_pending = False
        self.road_closed = set()
        self.reopened = {}

    def _observe_board(self, r, now, fresh_card):
        owner = (r.center_owner, r.red_owner, r.blue_owner)
        valid = all(n in (0, 1, 2) for n in owner) and r.center_active in (0, 1, 2, 3)
        # Active bit 1 may still be ours for 2 seconds after the last card.
        # Require two later team frames and a living teammate, never infer a count.
        live = r.stage == 4 and r.game_type == 4 and not r.ended and (r.hp or 0) > 0
        off = live and fresh_card and r.center_card is False
        if not off:
            self.off_card_since = None
        elif self.off_card_since is None:
            self.off_card_since = now
        roster = (
            ("HEAVY", r.ally_heavy_hp, r.ally_heavy_xy),
            ("INFANTRY", r.ally_infantry_hp, r.ally_infantry_xy),
        )
        alive = tuple(name for name, hp, _ in roster if (hp or 0) > 0)
        if alive != self.alive_roles or not live:
            self.cover_frames = 0
            self.center_roles = self.near_center = ()
        self.alive_roles = alive
        # Coordinates in the referee frame only. A near-centre teammate
        # is a possible obstruction. Only the activation stream confirms cover.
        candidates = tuple(
            name
            for name, _, xy in roster
            if live
            and name in alive
            and xy is not None
            and math.dist(xy, (6, 4)) <= self.arena.clearance_m
        )
        if not candidates:
            self.center_roles = self.near_center = ()
        if r.allies_seq > self.last_allies:
            self.center_roles = tuple(name for name in candidates if name in self.near_center)
            self.near_center = candidates
            self.last_allies = r.allies_seq
        candidate = (
            valid
            and alive
            and r.center_active in (1, 3)
            and self.off_card_since is not None
            and now - self.off_card_since > 2.0
        )
        was_covered = self.covered
        if not candidate:
            self.cover_frames = 0
        elif r.event_seq > self.last_event:
            self.cover_frames += 1
        self.covered = self.cover_frames >= 2
        if was_covered and valid and r.center_active in (0, 2):
            self.changed_at = now
        if not valid:
            self.owner_frames = 0
            self.last_activations = None
            self.board_stable = False
        elif r.event_seq > self.last_event:
            activations = (r.center_active, r.red_active, r.blue_active)
            self.board_stable = (
                self.owner_state == owner
                and activations == self.last_activations
                and all(v in (0, 1, 2, 3) for v in activations)
            )
            self.last_activations = activations
            self.owner_frames = self.owner_frames + 1 if self.owner_state == owner else 1
            self.owner_state = owner
            self.last_event = r.event_seq
            if self.owner_frames >= 2:
                if self.last_good_board is not None and self.last_good_board != owner:
                    self.changed_at = now
                self.last_good_board = owner
        return valid

    def _clear_roads(self, now, world):
        # Failure is sticky. Only a *subsequently observed* local obstruction
        # followed by a full clear interval can independently reopen that route.
        if not world.localized or world.stopped or not world.route_observed:
            self.reopened.clear()
            return ()
        cleared = []
        for name in ("HOME_1", "HOME_2", "ENTER_A", "ENTER_B"):
            if name in world.blocked:
                self.road_closed.add(name)
                self.reopened.pop(name, None)
            elif name in self.road_closed and now - self.reopened.setdefault(name, now) >= 1:
                self.road_closed.remove(name)
                self.reopened.pop(name, None)
                cleared.append(name)
        return tuple(cleared)

    def _progress(self, p, remaining):
        if not self.match.move:
            return True
        moved = self.last_location is None or math.dist(self.last_location, p) >= 0.06
        advanced = False
        if remaining is not None and math.isfinite(remaining) and remaining > 0:
            # A replan can lengthen the path. Rebase without counting the jump
            # as motion, and keep checking map displacement during stale feedback.
            advanced = self.last_distance is not None and remaining < self.last_distance - 0.06
            if self.last_distance is None or moved or advanced or remaining > self.last_distance + 0.06:
                self.last_distance = remaining
        if moved or advanced:
            self.last_location = p
        return moved or advanced

    def _life_events(self, r):
        playing = r.stage == 4 and r.game_type == 4
        gap = False
        # Only the parser sees every pair of consecutive 0x0201 frames.
        # Scheduling delays and missing game clocks do not imply a missing life.
        if not self.match.first and (playing or r.stage is None):
            if r.hp is None:
                self.lost_status = True
            elif self.lost_status or r.status_gap_count > self.status_gaps:
                gap = True
                self.lost_status = False
        if r.hp is not None:
            self.status_gaps = r.status_gap_count
        revived = self.last_life is not None and r.revival_count > self.last_life
        self.last_life = r.revival_count
        return gap, revived

    def step(self, now: float, r: RefereeSnapshot, w: World) -> Decision:
        if not math.isfinite(now) or now < self.last_tick:
            raise ValueError("monotonic time required")
        self.last_tick = now
        a, m = self.arena, self.match
        # The parser already confirmed preparation. One serial read may also
        # include the live frame. Reset before reading old goals or feedback.
        retiring = False
        if self.round_id is None or r.round_id > self.round_id:
            if self.round_id is not None:
                retiring = bool(m.move)
                m.new_match()
            self.reset_history()
            self.round_id = r.round_id
        pos = w.position
        located = bool(w.localized and pos and all(math.isfinite(x) for x in pos))
        # p is only a geometry placeholder when the localization gate vetoes all movement.
        p = pos if located else a.home
        valid_clock = (
            r.stage is not None and r.reported_remaining_s is not None and r.remaining_s is not None
        )
        ids_ok = r.robot_id == a.robot
        hp_ok = ids_ok and r.max_hp == 400 and r.hp is not None and 0 <= r.hp <= 400
        hp = r.hp if hp_ok else 0
        fresh_card = (
            r.center_card is not None
            and r.supply_card is not None
            and (r.stamp(0x0209) is None or now - r.stamp(0x0209) <= 0.8)
        )
        gap, revived = self._life_events(r)
        if gap or revived or hp == 0 or w.controller_restart:
            self.in_zone = self.in_home = self.covered = False
            self.station = self.off_card_since = None
            self.join_pending = False
            self.cover_frames = 0
            self.center_roles = self.near_center = ()
        event_ok = self._observe_board(r, now, fresh_card)
        score_ok = (
            r.ally_control is not None
            and r.enemy_control is not None
            and 0 <= r.ally_control <= 600
            and 0 <= r.enemy_control <= 600
        )
        us, them = (r.ally_control, r.enemy_control) if score_ok else (0, 0)
        confirmed = event_ok and self.board_stable and r.game_type == 4 and r.stage == 4 and not r.ended
        field = assess(r, w.view, confirmed, self.covered, a.pressure_hp)
        if (
            r.round_id > 0
            and r.stage in (2, 3)
            and ids_ok
            and hp_ok
            and hp == 400
            and located
            and math.dist(p, a.home) <= 0.85
        ):
            self.witnessed = True
        initial = self.witnessed and valid_clock and r.reported_remaining_s >= 290 and hp == 400
        # A positive local card allows early stopping inside the calibrated margin.
        # Proximity starts card sampling while the navigation goal remains active.
        dA, dB = math.dist(p, a.A), math.dist(p, a.B)
        central = a.central(p, 0.25)
        # Passing a different candidate on the way to the requested goal
        # is not an arrival. Actual card evidence still wins immediately.
        zone_distance = min(dA, dB, math.dist(p, a.center))
        home_distance = min(math.dist(p, a.home), math.dist(p, a.home_fix))
        if self.destination is not None:
            if m.move in ("ENTER_A", "ENTER_B"):
                zone_distance = math.dist(p, self.destination)
            if m.move in ("HOME_1", "HOME_2"):
                home_distance = math.dist(p, self.destination)
        self.in_zone = bool(
            located
            and central
            and (
                self.in_zone
                or zone_distance <= 0.18
                or (fresh_card and r.center_card)
                or self.match.move in LOCAL
            )
        )
        self.in_home = bool(
            located
            and math.dist(p, a.home) <= 0.64
            and (self.in_home or home_distance <= 0.18 or (fresh_card and r.supply_card))
        )
        if self.in_zone:
            if self.station is None or not m.move or m.move not in LOCAL:
                self.station = "A" if dA <= dB else "B"
        else:
            self.station = None
        alt = a.B if self.station != "B" else a.A
        alt_name = "ENTER_B" if alt == a.B else "ENTER_A"
        conflict = bool(
            fresh_card
            and located
            and (
                (r.center_card and not a.central(p, -0.35))
                or (r.supply_card and math.dist(p, a.home) > 1.95)
                or (r.center_card and r.supply_card)
            )
        )
        if not conflict:
            self.first_conflict = None
        elif self.first_conflict is None:
            self.first_conflict = now
        # Unknown ownership is distinct from neutral. Only pass a signed owner
        # to the scoreboard after two independent, fresh observations.
        owner = {0: 0, 1: 1, 2: -1}.get(r.center_owner, 0)
        high = (r.red_owner, r.blue_owner)
        local_end = valid_clock and r.stage == 4 and r.remaining_s <= 0 and r.reported_remaining_s > 0
        left = (max(0.001, r.remaining_s) if local_end else r.remaining_s) if valid_clock else 0.0
        cleared = self._clear_roads(now, w)
        via = a.home_via
        via_done = bool(via and located and math.dist(p, via) <= 0.18)
        # From the junction, the common section is a new leg. Never ignore a
        # current obstruction. A failure at the old exit no longer describes it.
        self.join_pending = via_done and m.returning and (m.move == "HOME_2" or self.join_pending)
        if self.join_pending and w.route_observed and not w.stopped and "HOME_1" not in w.blocked:
            self.road_closed.discard("HOME_1")
            self.reopened.pop("HOME_1", None)
            cleared += ("HOME_1",)
        blocked = w.blocked.union(self.road_closed)

        def allowed(key):
            return key not in blocked and (key not in m.failed_targets or key in cleared)

        primary = allowed("HOME_1")
        can_bypass = via is not None and not via_done and (self.in_zone or m.move == "HOME_2")
        secondary = (bool(a.second_return) or can_bypass) and allowed("HOME_2")
        which = 1 if secondary and (not primary or m.move == "HOME_2") else 0
        reserve = a.reserve(which)
        eta_a, eta_b = (a.eta(a.path(p, z)) for z in (a.A, a.B))
        home_eta = a.eta(a.path(p, a.home, which))
        ingress = min(a.eta(a.path(a.home, z)) for z in (a.A, a.B))
        deficit = them - us if score_ok else 0
        recovery = 200 if deficit >= 400 else 132 if deficit >= 200 else 100
        if self.in_home and fresh_card and r.supply_card and r.recovery_buff in (25, 33, 50):
            recovery = 4 * r.recovery_buff
        cycle = home_eta + (400 - hp) / recovery + ingress + a.roundtrip_margin_s
        extra = 5 if event_ok and self.owner_frames >= 2 and owner == -1 else 0
        combat = (
            r.last_noncombat_at is None
            or now - r.last_noncombat_at > 0.65
            or (r.last_hit_at is not None and r.last_hit_at > r.last_noncombat_at)
        )
        feedback = w.feedback
        active = feedback is not None and feedback.tag == m.tag() and bool(m.move)
        approach = (m.move in ("ENTER_A", "ENTER_B") and self.in_zone) or (
            m.move in ("HOME_1", "HOME_2") and self.in_home
        )
        succeeded = (
            active
            and feedback.status == "SUCCEEDED"
            and self.destination is not None
            and math.dist(p, self.destination) <= (0.05 if approach else 0.18)
        )
        canceled = active and feedback.status == "CANCELED"
        failed = active and not succeeded and not canceled
        shifting = m.move in ("CHANGE_IN_ZONE", "TRY_ALT_ONCE", "SHELTER_IN_ZONE")
        switch = bool(a.switch_verified and allowed(alt_name) and (shifting or math.dist(p, alt) > 0.18))
        exits = primary or secondary
        escape = bool(a.escape_verified and exits and a.eta((p, a.outbound[-1])) <= left and primary)
        # Verified home access for a disabled/revived robot remains a valid goal
        # even if a normal round trip would no longer pay for itself.
        must_recover = bool(m.must_home or m.unknown or gap or revived)
        fresh_server = any((score_ok, event_ok, fresh_card, r.ammo is not None))
        stopped = w.stopped

        home_fix = a.home_fix if math.dist(p, a.home_fix) > 0.12 else a.home
        fix = self.destination if m.move == "ADJUST_ONCE" else a.card_correction(p)
        fix_eta = a.eta((p, fix)) if fix is not None else math.inf
        # In-zone offsets are always re-evaluated against the recently visible
        # exits. The absence of a visible opponent never means a handover.
        obs = Obs(
            game=r.stage == 4 and r.game_type == 4,
            clock_ok=valid_clock,
            hp_ok=hp_ok,
            card_ok=fresh_card,
            event_ok=event_ok,
            score_ok=score_ok,
            red_card=r.red_card,
            killed=ids_ok and r.dead is True,
            power=r.chassis_powered is True,
            localized=located,
            nav_ok=w.navigation_ok,
            safety_stop=stopped,
            old_goal=w.old_goal or retiring,
            input_server_ok=fresh_server,
            at_home=self.in_home,
            home_card=r.supply_card is True,
            at_zone=self.in_zone,
            card=r.center_card is True,
            adjust_ok=(
                fix is not None
                and (m.move == "ADJUST_ONCE" or math.dist(p, fix) > 0.12)
                and "ADJUST_ONCE" not in blocked
                and not {"ENTER_A", "ENTER_B"}.issubset(blocked)
            ),
            adjust_s=fix_eta,
            alt_ok=switch,
            enter_a=allowed("ENTER_A"),
            enter_b=allowed("ENTER_B"),
            prefer_b=(
                self.covered
                and bool(self.center_roles)
                and math.dist(a.A, a.center) < math.dist(a.B, a.center)
                and not self.in_zone
            ),
            route1=primary,
            route2=secondary,
            refuge=switch and a.escape_verified and a.eta((p, alt)) < min(left, 3),
            hp=hp,
            damage_ok=hp_ok and not gap,
            noncombat=not combat,
            reserve=reserve,
            alt_cost=a.switch_damage_hp,
            alt_reserve=reserve,
            pressure_hp=field.pressure_hp,
            enemy_lock=confirmed and field.losing and field.center == "ENEMY_CONTESTED",
            damage_tiebreak=confirmed and field.forecast == "DAMAGE_BEHIND",
            center_released=confirmed and (r.center_active == 1 or (r.center_active == 3 and owner != -1)),
            warning_margin=a.warning_margin_hp,
            time_left=left,
            projected_end_s=field.projected_end_s,
            cycle=cycle,
            eta=eta_a,
            eta_b=eta_b,
            owner=owner,
            enemy_active=r.center_active in (2, 3),
            us=us,
            them=them,
            high_us=high.count(1),
            high_them=high.count(2),
            inconsistent=conflict,
            contradiction_used=conflict and now - self.first_conflict >= 2,
            route_alert=not primary or bool(field.reasons),
            safer=escape,
            rescue_ok=exits and not self.covered and hp > reserve + a.switch_damage_hp,
            major=now - self.changed_at < 2.5,
            goal_extra=extra,
            marginal=self.in_zone and not a.central(p, 0.40),
            fresh_exit=exits,
            shield_ok=switch,
            risk_wait_s=a.response_s,
            entry_slack=a.roundtrip_margin_s,
            owner_observed_twice=self.owner_frames >= 2,
        )
        horizon = duration_gate(obs)
        possible = (
            must_recover or cycle + extra < horizon or (self.covered and home_eta + a.settle_s < horizon)
        )
        # Returning from supply can still rescue a loss if waiting for 400 HP
        # would consume the last useful arrival window. Only a real HP increase
        # and a confirmed supply card can release that task in RefMatch.
        arrivals = [eta for ok, eta in ((obs.enter_a, eta_a), (obs.enter_b, eta_b)) if ok]
        travel = min(arrivals, default=math.inf) + obs.entry_slack
        early_exit = (
            self.in_home
            and hp_ok
            and fresh_card
            and r.supply_card is True
            and field.losing
            and not self.covered
            and r.center_active == 0
            and owner in (-1, 0)
            and hp > reserve + a.warning_margin_hp
            and leaving_improves_result(r, travel, (400 - hp) / recovery)
        )
        obs = replace(obs, home_possible=possible, early_home_exit=early_exit)
        awaiting = approach and not active
        sample = Sample(
            obs,
            stage=r.stage if r.stage is not None else -1,
            kind=r.game_type or 0,
            robot=r.robot_id or 0,
            side_matches=ids_ok,
            fresh_start=initial,
            result=r.winner,
            disqual=r.ended or r.forfeited,
            clock_expired=local_end,
            hw_restart=w.controller_restart,
            card_seq=r.rfid_seq,
            event_seq=r.event_seq,
            ammo=r.ammo,
            buffer=r.buffer_j,
            independent_clear=cleared,
            feedback_tag=feedback.tag if active else None,
            awaiting_arrival=awaiting,
            local_done=succeeded or (via_done and m.move == "HOME_2"),
            local_failed=failed,
            local_canceled=canceled,
            route_progress=self._progress(p, w.remaining_m),
            life_gap=gap,
            revived=revived,
        )
        c = m.tick(int(now * 10 + 1e-6), sample)
        if m.move == "HOME_1" or not m.returning:
            self.join_pending = False
        if not c.target:
            self.destination = None
        elif c.issued:
            goals = {
                "ENTER_A": a.A,
                "ENTER_B": a.B,
                "ADJUST_ONCE": fix,
                "TRY_ALT_ONCE": alt,
                "CHANGE_IN_ZONE": alt,
                "SHELTER_IN_ZONE": alt,
                "HOME_1": a.home,
                "HOME_2": via or a.home_fix,
                "HOME_ADJUST": home_fix,
                "SAVE_ONE_WAY": a.outbound[-1],
            }
            self.destination = goals[c.target]
            self.last_distance = None
            self.last_location = p
        reason = {
            "HEAL": "已确认补给，继续回血至满血或出现有效的提前返场机会",
            "HOME_ADJUST": "到达补给候选点后持续未读卡，尝试一次补给区内校正",
            "ADJUST_ONCE": "到达中央候选点后未读卡，尝试一次区内校正",
            "WAIT_FAULT": "已用完当前纠偏机会，等待重新获得有效证据",
            "CHECK_HOME": "核实本车己方补给卡",
            "CHECK_CARD": "核实本车中央卡",
            "ENTER_A": "沿可用平路进中，保持 A 入口任务",
            "ENTER_B": "沿可用平路进中，保持 B 入口任务",
            "HOME_1": "沿主路回补",
            "HOME_2": "主出口受阻，先绕至侧向汇合点" if via else "沿备用路回补",
            "HOLD_UNKNOWN": "生命资格未确认，剩余时间不足以往返",
            "HOLD_TEMP": "处在控制区边缘，维持读卡并复核位置",
            "STOP_DEAD": "本车血量归零，等待裁判复活",
            "RED_LOCK": "本车被罚下，本局停止",
            "FINISHED": "本局已结束，撤销当前任务",
        }.get(c.action, c.action)
        if c.action == "STOP_SAFE":
            reason = next(
                (
                    text
                    for error, text in (
                        (bool(w.reason), w.reason),
                        (not valid_clock, "裁判时钟断流"),
                        (r.game_type != 4, "不是联盟赛 3V3"),
                        (local_end, "本地时间到，等待裁判结算"),
                        (not ids_ok, "本车 ID 与场地阵营不匹配或状态断流"),
                        (not hp_ok, "本车血量无效"),
                        (not obs.power, "裁判底盘供电关闭"),
                        (not fresh_server, "场地裁判数据已过期"),
                        (not located, "缺少 map 到 base_link 的位置"),
                        (not w.navigation_ok, "等待导航就绪"),
                    )
                    if error
                ),
                "等待有效比赛状态",
            )
        elif conflict and c.action in ("WAIT_FAULT", "RECOVER"):
            reason = "读卡与位置冲突"
        elif c.action in ("HOME_1", "HOME_2"):
            reason += "，" + (
                "复活后先解除虚弱"
                if m.must_home
                else "核验本局生命资格"
                if m.unknown
                else "敌控僵持且持续失血，趁来得及返场先回补"
                if m.relief
                else "按撤离预算完成回补"
            )
        elif c.action == "WAIT_SAFE":
            reason = "没有当前可达且能及时生效的候选点"
            if self.in_zone and fresh_card and m.zone_no >= 2:
                if m.correction:
                    reason = "本次中央校正已用，等待重新读卡或备点可用"
                elif fix is None:
                    reason = "未配置独立的中央读卡校正点"
                elif not obs.adjust_ok:
                    reason = "中央读卡校正路径受阻"
        elif c.action == "WAIT_ON_CARD":
            reason = "返程受阻，保住现有读卡"
        elif c.action in ("CHECK_CARD", "CHECK_HOME") and not fresh_card:
            reason = "等待本车读卡报文"
        elif c.action in ("ENTER_A", "ENTER_B") and hp < 400 and self.in_home and m.leaving_home:
            reason = "已读卡并回血，按当前三点推演提前返场有利于赛果"
        elif c.action == "ENTER_B" and obs.prefer_b:
            reason = "己方持续激活，两次裁判坐标提示队友靠近中心，本次优先从 B 进入"
        elif c.action == "CHANGE_IN_ZONE":
            reason = "持续失血，换到已验证的备用位"
            if obs.enemy_lock:
                reason += "，敌控僵持且按当前态势将落后"
            elif obs.damage_tiebreak:
                reason += "，预计控制度持平而总伤落后"
            if field.reasons:
                reason += "，" + "、".join(field.reasons)
        elif c.action in ("HOLD", "HOLD_ALERT", "HOLD_END", "WAIT_RELEASE"):
            reason = {
                "KEEP": "己控持续计分，保持读卡",
                "DENY": "中立争夺，阻止对方单独增加进度",
                "TAKE": "保持激活争取控制",
                "OBSERVE": "双方激活冻结敌控，我方仍失分",
                "NEUTRALIZE": "敌方退出，优先消除对方进度",
                "VERIFY": "等待新鲜归属与读卡证据",
            }.get(c.objective, c.objective)
            if c.action == "HOLD_ALERT" and hp <= reserve + a.warning_margin_hp:
                reason += "，血量进入预警区"
            if field.reasons:
                reason += "，" + "、".join(field.reasons)
        if awaiting and (m.zone_yes >= 2 or m.home_yes >= 2) and c.action in (
            "HOLD", "HOLD_ALERT", "HOLD_END", "HEAL", "WAIT_RELEASE"
        ):
            reason = "保卡：" + reason
        eligible = (
            valid_clock
            and r.stage == 4
            and r.game_type == 4
            and not local_end
            and hp_ok
            and hp > 0
            and not (m.closed or m.red or m.death or m.unknown or m.must_home or m.series_ban)
            and not r.ended
        )
        return Decision(
            c,
            self.destination,
            reserve,
            cycle,
            reason,
            field,
            field.engagement(eligible, r.recent_shot is True),
            plan(
                r, field, c, eligible, horizon <= cycle + extra or m.early, self.covered, self.center_roles
            ),
        )
