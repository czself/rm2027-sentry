"""Reproduce the six 1.2 failures across the referee, engine and Nav2 boundary."""

import struct
import unittest
from dataclasses import replace

from test_decision_referee import game, packet, score, status

from sentry_decision.arena import Arena
from sentry_decision.navigation import NavResult
from sentry_decision.referee import Referee, RefereeSnapshot
from sentry_decision.runtime import Engine, World, obstacles

ARENA = Arena.load()
HOME = World(ARENA.home, True, True)
ZONE = World(ARENA.A, True, True)
BASE = RefereeSnapshot(
    game_type=4,
    stage=4,
    round_id=1,
    robot_id=7,
    hp=400,
    max_hp=400,
    chassis_powered=True,
    gimbal_powered=True,
    shooter_powered=True,
    ammo=600,
    center_owner=0,
    center_active=0,
    red_owner=0,
    red_active=0,
    blue_owner=0,
    blue_active=0,
    ally_control=300,
    enemy_control=300,
    ally_heavy_hp=300,
    ally_infantry_hp=200,
    center_card=False,
    supply_card=True,
    remaining_s=150,
    reported_remaining_s=150,
)
HOLD = replace(BASE, center_card=True, supply_card=False, center_owner=1, center_active=3)


def reading(k, home):
    return (
        status(400, k, outputs=7)
        + score(460, 440, k)
        + packet(0x101, struct.pack("<II", 0, 0 if home else 7 << 24), k)
        + packet(0x209, struct.pack("<IH", 1 if home else 1 << 13, 0), k)
    )


def step(engine, k, r=HOLD, world=ZONE):
    return engine.step(k / 10, replace(r, event_seq=1 + k // 10, rfid_seq=1 + k // 3), world)


def started(arena=ARENA):
    engine = Engine(arena)
    for k in range(6):
        step(engine, k, BASE, HOME)
    return engine


class RuntimeTest(unittest.TestCase):
    def test_new_round_between_ticks(self):
        ref, engine = Referee(), Engine(ARENA)
        ref.feed(game(5, 0, 1), 0)
        self.assertEqual(engine.step(0, ref.snapshot(0), HOME).choice.action, "FINISHED")
        ref.feed(game(3, 2, 2) + game(3, 1, 3) + game(4, 300, 4) + reading(4, True), 3)
        self.assertEqual(engine.step(3, ref.snapshot(3), HOME).choice.action, "CHECK_HOME")
        self.assertEqual(engine.round_id, 1)
        self.assertTrue(engine.match.unknown)
        ref.feed(reading(5, True), 3.4)
        self.assertEqual(engine.step(3.4, ref.snapshot(3.4), HOME).choice.action, "ENTER_A")

    def test_scheduler_pause_is_not_a_lost_life(self):
        for skip_frames in (False, True):
            ref, engine = Referee(), Engine(ARENA)
            for k in range(20):
                paused = 12 < k < 18
                if paused and skip_frames:
                    continue
                clock = game(4, 300 - k // 10, k) if k % 10 == 0 else b""
                ref.feed(clock + reading(k, k < 6), k / 10)
                if not paused:
                    decision = engine.step(k / 10, ref.snapshot(k / 10), HOME if k < 6 else ZONE)
            self.assertEqual(decision.choice.action, "HOME_1" if skip_frames else "HOLD")
            self.assertEqual(ref.snapshot(1.9).status_gap_count, int(skip_frames))

    def test_center_card_one_correction(self):
        engine = started()
        missing = replace(HOLD, center_card=False)
        near = replace(ZONE, position=(1.97, -4.85))
        arrived = replace(ZONE, feedback=NavResult(engine.match.tag(), "SUCCEEDED"))
        decisions = [step(engine, 6, missing, arrived)]
        decisions.extend(step(engine, k, missing, ZONE if k < 15 else near) for k in range(7, 46))
        self.assertEqual(decisions[11].choice.action, "ADJUST_ONCE")
        self.assertEqual([d.point for d in decisions if d.choice.issued], [ARENA.center_fix])
        self.assertNotEqual(ARENA.center_fix, ARENA.A)
        self.assertEqual(decisions[-1].choice.action, "WAIT_SAFE")
        for k in range(46, 52):
            d = step(engine, k)
        self.assertEqual(d.choice.action, "HOLD")

    def test_replan_vs_stall(self):
        for moving in (True, False):
            engine = started()
            for i in range(23):
                p = (-0.65 - 0.04 * i, -1.25 - 0.07 * i) if moving else (-0.65, -1.25)
                remaining = 12.5 - 0.08 * (i - 1) if i and moving else 10.0
                d = step(
                    engine,
                    i + 6,
                    replace(BASE, supply_card=False),
                    World(p, True, True, remaining_m=remaining),
                )
            self.assertEqual(d.choice.target, "ENTER_A" if moving else "ENTER_B")

    def test_cancel_current_then_ignore_late_result(self):
        engine = started()
        old = engine.match.tag()
        road = World((-0.65, -1.25), True, True)
        r = replace(BASE, supply_card=False)
        cancel = replace(road, feedback=NavResult(old, "CANCELED"))
        self.assertIsNone(step(engine, 6, r, cancel).point)
        d = step(engine, 7, r, road)
        self.assertTrue(d.choice.issued)
        self.assertNotEqual(d.choice.tag, old)
        self.assertEqual(d.point, ARENA.A)
        self.assertEqual(step(engine, 8, r, cancel).choice.tag, d.choice.tag)
        self.assertFalse(engine.match.failed_targets)

    def test_no_missing_hill_when_all_held(self):
        engine = started()
        held = replace(
            HOLD,
            center_active=1,
            red_owner=1,
            red_active=1,
            blue_owner=1,
            blue_active=1,
            remaining_s=20,
            reported_remaining_s=20,
            ally_control=100,
        )
        for k in range(6, 22):
            d = step(engine, k, held)
        self.assertEqual(d.tactics.objective, "ALL_HELD_DEFICIT")
        one = replace(held, blue_owner=0, blue_active=0)
        for k in range(22, 42):
            d = step(engine, k, one)
        self.assertEqual(d.tactics.objective, "NEED_HILL")

    def test_local_detour_then_shared_return(self):
        engine = started()
        for k in range(6, 20):
            step(engine, k)
        low = replace(HOLD, hp=130)
        echoes = [(1.58, -5.45), (1.58, -5.46), (1.58, -5.47)]
        blocked = obstacles(ARENA, ARENA.A, echoes)
        both = blocked.union({"HOME_2"})
        d = step(engine, 20, low, replace(ZONE, blocked=both))
        self.assertEqual(d.choice.action, "WAIT_ON_CARD")
        for k in range(21, 33):
            d = step(engine, k, low, replace(ZONE, blocked=blocked))
        self.assertEqual((d.choice.action, d.point), ("HOME_2", ARENA.home_via))
        join = replace(ZONE, position=ARENA.home_via, blocked=obstacles(ARENA, ARENA.home_via, echoes))
        off = replace(low, center_card=False)
        self.assertIsNone(step(engine, 33, off, join).point)
        self.assertEqual(step(engine, 34, off, join).point, ARENA.home)
        self.assertFalse(engine.match.failed_targets)

    def test_detour_arrival_during_missing_scan_tf(self):
        engine = started()
        for k in range(6, 20):
            step(engine, k)
        low = replace(HOLD, hp=130)
        self.assertEqual(step(engine, 20, low).point, ARENA.home)
        failed = NavResult(engine.match.tag(), "FAILED")
        step(engine, 21, low, replace(ZONE, feedback=failed))
        self.assertEqual(step(engine, 22, low).point, ARENA.home_via)
        off = replace(low, center_card=False)
        join = replace(ZONE, position=ARENA.home_via)
        self.assertIsNone(step(engine, 23, off, replace(join, route_observed=False)).point)
        self.assertEqual(step(engine, 24, off, join).point, ARENA.home)

    def test_deadlock_and_damage_tiebreak(self):
        for owner, diff, verified, expected in (
            (2, -50, False, "HOME_1"),
            (2, -50, True, "CHANGE_IN_ZONE"),
            (0, -50, False, "HOLD_ALERT"),
            (0, -50, True, "CHANGE_IN_ZONE"),
            (0, 50, True, "HOLD_ALERT"),
        ):
            engine = started(replace(ARENA, switch_verified=verified))
            for k in range(6, 56):
                hp = 220 if k < 50 else 210 if k < 55 else 200
                r = replace(HOLD, hp=hp, center_owner=owner, damage_diff=diff, last_noncombat_at=0.6)
                d = step(engine, k, r)
            self.assertEqual(d.choice.action, expected, (owner, diff, verified))
            self.assertEqual(step(engine, 56, r).choice.action, expected)
            if owner == 2 and not verified:
                for k in range(57, 72):
                    d = step(engine, k, replace(r, center_active=3 if k < 60 else 1))
                self.assertFalse(engine.match.returning)
                self.assertEqual(d.choice.objective, "NEUTRALIZE")

    def test_last_scoring_second_at_supply(self):
        for diff, expected in ((-50, "ENTER_A"), (0, "HEAL"), (50, "HEAL")):
            engine = Engine(ARENA)
            for i in (0, 1):
                r = replace(
                    BASE,
                    damage_diff=diff,
                    remaining_s=33,
                    reported_remaining_s=33,
                    hp=260 + 40 * i,
                    rfid_seq=i + 1,
                    event_seq=i + 1,
                )
                d = engine.step(0.4 * i, r, HOME)
            self.assertEqual(d.choice.action, expected)
