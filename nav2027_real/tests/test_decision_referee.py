"""Offline contract tests using synthetic 2027 regular-link frames."""

from dataclasses import FrozenInstanceError
import math
from pathlib import Path
import random
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sentry_decision.referee import Referee, RefereeSnapshot, crc8, crc16


def packet(cmd, payload, seq):
    header = struct.pack('<BHB', 0xa5, len(payload), seq & 255)
    raw = header + bytes([crc8(header)]) + struct.pack('<H', cmd) + payload
    return raw + struct.pack('<H', crc16(raw))


def game(stage, seconds, seq, kind=4):
    return packet(1, struct.pack('<BHQ', stage << 4 | kind, seconds, 0), seq)


def status(hp, seq, robot=7, outputs=2):
    return packet(0x201, struct.pack('<BBHHHHHfB', robot, 1, hp, 400,
                                     30, 260, 100, 25.0, outputs), seq)


def score(ally, enemy, seq, hp=400):
    return packet(3, struct.pack('<HHHHh7H', 0, 0, 300, 0, -20, hp,
                                 0, 0, 0, 0, ally, enemy), seq)


def warning(level, robot, count, seq):
    return packet(0x104, bytes([level, robot, count]), seq)


def hurt(reason, hit, seq):
    return packet(0x206, struct.pack('<BHhh', reason << 4 | 3, hit, 10, -20), seq)


class StreamTest(unittest.TestCase):
    # Independent expected frames computed with the C-board crc_ref.c tables.
    clock = bytes.fromhex('a5 0b 00 05 3d 01 00 44 96 00 00 00 00 00 00 00 00 00 c3 70')
    robot = bytes.fromhex('a5 11 00 06 ff 01 02 6b 01 b6 00 90 01 1e 00 04 01'
                          ' 64 00 00 00 c8 41 02 c8 50')
    team = bytes.fromhex('a5 18 00 07 2f 03 00 c2 01 84 03 36 01 00 00 fa fe b4 00'
                         ' 17 00 18 00 19 00 1a 00 a6 01 90 01 08 02')

    def test_board_checksum_vectors_and_every_split(self):
        self.assertEqual(game(4, 150, 5), self.clock)
        self.assertEqual(status(182, 6, robot=107), self.robot)
        stream = self.clock + self.robot + self.team
        for split in range(len(stream) + 1):
            r = Referee()
            n = r.feed(stream[:split], 5.0) + r.feed(stream[split:], 5.0)
            self.assertEqual(n, 3)
            s = r.snapshot(5.0)
            self.assertEqual((s.game_type, s.stage, s.remaining_s), (4, 4, 150.0))
            self.assertEqual((s.robot_id, s.hp, s.max_hp, s.power_limit_w), (107, 182, 400, 100))
            self.assertTrue(s.chassis_powered)
            self.assertEqual((s.ally_heavy_hp, s.ally_infantry_hp, s.ally_sentry_hp),
                             (450, 310, 180))
            self.assertEqual((s.damage_diff, s.ally_control, s.enemy_control), (-262, 422, 400))

    def test_noise_wrong_length_old_protocol_and_corruption(self):
        bad_header = bytearray(self.clock)
        bad_header[4] ^= 1
        bad_header[-2:] = struct.pack('<H', crc16(bad_header[:-2]))
        wrong = [(3, 16), (0x101, 4), (0x201, 13), (0x206, 1), (0x209, 5)]
        obsolete = b''.join(packet(cmd, bytes(n), 2) for cmd, n in wrong)
        garbage = b'\xa5\xff\xff\x07' + bytes([crc8(b'\xa5\xff\xff\x07')])
        r = Referee()
        stream = (b'\0\xa5\xa5' + garbage + bad_header + obsolete + self.robot[:-1] +
                  self.clock + self.team[:-2] + b'xx' + self.robot)
        self.assertEqual(sum(r.feed(bytes([b]), 1) for b in stream), 2)
        self.assertEqual(r.snapshot(1).hp, 182)
        self.assertEqual(r.snapshot(1).score_seq, 0)
        self.assertIsNone(r.snapshot(1).winner)

    def test_random_chunks_and_sequence_wrap(self):
        rng = random.Random(27)
        stream = b''.join(rng.randbytes(i % 8) + status(400 - i % 2, i) for i in range(600))
        r = Referee()
        n = pos = 0
        while pos < len(stream):
            end = pos + rng.randint(1, 38)
            n += r.feed(stream[pos:end], 0.0)
            pos = end
        self.assertEqual(n, 600)
        self.assertEqual(r.snapshot(0.0).status_seq, 600)

    def test_duplicate_and_invalid_frames_do_not_refresh(self):
        r = Referee()
        r.feed(self.clock + self.robot, 1.0)
        for i in range(10):
            self.assertEqual(r.feed(self.robot + self.clock + self.robot[:-1] + b'x',
                                    1.1 + i), 0)
        s = r.snapshot(11)
        self.assertEqual((s.game_seq, s.status_seq, s.stamp(0x201)), (1, 1, 1.0))
        self.assertIsNone(s.stage)
        self.assertIsNone(s.hp)
        self.assertIsNone(s.dead)
        self.assertIsNone(s.chassis_powered)

    def test_unknown_valid_outer_frame_ignored_as_a_unit(self):
        r = Referee()
        other = packet(0x301, b'\0' * 6 + self.robot, 7)
        self.assertEqual(r.feed(other[:-2], 0), 0)
        self.assertEqual(r.feed(other[-2:] + self.clock, 0), 1)
        self.assertIsNone(r.snapshot(0).robot_id)
        self.assertEqual(r.snapshot(0).count(0x301), 0)

    def test_truncated_score_does_not_hide_last_short_result(self):
        r = Referee()
        self.assertEqual(r.feed(self.team[:8] + packet(2, b'\1', 1), 10), 1)
        s = r.snapshot(10)
        self.assertEqual(s.winner, 1)
        self.assertTrue(s.ended)
        self.assertIsNone(s.ally_control)

    def test_monotonic_clock_contract(self):
        r = Referee()
        r.snapshot(2)
        for now in (math.nan, math.inf, -1, 1.99):
            with self.assertRaises(ValueError):
                r.feed(self.clock, now)
        self.assertEqual(r.snapshot(2), RefereeSnapshot())


class ObservationsTest(unittest.TestCase):
    def test_rmul_second_word_zones_and_own_vs_team_cards(self):
        r = Referee()
        bits = (1 << 16 | 2 << 18 | 2 << 20 | 1 << 22 | 3 << 24 | 1 << 26)
        events = packet(0x101, struct.pack('<II', 0xffffffff, bits), 9)
        rfid = packet(0x209, struct.pack('<IH', 1 << 13, 0xffff), 9)
        self.assertEqual(r.feed(events + rfid, 0), 2)
        s = r.snapshot(0)
        self.assertTrue(s.supply_active)
        self.assertFalse(s.supply_card)
        self.assertTrue(s.center_card)
        self.assertEqual((s.red_active, s.red_owner, s.blue_active, s.blue_owner), (1, 2, 2, 1))
        self.assertEqual((s.center_active, s.center_owner), (3, 1))
        r.feed(packet(0x101, struct.pack('<II', 0, 3 << 26), 10) +
               packet(0x209, struct.pack('<IH', 1, 0), 10), 0.3)
        s = r.snapshot(0.3)
        self.assertIsNone(s.center_owner)
        self.assertEqual(s.center_active, 0)
        self.assertFalse(s.center_card)
        self.assertTrue(s.supply_card)
        self.assertFalse(s.supply_active)
        self.assertEqual((s.event_seq, s.rfid_seq), (2, 2))

    def test_zero_values_expire_by_command_and_snapshots_are_immutable(self):
        r = Referee()
        r.feed(game(4, 70, 0) + status(200, 1, outputs=5) + score(599, 600, 2) +
               packet(0x202, struct.pack('<8sHHH', b'abcdefgh', 0, 10, 60), 3) +
               packet(0x208, struct.pack('<4H', 0, 2, 3, 4), 4) +
               packet(0x209, bytes(6), 5), 0)
        s = r.snapshot(0)
        self.assertEqual(s, r.snapshot(0))
        self.assertFalse(s.chassis_powered)
        self.assertEqual((s.ammo, s.buffer_j, s.ally_heavy_hp), (0, 0, 0))
        self.assertEqual(s.stamp(0x208), 0)
        self.assertIsNone(s.stamp(0x104))
        with self.assertRaises(FrozenInstanceError):
            s.hp = 300
        t = r.snapshot(0.6)
        self.assertEqual((t.ammo, t.buffer_j, t.hp), (None, None, None))
        self.assertFalse(t.supply_card)
        self.assertEqual(t.ally_control, 599)
        t = r.snapshot(1.1)
        self.assertIsNone(t.ally_control)
        self.assertIsNone(t.supply_card)
        self.assertAlmostEqual(t.remaining_s, 68.9)
        self.assertIsNone(r.snapshot(2.6).remaining_s)
        self.assertEqual(s.hp, 200)
        self.assertEqual(t.count(0x208), 1)

    def test_damage_is_a_local_hint_with_an_independent_event_id(self):
        r = Referee()
        r.feed(hurt(0, 65535, 1), 0)
        self.assertEqual(r.feed(hurt(0, 65535, 2), 0.2), 0)
        self.assertEqual(r.snapshot(0.2).last_hit_at, 0)
        r.feed(hurt(0, 0, 3), 0.3)
        for reason in (1, 2, 5):
            r.feed(hurt(reason, 0, 4), reason)
            s = r.snapshot(reason)
            self.assertEqual((s.hurt_reason, s.last_noncombat_at, s.last_hit_at),
                             (reason, reason, 0.3))
        self.assertEqual(s.hurt_seq, 5)
        self.assertIsNone(r.snapshot(6.1).hurt_reason)
        self.assertIsNone(s.hp)

    def test_warning_refresh_and_other_robot(self):
        r = Referee()
        r.feed(status(400, 1, 107) + warning(2, 103, 1, 2), 0)
        s = r.snapshot(0)
        self.assertEqual((s.yellow_count, s.last_yellow_at, s.last_noncombat_at), (0, None, 0))
        r.feed(warning(2, 107, 1, 3), 1)
        r.feed(warning(2, 107, 1, 4), 2)
        s = r.snapshot(2)
        self.assertEqual((s.yellow_count, s.last_yellow_at, s.last_noncombat_at), (1, 1, 1))
        r.feed(warning(1, 0, 1, 5) + warning(3, 103, 1, 6), 3)
        s = r.snapshot(3)
        self.assertFalse(s.red_card)
        self.assertEqual((s.yellow_count, s.last_noncombat_at), (1, 3))
        r.feed(warning(2, 107, 3, 7), 4)
        self.assertTrue(r.snapshot(4).red_card)
        self.assertIsNone(r.snapshot(8).warning_level)
        self.assertTrue(r.snapshot(8).red_card)

    def test_card_arriving_before_or_after_id_is_assigned_to_exact_robot(self):
        for first in (True, False):
            for robot in (7, 107):
                r = Referee()
                own = status(400, 1, robot)
                cards = warning(2, 107, 1, 2) + warning(3, 107, 1, 3)
                r.feed(cards + own if first else own + cards, 0.1)
                s = r.snapshot(0.1)
                self.assertEqual(s.red_card, robot == 107)
                self.assertEqual(s.yellow_count, int(robot == 107))
                self.assertEqual(s.last_noncombat_at, 0.1 if robot == 107 else None)


class RoundTest(unittest.TestCase):
    def test_first_live_frame_discards_pre_game_values_and_unconfirmed_double_zero(self):
        r = Referee()
        r.feed(game(3, 1, 1) + score(600, 600, 2) + packet(0x101, bytes(8), 3) +
               packet(0x209, bytes(6), 4), 0)
        r.feed(game(4, 299, 5), 0.1)
        s = r.snapshot(0.1)
        self.assertEqual((s.ally_control, s.center_owner, s.center_card), (None, None, None))
        self.assertIsNone(s.stamp(3))
        self.assertEqual(s.score_seq, 1)
        self.assertEqual(r.feed(score(0, 0, 6) + score(500, 65535, 7), 0.2), 0)
        self.assertFalse(r.snapshot(0.2).ended)
        self.assertIsNone(r.snapshot(0.2).ally_control)
        r.feed(score(3, 2, 8) + score(0, 0, 9), 0.3)
        s = r.snapshot(0.3)
        self.assertTrue(s.ended)
        self.assertIsNone(s.winner)

    def test_warning_rebroadcast_does_not_poison_new_round(self):
        for level, robot in ((2, 7), (3, 7), (4, 0)):
            r = Referee()
            r.feed(game(4, 5, 1) + status(400, 2) + warning(level, robot, 1, 3), 0)
            r.feed(game(1, 180, 4) + game(1, 179, 5) + status(400, 6) +
                   warning(level, robot, 1, 7), 1)
            r.feed(game(4, 299, 8) + warning(level, robot, 1, 9), 2)
            s = r.snapshot(2)
            self.assertFalse(s.red_card or s.ended or s.yellow_count or s.forfeited)
            self.assertIsNone(s.warning_level)
            r.feed(warning(0, 0, 0, 10) + warning(level, robot, 1, 11), 3)
            self.assertTrue(r.snapshot(3).red_card or r.snapshot(3).forfeited
                            or r.snapshot(3).yellow_count)

    def test_projected_clock_does_not_latch_official_end(self):
        r = Referee()
        r.feed(game(4, 1, 1), 100)
        r.feed(game(4, 1, 2), 100.8)
        s = r.snapshot(101.1)
        self.assertEqual((s.remaining_s, s.reported_remaining_s), (0, 1))
        self.assertFalse(s.ended)
        r.feed(game(4, 300, 3), 101.5)
        self.assertEqual(r.snapshot(101.5).remaining_s, 0)
        r.feed(game(4, 0, 4), 102)
        self.assertTrue(r.snapshot(102).ended)
        self.assertIsNone(r.snapshot(102).winner)

    def test_terminal_signals_are_latched_even_if_the_result_is_lost(self):
        for frame in (game(5, 5, 1), score(0, 10, 2), score(10, 0, 2), warning(4, 0, 1, 3)):
            r = Referee()
            r.feed(game(4, 30, 0) + frame, 1)
            r.feed(game(4, 29, 5), 2)
            self.assertTrue(r.snapshot(8).ended)
        self.assertTrue(r.snapshot(8).forfeited)
        r = Referee()
        r.feed(packet(2, b'\0', 1), 7)
        self.assertEqual(r.snapshot(30).winner, 0)
        self.assertTrue(r.snapshot(30).ended)

    def test_confirmed_preparation_clears_old_round_only_once(self):
        r = Referee()
        r.feed(game(4, 80, 1) + status(150, 2) + warning(3, 7, 1, 3) +
               packet(0x209, bytes(6), 4) + packet(2, b'\2', 5), 0)
        first = game(1, 180, 6)
        r.feed(first + first, 0.1)
        s = r.snapshot(0.1)
        self.assertEqual((s.round_id, s.winner, s.red_card), (0, 2, True))
        r.feed(game(1, 180, 7), 0.2)
        s = r.snapshot(0.2)
        self.assertEqual((s.round_id, s.winner, s.red_card, s.ended), (1, None, False, False))
        self.assertIsNone(s.hp)
        self.assertIsNone(s.stamp(0x201))
        self.assertIsNone(s.supply_card)
        self.assertEqual((s.game_seq, s.status_seq, s.rfid_seq), (3, 1, 1))
        r.feed(game(1, 179, 8) + game(2, 10, 9) + game(3, 3, 10) + game(4, 298, 11), 1)
        s = r.snapshot(1)
        self.assertEqual((s.round_id, s.game_seq, s.remaining_s), (1, 7, 298))

    def test_old_or_non_rmul_reports_cannot_release_end(self):
        r = Referee()
        r.feed(game(5, 1, 0) + game(1, 180, 1), 0)
        r.feed(game(1, 170, 2) + game(1, 169, 3, kind=5) + game(1, 168, 4), 10)
        self.assertTrue(r.snapshot(10).ended)
        self.assertEqual(r.snapshot(10).round_id, 0)
        r.feed(game(2, 14, 5), 11)
        self.assertEqual(r.snapshot(11).round_id, 1)

    def test_observed_life_edges_do_not_count_self_check_or_delayed_team_hp(self):
        r = Referee()
        r.feed(game(2, 8, 1) + status(0, 2) + status(400, 3) + game(4, 200, 4) +
               status(80, 5), 0)
        self.assertEqual(r.snapshot(0).revival_count, 0)
        r.feed(status(0, 6) + status(0, 7) + score(590, 600, 8, hp=80), 0.1)
        s = r.snapshot(0.1)
        self.assertEqual((s.death_count, s.last_death_at, s.dead), (1, 0.1, True))
        r.feed(game(4, 195, 9) + status(80, 10) + score(590, 600, 11, hp=0), 5.1)
        s = r.snapshot(5.1)
        self.assertEqual((s.death_count, s.revival_count, s.dead), (1, 1, False))
        self.assertEqual((s.last_revival_at, s.last_gap_at), (5.1, 5.1))
        r.feed(status(0, 12, 107), 5.2)
        self.assertEqual(r.snapshot(5.2).death_count, 1)
        self.assertEqual(r.snapshot(5.2).last_gap_at, 5.2)


if __name__ == '__main__':
    unittest.main()
