"""Read-only RMUL 2027 3v3 regular-link decoder, protocol V1.0.0.

Call feed and snapshot serially with seconds from the same monotonic clock.
Times are receive times. The serial link has no round number or pause flag.
The common 2027 protocol defines more messages than this module uses. In
particular, radar and custom-terminal data are not inputs to this cache.
"""

import math
import struct
from collections import Counter, deque
from dataclasses import dataclass, field, replace


def _checksum(data: bytes, initial: int, polynomial: int) -> int:
    value = initial
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (polynomial if value & 1 else 0)
    return value


def crc8(data: bytes) -> int:
    """Header checksum, matching crc_ref.c and protocol appendix 1."""
    return _checksum(data, 0xFF, 0x8C)


def crc16(data: bytes) -> int:
    """Whole-frame checksum excluding the two little-endian trailer bytes."""
    return _checksum(data, 0xFFFF, 0x8408)


# Payload bytes from table 1-5, local freshness budget (s), lifetime counter.
# The freshness limits are engineering defaults, not protocol guarantees.
_PACKETS = {
    0x0001: (11, 2.5, "game_seq"),
    0x0002: (1, math.inf, "result_seq"),
    0x0003: (24, 1.0, "score_seq"),
    0x0101: (8, 2.5, "event_seq"),
    0x0104: (3, 2.5, "warning_seq"),
    0x0201: (17, 0.5, "status_seq"),
    0x0202: (14, 0.5, "power_seq"),
    0x0203: (12, 2.0, "position_seq"),
    0x0204: (7, 1.0, "buff_seq"),
    0x0206: (7, 1.0, "hurt_seq"),
    0x0207: (7, 0.6, "shot_seq"),
    0x0208: (8, 0.5, "ammo_seq"),
    0x0209: (6, 1.0, "rfid_seq"),
    0x020B: (40, 2.0, "allies_seq"),
}


@dataclass(frozen=True)
class RefereeSnapshot:
    """Fresh observations expire to None, including booleans and zero scores.

    Owner is 0 neutral, 1 ally, 2 enemy. Active is 0 neither, 1 ally, 2
    enemy, 3 both. Red/blue name physical hills regardless of team color.
    Cards are local to this robot. supply_active is a team observation.
    """

    game_type: int | None = None
    stage: int | None = None
    reported_remaining_s: int | None = None
    remaining_s: float | None = None  # local upper bound during stage 4
    robot_id: int | None = None
    hp: int | None = None
    max_hp: int | None = None
    dead: bool | None = None  # observed zero HP, cause unknown
    chassis_powered: bool | None = None
    gimbal_powered: bool | None = None
    shooter_powered: bool | None = None
    cooling_per_s: int | None = None
    heat_limit: int | None = None
    heat_17mm: int | None = None
    recovery_buff: int | None = None
    cooling_buff: int | None = None
    defence_buff: int | None = None
    vulnerability: int | None = None
    attack_buff: int | None = None
    recent_shot: bool | None = None  # positive referee event only, not a hit
    gold: int | None = None
    power_limit_w: int | None = None
    buffer_j: int | None = None
    ammo: int | None = None
    ally_heavy_hp: int | None = None
    ally_infantry_hp: int | None = None
    ally_sentry_hp: int | None = None
    # Optional referee-frame coordinates. Availability on RMUL fields varies.
    # They do not share the local map origin and cannot substitute for RFID.
    self_xy: tuple[float, float] | None = None
    ally_heavy_xy: tuple[float, float] | None = None
    ally_infantry_xy: tuple[float, float] | None = None
    ally_control: int | None = None
    enemy_control: int | None = None
    damage_diff: int | None = None
    center_owner: int | None = None
    red_owner: int | None = None
    blue_owner: int | None = None
    center_active: int | None = None
    red_active: int | None = None
    blue_active: int | None = None
    center_card: bool | None = None
    supply_card: bool | None = None
    supply_active: bool | None = None
    hurt_reason: int | None = None
    warning_level: int | None = None
    warning_robot_id: int | None = None
    warning_count: int | None = None

    # Latched for this round. A local clock estimate of zero never sets ended.
    round_id: int = 0  # local generation, incremented on confirmed preparation
    winner: int | None = None  # 0 draw, 1 red, 2 blue
    forfeited: bool = False
    red_card: bool = False
    ended: bool = False
    yellow_count: int = 0  # individual, excludes simultaneous team yellows
    death_count: int = 0
    revival_count: int = 0
    last_death_at: float | None = None
    last_revival_at: float | None = None
    last_gap_at: float | None = None
    status_gap_count: int = 0  # 0x0201 only, independent of game-clock outages
    last_yellow_at: float | None = None  # own individual yellow
    last_noncombat_at: float | None = None  # yellow, module offline or impact
    last_hit_at: float | None = None  # local report only, not confirmed HP loss

    # Per-message receive counts never wrap or reset on round boundaries.
    game_seq: int = 0
    result_seq: int = 0
    score_seq: int = 0
    event_seq: int = 0
    warning_seq: int = 0
    status_seq: int = 0
    power_seq: int = 0
    position_seq: int = 0
    allies_seq: int = 0
    buff_seq: int = 0
    shot_seq: int = 0
    hurt_seq: int = 0
    ammo_seq: int = 0
    rfid_seq: int = 0
    _stamps: tuple[tuple[int, float], ...] = field(default=(), repr=False)

    def count(self, cmd_id: int) -> int:
        """Count accepted frames of this type, independent of snapshot calls."""
        return getattr(self, _PACKETS[cmd_id][2]) if cmd_id in _PACKETS else 0

    def stamp(self, cmd_id: int) -> float | None:
        """Receive time of this round's last accepted frame, even if expired."""
        return dict(self._stamps).get(cmd_id)


class Referee:
    """One ordered byte stream. The caller owns the serial port and scheduling."""

    def __init__(self) -> None:
        self._tail = b""
        self._now = -math.inf
        self._counts: Counter[int] = Counter()
        # Compare complete frames. The wire sequence is only eight bits, and
        # different commands may legitimately use the same sequence number.
        self._recent: deque[bytes] = deque(maxlen=32)
        self._last_warning: bytes | None = None
        self._reset(0)

    def _reset(self, round_id: int) -> None:
        self._history = RefereeSnapshot(round_id=round_id)
        self._observations: dict[int, tuple[float, dict]] = {}
        self._deadline: float | None = None
        self._prepared = False
        self._positive_scores = False
        self._previous_life: tuple[int, bool] | None = None
        self._previous_warning = self._last_warning
        self._warnings: dict[tuple[int, int], tuple[int, float]] = {}
        self._hits: deque[int] = deque(maxlen=32)

    def _check_time(self, now: float) -> None:
        if not math.isfinite(now) or now < self._now:
            raise ValueError("expected finite, nondecreasing monotonic seconds")
        self._now = now

    def feed(self, data: bytes, now: float) -> int:
        """Consume arbitrary fragments. Return the number of accepted frames."""
        self._check_time(now)
        stream = self._tail + bytes(data)
        pos = 0
        accepted = 0
        pending = None
        while (pos := stream.find(b"\xa5", pos)) != -1:
            if len(stream) - pos < 7:
                if pending is None:
                    pending = pos
                break
            length, _, check, cmd = struct.unpack_from("<HBBH", stream, pos + 1)
            if (
                not 1 <= length <= 118
                or crc8(stream[pos : pos + 4]) != check
                or (cmd in _PACKETS and length != _PACKETS[cmd][0])
            ):
                pos += 1
                continue
            end = pos + 9 + length
            if end > len(stream):
                # A truncated long frame could otherwise hide a complete
                # end-of-game packet. Retain the first incomplete candidate
                # until a later one passes both checksums. 0x0301 can contain
                # arbitrary application bytes, so keep its payload opaque.
                if pending is None:
                    pending = pos
                if cmd == 0x0301:
                    break
                pos += 1
                continue
            if crc16(stream[pos : end - 2]) != struct.unpack_from("<H", stream, end - 2)[0]:
                pos += 1
                continue
            frame = stream[pos:end]
            pending = None
            pos = end
            if cmd not in _PACKETS or frame in self._recent:
                continue
            fields = self._decode(cmd, frame[7:-2], now)
            if fields is None:
                continue
            self._recent.append(frame)
            self._observations[cmd] = (now, fields)
            self._counts[cmd] += 1
            accepted += 1
        self._tail = stream[pending:] if pending is not None else b""
        return accepted

    def snapshot(self, now: float) -> RefereeSnapshot:
        """Return an immutable view. Reading it consumes no events."""
        self._check_time(now)
        fields = {_PACKETS[cmd][2]: value for cmd, value in self._counts.items()}
        stamps = []
        for cmd, (at, values) in self._observations.items():
            stamps.append((cmd, at))
            if now - at <= _PACKETS[cmd][1]:
                fields.update(values)
        if fields.get("game_type") == fields.get("stage") == 4 and self._deadline is not None:
            fields["remaining_s"] = max(0.0, self._deadline - now)
        return replace(self._history, _stamps=tuple(stamps), **fields)

    def _game(self, data: bytes, now: float) -> dict | None:
        mode, seconds = struct.unpack_from("<BH", data)
        game_type, stage = mode & 15, mode >> 4
        if stage > 5 or (game_type == stage == 4 and seconds > 300):
            return None
        previous = self._observations.get(0x0001)
        if previous and now - previous[0] > _PACKETS[0x0001][1]:
            self._history = replace(self._history, last_gap_at=now)
            previous = None

        # Two distinct consecutive pre-match reports tolerate missing the start
        # of preparation. A single stray report cannot release terminal latches.
        if game_type == 4 and stage in (1, 2, 3):
            if (
                not self._prepared
                and previous
                and previous[1]["game_type"] == 4
                and 1 <= previous[1]["stage"] <= stage
            ):
                self._reset(self._history.round_id + 1)
                self._prepared = True
        elif game_type == 4 and stage in (4, 5):
            self._prepared = False
            if stage == 5 or seconds == 0:
                self._history = replace(self._history, ended=True)
            if stage == 4:
                if self._deadline is None:
                    # Pre-match scores/zone states need not reflect the game.
                    # RFID bits are always zero outside the match (table 1-19).
                    for cmd in (
                        0x0003,
                        0x0101,
                        0x0202,
                        0x0203,
                        0x0204,
                        0x0206,
                        0x0207,
                        0x0208,
                        0x0209,
                        0x020B,
                    ):
                        self._observations.pop(cmd, None)
                # Repeated or delayed "1 s left" reports cannot extend play.
                candidate = now + seconds
                self._deadline = candidate if self._deadline is None else min(self._deadline, candidate)
        return dict(
            game_type=game_type, stage=stage, reported_remaining_s=seconds, remaining_s=float(seconds)
        )

    def _playing(self, now: float) -> bool:
        game = self._observations.get(0x0001)
        return bool(
            game
            and now - game[0] <= _PACKETS[0x0001][1]
            and game[1]["game_type"] == 4
            and game[1]["stage"] == 4
            and not self._history.ended
        )

    def _status(self, data: bytes, now: float) -> dict:
        robot, hp, maximum, cooling, limit, power, outputs = struct.unpack("<BxHHHHH4xB", data)
        old = self._observations.get(0x0201)
        if old and (now - old[0] > _PACKETS[0x0201][1] or old[1]["robot_id"] != robot):
            self._history = replace(
                self._history, last_gap_at=now, status_gap_count=self._history.status_gap_count + 1
            )
        if not old or old[1]["robot_id"] != robot:
            self._resolve_cards(robot)
        dead = hp == 0
        if (
            dead
            or not old
            or old[1]["robot_id"] != robot
            or old[1]["dead"]
            or now - old[0] > _PACKETS[0x0201][1]
        ):
            self._observations.pop(0x0207, None)
        # Only the direct status stream drives life edges. A delayed 3 Hz team
        # report or the self-check HP reset must never invent a second life.
        if robot in (7, 107) and self._playing(now) and not self._history.red_card:
            h = self._history
            if self._previous_life == (robot, not dead):
                if dead:
                    self._history = replace(h, death_count=h.death_count + 1, last_death_at=now)
                else:
                    self._history = replace(h, revival_count=h.revival_count + 1, last_revival_at=now)
            self._previous_life = (robot, dead)
        return dict(
            robot_id=robot,
            hp=hp,
            max_hp=maximum,
            dead=dead,
            power_limit_w=power,
            cooling_per_s=cooling,
            heat_limit=limit,
            gimbal_powered=bool(outputs & 1),
            chassis_powered=bool(outputs & 2),
            shooter_powered=bool(outputs & 4),
        )

    def _resolve_cards(self, robot: int) -> None:
        # A warning may precede this round's first 0x0201. Wait for the
        # precise local ID before latching an individual card.
        if robot not in (7, 107):
            return
        # Individual yellows also cost the other living team members HP.
        # Reject a wrong-color report, including one buffered before our ID.
        for teammate in (robot - 6, robot - 4, robot):  # 1, 3, 7 or 101, 103, 107
            card = self._warnings.get((2, teammate))
            last = self._history.last_noncombat_at
            if card and (last is None or card[1] > last):
                self._history = replace(self._history, last_noncombat_at=card[1])
        yellow = self._warnings.get((2, robot))
        if yellow and yellow[0] > self._history.yellow_count:
            self._history = replace(self._history, yellow_count=yellow[0], last_yellow_at=yellow[1])
        if (3, robot) in self._warnings or self._history.yellow_count >= 3:
            self._history = replace(self._history, red_card=True)

    def _warning(self, data: bytes, now: float) -> dict | None:
        level, robot, count = data
        if level > 4 or data == self._previous_warning:
            return None
        # Until an all-clear or a changed tuple arrives, the previous round's
        # last warning has no distinguishing ID in this protocol.
        self._previous_warning = None
        self._last_warning = data if level else None
        key = (level, robot)
        # 0x0104 rebroadcasts the latest warning at 1 Hz, including after a
        # teammate's penalty. Never turn those refreshes into additional cards.
        if key not in self._warnings or count > self._warnings[key][0]:
            self._warnings[key] = (count, now)
            status = self._observations.get(0x0201)
            if level == 1:
                self._history = replace(self._history, last_noncombat_at=now)
            if status:
                self._resolve_cards(status[1]["robot_id"])
            if level == 4:
                self._history = replace(self._history, forfeited=True, ended=True)
        return dict(warning_level=level, warning_robot_id=robot, warning_count=count)

    def _decode(self, cmd: int, data: bytes, now: float) -> dict | None:
        if cmd == 0x0001:
            return self._game(data, now)
        if cmd == 0x0002:
            if data[0] > 2:
                return None
            self._history = replace(self._history, winner=data[0], ended=True)
            return {}
        if cmd == 0x0003:
            heavy, infantry, diff, sentry, ally, enemy = struct.unpack("<H2xH2xhH8xHH", data)
            # A zero-filled startup placeholder must not end a new game.
            if max(ally, enemy) > 600 or (ally == enemy == 0 and not self._positive_scores):
                return None
            if self._playing(now):
                if ally == 0 or enemy == 0:
                    self._history = replace(self._history, ended=True)
                else:
                    self._positive_scores = True
            return dict(
                ally_heavy_hp=heavy,
                ally_infantry_hp=infantry,
                ally_sentry_hp=sentry,
                damage_diff=diff,
                ally_control=ally,
                enemy_control=enemy,
            )
        if cmd == 0x0101:
            common, events = struct.unpack("<II", data)
            fields = {"supply_active": bool(common & 1)}
            for zone, shift in (("red", 16), ("blue", 20), ("center", 24)):
                fields[zone + "_active"] = (events >> shift) & 3
                owner = (events >> (shift + 2)) & 3
                fields[zone + "_owner"] = owner if owner < 3 else None
            return fields
        if cmd == 0x0104:
            return self._warning(data, now)
        if cmd == 0x0201:
            return self._status(data, now)
        if cmd == 0x0202:
            energy, heat = struct.unpack_from("<HH", data, 8)
            return dict(buffer_j=energy, heat_17mm=heat)
        if cmd in (0x0203, 0x020B):

            def xy(offset):
                x, y = struct.unpack_from("<ff", data, offset)
                # Outside the 12 m x 8 m field or a common zero placeholder.
                if 0 <= x <= 12 and 0 <= y <= 8 and (x or y):
                    return x, y
                return None

            if cmd == 0x0203:
                return dict(self_xy=xy(0))
            return dict(ally_heavy_xy=xy(0), ally_infantry_xy=xy(16))
        if cmd == 0x0204:
            recovery, cooling, defence, vulnerability, attack = struct.unpack("<BHBBH", data)
            return dict(
                recovery_buff=recovery,
                cooling_buff=cooling,
                defence_buff=defence,
                vulnerability=vulnerability,
                attack_buff=attack,
            )
        if cmd == 0x0206:
            flags, hit = struct.unpack_from("<BH", data)
            reason = flags >> 4
            if reason == 0:
                if hit in self._hits:
                    return None
                self._hits.append(hit)
                self._history = replace(self._history, last_hit_at=now)
            elif reason in (1, 2, 5):
                self._history = replace(self._history, last_noncombat_at=now)
            else:
                return None
            return dict(hurt_reason=reason)
        if cmd == 0x0207:
            status = self._observations.get(0x0201)
            if (
                data[:2] != b"\x01\x01"
                or not self._playing(now)
                or not status
                or now - status[0] > _PACKETS[0x0201][1]
                or status[1]["dead"]
                or status[1]["robot_id"] not in (7, 107)
            ):
                return None
            return dict(recent_shot=True)
        if cmd == 0x0208:
            ammo, gold = struct.unpack_from("<H2xH", data)
            return dict(ammo=ammo, gold=gold)
        if cmd == 0x0209:
            cards = struct.unpack_from("<I", data)[0]
            return dict(supply_card=bool(cards & 1), center_card=bool(cards & (1 << 13)))
        raise AssertionError("unhandled command")
