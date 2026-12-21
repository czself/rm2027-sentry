"""Calibrated ROS map points and route lengths used only for choosing tasks.
Nav2 retains global planning, costmaps and the original collision monitor.
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path

XY = tuple[float, float]
Route = tuple[XY, ...]
DEFAULT_MAP = Path(__file__).with_name("practice_red.json")


def between(v, lo, hi):
    return type(v) in (int, float) and math.isfinite(v) and lo <= v <= hi


def point(v):
    if len(v) != 2 or not all(between(c, -1e3, 1e3) for c in v):
        raise ValueError(f"invalid map coordinate {v!r}")
    return tuple(v)


def nearest(p: XY, path: Route):
    """Cross-track distance and remaining route from the nearest projection."""
    if len(path) == 1:
        return math.dist(p, path[0]), (p, path[0])
    best = math.inf
    suffix = ()
    for j, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy or 1)
        t = min(1, max(0, t))
        q = a[0] + t * dx, a[1] + t * dy
        d = math.dist(q, p)
        if d < best:
            best = d
            suffix = (p, q, *path[j + 1 :])
    return best, suffix


def distance(path: Route):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


@dataclass(frozen=True)
class Arena:
    name: str
    side: str
    switch_verified: bool
    escape_verified: bool
    center: XY
    center_yaw_deg: float
    A: XY
    B: XY
    home: XY
    home_fix: XY
    outbound: Route
    second_return: Route
    clearance_m: float
    estimated_speed_mps: float
    settle_s: float
    roundtrip_margin_s: float
    recovery_floor_hp: int
    exit_damage_p90: tuple[int, int]
    switch_damage_hp: int
    warning_margin_hp: int
    pressure_hp: int
    response_s: float
    measured_out_s: float | None = None
    measured_back_s: float | None = None
    center_fix: XY | None = None
    home_via: XY | None = None

    @classmethod
    def load(cls, filename=DEFAULT_MAP):
        d = json.loads(Path(filename).read_text(encoding="utf8"))
        for key in ("A", "B", "home", "home_fix", "center"):
            d[key] = point(d[key])
        for key in ("center_fix", "home_via"):
            if d.get(key) is not None:
                d[key] = point(d[key])
        for key in ("outbound", "second_return"):
            d[key] = tuple(map(point, d[key]))
        d["exit_damage_p90"] = tuple(d["exit_damage_p90"])
        arena = cls(**d)
        arena.validate()
        return arena

    def validate(self):
        if self.side not in ("red", "blue") or not all(
            type(x) is bool for x in (self.switch_verified, self.escape_verified)
        ):
            raise ValueError("invalid team or position flag")
        bounds = {
            "center_yaw_deg": (-360, 360),
            "clearance_m": (0.44, 1),
            "estimated_speed_mps": (0.05, 3),
            "settle_s": (0.1, 10),
            "roundtrip_margin_s": (0, 20),
            "response_s": (0, 4),
            "pressure_hp": (1, 400),
            "switch_damage_hp": (0, 400),
            "warning_margin_hp": (0, 400),
            "recovery_floor_hp": (1, 400),
        }
        for value in (self.measured_out_s, self.measured_back_s):
            if value is not None and not between(value, 1, 300):
                raise ValueError("invalid measured transit time")
        for k, interval in bounds.items():
            if not between(getattr(self, k), *interval):
                raise ValueError(f"invalid {k}")
        if len(self.exit_damage_p90) != 2 or not all(between(x, 0, 400) for x in self.exit_damage_p90):
            raise ValueError("both route budgets required")
        if (
            not self.outbound
            or not all(self.central(p, 0.40) for p in (self.A, self.B))
            or math.dist(self.A, self.B) < 0.35
            or not 0.12 < math.dist(self.home, self.home_fix) < 0.68
            or math.dist(self.home, self.center) < 3
            or self.central(self.outbound[-1], 0.10)
        ):
            raise ValueError("invalid central, supply or exit geometry")
        if self.center_fix is not None and (
            not self.central(self.center_fix, 0.40) or math.dist(self.center_fix, self.center) <= 0.18
        ):
            raise ValueError("invalid central card correction")
        if self.home_via is not None and (
            self.second_return
            or self.central(self.home_via)
            or math.dist(self.home_via, self.outbound[-1]) > 3
            or nearest(self.home_via, (self.A, *reversed(self.outbound)))[0] < self.clearance_m
        ):
            raise ValueError("invalid local return detour")
        if self.second_return and self.outbound == self.second_return:
            raise ValueError("the same road cannot be its own fallback")
        for seq in (self.outbound, self.second_return):
            if not seq:
                continue
            if not 2 <= len(seq) <= 128 or distance((self.home, *seq, self.A)) > 35:
                raise ValueError("invalid ground corridor")

    @property
    def robot(self):
        return 7 if self.side == "red" else 107

    def central(self, p, margin=0.25):
        angle = math.radians(self.center_yaw_deg)
        dx, dy = p[0] - self.center[0], p[1] - self.center[1]
        u, v = math.cos(angle), math.sin(angle)
        return max(abs(dx * u + dy * v), abs(dy * u - dx * v)) <= 1.5 - margin

    def card_correction(self, p):
        return self.center if math.dist(p, self.center) > 0.18 else self.center_fix

    def path(self, p, goal, return_index=0):
        if goal == self.home and self.home_via is not None:
            # The bypass is a different first leg only. Both routes still
            # traverse the same measured ground corridor after the junction.
            via = self.home_via
            if return_index:
                return (p, via, *reversed(self.outbound), self.home)
            if math.dist(p, via) < min(math.dist(p, self.A), math.dist(p, self.B)):
                return nearest(p, (via, *reversed(self.outbound), self.home))[1]
        seq = self.second_return if return_index else self.outbound
        if not seq:
            return ()
        if goal == self.home:
            start = min((self.A, self.B), key=lambda q: math.dist(p, q))
            return nearest(p, (start, *reversed(seq), self.home))[1]
        if self.central(p, 0.10):
            return (p, goal)
        return nearest(p, (self.home, *seq, goal))[1]

    def eta(self, path):
        if not path:
            return math.inf
        # Scale only the route actually timed. B and alternate exits retain
        # the configured estimate. This never changes commanded speed.
        elapsed = None
        if path[-1] == self.home and self.home_via is not None and path[1] == self.home_via:
            # Include both Nav2 arrivals, without treating the detour as timed.
            return distance(path) / self.estimated_speed_mps + 2 * self.settle_s
        if path[-1] == self.A:
            elapsed = self.measured_out_s
        elif path[-1] == self.home and (not self.second_return or self.outbound[0] in path):
            elapsed = self.measured_back_s
        if elapsed is not None:
            reference = distance((self.home, *self.outbound, self.A))
            return elapsed * distance(path) / reference + self.settle_s
        return distance(path) / self.estimated_speed_mps + self.settle_s

    def reserve(self, index):
        return max(self.recovery_floor_hp, self.exit_damage_p90[index] + 40)
