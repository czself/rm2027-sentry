"""Competition observations. No access to actuators, aim coordinates or fire commands."""

import math
from dataclasses import dataclass

from .referee import RefereeSnapshot

# Strings from the detector, not the serial driver's packed ID or a referee ID.
ROLES = {"1": "HEAVY", "3": "INFANTRY", "guard": "SENTRY", "7": "SENTRY"}


@dataclass(frozen=True, slots=True)
class View:
    status: str = "UNAVAILABLE"
    labels: tuple[str, ...] = ()
    tracked: str | None = None
    multiple: bool = False
    repeated_labels: tuple[str, ...] = ()
    recent_labels: tuple[str, ...] = ()


class Vision:
    """Associate only fresh classifier labels with a contemporary tracker message.

    TEMP_LOST can still say tracking=True. Two labels on the same car are
    deduplicated. Classifications alone never prove side, position or HP.
    """

    def __init__(self):
        self.detector_at = self.tracker_at = -math.inf
        self.seen = ()
        self.previous = ()
        self.tracked = None
        self.last_seen = {}

    def armors(self, stamp, numbers):
        if stamp <= self.detector_at:
            return
        self.previous = self.seen if stamp - self.detector_at <= 0.30 else ()
        self.detector_at = stamp
        self.seen = tuple(sorted({ROLES[n] for n in numbers if n in ROLES}))
        for role in self.seen:
            self.last_seen[role] = stamp

    def target(self, stamp, tracking, label):
        if stamp > self.tracker_at:
            self.tracker_at = stamp
            self.tracked = ROLES.get(label) if tracking else None

    def read(self, now):
        detector = 0 <= now - self.detector_at <= 0.30
        tracker = 0 <= now - self.tracker_at <= 0.30
        labels = self.seen if detector else ()
        tracked = self.tracked if tracker else None
        repeated = tuple(label for label in labels if label in self.previous)
        recent = tuple(
            sorted(
                role for role, t in self.last_seen.items() if role not in labels and 0 <= now - t <= 2.0
            )
        )
        multiple = len(repeated) >= 2
        if tracked and tracked in labels and abs(self.detector_at - self.tracker_at) <= 0.10:
            state = "VISUAL_TRACK"
        elif tracked:
            state = "TRACK_ONLY"
        elif labels:
            state = "DETECTED"
        elif detector:
            state = "NO_LABEL"
        else:
            state = "UNAVAILABLE"
        return View(state, labels, tracked, multiple, repeated, recent)


def zone(owner, active):
    """First index is ownership, second index is current activation."""
    if owner not in (0, 1, 2) or active not in (0, 1, 2, 3):
        return "UNKNOWN"
    return (
        ("NEUTRAL", "GAINING", "LOSING", "DENIED"),
        ("DECAYING", "HELD", "THREATENED", "HELD_CONTESTED"),
        ("ENEMY_DECAYING", "NEUTRALIZING", "ENEMY_HELD", "ENEMY_CONTESTED"),
    )[owner][active]


def _control_steps(owner, active, favor):
    """(initial side, time to lose it, time to gain, successor).

    A server event reports the activation and owner but no progress counter.
    Follow unchanged activations, with the hidden progress most favorable
    to one side. Two active teams freeze, including on an enemy-held card.
    """
    if active == 3 or active == owner:
        return owner, math.inf, math.inf, 0
    if owner == 0:
        # Either side may have 0..4 unfinished points on a neutral card.
        return 0, 0, 1 if active == favor else 9, active
    loss = 5 if owner == favor else 1
    return owner, loss, loss + 5, active


def _rollout(r, zones, favor, seconds, arrival=None):
    paths = [_control_steps(owner, active, favor) for owner, active in zones]
    if arrival is not None:
        # Project the single change we control: entering an inactive centre.
        # An inactive neutral zone may retain partial progress indefinitely.
        if r.center_owner == 0:
            paths[0] = 0, 0, arrival + (1 if favor == 1 else 9), 1
        else:
            # Old enemy progress also decays while our robot is travelling.
            loss = paths[0][1]
            paths[0] = 2, loss, max(loss, arrival) + 5, 1
    us, them = r.ally_control, r.enemy_control
    for t in range(seconds):
        for owner, loss, acquire, successor in paths:
            side = owner if t < loss else (successor if t >= acquire else 0)
            us -= side == 2
            them -= side == 1
        # Settle all three deductions together, not in the order of the zones.
        if us <= 0 or them <= 0:
            if max(us, them) <= 0:
                return "ZERO_RACE", t + 1
            return ("WIN_ZERO" if us > 0 else "LOSE_ZERO"), t + 1
    if us != them:
        return ("LEADING" if us > them else "TRAILING"), None
    if r.damage_diff:
        return ("DAMAGE_AHEAD" if r.damage_diff > 0 else "DAMAGE_BEHIND"), None
    return "TIE_UNRESOLVED", None


def _project(r: RefereeSnapshot, confirmed: bool):
    """What if activations, lives and the damage difference stay unchanged?"""
    if not confirmed or r.remaining_s is None or r.ally_control is None or r.enemy_control is None:
        return "UNKNOWN", None, None
    if not (0 < r.remaining_s <= 300 and 0 < r.ally_control <= 600 and 0 < r.enemy_control <= 600):
        return "UNKNOWN", None, None
    zones = ((r.center_owner, r.center_active), (r.red_owner, r.red_active), (r.blue_owner, r.blue_active))
    if any(owner not in (0, 1, 2) or active not in (0, 1, 2, 3) for owner, active in zones):
        return "UNKNOWN", None, None
    net = sum((owner == 1) - (owner == 2) for owner, _ in zones)
    # Both progress extremes, and the two possible final server tick counts.
    projections = {
        _rollout(r, zones, favor, seconds)
        for favor in (1, 2)
        for seconds in {math.floor(r.remaining_s), math.ceil(r.remaining_s)}
    }
    outcomes = {outcome for outcome, _ in projections}
    end = min([r.remaining_s] + [t for _, t in projections if t is not None])
    if len(outcomes) == 1:
        return outcomes.pop(), net, end
    if outcomes <= {"LOSE_ZERO", "TRAILING", "DAMAGE_BEHIND"}:
        return "TRAILING", net, end
    if outcomes <= {"WIN_ZERO", "LEADING", "DAMAGE_AHEAD"}:
        return "LEADING", net, end
    return "UNRESOLVED", net, end


def outlook(r: RefereeSnapshot, confirmed: bool):
    return _project(r, confirmed)[:2]


def leaving_improves_result(r, travel, heal):
    """Compare immediate and fully healed return under the same adverse progress.

    A positive result needs at least a possible draw rather than just one
    additional deduction. Both scenarios include high ground and early zero.
    The caller supplies a confirmed, currently losing board with idle centre.
    """
    if not math.isfinite(travel) or heal <= 0 or r.center_active != 0 or r.center_owner not in (0, 2):
        return False
    zones = ((r.center_owner, r.center_active), (r.red_owner, r.red_active), (r.blue_owner, r.blue_active))

    def worst(arrival):
        ranks = []
        for seconds in {math.floor(r.remaining_s), math.ceil(r.remaining_s)}:
            outcome, _ = _rollout(r, zones, 2, seconds, arrival)
            if outcome in ("WIN_ZERO", "LEADING", "DAMAGE_AHEAD"):
                ranks.append(1)
            elif outcome == "TIE_UNRESOLVED":
                ranks.append(0)
            else:
                ranks.append(-1)
        return min(ranks)

    return worst(travel) > worst(travel + heal)


def constraints(r):
    """Known limitations only. Power and heat reports are not firing permissions."""
    limits = []
    if r.ammo == 0:
        limits.append("EMPTY")
    if r.shooter_powered is False:
        limits.append("SHOOTER_UNPOWERED")
    if r.gimbal_powered is False:
        limits.append("GIMBAL_UNPOWERED")
    if r.heat_limit and r.heat_17mm is not None and r.heat_17mm >= r.heat_limit:
        limits.append("HEAT_LIMIT")
    if r.buffer_j is not None and r.buffer_j <= 15:
        limits.append("LOW_BUFFER")
    if r.vulnerability is not None and r.defence_buff is not None and r.vulnerability > r.defence_buff:
        limits.append("VULNERABLE")
    return tuple(limits)


@dataclass(frozen=True, slots=True)
class Situation:
    view: View
    center: str
    red: str
    blue: str
    forecast: str
    net_per_s: int | None
    projected_end_s: float | None
    team: str
    limits: tuple[str, ...]
    resources_known: bool
    pressure_hp: int
    reasons: tuple[str, ...]

    @property
    def losing(self):
        return self.forecast in ("LOSE_ZERO", "TRAILING", "DAMAGE_BEHIND")

    def engagement(self, eligible, shot):
        # Observation channel parallel to the navigation intent. Never an authorization.
        if not eligible:
            return "INACTIVE"
        if shot:
            return "SHOT_REPORTED"
        if any(v in self.limits for v in ("EMPTY", "SHOOTER_UNPOWERED", "GIMBAL_UNPOWERED", "HEAT_LIMIT")):
            return "RESOURCE_LIMITED"
        return self.view.status


def assess(r, view, confirmed, covered, pressure_hp):
    zones = tuple(
        zone(getattr(r, k + "_owner"), getattr(r, k + "_active")) for k in ("center", "red", "blue")
    )
    forecast, net, end = _project(r, confirmed)
    allies = (r.ally_heavy_hp, r.ally_infantry_hp)
    if covered:
        team = "RELAY_OBSERVED"
    elif None in allies:
        team = "UNKNOWN"
    elif not any(allies):
        team = "NO_OTHER_HP"
    elif not allies[0]:
        team = "NO_HEAVY_HP"
    elif not allies[1]:
        team = "NO_INFANTRY_HP"
    else:
        team = "BOTH_HAVE_HP"
    limits = constraints(r)
    known = (
        None not in (r.ammo, r.gimbal_powered, r.shooter_powered, r.heat_17mm, r.heat_limit)
        and r.heat_limit > 0
    )
    reasons = []
    if confirmed and r.center_active in (2, 3):
        if view.multiple:
            reasons.append("连续观测到多种装甲类别")
        if limits:
            reasons.append("本车资源或供电受限")
        if team == "NO_OTHER_HP":
            reasons.append("两名队友均无正血量")
        if any(v in ("THREATENED", "DECAYING") for v in zones[1:]):
            reasons.append("己控高地的占领进度正在下降")
    # Only repeated actual damage can cause a switch. An isolated label, lost
    # video, a tie, or an empty magazine must never initiate movement alone.
    threshold = max(1, math.ceil(pressure_hp / 2)) if reasons else pressure_hp
    return Situation(view, *zones, forecast, net, end, team, limits, known, threshold, tuple(reasons))
