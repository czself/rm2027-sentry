"""RMUL 2027. Pure control-area accounting and one mutually exclusive task per observation.

Obs describes normalized evidence. Defaults model a stable red-side training fixture.
Only runtime.Engine converts hardware data to observations. No I/O in this module.
"""

from dataclasses import dataclass
from itertools import product
from math import isclose


def segment(t, p=5, relay=False, grace=2.0):
    """离开时己方已控、对方持续激活、无死亡。连续时间近似，返回己/中/敌各自秒数。"""
    if not 1 <= p <= 5 or not 0 <= grace <= 2 or t < 0:
        raise ValueError((t, p, grace))
    if relay:
        return (t, 0.0, 0.0)
    a = min(t, grace + p)
    b = min(5.0, max(0.0, t - a))
    return a, b, max(0.0, t - a - b)


def result(own, opp, high_us, high_them, centre_timeline):
    """两高地归属固定，分段复算。先碰到零的时刻截断。返回 +1/0/-1，0 表示同秒或平分待判。"""
    if min(own, opp) <= 0:
        return (own > opp) - (own < opp)
    for dt, centre in centre_timeline:
        loss_us, loss_them = high_them + (centre == -1), high_us + (centre == 1)
        t_us = own / loss_us if loss_us else float("inf")
        t_them = opp / loss_them if loss_them else float("inf")
        if min(t_us, t_them) <= dt + 1e-9:
            if isclose(t_us, t_them, abs_tol=1e-9):
                return 0
            return 1 if t_them < t_us else -1
        own -= dt * loss_us
        opp -= dt * loss_them
    return 0 if isclose(own, opp, abs_tol=1e-9) else (1 if own > opp else -1)


def envelope(t, c):
    """退场且无接替，对面保持激活。己控进度1~5，尾效0~2。中立可能已经有对方残余进度。"""
    if c == 1:
        for p, g in product((1, 5), (0.0, 2.0)):
            a, b, e = segment(t, p, False, g)
            yield ((a, 1), (b, 0), (e, -1))
    elif c == 0:
        for delay in (1.0, 11.0):
            yield ((min(t, delay), 0), (max(0.0, t - delay), -1))
    else:
        yield ((t, -1),)


@dataclass(frozen=True, slots=True)
class Obs:
    # 所有 bool 表示已核验的证据，绝不将“不知道”写作无人或道路畅通。
    game: bool = True
    clock_ok: bool = True
    hp_ok: bool = True
    card_ok: bool = True
    event_ok: bool = True
    score_ok: bool = True
    red_card: bool = False
    killed: bool = False
    power: bool = True
    localized: bool = True
    nav_ok: bool = True
    safety_stop: bool = False
    old_goal: bool = False
    fault: bool = False
    needs_home: bool = False
    committed: bool = False
    at_home: bool = False
    home_card: bool = False
    home_timeout: bool = False
    home_retry: bool = True
    lockout: bool = False
    at_zone: bool = True
    card: bool = True
    missing_confirmed: bool = False
    adjust_ok: bool = False
    adjust_s: float = 1.0
    alt_ok: bool = True
    switch_clear: bool = True
    enter_a: bool = True
    enter_b: bool = True
    prefer_b: bool = False
    route1: bool = True
    route2: bool = False
    refuge: bool = False
    hp: int = 180
    d1: int = 0
    d3: int = 0
    repeated: bool = False
    damage_ok: bool = True
    noncombat: bool = False
    reserve: int = 150
    pressure_hp: int = 40
    enemy_lock: bool = False
    damage_tiebreak: bool = False
    center_released: bool = False
    early_home_exit: bool = False
    warning_margin: int = 60
    alt_cost: int = 10
    alt_reserve: int = 150
    time_left: float = 150
    projected_end_s: float | None = None
    cycle: float = 28.2
    eta: float = 12
    eta_b: float | None = None  # B 给出不同的预计耗时，未分开标定时沿用相同的保守估计
    owner: int = 1
    enemy_active: bool = True
    us: int = 310
    them: int = 305
    high_us: int = 1
    high_them: int = 1
    reset: bool = False
    inconsistent: bool = False
    input_server_ok: bool = True
    route_alert: bool = False
    safer: bool = False
    rescue_ok: bool = False
    rescue_used: bool = False
    major: bool = False
    goal_extra: float = 0
    marginal: bool = False
    validated_hold: bool = True
    frozen: bool = False
    prior_board_lost: bool = False
    unknown_life: bool = False
    home_possible: bool = True
    rescue_in_flight: bool = False
    fresh_exit: bool = True
    shield_ok: bool = True
    retreat_by_score: bool = False
    risk_wait_s: float = 1.0
    entry_slack: float = 2.0
    departed: bool = False
    contradiction_used: bool = False
    critical_restart: bool = False
    spend_ok: bool = True
    # 已确认的提前终局必须有两帧新鲜同步证据才能解除，断流不会刷新成普通局。
    retain_end: bool = False
    owner_observed_twice: bool = True


def scored(o):
    return o.score_ok and o.event_ok and o.owner_observed_twice and not o.frozen


def duration_gate(o):
    if o.retain_end and not scored(o):
        return 0.0
    deadline = o.time_left
    if scored(o):
        if o.projected_end_s is not None:
            deadline = min(deadline, o.projected_end_s)
        else:
            # 还没有足够的激活证据时才沿用当前归属的估算。
            for n, d in ((o.high_them + (o.owner == -1), o.us), (o.high_us + (o.owner == 1), o.them)):
                if n:
                    deadline = min(deadline, d / n)
        # 弃点可能造成新的提前归零。按最快失控做保守复核。
        if o.at_zone and o.card_ok and o.card and o.owner != -1:
            x = 6 if o.owner == 1 else 1
            if o.us > o.high_them * x:
                deadline = min(deadline, x + (o.us - o.high_them * x) / (o.high_them + 1))
    return deadline


def leave_status(o):
    if not scored(o) or not o.enemy_active:
        return "unknown"
    signs = set()
    for dt in (-1, 0, 1):
        t = max(0.0, o.time_left + dt)
        for line in envelope(t, o.owner):
            for a, b in ((o.us, o.them), (o.us - o.high_them - 1, o.them), (o.us, o.them - o.high_us - 1)):
                signs.add(result(a, b, o.high_us, o.high_them, line))
    return "ahead" if signs == {1} else ("behind" if signs == {-1} else "unknown")


def road(o):
    if o.home_possible:
        if o.route1:
            return "HOME_1"
        if o.route2:
            return "HOME_2"
    if o.at_zone and o.card_ok and o.card and not (o.unknown_life or o.needs_home):
        return "WAIT_ON_CARD"
    return "WAIT_SAFE"


def enter(o):
    if not o.card_ok:
        return "WAIT_SAFE"
    allowed = duration_gate(o) - o.entry_slack - o.goal_extra
    times = []
    if o.enter_a:
        times.append((o.eta, "ENTER_A"))
    if o.enter_b:
        times.append((o.eta_b if o.eta_b is not None else o.eta, "ENTER_B"))
    times = [item for item in times if 0 <= item[0] <= allowed]
    if o.prefer_b and any(target == "ENTER_B" for _, target in times):
        return "ENTER_B"
    return min(times)[1] if times else "WAIT_SAFE"


def damage_risk(o):
    rate = max(o.d1, o.d3 / 3) if o.damage_ok and not o.noncombat else 0
    urgent = o.hp - rate * o.risk_wait_s <= o.reserve
    danger = rate > 0 and o.hp <= rate * min(o.time_left, 3)
    return rate > 0, urgent, danger


def decide(o):
    # 单次仲裁输出互斥的意图。上游负责完成硬件检查、连续确认和时间窗口计算。
    if (
        (o.clock_ok and (not o.game or o.time_left <= 0))
        or o.red_card
        or (o.score_ok and min(o.us, o.them) <= 0)
    ):
        return "STOP_MATCH"
    if o.killed or (o.hp_ok and o.hp <= 0):
        return "STOP_DEAD"
    if (
        not all((o.power, o.localized, o.nav_ok, o.clock_ok, o.input_server_ok, o.hp_ok))
        or o.safety_stop
        or o.fault
    ):
        return "STOP_SAFE"
    if o.critical_restart or (o.inconsistent and o.contradiction_used):
        return "WAIT_FAULT"
    if o.reset or o.prior_board_lost or o.inconsistent:
        return "RECOVER"
    if o.old_goal:
        return "CANCEL_AND_WAIT"
    if o.lockout:
        return "WAIT_FAULT"
    if o.at_home:
        if not o.card_ok:
            return "CHECK_HOME"
        if not o.home_card:
            if not o.home_timeout:
                return "CHECK_HOME"
            return "HOME_ADJUST" if o.home_retry else "WAIT_FAULT"
        if o.hp < 400:
            if o.early_home_exit and o.spend_ok and o.hp > o.reserve and not o.home_timeout and scored(o):
                departure = enter(o)
                if departure in ("ENTER_A", "ENTER_B"):
                    return departure
            return "WAIT_FAULT" if o.home_timeout else "HEAL"
        # 只在新生命的本车己方卡见证、HP与时钟可信后离开。
        return enter(o) if o.spend_ok and o.reserve < 400 else "WAIT_SAFE"
    if o.needs_home:
        return road(o)
    if o.unknown_life:
        if o.at_zone and duration_gate(o) <= o.cycle + o.goal_extra:
            return "HOLD_UNKNOWN"
        return road(o)
    exposed, urgent, danger = damage_risk(o)
    # When the unchanged board loses, two actual hits are enough to consider
    # an already verified in-zone move. A scoreboard alone never moves the car.
    pressure = (
        o.damage_ok
        and not o.noncombat
        and o.repeated
        and (o.d3 >= o.pressure_hp or ((o.enemy_lock or o.damage_tiebreak) and o.d1 > 0))
    )
    late = duration_gate(o) <= o.cycle + o.goal_extra
    held = o.at_zone and o.card_ok and o.card
    can_swap = all(
        (
            held,
            o.alt_ok,
            o.switch_clear,
            o.hp - o.alt_cost > o.alt_reserve,
            o.damage_ok,
            o.fresh_exit,
            o.shield_ok,
        )
    )
    # 折返到达有效点即按现场重新仲裁。回补仅路过中央不属于本例。
    if o.at_zone and o.refuge and o.card_ok and (danger or (late and urgent and exposed)):
        return "SHELTER_IN_ZONE"
    if o.rescue_in_flight and not o.at_zone:
        if urgent or danger:
            # 本分支尚未到区，只有回补和单程保车可能可行。
            if late:
                return "SAVE_ONE_WAY" if o.safer and (o.route1 or o.route2) else "WAIT_SAFE"
            return road(o)
        if not scored(o) or not o.card_ok or not o.rescue_ok:
            return "WAIT_SAFE"
        return enter(o)
    returning = o.committed and not o.rescue_in_flight
    # 仍在区内且尚未离开，统一使用末局判断。以免旧任务抢占紧急避险。
    if returning and not (o.at_zone and not o.departed and late):
        # 重大变化只允许对仍可行的方案重评一次，低血与复活无权借此折返。
        if (
            o.major
            and o.departed
            and not o.home_possible
            and scored(o)
            and o.rescue_ok
            and not o.rescue_used
            and not urgent
            and not danger
            and o.damage_ok
            and o.card_ok
            and o.fresh_exit
            and enter(o) in ("ENTER_A", "ENTER_B")
        ):
            return "RESCUE_ONCE"
        # 不把路过中央当成到达补给或主动补中。
        if late and not o.home_possible and o.safer and (o.route1 or o.route2):
            return "SAVE_ONE_WAY"
        return road(o)
    if late and o.at_zone:
        if pressure and can_swap and duration_gate(o) > 3 and not (urgent or danger):
            return "CHANGE_IN_ZONE"
        if danger or (urgent and exposed):
            # 现场区内避险已在任务锁之前判定。
            if o.safer and (o.route1 or o.route2):
                if (
                    not held
                    or leave_status(o) == "ahead"
                    or danger
                    or (scored(o) and o.owner == -1 and o.enemy_active)
                ):
                    return "SAVE_ONE_WAY"
        # 无即时危险不为血线放弃末局贡献。
        if held:
            return "HOLD_END"
        if danger or urgent:
            return "WAIT_SAFE"
    elif urgent or danger:
        if late:
            return "SAVE_ONE_WAY" if o.safer and (o.route1 or o.route2) else "WAIT_SAFE"
        return road(o)
    if not o.at_zone:
        return enter(o)
    if not o.card_ok:
        return "CHECK_CARD"
    if not o.card:
        if not o.missing_confirmed:
            return "CHECK_CARD"
        if o.adjust_ok and duration_gate(o) > o.adjust_s:
            return "ADJUST_ONCE"
        if (
            o.alt_ok
            and o.switch_clear
            and o.hp - o.alt_cost > o.alt_reserve
            and o.fresh_exit
            and duration_gate(o) > 3
            and o.shield_ok
        ):
            return "TRY_ALT_ONCE"
        return "WAIT_SAFE"
    if not late and pressure and can_swap:
        return "CHANGE_IN_ZONE"
    # A frozen enemy point still drains our score. If there is no safe shift,
    # leave only on sustained losses, with enough time for a complete return.
    if (
        not late
        and o.enemy_lock
        and scored(o)
        and o.owner == -1
        and o.enemy_active
        and pressure
        and o.d1 > 0
        and o.hp <= o.reserve + o.warning_margin
        and o.home_possible
        and (o.route1 or o.route2)
    ):
        return road(o)
    if o.marginal or not o.validated_hold:
        return "HOLD_TEMP"
    if o.route_alert or o.hp <= o.reserve + o.warning_margin or not o.damage_ok or not scored(o):
        return "HOLD_ALERT"
    if o.owner == -1 and o.enemy_active:
        return "WAIT_RELEASE"
    return "HOLD"
