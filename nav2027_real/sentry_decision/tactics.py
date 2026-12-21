"""Local RMUL match decisions and team expectations. No inter-robot transmitter."""

from dataclasses import dataclass

from .field import Situation
from .match import HOLD, Choice
from .referee import RefereeSnapshot


@dataclass(frozen=True, slots=True)
class Tactics:
    phase: str
    objective: str
    reason: str
    armor: dict[str, str]
    opponent_active: tuple[str, ...] | None
    near_center: tuple[str, ...]
    infantry: str
    heavy: str
    relay: str
    contribution: str


def _labels(view):
    result = {}
    for role in ("HEAVY", "INFANTRY", "SENTRY"):
        if role == view.tracked and view.status == "VISUAL_TRACK":
            state = "TRACK_AND_DETECTION"
        elif role in view.repeated_labels:
            state = "REPEATED"
        elif role in view.labels:
            state = "ONE_FRAME"
        elif role == view.tracked:
            state = "PREDICTION_ONLY"
        elif role in view.recent_labels:
            state = "RECENT_ONLY"
        else:
            state = "UNKNOWN"
        result[role] = state
    return result


def _phase(r, c, late, eligible):
    if r.ended or c.action in ("FINISHED", "RED_LOCK", "DISQUALIFIED", "STOP_MATCH"):
        return "CLOSED"
    if r.game_type != 4 or r.stage is None:
        return "WAIT_REFEREE"
    if r.stage != 4:
        return "PREMATCH"
    if c.action == "STOP_DEAD":
        return "DEAD"
    if c.action in ("STOP_SAFE", "RECOVER", "WAIT_FAULT", "CANCEL_AND_WAIT"):
        return "INTERRUPTED"
    if not eligible:
        return "REQUALIFY"
    if late:
        return "ENDGAME"
    if c.action in ("CHECK_HOME", "HOME_1", "HOME_2", "HEAL", "HOME_ADJUST"):
        return "SUPPLY"
    if c.action in HOLD:
        return "ON_POINT"
    if c.action in ("ENTER_A", "ENTER_B"):
        return "APPROACH"
    return "REPOSITION"


def _objective(phase, r, field, c):
    inactive = {
        "CLOSED": ("STOP", "本局结束或罚下，结束本局任务"),
        "WAIT_REFEREE": ("WAIT", "等待联盟赛 3V3 时钟与场地数据"),
        "PREMATCH": ("PREPARE", "清除上局任务，等待正式比赛"),
        "DEAD": ("REVIVE", "等待复活，新生命先解除虚弱"),
        "INTERRUPTED": ("RECHECK", "当前动作受阻，先处理本拍中断原因"),
        "REQUALIFY": ("VERIFY_LIFE", "核对本车生命和补给资格"),
    }
    if phase in inactive:
        return inactive[phase]
    if c.objective == "RECOVER_HP":
        return "RECOVER_HP", "优先恢复本车，观察中区是否有人接替"
    if c.action in ("SHELTER_IN_ZONE", "SAVE_ONE_WAY"):
        return "PRESERVE_LIFE", "先保住本车和战亡会额外损失的 10 点控制度"
    if (
        c.action in ("CHECK_CARD", "ADJUST_ONCE", "TRY_ALT_ONCE", "HOLD_UNKNOWN")
        or c.objective == "VERIFY"
    ):
        return "VERIFY_CARD", "先确认本人激活，不能只凭坐标宣称控点"
    if c.action == "CHANGE_IN_ZONE":
        return "KEEP_CARD", "降低持续失血，换位后重新确认读卡"
    if c.action in ("WAIT_SAFE", "WAIT_ON_CARD"):
        return "WAIT_ROUTE", "保留当前贡献，重新检查可用路线与时间"
    if field.forecast == "UNKNOWN":
        return "VERIFY_FIELD", "继续执行当前底盘任务，等待三点和比分确认"
    if field.forecast == "DAMAGE_BEHIND":
        return "DAMAGE_TIEBREAK", "预计控制度打平，目前全队总伤落后，需要额外得分"
    if field.forecast == "DAMAGE_AHEAD":
        return "PROTECT_TIEBREAK", "预计控制度打平且全队总伤领先，保留得分与血量"
    if field.forecast == "TIE_UNRESOLVED":
        return "HOLD_TIE", "控制度未分胜负，比较总伤及全队剩余血量"
    if field.center == "ENEMY_CONTESTED":
        return "BREAK_DEADLOCK", "双方激活冻结敌控，我方仍在掉分，保持读卡以便对方退出后立刻消除进度"
    if field.losing and r.center_owner == 1:
        if r.red_owner == r.blue_owner == 1:
            return "ALL_HELD_DEFICIT", "三点均已控制，按当前趋势仍追不上，维持激活并避免额外战亡"
        return "NEED_HILL", "只守中不足以扭转，保住中区并标记高地缺口"
    if field.center in ("ENEMY_HELD", "NEUTRALIZING", "ENEMY_DECAYING"):
        return "NEUTRALIZE", "先消去敌方进度，不能将到达当作夺回"
    if field.center in ("DENIED", "LOSING"):
        return "DENY", "中央尚未归属，争取阻止对方先控"
    if r.center_owner == 1:
        return "DEFEND", "维持己方控制，观察高地和交接"
    return "CAPTURE", "尽快取得有效读卡并维持激活"


def _team(phase, r, field, c, covered):
    # These are expectations about roles, not messages or claims about their intent.
    if phase in ("CLOSED", "WAIT_REFEREE", "PREMATCH"):
        return "待比赛状态确认", "待比赛状态确认", "INACTIVE"
    absent = phase in ("DEAD", "REQUALIFY") or c.objective == "RECOVER_HP" or c.action == "SAVE_ONE_WAY"
    if covered:
        relay = "OBSERVED"
    elif absent or c.action == "WAIT_ON_CARD":
        relay = "NEEDED"
    elif c.action in HOLD and c.objective != "VERIFY" and r.center_card is True:
        relay = "SELF_HOLD"
    else:
        relay = "UNCONFIRMED"
    if r.ally_infantry_hp is None:
        infantry = "步兵血量未知，不预设接替"
    elif r.ally_infantry_hp == 0:
        infantry = "步兵无正血量，取消对步兵补位的预期"
    elif covered:
        infantry = "己方仍激活，维持中区交接，接替者身份未知"
    elif relay == "SELF_HOLD":
        infantry = "哨兵已读卡，步兵可机动，注意补给通道"
    else:
        infantry = "过洞步兵优先补中，等裁判确认接替"
    if r.ally_heavy_hp is None:
        heavy = "重装血量未知，不预设高地可控"
    elif r.ally_heavy_hp == 0:
        heavy = "重装无正血量，哨兵仍走平地"
    elif r.robot_id not in (7, 107) or "UNKNOWN" in (field.red, field.blue):
        heavy = "等待高地信息和阵营确认"
    else:
        near, far = (field.red, field.blue) if r.robot_id == 7 else (field.blue, field.red)
        if near in ("DECAYING", "THREATENED", "HELD_CONTESTED"):
            heavy = "己侧高地正在失去进度或双方争夺，优先保住现有控制"
        elif near != "HELD":
            heavy = "确认装配后优先争取己侧高地"
        elif far in ("ENEMY_HELD", "ENEMY_CONTESTED", "NEUTRALIZING", "ENEMY_DECAYING"):
            heavy = "维持己高，避免为争对侧同时丢掉己高"
        else:
            heavy = "维持有效高地控制，观察实际激活"
    return infantry, heavy, relay


def plan(r: RefereeSnapshot, field: Situation, c: Choice, eligible, late, covered, center_roles):
    phase = _phase(r, c, late, eligible)
    objective, reason = _objective(phase, r, field, c)
    infantry, heavy, relay = _team(phase, r, field, c, covered)
    zones = (("CENTER", r.center_active), ("RED", r.red_active), ("BLUE", r.blue_active))
    opponents = None if any(a is None for _, a in zones) else tuple(z for z, a in zones if a in (2, 3))
    # Keep the match contribution independent of the vision track. Never
    # claim damage from the latest shot or infer the team of an armour label.
    if phase in ("CLOSED", "WAIT_REFEREE", "PREMATCH", "DEAD", "INTERRUPTED", "REQUALIFY"):
        contribution = "INACTIVE"
    elif c.objective == "RECOVER_HP" or c.action in ("SHELTER_IN_ZONE", "SAVE_ONE_WAY"):
        contribution = "PRESERVE"
    elif any(
        name in field.limits for name in ("EMPTY", "HEAT_LIMIT", "GIMBAL_UNPOWERED", "SHOOTER_UNPOWERED")
    ):
        contribution = "CONTROL_ONLY"
    elif not field.resources_known:
        contribution = "VERIFY_RESOURCES"
    elif objective == "DAMAGE_TIEBREAK":
        contribution = "TEAM_DAMAGE"
    elif field.center in ("HELD_CONTESTED", "ENEMY_CONTESTED", "DENIED"):
        contribution = "CONTEST"
    else:
        contribution = "CONTROL"
    return Tactics(
        phase,
        objective,
        reason,
        _labels(field.view),
        opponents,
        center_roles,
        infantry,
        heavy,
        relay,
        contribution,
    )
