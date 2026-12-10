/**
 * @file sentinel_fire_auth.c
 * @brief 哨兵火控授权状态机实现
 *
 * 评估链（优先级从高到低）：
 *   急停 / 电机 / SA / 自动开火开关 → BLOCKED
 *   无目标 / 过期 / 切换锁定       → BLOCKED
 *   裁判 / 热量 / 发弹量            → BLOCKED
 *   摩擦轮掉速                      → BLOCKED (← FRICTION_DROP)
 *   云台未瞄准                      → TRACKING (← NOT_AIMED)
 *   视觉 FIRE_ADVICE=0             → AIMED
 *   全部通过                        → AUTHORIZED
 */

#include "sentinel_fire_auth.h"

#include <stddef.h>
#include <string.h>

/*============================================================================
 * 实现
 *============================================================================*/

void SentinelFireAuth_Init(SentinelFireAuthState *state)
{
    if (state == NULL) {
        return;
    }
    memset(state, 0, sizeof(*state));
    state->state = SENTINEL_FIRE_BLOCKED;
}

SentinelFireAuthLevel SentinelFireAuth_Evaluate(
    SentinelFireAuthState *state,
    const SentinelFireAuthConfig *config,
    const SentinelFireAuthInput *input)
{
    SentinelFireAuthRejectReason reason = 0U;
    SentinelFireAuthLevel result;

    if (state == NULL || config == NULL || input == NULL) {
        return SENTINEL_FIRE_BLOCKED;
    }

    (void)config; /* 瞄准阈值、过期时间在调用方评估后通过 bool 传入 */

    /* 门 1: 系统安全 */
    if (input->emergency_stop) {
        reason |= SENTINEL_FA_REJECT_EMERGENCY_STOP;
    }
    if (!input->motors_healthy) {
        reason |= SENTINEL_FA_REJECT_MOTOR_UNHEALTHY;
    }
    if (!input->safety_armed) {
        reason |= SENTINEL_FA_REJECT_SAFETY_NOT_ARMED;
    }
    if (!input->auto_fire_switch) {
        reason |= SENTINEL_FA_REJECT_AUTO_FIRE_OFF;
    }

    /* 门 2: 目标 */
    if (!input->target_valid) {
        reason |= SENTINEL_FA_REJECT_NO_TARGET;
    }
    if (!input->target_fresh) {
        reason |= SENTINEL_FA_REJECT_TARGET_STALE;
    }
    if (!input->target_stable) {
        reason |= SENTINEL_FA_REJECT_TARGET_SWITCHING;
    }

    /* 门 3: 裁判 */
    if (!input->referee_allows) {
        reason |= SENTINEL_FA_REJECT_REFEREE_LOCK;
    }
    if (!input->heat_allows) {
        reason |= SENTINEL_FA_REJECT_HEAT;
    }
    if (!input->projectiles_allow) {
        reason |= SENTINEL_FA_REJECT_PROJECTILES;
    }

    /* 门 4: 摩擦轮 */
    if (!input->friction_ready) {
        reason |= SENTINEL_FA_REJECT_FRICTION_DROP;
    }

    /* 门 5: 云台瞄准 —— 在已跟踪的前提下才检查 */
    if (!input->gimbal_aimed && input->target_valid) {
        reason |= SENTINEL_FA_REJECT_GIMBAL_NOT_AIMED;
    }

    /* 门 6: 视觉 FIRE_ADVICE —— 在所有硬件条件通过后才有意义 */
    if (!input->target_fire_advice) {
        reason |= SENTINEL_FA_REJECT_FIRE_ADVICE;
    }

    /* 判定最终状态 */
    if (reason != 0U) {
        /*
         * 有拒绝原因时按严重程度判定当前级别。
         * 硬件/目标/裁判问题 → BLOCKED
         * 仅云台误差 → 如果有目标则 TRACKING，否则 BLOCKED
         * 仅 FIRE_ADVICE → AIMED
         */
        SentinelFireAuthRejectReason hard_blocks =
            reason & ~(SENTINEL_FA_REJECT_GIMBAL_NOT_AIMED |
                       SENTINEL_FA_REJECT_FIRE_ADVICE);

        if (hard_blocks != 0U) {
            result = SENTINEL_FIRE_BLOCKED;
        } else if (reason & SENTINEL_FA_REJECT_GIMBAL_NOT_AIMED) {
            result = input->target_valid
                         ? SENTINEL_FIRE_TRACKING
                         : SENTINEL_FIRE_BLOCKED;
        } else {
            /* 仅 FIRE_ADVICE 未置位 */
            result = SENTINEL_FIRE_AIMED;
        }
    } else {
        result = SENTINEL_FIRE_AUTHORIZED;
    }

    /* 状态历史 */
    if (result == SENTINEL_FIRE_AUTHORIZED) {
        if (state->state != SENTINEL_FIRE_AUTHORIZED) {
            state->authorized_entry_ms = input->now_ms;
        }
        if (input->now_ms >= state->last_eval_ms) {
            state->authorized_duration +=
                input->now_ms - state->last_eval_ms;
        }
    }

    state->state = result;
    state->reject_reason = reason;
    state->reject_history |= reason;
    state->last_eval_ms = input->now_ms;

    return result;
}

/*============================================================================
 * 诊断字符串
 *============================================================================*/

const char *SentinelFireAuth_StateString(SentinelFireAuthLevel s)
{
    switch (s) {
    case SENTINEL_FIRE_BLOCKED:    return "BLOCKED";
    case SENTINEL_FIRE_TRACKING:   return "TRACKING";
    case SENTINEL_FIRE_AIMED:      return "AIMED";
    case SENTINEL_FIRE_AUTHORIZED: return "AUTH";
    default:                       return "???";
    }
}

const char *SentinelFireAuth_RejectString(SentinelFireAuthRejectReason reason)
{
    if (reason == 0U) {
        return "none";
    }

    /* 按优先级输出最关键的拒绝原因 */
    if (reason & SENTINEL_FA_REJECT_EMERGENCY_STOP)   return "estop";
    if (reason & SENTINEL_FA_REJECT_MOTOR_UNHEALTHY)  return "motor";
    if (reason & SENTINEL_FA_REJECT_SAFETY_NOT_ARMED) return "sa_off";
    if (reason & SENTINEL_FA_REJECT_AUTO_FIRE_OFF)    return "af_off";
    if (reason & SENTINEL_FA_REJECT_NO_TARGET)        return "no_tgt";
    if (reason & SENTINEL_FA_REJECT_TARGET_STALE)     return "stale";
    if (reason & SENTINEL_FA_REJECT_TARGET_SWITCHING) return "switch";
    if (reason & SENTINEL_FA_REJECT_REFEREE_LOCK)     return "ref_lock";
    if (reason & SENTINEL_FA_REJECT_HEAT)             return "heat";
    if (reason & SENTINEL_FA_REJECT_PROJECTILES)      return "no_ammo";
    if (reason & SENTINEL_FA_REJECT_FRICTION_DROP)    return "fric";
    if (reason & SENTINEL_FA_REJECT_GIMBAL_NOT_AIMED) return "aim_err";
    if (reason & SENTINEL_FA_REJECT_FIRE_ADVICE)      return "fa=0";
    return "multi";
}