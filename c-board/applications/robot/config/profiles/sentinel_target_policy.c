/**
 * @file sentinel_target_policy.c
 * @brief 哨兵目标策略实现
 */

#include "sentinel_target_policy.h"

#include <math.h>
#include <string.h>

#include "sentinel_config.h"

/*============================================================================
 * 编译期不变量
 *============================================================================*/

#if SENTINEL_AUTO_AIM_ENABLED != 1U
#error "SENTINEL_AUTO_AIM_ENABLED must be 1 for target policy"
#endif

/*============================================================================
 * 友方/敌方判定
 *
 * 新协议 ID 0-7，红蓝双方通过上位机颜色通信标识。
 * 当前阶段（无裁判颜色）使用简化规则：
 *   - 英雄 1、步兵 3/4/5、哨兵 6 视为可能敌方（由 TRACKING 进一步筛选）
 *   - 前哨站 0、工程 2 在任何情况下都不接管
 *   - 基地 7 仅在基地攻防模式下可接管（后续扩展）
 *============================================================================*/

static bool SentinelTargetPolicy_IsHostile(RmVisionTargetId id)
{
    switch (id) {
    case RM_VISION_TARGET_HERO:
    case RM_VISION_TARGET_INFANTRY_3:
    case RM_VISION_TARGET_INFANTRY_4:
    case RM_VISION_TARGET_INFANTRY_5:
    case RM_VISION_TARGET_SENTRY:
        return true;
    case RM_VISION_TARGET_OUTPOST:
    case RM_VISION_TARGET_ENGINEER:
        return false;
    case RM_VISION_TARGET_BASE:
        /* 基地攻防模式未启用，暂不接管 */
        return false;
    default:
        return false;
    }
}

/**
 * @brief 提取距离（米），退化输入返回无穷大。
 */
static float SentinelTarget_Distance(const RmVisionTarget *target)
{
    float dx = target->x;
    float dy = target->y;
    float dz = target->z;

    if (isfinite(dx) && isfinite(dy) && isfinite(dz)) {
        return sqrtf(dx * dx + dy * dy + dz * dz);
    }
    return INFINITY;
}

/*============================================================================
 * 接口实现
 *============================================================================*/

void SentinelTargetPolicy_Init(SentinelTargetPolicyState *state)
{
    memset(state, 0, sizeof(*state));
    state->last_target_id = RM_VISION_TARGET_COUNT;
}

SentinelTargetDecision SentinelTargetPolicy_Evaluate(
    SentinelTargetPolicyState *state,
    const SentinelTargetPolicyConfig *config,
    const RmVisionTarget *target,
    uint32_t now_ms)
{
    SentinelRejectReason reject = SENTINEL_REJECT_NONE;
    RmVisionTargetId target_id;
    bool tracking;
    bool is_new_frame;
    uint8_t armors_num;
    float distance;

    if (state == NULL || config == NULL) {
        return SENTINEL_TARGET_REJECT;
    }

    /* 目标帧已经丢失：保留最近一次 ACCEPT 的角度引用一小段时间，
     * 超时后再清除锁定。调用方用 NULL 明确表示本周期没有可用目标。 */
    if (target == NULL) {
        /* 目标丢失：下一条恢复的目标帧必须按“新帧”重新计数。 */
        state->have_frame_seq = false;
        reject = SENTINEL_REJECT_TIMEOUT;
        state->last_reject_reason = reject;
        state->total_reject_count++;
        if (state->locked &&
            (uint32_t)(now_ms - state->last_accept_ms) <
                config->hold_timeout_ms) {
            return SENTINEL_TARGET_HOLD;
        }
        if (state->locked) {
            state->locked = false;
            state->locked_target_id = RM_VISION_TARGET_COUNT;
        }
        return SENTINEL_TARGET_REJECT;
    }

    target_id  = (RmVisionTargetId)RmVisionTarget_GetTargetId(target);
    tracking   = (target->flags & RM_VISION_TARGET_FLAG_TRACKING) != 0U;
    armors_num = RmVisionTarget_GetArmorsNum(target);

    /*
     * 判定是否是新的一帧：上游每收到一帧就递增 seq，而控制层可能在同一帧
     * 上被调用多个周期。只有 seq 变化时才视为新帧，用于切换锁定计数与
     * 帧到达时间，避免把“重复调用”当作“连续多帧”。
     */
    is_new_frame = !state->have_frame_seq ||
                   (target->seq != state->last_frame_seq);
    if (is_new_frame) {
        state->last_frame_seq = target->seq;
        state->have_frame_seq = true;
        state->last_frame_ms = now_ms;
    }

    /*--------------------------------------------------------------------
     * 过滤链：优先级从高到低
     *--------------------------------------------------------------------*/

    /* 1. TRACKING=0 不做任何接管 */
    if (!tracking) {
        reject |= SENTINEL_REJECT_NOT_TRACKING;
        goto reject;
    }

    /* 2. 未知 ID */
    if (target_id >= RM_VISION_TARGET_COUNT) {
        reject |= SENTINEL_REJECT_UNKNOWN_ID;
        goto reject;
    }

    /* 3. 本方 ID（友方不攻击） */
    if (config->enemy_only && !SentinelTargetPolicy_IsHostile(target_id)) {
        reject |= SENTINEL_REJECT_FRIENDLY_ID;
        goto reject;
    }

    /* 4. 装甲板数量非法 */
    if (armors_num < config->min_armors_num ||
        armors_num > config->max_armors_num) {
        reject |= SENTINEL_REJECT_INVALID_ARMORS;
        goto reject;
    }

    /* 5. 距离检查 */
    distance = SentinelTarget_Distance(target);
    if (distance < config->min_distance_m) {
        reject |= SENTINEL_REJECT_TOO_CLOSE;
        goto reject;
    }
    if (distance > config->max_distance_m) {
        reject |= SENTINEL_REJECT_TOO_FAR;
        goto reject;
    }

    /*--------------------------------------------------------------------
     * 切换锁定：要求同一目标连续出现 N 帧后才允许接管
     *--------------------------------------------------------------------*/
    if (config->switch_lock_frames > 1U) {
        /*
         * 只在“新帧”上推进稳定计数。同一缓存帧被重复调用不得累加，
         * 否则单帧会被误判为“连续 N 帧”而提前接管。
         */
        if (is_new_frame) {
            if (target_id != state->last_target_id) {
                state->stable_count = 1U;
                state->last_target_id = target_id;
            } else if (state->stable_count < config->switch_lock_frames) {
                state->stable_count++;
            }
        }
        if (state->stable_count < config->switch_lock_frames) {
            reject |= SENTINEL_REJECT_SWITCH_LOCK;
            goto reject;
        }
    }

    /*--------------------------------------------------------------------
     * 通过全部检查
     *--------------------------------------------------------------------*/
    if (state->locked_target_id != target_id) {
        state->locked_target_id = target_id;
        state->total_switch_count++;
    }
    state->locked = true;
    state->last_accept_ms = now_ms;
    state->last_reject_reason = SENTINEL_REJECT_NONE;
    state->total_accept_count++;

    return SENTINEL_TARGET_ACCEPT;

reject:
    state->last_reject_reason = reject;
    state->total_reject_count++;

    /* 持有超时：目标丢失或切换锁定期内保持 ACCEPT 前的 HOLD 状态。
     * HOLD 期间云台保持当前角度引用，不做视觉新一轮更新。 */
    if (state->locked &&
        (uint32_t)(now_ms - state->last_accept_ms) < config->hold_timeout_ms) {
        return SENTINEL_TARGET_HOLD;
    }

    /* 超时后清除锁定 */
    if (state->locked) {
        state->locked = false;
        state->locked_target_id = RM_VISION_TARGET_COUNT;
    }

    return SENTINEL_TARGET_REJECT;
}

/*============================================================================
 * 诊断：拒绝原因文字
 *============================================================================*/

const char *SentinelTargetPolicy_RejectString(SentinelRejectReason reason)
{
    if (reason == SENTINEL_REJECT_NONE) {
        return "none";
    }
    if (reason & SENTINEL_REJECT_UNKNOWN_ID) {
        return "unknown_id";
    }
    if (reason & SENTINEL_REJECT_FRIENDLY_ID) {
        return "friendly";
    }
    if (reason & SENTINEL_REJECT_NOT_TRACKING) {
        return "no_tracking";
    }
    if (reason & SENTINEL_REJECT_NONFINITE) {
        return "nonfinite";
    }
    if (reason & SENTINEL_REJECT_TOO_CLOSE) {
        return "too_close";
    }
    if (reason & SENTINEL_REJECT_TOO_FAR) {
        return "too_far";
    }
    if (reason & SENTINEL_REJECT_INVALID_ARMORS) {
        return "bad_armors";
    }
    if (reason & SENTINEL_REJECT_TIMEOUT) {
        return "timeout";
    }
    if (reason & SENTINEL_REJECT_SWITCH_LOCK) {
        return "switch_lock";
    }
    return "???";
}
