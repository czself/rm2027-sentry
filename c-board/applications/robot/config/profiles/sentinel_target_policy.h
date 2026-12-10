/**
 * @file sentinel_target_policy.h
 * @brief 哨兵目标策略 —— 视觉链路安全门的下游过滤层
 *
 * 位于 vision_link 和云台控制之间，只做纯逻辑过滤。
 * 不改变电机控制、不发起通信、不复制 tracker。
 *
 * M2 验收：
 * - 合法敌方目标可接管云台；
 * - 未知 ID、本方 ID、TRACKING=0、超时、非法装甲板数量不接管；
 * - 目标切换时锁定期足够长，不出现单周期大角度跳变；
 * - 拒绝原因可被上层诊断日志引用。
 */

#ifndef PROFILE_SENTINEL_TARGET_POLICY_H
#define PROFILE_SENTINEL_TARGET_POLICY_H

#include <stdbool.h>
#include <stdint.h>

#include "vision_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 * 目标决策
 *============================================================================*/

typedef enum {
    SENTINEL_TARGET_REJECT = 0,
    SENTINEL_TARGET_ACCEPT,
    SENTINEL_TARGET_HOLD,
} SentinelTargetDecision;

/*============================================================================
 * 拒绝原因 —— 每个值对应一个唯一的二进制位，允许同时报告多个原因
 *============================================================================*/

typedef enum {
    SENTINEL_REJECT_NONE            = 0,
    SENTINEL_REJECT_UNKNOWN_ID      = (1U << 0),
    SENTINEL_REJECT_FRIENDLY_ID     = (1U << 1),
    SENTINEL_REJECT_NOT_TRACKING    = (1U << 2),
    SENTINEL_REJECT_NONFINITE       = (1U << 3),
    SENTINEL_REJECT_TOO_CLOSE       = (1U << 4),
    SENTINEL_REJECT_TOO_FAR         = (1U << 5),
    SENTINEL_REJECT_INVALID_ARMORS  = (1U << 6),
    SENTINEL_REJECT_TIMEOUT         = (1U << 7),
    SENTINEL_REJECT_SWITCH_LOCK     = (1U << 8),
} SentinelRejectReason;

/*============================================================================
 * 策略配置（全编译期常量，零 RAM 开销）
 *============================================================================*/

typedef struct {
    bool enemy_only;
    uint8_t min_armors_num;
    uint8_t max_armors_num;
    float min_distance_m;
    float max_distance_m;
    uint8_t switch_lock_frames;
    uint32_t hold_timeout_ms;
} SentinelTargetPolicyConfig;

/*============================================================================
 * 策略状态（运行时快照）
 *============================================================================*/

typedef struct {
    RmVisionTargetId last_target_id;
    uint8_t stable_count;
    bool locked;
    RmVisionTargetId locked_target_id;
    uint32_t last_accept_ms;
    uint32_t last_frame_ms;
    /*
     * 上一帧的源序号。策略每个控制周期都会被调用，但同一帧可能被重复传入
     * （缓存快照）。stable_count 只能在“真正的下一帧”到达时递增，
     * 因此用 seq 变化而不是调用次数来判定新帧。
     */
    uint16_t last_frame_seq;
    bool have_frame_seq;
    SentinelRejectReason last_reject_reason;
    uint32_t total_accept_count;
    uint32_t total_reject_count;
    uint32_t total_switch_count;
} SentinelTargetPolicyState;

/*============================================================================
 * 接口
 *============================================================================*/

/**
 * @brief 初始化策略状态。首次使用前必须调用。
 */
void SentinelTargetPolicy_Init(SentinelTargetPolicyState *state);

/**
 * @brief 评估本帧目标是否可以接管云台。
 *
 * @param state  策略状态（输入输出，会更新内部计数器）
 * @param config 策略配置（只读）
 * @param target 当前帧已解码且已通过有限值检查的目标
 * @param now_ms 当前单调毫秒
 * @return ACCEPT / REJECT / HOLD
 */
SentinelTargetDecision SentinelTargetPolicy_Evaluate(
    SentinelTargetPolicyState *state,
    const SentinelTargetPolicyConfig *config,
    const RmVisionTarget *target,
    uint32_t now_ms);

/**
 * @brief 将拒绝原因位掩码转换为人类可读字符串（用于日志/诊断）。
 */
const char *SentinelTargetPolicy_RejectString(SentinelRejectReason reason);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_SENTINEL_TARGET_POLICY_H */