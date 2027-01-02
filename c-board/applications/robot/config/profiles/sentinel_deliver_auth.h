/**
 * @file sentinel_deliver_auth.h
 * @brief 哨兵投送控制授权状态机
 *
 * 评估 7 个独立安全门，产生四级授权：
 *   BLOCKED → TRACKING → ALIGNED → AUTHORIZED
 *
 * 任一条件不满足则降级。AUTHORIZED 是所有门控均通过的必经之路；
 * DELIVER_ADVICE 只是必要条件之一，不能单独驱动供料。
 *
 * 自主投送编译期开关保持关闭（SENTINEL_AUTO_DELIVER_ENABLED=0）；
 * AF 0/1 仅控制操作手触发的相位门控，上电值由 VISION_PHASE_FIRE_GATE_DEFAULT 决定。
 * 实际连发仍由投送层检查自动瞄准模式、SC 连发档与 SD 扳机。
 */

#ifndef PROFILE_SENTINEL_DELIVER_AUTH_H
#define PROFILE_SENTINEL_DELIVER_AUTH_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 * 授权状态
 *============================================================================*/

typedef enum {
    SENTINEL_DELIVER_BLOCKED = 0,   /* 安全门未通过 */
    SENTINEL_DELIVER_TRACKING,      /* 有目标在跟踪 */
    SENTINEL_DELIVER_ALIGNED,         /* 云台已跟随 */
    SENTINEL_DELIVER_AUTHORIZED,    /* 全部条件通过 */
} SentinelFireAuthLevel;

/*============================================================================
 * 拒绝原因位掩码 —— 每一位对应一个独立安全门
 *============================================================================*/

typedef enum {
    SENTINEL_FA_REJECT_EMERGENCY_STOP   = (1U << 0),  /* 急停 */
    SENTINEL_FA_REJECT_MOTOR_UNHEALTHY  = (1U << 1),  /* 电机掉线 */
    SENTINEL_FA_REJECT_SAFETY_NOT_ARMED = (1U << 2),  /* SA 未上电 */
    SENTINEL_FA_REJECT_AUTO_DELIVER_OFF    = (1U << 3),  /* 自动投送开关关闭 */
    SENTINEL_FA_REJECT_NO_TARGET        = (1U << 4),  /* 无有效目标 */
    SENTINEL_FA_REJECT_TARGET_STALE     = (1U << 5),  /* 目标过期 */
    SENTINEL_FA_REJECT_REFEREE_LOCK     = (1U << 6),  /* 裁判禁止投送 */
    SENTINEL_FA_REJECT_HEAT             = (1U << 7),  /* 热量超限 */
    SENTINEL_FA_REJECT_PROJECTILES      = (1U << 8),  /* 剩余发弹量为零 */
    SENTINEL_FA_REJECT_GIMBAL_NOT_ALIGNED = (1U << 9),  /* 云台未跟随 */
    SENTINEL_FA_REJECT_TARGET_SWITCHING = (1U << 10), /* 目标切换锁定中 */
    SENTINEL_FA_REJECT_FRICTION_DROP    = (1U << 11), /* 摩擦轮掉速 */
    SENTINEL_FA_REJECT_DELIVER_ADVICE      = (1U << 12), /* 视觉DELIVER_ADVICE=0 */
} SentinelFireAuthRejectReason;

/*============================================================================
 * 授权输入 —— 所有门控的当前状态
 *
 * 由调用方（gimbal.c）在每个控制周期填充，不从内部读取任何全局状态。
 *============================================================================*/

typedef struct {
    uint32_t now_ms;

    /* 安全门：系统 */
    bool emergency_stop;
    bool motors_healthy;
    bool safety_armed;

    /* 安全门：操作手 */
    bool auto_deliver_switch;      /* 操作手显式打开自动投送 */

    /* 安全门：目标 */
    bool target_valid;          /* 目标策略 ACCEPT 输出 */
    bool target_fresh;          /* 目标年龄 < 阈值 */
    bool target_deliver_advice;    /* 视觉帧 DELIVER_ADVICE 位 */
    bool target_stable;         /* 不在切换锁定中 */

    /* 安全门：云台 */
    bool gimbal_aligned;          /* 角度误差 < 阈值 */

    /* 安全门：裁判 */
    bool referee_allows;        /* 裁判 power_management 允许 */
    bool heat_allows;           /* 热量未超 SENTINEL_HEAT_STOP_RATIO */
    bool pellets_allow;     /* 剩余发弹量 > 0 */

    /* 安全门：摩擦轮 */
    bool friction_ready;        /* 摩擦轮已升速稳定 */

} SentinelFireAuthInput;

/*============================================================================
 * 配置（编译期常量）
 *============================================================================*/

typedef struct {
    float gimbal_yaw_error_deg;       /* 云台 Yaw 跟随误差阈值 (°) */
    float gimbal_pitch_error_deg;      /* 云台 Pitch 跟随误差阈值 (°) */
    uint32_t target_stale_ms;          /* 目标过期时间 (ms) */
} SentinelFireAuthConfig;

/*============================================================================
 * 状态
 *============================================================================*/

typedef struct {
    SentinelFireAuthLevel state;
    SentinelFireAuthRejectReason reject_reason;  /* 当前拒绝原因 */
    SentinelFireAuthRejectReason reject_history; /* 累计拒绝原因 */
    uint32_t authorized_entry_ms;  /* 最近一次进入 AUTHORIZED 的时间 */
    uint32_t authorized_duration;  /* 累计授权时长 (ms) */
    uint32_t last_eval_ms;         /* 最近一次评估时间 */
} SentinelFireAuthState;

/*============================================================================
 * 接口
 *============================================================================*/

/** Geometric half-window in degrees; invalid input returns a finite bound. */
float SentinelFireAuth_AdaptiveErrorLimitDeg(float distance_m, float half_width_m,
                                             float min_deg, float max_deg);

/* Smoothly approach the long-range floor without changing near-range geometry.
 * Smoothstep has zero endpoint slopes, avoiding a threshold jump at either end. */
static inline float SentinelFireAuth_RangeErrorLimitDeg(
    float distance_m, float half_width_m, float min_deg, float max_deg,
    float tighten_start_m, float tighten_end_m)
{
    const float limit = SentinelFireAuth_AdaptiveErrorLimitDeg(
        distance_m, half_width_m, min_deg, max_deg);
    if (!isfinite(tighten_start_m) || !isfinite(tighten_end_m) ||
        tighten_start_m < 0.3f || tighten_end_m <= tighten_start_m ||
        !isfinite(distance_m) || distance_m <= tighten_start_m) {
        return limit;
    }
    if (distance_m >= tighten_end_m) {
        return fminf(limit, min_deg);
    }
    const float t = (distance_m - tighten_start_m) / (tighten_end_m - tighten_start_m);
    const float blend = t * t * (3.0f - 2.0f * t);
    return limit + (fminf(limit, min_deg) - limit) * blend;
}

void SentinelFireAuth_Init(SentinelFireAuthState *state);

SentinelFireAuthLevel SentinelFireAuth_Evaluate(
    SentinelFireAuthState *state,
    const SentinelFireAuthConfig *config,
    const SentinelFireAuthInput *input);

const char *SentinelFireAuth_StateString(SentinelFireAuthLevel s);
const char *SentinelFireAuth_RejectString(SentinelFireAuthRejectReason reason);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_SENTINEL_DELIVER_AUTH_H */
