/**
 * @file sentinel_profile.h
 * @brief 哨兵机器人 profile 绑定接口
 *
 * M1-M2：只做编译期验证，不改变已有电机控制算法。
 * M3：接入裁判战斗快照。
 * M4：接入 FireAuthorization 投送控制许可。
 */

#ifndef PROFILE_SENTINEL_PROFILE_H
#define PROFILE_SENTINEL_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

#include "robot_types.h"
#include "sentinel_referee.h"

/*============================================================================
 * 哨兵运行时策略输入/输出（逐步填充）
 *============================================================================*/

typedef struct {
    RobotControlMode_e control_mode;
    uint32_t now_ms;

    /* 视觉状态 */
    bool vision_link_online;
    bool vision_has_target;
    uint8_t vision_target_id;

    /* M3: 裁判战斗快照 */
    RefereeCombatSnapshot combat;

    /* M3: 标定快照 */
    SentinelCalibrationSnapshot calibration;
} SentinelRuntimeInput;

typedef struct {
    bool auto_align_enabled;
    bool auto_deliver_allowed;
    bool spin_enabled;
    uint8_t target_policy; /* 当前阶段固定为 RIVAL_ONLY */
} SentinelRuntimeOutput;

/*============================================================================
 * Profile 接口
 *============================================================================*/

bool SentinelProfile_Init(void);

void SentinelProfile_Update(const SentinelRuntimeInput *input,
                            SentinelRuntimeOutput *output);

#endif /* PROFILE_SENTINEL_PROFILE_H */