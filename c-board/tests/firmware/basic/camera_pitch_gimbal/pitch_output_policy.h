#ifndef PITCH_OUTPUT_POLICY_H
#define PITCH_OUTPUT_POLICY_H

#include <stdbool.h>

#include "pitch_recovery.h"

/*
 * 主循环输出决策（纯函数，可在主机测试）。
 *
 * 优先级：停机条件（SA 下位/遥控/姿态/电机失效）最高；其次是恢复的
 * 速度/保持输出；HOLD 中释放 SB 进入 HANDOFF 时，由已验证的到位状态
 * 直接在 SA 保持上位的情况下交给普通角度环（armed 置位并释放恢复）。
 */
typedef enum {
    PITCH_OUTPUT_STOP = 0,
    PITCH_OUTPUT_NORMAL,         /* 普通角度环 */
    PITCH_OUTPUT_RECOVERY_SPEED, /* 恢复速度环 */
    PITCH_OUTPUT_RECOVERY_HOLD,  /* 恢复以角度环保持 */
} PitchOutputMode;

typedef struct {
    bool armed;            /* 当前普通使能状态 */
    bool sa_up;
    bool remote_ok;
    bool attitude_ok;
    bool motor_online;
    PitchRecoveryState recovery_state;
    PitchRecoveryOutputMode recovery_output;
    float recovery_speed_dps;
    float hold_deg;
} PitchOutputInput;

typedef struct {
    PitchOutputMode mode;
    bool armed;             /* 本周期之后的普通使能状态 */
    bool enabled;           /* 是否允许电机输出 */
    bool release_recovery;  /* 安全交接：接管并释放恢复状态 */
    float reference;        /* SPEED 为角速度，HOLD/HANDOFF 为保持角 */
} PitchOutputDecision;

void PitchOutputDecide(const PitchOutputInput *input,
                       PitchOutputDecision *decision);

/** 只有决策允许且电机命令确实成功提交时才打开全局输出门。 */
bool PitchOutputEnable(bool decision_enabled, bool command_submitted);

#endif