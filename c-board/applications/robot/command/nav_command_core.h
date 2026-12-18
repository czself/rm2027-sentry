/**
 * @file nav_command_core.h
 * @brief 上位机 NAV 接管的纯逻辑仲裁（不依赖 HAL/ROS，可主机测试）
 * @date 2026-12-02
 *
 * 入口条件（全部满足）：
 * - 遥控 SB 中位，即 ROBOT_CONTROL_AUTO_ALIGN（哨兵自动跟随 + 底盘自主）；
 * - SA 在使能位（operator_enable_request=1）；
 * - 遥控链路在线、数据有效、无急停；
 * - 左摇杆与旋转意图都在死区内（操作者未接管）；
 * - 收到新鲜且 ENABLE=1 的 0xA6 导航帧。
 *
 * 退出策略：
 * - 任一条件失效立即退出；
 * - 退出后锁存，必须把 SB 拨离中位再回中位才能重新进入，
 *   防止链路恢复或操作者松手后自主运动意外恢复。
 */

#ifndef ROBOT_NAV_COMMAND_CORE_H
#define ROBOT_NAV_COMMAND_CORE_H

#include <stdbool.h>
#include <stdint.h>

#include "robot_types.h"
#include "vision_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t engaged;             /* 1=当前 NAV 已接管底盘 */
    uint8_t locked_out;          /* 1=退出后锁存，等待 SB 拨离中位 */
    uint32_t conditions_since_ms; /* 入口去抖起点，0 表示未开始 */
} NavCommandState;

/** @brief 清零状态机（上电/测试用）。 */
void NavCommand_Reset(NavCommandState *state);

/**
 * @brief 执行一步 NAV 仲裁。
 *
 * @param state   状态机；不可为 NULL
 * @param input   遥控/安全输入；不修改
 * @param nav     最新导航速度；nav_fresh=false 时可为 NULL
 * @param nav_fresh 0xA6 帧是否仍在新鲜窗口内
 * @param now_ms  单调毫秒
 * @param output  输出为 input 的副本，再填写 nav_active / nav_* 字段
 */
void NavCommand_Step(NavCommandState *state,
                     const Input_Data_t *input,
                     const RmVisionNav *nav,
                     bool nav_fresh,
                     uint32_t now_ms,
                     Input_Data_t *output);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NAV_COMMAND_CORE_H */