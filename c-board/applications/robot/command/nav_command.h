/**
 * @file nav_command.h
 * @brief 上位机 NAV 接管的板级入口
 * @date 2026-12-02
 */

#ifndef ROBOT_NAV_COMMAND_H
#define ROBOT_NAV_COMMAND_H

#include <stdint.h>

#include "robot_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 初始化状态机；必须在控制任务开始前调用。 */
void NavCommand_Init(void);

/**
 * @brief 从视觉链路读取 0xA6 导航帧并执行仲裁。
 *
 * 在 Input_GetData() 之后、Gimbal_Update()/Chassis_Update() 之前调用。
 * 就地更新 input 的 nav_active 与 nav_* 字段，并把接管状态回送给遥测。
 */
void NavCommand_Apply(Input_Data_t *input, uint32_t now_ms);

/**
 * @brief 强制退出 NAV 并锁存。
 *
 * 安全层否决输出（急停、设备/任务健康、初始化失败）时调用。锁存后必须由
 * 操作者把 SB 拨离中位再回中位，NAV 不会随安全条件恢复而自动重新接管。
 */
void NavCommand_ForceDisengage(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_NAV_COMMAND_H */