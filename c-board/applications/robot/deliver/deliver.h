/**
 * @file deliver.h
 * @brief 投送控制模块
 */

#ifndef ROBOT_DELIVER_H
#define ROBOT_DELIVER_H

#include <stdbool.h>

#include "dji_motor.h"
#include "robot_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 * 投送状态枚举
 *============================================================================*/
typedef enum {
    DELIVER_OFF = 0,          // 关闭
    DELIVER_FRICTION_ON,      // 仅摩擦轮
    DELIVER_SINGLE,           // 单发
    DELIVER_CONTINUOUS,       // 连发
} ShootState_e;

typedef enum {
    DELIVER_MOTOR_LOADER = 0,
    DELIVER_MOTOR_FRICTION_LEFT,
    DELIVER_MOTOR_FRICTION_RIGHT,
} ShootMotor_e;

typedef enum {
    DELIVER_LOADER_JAM_IDLE = 0,
    DELIVER_LOADER_JAM_REVERSING,
    DELIVER_LOADER_JAM_LOCKED,
} ShootLoaderJamState_e;

typedef struct {
    RobotFireMode_e input_deliver_mode;
    uint8_t deliver_trigger_down;
    uint8_t deliver_trigger_pressed;
    uint8_t single_trigger_consumed;
    uint32_t single_trigger_activation_count;
    ShootState_e deliver_state;
    uint8_t friction_ready;
    uint8_t single_active;
    uint8_t pending_deliveries;
    uint32_t single_start_count;
    uint32_t single_timeout_count;
    ShootLoaderJamState_e loader_jam_state;
    uint8_t loader_jam_retry_count;
    uint32_t loader_jam_fault_count;
} ShootTuningSnapshot;

/**
 * @brief 投送初始化
 */
bool Deliver_Init(void);

/**
 * @brief 投送更新
 * @param input 输入数据
 */
void Deliver_Update(Input_Data_t *input);

/**
 * @brief 调参串口请求一次单发，成功入队返回 true。停机清空队列。
 */
bool Deliver_RequestDebugSingleShot(void);

/** Request one bench shot only while armed, friction-ready and idle. */
bool Deliver_RequestBenchSingleShot(void);

/**
 * @brief 投送停止
 */
void Deliver_Stop(void);
bool Deliver_IsHealthy(void);
ShootState_e Deliver_GetState(void);
float Deliver_GetLoaderRef(void);
float Deliver_GetLoaderFeedback(void);
uint8_t Deliver_IsSingleActive(void);
uint8_t Deliver_GetPendingDeliveries(void);
bool Deliver_GetTuningSnapshot(ShootTuningSnapshot *snapshot);
bool Deliver_GetMotorTuningSnapshot(ShootMotor_e selection,
                                  DJIMotorTuningSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_DELIVER_H */
