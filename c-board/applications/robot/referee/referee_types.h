/**
 * @file minimal_referee_types.h
 * @brief 最小裁判数据类型
 */

#ifndef ROBOT_REFEREE_TYPES_H
#define ROBOT_REFEREE_TYPES_H

#include <stdint.h>

typedef struct {
    uint8_t online;
    uint16_t robot_id;
    uint8_t robot_color;          /* 0=红 1=蓝，取自 robot_id>10 */
    uint16_t chassis_power_limit;
    uint16_t delivery_heat_limit;
    uint16_t delivery_heat;
    uint16_t allowance_17mm;
    float deliver_initial_speed;
    uint8_t power_management_chassis_output;
    uint8_t power_management_delivery_output;
} MinimalRefereeData_t;

#endif /* ROBOT_REFEREE_TYPES_H */