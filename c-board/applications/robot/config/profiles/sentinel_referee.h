/**
 * @file sentinel_referee.h
 * @brief 哨兵裁判系统战斗快照适配器
 *
 * 从 MinimalReferee 和 rm_referee 提取哨兵投送控制所需字段，
 * 作为版本化只读快照，不让视觉/投送控制模块直接访问原始协议结构。
 *
 * M3 阶段：只做快照读取；M4 阶段：投送控制许可
 */

#ifndef PROFILE_SENTINEL_REFEREE_H
#define PROFILE_SENTINEL_REFEREE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*============================================================================
 * 战斗快照 —— 裁判数据的一次性只读快照
 *============================================================================*/

typedef struct {
    bool online;
    uint32_t timestamp_ms;
    uint8_t rival_color;          /* 0=红方为敌, 1=蓝方为敌 */
    uint16_t robot_id;
    float pellet_speed_mps;
    bool pellet_speed_valid;
    uint32_t pellet_speed_timestamp_ms; /* Last valid 0x0207, independent of RX. */
    float heat_limit;
    float heat_current;
    uint16_t pellet_remaining;
    bool allow_deliver;           /* 裁判 power_management 允许投送 */
    bool sentry_info_valid;
    uint32_t sentry_info_bits;    /* 0x020D 哨兵自主决策信息 */
} RefereeCombatSnapshot;

/*============================================================================
 * 标定快照 —— 版本化标定参数（M3 占位）
 *============================================================================*/

typedef struct {
    bool valid;
    uint32_t version;
    uint32_t timestamp_ms;
    /* M4 后填充相机到云台/输出口外参等 */
} SentinelCalibrationSnapshot;

/*============================================================================
 * 接口
 *============================================================================*/

/**
 * @brief 从当前裁判数据构造战斗快照。
 *
 * @param out  输出快照
 * @param now_ms 当前单调毫秒
 * @return true 裁判在线，快照有效
 */
bool SentinelReferee_GetCombatSnapshot(RefereeCombatSnapshot *out,
                                       uint32_t now_ms);

/**
 * @brief 获取当前标定快照。
 * M3 返回 valid=false 的占位快照。
 */
void SentinelReferee_GetCalibrationSnapshot(
    SentinelCalibrationSnapshot *out);

#ifdef __cplusplus
}
#endif

#endif /* PROFILE_SENTINEL_REFEREE_H */
