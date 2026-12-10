/**
 * @file sentinel_referee.h
 * @brief 哨兵裁判系统战斗快照适配器
 *
 * 从 MinimalReferee 和 rm_referee 提取哨兵火控所需字段，
 * 作为版本化只读快照，不让视觉/火控模块直接访问原始协议结构。
 *
 * M3 阶段：只做快照读取；M4 阶段：火控许可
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
    uint8_t enemy_color;          /* 0=红方为敌, 1=蓝方为敌 */
    uint16_t robot_id;
    float bullet_speed_mps;
    float heat_limit;
    float heat_current;
    uint16_t projectile_remaining;
    bool allow_shoot;           /* 裁判 power_management 允许射击 */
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
    /* M4 后填充相机到云台/枪口外参等 */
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