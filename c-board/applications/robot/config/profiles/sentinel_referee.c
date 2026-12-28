/**
 * @file sentinel_referee.c
 * @brief 哨兵裁判快照适配器实现
 */

#include "sentinel_referee.h"

#include <string.h>

#include "referee.h"
#include "robot_config.h"
#include <math.h>

/*============================================================================
 * 实现
 *============================================================================*/

bool SentinelReferee_GetCombatSnapshot(RefereeCombatSnapshot *out,
                                       uint32_t now_ms)
{
    if (out == NULL) {
        return false;
    }

    memset(out, 0, sizeof(*out));

    const MinimalRefereeData_t *ref = MinimalReferee_GetData();
    const MinimalRefereeFreshness *freshness = MinimalReferee_GetFreshness();
    if (ref == NULL || ref->online == 0U || freshness->rx_received == 0U ||
        (uint32_t)(now_ms - freshness->last_rx_ms) > SENTINEL_REFEREE_STALE_MS) {
        return false;
    }

    out->online      = true;
    out->timestamp_ms = freshness->last_rx_ms;
    out->robot_id    = ref->robot_id;

    /*
     * 目标颜色：本车颜色取反。
     * 裁判 robot_color: 0=红 1=蓝
     * 视觉帧 target_id 目前无法区分队伍（后续接 0x020D 或图形化 UI 获取）。
     * 此处仅提供颜色信息给上层诊断，不做目标筛选。
     */
    out->rival_color = (ref->robot_color == 0U) ? 1U : 0U;

    out->pellet_speed_timestamp_ms = freshness->last_shoot_ms;
    out->pellet_speed_valid = freshness->shoot_received != 0U &&
        (uint32_t)(now_ms - freshness->last_shoot_ms) <= SENTINEL_REFEREE_STALE_MS &&
        isfinite(ref->deliver_initial_speed) && ref->deliver_initial_speed >= 5.0f &&
        ref->deliver_initial_speed <= 100.0f;
    out->pellet_speed_mps = out->pellet_speed_valid ? ref->deliver_initial_speed : 0.0f;
    out->heat_limit           = (float)ref->delivery_heat_limit;
    out->heat_current         = (float)ref->delivery_heat;
    out->pellet_remaining = ref->allowance_17mm;
    out->allow_deliver          = (MinimalReferee_AllowShoot() != 0U);

    /*
     * 0x020D 哨兵自主决策信息暂未映射，
     * 上层仅通过 sentry_info_valid 判断该数据是否可用。
     */
    out->sentry_info_valid = false;
    out->sentry_info_bits  = 0U;

    return true;
}

void SentinelReferee_GetCalibrationSnapshot(
    SentinelCalibrationSnapshot *out)
{
    if (out == NULL) {
        return;
    }

    memset(out, 0, sizeof(*out));
    /* M3: 标定快照占位，M4 后接入版本化标定文件 */
    out->valid = false;
}
