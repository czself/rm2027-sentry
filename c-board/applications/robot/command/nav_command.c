/**
 * @file nav_command.c
 * @brief 上位机 NAV 接管的板级入口实现
 * @date 2026-12-02
 */

#include "nav_command.h"

#include <stddef.h>

#include "robot_config.h"
#include "nav_command_core.h"
#include "vision_link.h"

static NavCommandState nav_state;

void NavCommand_Init(void)
{
    NavCommand_Reset(&nav_state);
}

void NavCommand_Apply(Input_Data_t *input, uint32_t now_ms)
{
    RmVisionNav nav;
    Input_Data_t output;
    bool nav_fresh;

    if (input == NULL) {
        return;
    }

#if ROBOT_NAV_ENABLE
    nav_fresh = RmVisionLink_GetNav(&nav, now_ms);
    NavCommand_Step(&nav_state, input,
                    nav_fresh ? &nav : NULL, nav_fresh,
                    now_ms, &output);
    *input = output;
    RmVisionLink_SetNavActive(output.nav_active != 0U);
#else
    (void)now_ms;
    input->nav_active = 0U;
    input->nav_vx_m_s = 0.0f;
    input->nav_vy_m_s = 0.0f;
    input->nav_wz_rad_s = 0.0f;
    RmVisionLink_SetNavActive(false);
#endif
}

void NavCommand_ForceDisengage(void)
{
    /*
     * 只有已经接管时才锁存。安全层在上电/未使能阶段会每周期调用本函数；
     * 若在未接管时也锁存，操作者正常上电后还要多拨一次 SB 才能用 NAV。
     */
    if (nav_state.engaged != 0U) {
        nav_state.engaged = 0U;
        nav_state.locked_out = 1U;
    }
    nav_state.conditions_since_ms = 0U;
    RmVisionLink_SetNavActive(false);
}