/**
 * @file nav_command_core.c
 * @brief 上位机 NAV 接管的纯逻辑仲裁
 * @date 2026-12-02
 */

#include "nav_command_core.h"

#include <math.h>
#include <string.h>

#include "robot_config.h"

static float NavClamp(float value, float limit)
{
    if (!isfinite(value)) {
        return 0.0f;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

void NavCommand_Reset(NavCommandState *state)
{
    if (state == NULL) {
        return;
    }

    memset(state, 0, sizeof(*state));
}

void NavCommand_Step(NavCommandState *state,
                     const Input_Data_t *input,
                     const RmVisionNav *nav,
                     bool nav_fresh,
                     uint32_t now_ms,
                     Input_Data_t *output)
{
    bool operator_override;
    bool host_request;
    bool conditions;
    float max_translation = CHASSIS_MAX_TRANSLATION_SPEED;
    float max_rotation = CHASSIS_MAX_ROTATION_SPEED_RAD_S;

    if (state == NULL || input == NULL || output == NULL) {
        return;
    }

    *output = *input;
    output->nav_active = 0U;
    output->nav_vx_m_s = 0.0f;
    output->nav_vy_m_s = 0.0f;
    output->nav_wz_rad_s = 0.0f;

    /*
     * NAV 只叠加在 SB 中位(AUTO_ALIGN) 上。离开中位是操作者的明确重新选择，
     * 在这里清除退出锁存；回到中位后需重新满足入口条件才会接管。
     */
    if (input->control_mode != ROBOT_CONTROL_AUTO_ALIGN) {
        state->engaged = 0U;
        state->locked_out = 0U;
        state->conditions_since_ms = 0U;
        return;
    }

    if (state->locked_out != 0U) {
        return;
    }

    operator_override =
        (fabsf(input->chassis_x_intent) > ROBOT_NAV_STICK_OVERRIDE) ||
        (fabsf(input->chassis_y_intent) > ROBOT_NAV_STICK_OVERRIDE) ||
        (fabsf(input->chassis_rotate_intent) > ROBOT_NAV_STICK_OVERRIDE);

    host_request = nav_fresh && (nav != NULL) &&
                   ((nav->flags & RM_VISION_NAV_FLAG_ENABLE) != 0U);

    conditions = (input->online != 0U) &&
                 (input->data_valid != 0U) &&
                 (input->emergency_stop == 0U) &&
                 (input->operator_enable_request != 0U) &&
                 !operator_override && host_request;

    if (!conditions) {
        state->conditions_since_ms = 0U;
        if (state->engaged != 0U) {
            state->engaged = 0U;
            state->locked_out = 1U;
        }
        return;
    }

    if (state->engaged == 0U) {
        if (state->conditions_since_ms == 0U) {
            state->conditions_since_ms = now_ms;
        }
        if ((uint32_t)(now_ms - state->conditions_since_ms) <
            ROBOT_NAV_ENGAGE_STABLE_MS) {
            return;
        }
        state->engaged = 1U;
    }

    output->nav_active = 1U;
    output->nav_vx_m_s = NavClamp(nav->vx, max_translation);
    output->nav_vy_m_s = NavClamp(nav->vy, max_translation);
    output->nav_wz_rad_s = NavClamp(nav->wz, max_rotation);
}