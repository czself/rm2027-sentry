#include "pitch_output_policy.h"

#include <stddef.h>

bool PitchOutputEnable(bool decision_enabled, bool command_submitted)
{
    return decision_enabled && command_submitted;
}

void PitchOutputDecide(const PitchOutputInput *input,
                       PitchOutputDecision *decision)
{
    if (input == NULL || decision == NULL) {
        return;
    }

    decision->mode = PITCH_OUTPUT_STOP;
    decision->armed = false;
    decision->enabled = false;
    decision->release_recovery = false;
    decision->reference = 0.0f;

    /* 停机优先：任一安全条件失效都零输出，SA 下位不会被恢复状态绕过。 */
    if (!input->sa_up || !input->remote_ok || !input->attitude_ok ||
        !input->motor_online) {
        return;
    }

    if (input->recovery_output == PITCH_RECOVERY_OUTPUT_SPEED) {
        decision->mode = PITCH_OUTPUT_RECOVERY_SPEED;
        decision->enabled = true;
        decision->reference = input->recovery_speed_dps;
        return;
    }

    if (input->recovery_output == PITCH_RECOVERY_OUTPUT_HOLD) {
        if (input->recovery_state == PITCH_RECOVERY_HANDOFF) {
            /* 到位后释放 SB：SA 保持上位，直接交给普通角度环。 */
            decision->mode = PITCH_OUTPUT_NORMAL;
            decision->armed = true;
            decision->enabled = true;
            decision->release_recovery = true;
            decision->reference = input->hold_deg;
            return;
        }
        decision->mode = PITCH_OUTPUT_RECOVERY_HOLD;
        decision->enabled = true;
        decision->reference = input->hold_deg;
        return;
    }

    if (input->armed) {
        decision->mode = PITCH_OUTPUT_NORMAL;
        decision->armed = true;
        decision->enabled = true;
        /* reference 由普通角度环参考继续决定。 */
    }
}