#include "pitch_recovery.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool FeedbackFresh(const PitchRecoveryInput *input)
{
    return input->imu_valid && input->motor_valid &&
           isfinite(input->pitch_deg) && isfinite(input->rate_dps) &&
           isfinite(input->encoder_deg) &&
           (uint32_t)(input->now_ms - input->imu_ms) <=
               PITCH_RECOVERY_FEEDBACK_MAX_AGE_MS &&
           (uint32_t)(input->now_ms - input->motor_ms) <=
               PITCH_RECOVERY_FEEDBACK_MAX_AGE_MS;
}

static bool EntryAllowed(const PitchRecoveryInput *input, bool new_sample)
{
    return new_sample && input->remote_ok && FeedbackFresh(input) &&
           input->pitch_deg >= PITCH_RECOVERY_ENTRY_MIN_DEG &&
           input->pitch_deg <= PITCH_RECOVERY_ENTRY_MAX_DEG &&
           fabsf(input->rate_dps) <= PITCH_RECOVERY_ENTRY_MAX_RATE_DPS &&
           input->encoder_deg >= PITCH_RECOVERY_MIN_ENCODER_DEG &&
           input->encoder_deg <= PITCH_RECOVERY_MAX_ENCODER_DEG;
}

static void LatchFault(PitchRecovery *recovery, PitchRecoveryFault fault)
{
    recovery->state = PITCH_RECOVERY_FAULT;
    recovery->fault = fault;
}

static void StartRunning(PitchRecovery *recovery, const PitchRecoveryInput *input)
{
    recovery->state = PITCH_RECOVERY_RUNNING;
    recovery->fault = PITCH_RECOVERY_FAULT_NONE;
    recovery->run_start_ms = input->motor_ms;
    recovery->feedback_bad_ms = 0U;
    recovery->duplicate_count = 0U;
    recovery->still_ms = 0U;
    recovery->hold_ok_ms = 0U;
    recovery->progress_ms = 0U;
    recovery->braking = false;
    recovery->still_pitch = input->pitch_deg;
    recovery->still_encoder = input->encoder_deg;
    recovery->progress_pitch = input->pitch_deg;
    recovery->progress_encoder = input->encoder_deg;
}

void PitchSampleTrack(PitchSampleTracker *tracker, uint32_t source_seq,
                      uint32_t now_ms)
{
    if (tracker == NULL) {
        return;
    }
    if (!tracker->seen || source_seq != tracker->seq) {
        tracker->seen = true;
        tracker->seq = source_seq;
        tracker->ms = now_ms;
    }
}

void PitchRecoveryInit(PitchRecovery *recovery)
{
    if (recovery == NULL) {
        return;
    }
    memset(recovery, 0, sizeof(*recovery));
    recovery->state = PITCH_RECOVERY_IDLE;
    recovery->fault = PITCH_RECOVERY_FAULT_NONE;
}

void PitchRecoveryRelease(PitchRecovery *recovery)
{
    if (recovery == NULL) {
        return;
    }
    recovery->state = PITCH_RECOVERY_IDLE;
    recovery->fault = PITCH_RECOVERY_FAULT_NONE;
    recovery->braking = false;
    recovery->hold_ok_ms = 0U;
    recovery->feedback_bad_ms = 0U;
    recovery->duplicate_count = 0U;
}

bool PitchRecoveryOwnsMotor(const PitchRecovery *recovery)
{
    return recovery != NULL &&
           (recovery->state == PITCH_RECOVERY_RUNNING ||
            recovery->state == PITCH_RECOVERY_HOLD ||
            recovery->state == PITCH_RECOVERY_HANDOFF);
}

bool PitchRecoveryBlocksControl(const PitchRecovery *recovery)
{
    return recovery != NULL && recovery->state != PITCH_RECOVERY_IDLE;
}

static bool FeedbackBad(PitchRecovery *recovery, uint32_t call_dt, bool fresh)
{
    if (fresh) {
        recovery->feedback_bad_ms = 0U;
        return false;
    }
    recovery->feedback_bad_ms += call_dt;
    if (recovery->feedback_bad_ms > PITCH_RECOVERY_FEEDBACK_GRACE_MS) {
        LatchFault(recovery, PITCH_RECOVERY_FAULT_FEEDBACK);
        return true;
    }
    return false;
}

static bool RunningStep(PitchRecovery *recovery, const PitchRecoveryInput *input,
                        uint32_t call_dt, uint32_t sample_dt, bool fresh,
                        bool new_sample, PitchRecoveryOutput *output)
{
    if (FeedbackBad(recovery, call_dt, fresh)) {
        return false;
    }
    if (!fresh || !new_sample) {
        /* 反馈暂不可信或不是完整新样本时只发 0 速度，不推进任何计时。 */
        output->mode = PITCH_RECOVERY_OUTPUT_SPEED;
        output->speed_dps = 0.0f;
        return true;
    }

    if (fabsf(input->rate_dps) > PITCH_RECOVERY_MAX_RATE_DPS) {
        LatchFault(recovery, PITCH_RECOVERY_FAULT_SPEED);
        return false;
    }

    if (input->pitch_deg < PITCH_RECOVERY_MIN_PITCH_DEG ||
        input->pitch_deg > PITCH_RECOVERY_MAX_PITCH_DEG ||
        input->encoder_deg < PITCH_RECOVERY_MIN_ENCODER_DEG ||
        input->encoder_deg > PITCH_RECOVERY_MAX_ENCODER_DEG) {
        LatchFault(recovery, PITCH_RECOVERY_FAULT_LIMIT);
        return false;
    }

    if ((uint32_t)(input->motor_ms - recovery->run_start_ms) >
        PITCH_RECOVERY_TIMEOUT_MS) {
        LatchFault(recovery, PITCH_RECOVERY_FAULT_TIMEOUT);
        return false;
    }

    /* 进入 ±2° 后先明确减速到 0，再按实测速度稳定确认交接。 */
    if (fabsf(input->pitch_deg) <= PITCH_RECOVERY_HOLD_BAND_DEG) {
        recovery->braking = true;
    }
    if (recovery->braking) {
        if (fabsf(input->pitch_deg) >
            PITCH_RECOVERY_HOLD_BAND_DEG + PITCH_RECOVERY_HOLD_EXIT_MARGIN_DEG) {
            LatchFault(recovery, PITCH_RECOVERY_FAULT_LIMIT);
            return false;
        }
        if (fabsf(input->pitch_deg) <= PITCH_RECOVERY_HOLD_BAND_DEG &&
            fabsf(input->rate_dps) <= PITCH_RECOVERY_HOLD_RATE_DPS) {
            recovery->hold_ok_ms += sample_dt;
            if (recovery->hold_ok_ms >= PITCH_RECOVERY_HOLD_CONFIRM_MS) {
                recovery->state = PITCH_RECOVERY_HOLD;
                recovery->hold_deg = input->pitch_deg;
                output->mode = PITCH_RECOVERY_OUTPUT_HOLD;
                output->hold_deg = recovery->hold_deg;
                return true;
            }
        } else {
            recovery->hold_ok_ms = 0U;
        }
    } else {
        recovery->hold_ok_ms = 0U;
    }

    if (fabsf(input->pitch_deg - recovery->still_pitch) >=
            PITCH_RECOVERY_PROGRESS_MIN_DEG ||
        fabsf(input->encoder_deg - recovery->still_encoder) >=
            PITCH_RECOVERY_PROGRESS_MIN_DEG) {
        recovery->still_ms = 0U;
        recovery->still_pitch = input->pitch_deg;
        recovery->still_encoder = input->encoder_deg;
    } else {
        recovery->still_ms += sample_dt;
        if (recovery->still_ms > PITCH_RECOVERY_NO_PROGRESS_MS) {
            LatchFault(recovery, PITCH_RECOVERY_FAULT_NO_PROGRESS);
            return false;
        }
    }

    if (!recovery->braking) {
        recovery->progress_ms += sample_dt;
        if (recovery->progress_ms >= PITCH_RECOVERY_PROGRESS_WINDOW_MS) {
            const float pitch_delta = input->pitch_deg - recovery->progress_pitch;
            const float encoder_delta = input->encoder_deg - recovery->progress_encoder;
            if (fabsf(pitch_delta) >= PITCH_RECOVERY_PROGRESS_MIN_DEG) {
                /* 抬头：pitch 减小、编码器增大；比值与只读实测一致。 */
                const float ratio = encoder_delta / -pitch_delta;
                if (pitch_delta >= 0.0f || encoder_delta <= 0.0f ||
                    ratio < PITCH_RECOVERY_ENCODER_RATIO_MIN ||
                    ratio > PITCH_RECOVERY_ENCODER_RATIO_MAX) {
                    LatchFault(recovery, PITCH_RECOVERY_FAULT_DIRECTION);
                    return false;
                }
            } else if (fabsf(encoder_delta) >= PITCH_RECOVERY_PROGRESS_MIN_DEG) {
                LatchFault(recovery, PITCH_RECOVERY_FAULT_DIRECTION);
                return false;
            }
            recovery->progress_ms = 0U;
            recovery->progress_pitch = input->pitch_deg;
            recovery->progress_encoder = input->encoder_deg;
        }
    }

    output->mode = PITCH_RECOVERY_OUTPUT_SPEED;
    output->speed_dps = recovery->braking ? 0.0f : PITCH_RECOVERY_SPEED_DPS;
    return true;
}

static bool HoldStep(PitchRecovery *recovery, const PitchRecoveryInput *input,
                     uint32_t call_dt, bool fresh, PitchRecoveryOutput *output)
{
    if (FeedbackBad(recovery, call_dt, fresh)) {
        return false;
    }
    if (isfinite(input->pitch_deg) && isfinite(input->encoder_deg) &&
        (input->pitch_deg < PITCH_RECOVERY_MIN_PITCH_DEG ||
         input->pitch_deg > PITCH_RECOVERY_MAX_PITCH_DEG ||
         input->encoder_deg < PITCH_RECOVERY_MIN_ENCODER_DEG ||
         input->encoder_deg > PITCH_RECOVERY_MAX_ENCODER_DEG)) {
        LatchFault(recovery, PITCH_RECOVERY_FAULT_LIMIT);
        return false;
    }
    /* HOLD 与 HANDOFF 都使用普通角度环保持当前位姿。 */
    output->mode = PITCH_RECOVERY_OUTPUT_HOLD;
    output->hold_deg = recovery->hold_deg;
    return true;
}

void PitchRecoveryStep(PitchRecovery *recovery,
                       const PitchRecoveryInput *input,
                       PitchRecoveryOutput *output)
{
    if (recovery == NULL || input == NULL || output == NULL) {
        return;
    }
    output->mode = PITCH_RECOVERY_OUTPUT_NONE;
    output->speed_dps = 0.0f;
    output->hold_deg = 0.0f;
    output->output_limit = PITCH_RECOVERY_OUTPUT_LIMIT;

    const bool had_sample = recovery->have_sample;
    const uint32_t call_dt =
        had_sample ? (uint32_t)(input->now_ms - recovery->last_call_ms) : 0U;
    const bool motor_new =
        !had_sample || input->motor_seq != recovery->last_motor_seq;
    const bool imu_new = !had_sample || input->imu_seq != recovery->last_imu_seq;
    const bool new_sample = had_sample && motor_new && imu_new;
    uint32_t sample_dt = 0U;
    if (had_sample && motor_new) {
        sample_dt = (uint32_t)(input->motor_ms - recovery->last_motor_ms);
    }
    recovery->last_call_ms = input->now_ms;
    recovery->last_motor_ms = input->motor_ms;
    recovery->last_motor_seq = input->motor_seq;
    recovery->last_imu_seq = input->imu_seq;
    recovery->have_sample = true;

    /* 上电后必须先观察到 SA 安全位和一次触发释放，才允许触发恢复。 */
    if (input->sa_down) {
        recovery->sa_safe_seen = true;
    }
    if (!input->trigger) {
        recovery->trigger_released = true;
    }

    bool edge = false;
    bool release_edge = false;
    if (motor_new && imu_new) {
        edge = input->trigger && !recovery->trigger_prev;
        release_edge = !input->trigger && recovery->trigger_prev;
        recovery->trigger_prev = input->trigger;
    }

    if (!input->remote_ok &&
        (recovery->state == PITCH_RECOVERY_RUNNING ||
         recovery->state == PITCH_RECOVERY_HOLD ||
         recovery->state == PITCH_RECOVERY_HANDOFF)) {
        LatchFault(recovery, PITCH_RECOVERY_FAULT_FEEDBACK);
    }

    if (input->sa_down) {
        /* SA 下位在 RUNNING / HOLD / HANDOFF 全部立即停止并零输出。 */
        recovery->state = PITCH_RECOVERY_IDLE;
        recovery->fault = PITCH_RECOVERY_FAULT_SA_DOWN;
        return;
    }

    /* 到位后释放 SB：明确、独立地把保持交给普通角度环；SA 保持上位。 */
    if (release_edge && recovery->state == PITCH_RECOVERY_HOLD) {
        recovery->state = PITCH_RECOVERY_HANDOFF;
        recovery->fault = PITCH_RECOVERY_FAULT_NONE;
    }

    if (edge && recovery->trigger_released && recovery->sa_safe_seen &&
        input->remote_ok && new_sample &&
        (recovery->state == PITCH_RECOVERY_IDLE ||
         recovery->state == PITCH_RECOVERY_FAULT) &&
        EntryAllowed(input, new_sample)) {
        StartRunning(recovery, input);
    }

    if (recovery->state == PITCH_RECOVERY_IDLE ||
        recovery->state == PITCH_RECOVERY_FAULT) {
        return;
    }

    if (!new_sample) {
        ++recovery->duplicate_count;
        if (recovery->duplicate_count > PITCH_RECOVERY_DUPLICATE_LIMIT) {
            LatchFault(recovery, PITCH_RECOVERY_FAULT_FEEDBACK);
            return;
        }
    } else {
        recovery->duplicate_count = 0U;
    }

    const bool fresh = new_sample && FeedbackFresh(input);
    if (recovery->state == PITCH_RECOVERY_RUNNING) {
        (void)RunningStep(recovery, input, call_dt, sample_dt, fresh, new_sample,
                          output);
    } else {
        (void)HoldStep(recovery, input, call_dt, fresh, output);
    }
    if (recovery->state == PITCH_RECOVERY_FAULT) {
        output->mode = PITCH_RECOVERY_OUTPUT_NONE;
        output->speed_dps = 0.0f;
        output->hold_deg = 0.0f;
    }
}