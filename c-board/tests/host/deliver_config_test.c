#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "robot_config.h"

#define PI_F 3.14159265358979323846f

static void AssertNear(float actual, float expected, float tolerance)
{
    assert(fabsf(actual - expected) <= tolerance);
}

int main(void)
{
    const float friction_target_rpm =
        fabsf(FRICTION_TARGET_SPEED_RAD_S) * 60.0f / (2.0f * PI_F);
    const float friction_kp_per_rpm =
        FRICTION_SPEED_KP * (2.0f * PI_F / 60.0f);
    const float friction_ramp_ms =
        fabsf(FRICTION_TARGET_SPEED_RAD_S) / FRICTION_SPEED_SLEW_RAD_S_PER_MS;
    const float loader_kp_per_rpm = LOADER_SPEED_KP * 6.0f;
    const float loader_ramp_ms =
        fabsf(LOADER_CONTINUOUS_SPEED_DEG_S) / LOADER_CONTINUOUS_SLEW_PER_MS;

    AssertNear(FRICTION_TARGET_SPEED_RAD_S, -733.0383f, 0.0001f);
    AssertNear(friction_target_rpm, 7000.0f, 0.01f);
    assert(FRICTION_SPEED_SLEW_RAD_S_PER_MS > 0.0f);
    assert(friction_ramp_ms >= 800.0f && friction_ramp_ms <= 1200.0f);

#if ROBOT_PROFILE_SENTINEL
    /* Early cutoff reserves the measured braking coast; tooth geometry stays 40 deg. */
    AssertNear(LOADER_PHASE_WINDOW_STEP_DEG, 32.0f, 0.001f);
    AssertNear(LOADER_OUTPUT_STEP_DEG, 40.0f, 0.001f);
    AssertNear(VISION_FIRE_MECH_DELAY_MS, 40.0f, 0.001f);
    AssertNear(LOADER_ANGLE_STEP, 1440.0f, 0.001f);
    AssertNear(LOADER_CONTINUOUS_DELIVERIES_PER_S, 9.0f, 0.001f);
    AssertNear(LOADER_CONTINUOUS_SPEED_DEG_S, 12960.0f, 0.001f);
    AssertNear(LOADER_CONTINUOUS_SPEED_DEG_S / 6.0f, 2160.0f, 0.001f);
    AssertNear(1000.0f / LOADER_CONTINUOUS_DELIVERIES_PER_S, 111.1111f, 0.001f);
    AssertNear(LOADER_CONTINUOUS_SLEW_PER_MS, 100.0f, 0.001f);
    AssertNear(loader_ramp_ms, 129.6f, 0.001f);
    AssertNear(LOADER_SPEED_MAX_OUT, 6000.0f, 0.001f);
    AssertNear(LOADER_SPEED_I_MAX, 1800.0f, 0.001f);
    /* Full-speed readiness and jam detection retain their configured ratios. */
    AssertNear(friction_target_rpm * FRICTION_READY_COMMAND_RATIO, 6860.0f, 0.01f);
    AssertNear(friction_target_rpm * FRICTION_READY_ERROR_RATIO, 560.0f, 0.01f);
    AssertNear(friction_target_rpm * FRICTION_READY_DROP_ERROR_RATIO, 1750.0f, 0.01f);
    AssertNear(fabsf(LOADER_CONTINUOUS_SPEED_DEG_S) *
                   LOADER_JAM_DETECT_COMMAND_RATIO, 7776.0f, 0.001f);
    AssertNear(LOADER_SPEED_MAX_OUT * LOADER_JAM_OUTPUT_RATIO, 4800.0f, 0.001f);
    /* Recovery bypasses the slew ramp; keep its original speed and duration. */
    AssertNear(LOADER_JAM_REVERSE_SPEED_DEG_S, -7200.0f, 0.001f);
    AssertNear(friction_kp_per_rpm, 10.0f, 0.001f);
    assert(FRICTION_SPEED_KI > 0.0f);
    AssertNear(FRICTION_SPEED_MAX_OUT, 12000.0f, 0.001f);
    assert(VISION_BALLISTIC_COMP_ENABLE == 1U);
    assert(VISION_PHASE_FIRE_GATE_DEFAULT == 1U);
    assert(SENTINEL_AUTO_DELIVER_ENABLED == 0U);
    AssertNear(SENTINEL_FALLBACK_PELLET_SPEED_MPS, 21.1f, 0.001f);
    assert(SENTINEL_FALLBACK_PELLET_SPEED_MPS >= 5.0f &&
           SENTINEL_FALLBACK_PELLET_SPEED_MPS <= 100.0f);
    AssertNear(VISION_BALLISTIC_DEFAULT_SPEED_MPS,
               SENTINEL_FALLBACK_PELLET_SPEED_MPS, 0.001f);
#else
    AssertNear(VISION_PITCH_TRIM_DEFAULT_DEG, 0.0f, 0.001f);
    AssertNear(VISION_YAW_TRIM_DEFAULT_DEG, 0.0f, 0.001f);
    AssertNear(LOADER_ANGLE_STEP, 1620.0f, 0.001f);
    AssertNear(LOADER_CONTINUOUS_DELIVERIES_PER_S, 5.0f, 0.001f);
    AssertNear(LOADER_CONTINUOUS_SPEED_DEG_S, 8100.0f, 0.001f);
    AssertNear(LOADER_CONTINUOUS_SLEW_PER_MS, 10.0f, 0.001f);
    AssertNear(loader_ramp_ms, 810.0f, 0.001f);
    AssertNear(LOADER_SPEED_MAX_OUT, 4000.0f, 0.001f);
    AssertNear(LOADER_SPEED_I_MAX, 1200.0f, 0.001f);
    AssertNear(LOADER_JAM_REVERSE_SPEED_DEG_S, -8100.0f, 0.001f);
    AssertNear(friction_kp_per_rpm, 5.0f, 0.001f);
    AssertNear(FRICTION_SPEED_MAX_OUT, 8000.0f, 0.001f);
    assert(VISION_PHASE_FIRE_GATE_DEFAULT == 0U);
    assert(VISION_BALLISTIC_COMP_ENABLE == 0U);
#endif

    AssertNear(loader_kp_per_rpm, 13.2f, 0.001f);

    assert(FRICTION_READY_ERROR_RATIO <
           FRICTION_READY_DROP_ERROR_RATIO);
    assert(LOADER_SPEED_MAX_OUT <= 10000.0f);
    assert(LOADER_SPEED_KI > 0.0f);
    assert(LOADER_SPEED_I_MAX < LOADER_SPEED_MAX_OUT);
    AssertNear(LOADER_SPEED_I_MAX / LOADER_SPEED_MAX_OUT, 0.30f, 0.001f);
    assert(LOADER_ANGLE_KP > 0.0f);
    assert(LOADER_SINGLE_REF_SLEW_DEG_PER_MS * 1000.0f <= LOADER_ANGLE_MAX_OUT);
    AssertNear(LOADER_JAM_DETECT_COMMAND_RATIO, 0.60f, 0.001f);
    AssertNear(LOADER_JAM_OUTPUT_RATIO, 0.80f, 0.001f);
    AssertNear(LOADER_JAM_SPEED_THRESHOLD_DEG_S, 360.0f, 0.001f);
    assert(LOADER_JAM_SPEED_THRESHOLD_DEG_S <
           fabsf(LOADER_CONTINUOUS_SPEED_DEG_S) * LOADER_JAM_DETECT_COMMAND_RATIO);
    assert(LOADER_JAM_REVERSE_SPEED_DEG_S * LOADER_CONTINUOUS_SPEED_DEG_S < 0.0f);
    assert(fabsf(LOADER_JAM_REVERSE_SPEED_DEG_S) <= fabsf(LOADER_CONTINUOUS_SPEED_DEG_S));
    assert(LOADER_JAM_DETECT_MS == 120U);
    assert(LOADER_JAM_REVERSE_MS == 120U);
    assert(LOADER_JAM_MAX_RETRIES == 2U);

    puts("rm_robot deliver configuration tests passed");
    return 0;
}
