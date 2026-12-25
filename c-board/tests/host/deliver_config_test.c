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

    AssertNear(friction_target_rpm, 7000.0f, 0.01f);
    AssertNear(friction_kp_per_rpm, 5.0f, 0.001f);
    assert(FRICTION_TARGET_SPEED_RAD_S < 0.0f);
    assert(FRICTION_SPEED_SLEW_RAD_S_PER_MS > 0.0f);
    assert(friction_ramp_ms >= 800.0f && friction_ramp_ms <= 1200.0f);
    AssertNear(FRICTION_SPEED_MAX_OUT, 8000.0f, 0.001f);

#if ROBOT_PROFILE_SENTINEL
    assert(VISION_BALLISTIC_COMP_ENABLE == 1U);
    assert(SENTINEL_AUTO_DELIVER_ENABLED == 0U);
    AssertNear(SENTINEL_FALLBACK_PELLET_SPEED_MPS, 19.8f, 0.001f);
    assert(SENTINEL_FALLBACK_PELLET_SPEED_MPS >= 5.0f &&
           SENTINEL_FALLBACK_PELLET_SPEED_MPS <= 100.0f);
    AssertNear(VISION_BALLISTIC_DEFAULT_SPEED_MPS,
               SENTINEL_FALLBACK_PELLET_SPEED_MPS, 0.001f);
#else
    assert(VISION_BALLISTIC_COMP_ENABLE == 0U);
#endif

    AssertNear(LOADER_ANGLE_STEP, 1620.0f, 0.001f);
    AssertNear(LOADER_CONTINUOUS_SPEED_DEG_S, 8100.0f, 0.001f);
    AssertNear(loader_kp_per_rpm, 13.2f, 0.001f);

    assert(FRICTION_READY_ERROR_RATIO <
           FRICTION_READY_DROP_ERROR_RATIO);
    assert(LOADER_SPEED_MAX_OUT <= 10000.0f);
    assert(LOADER_SPEED_KI > 0.0f);
    assert(LOADER_SPEED_I_MAX < LOADER_SPEED_MAX_OUT);
    assert(LOADER_ANGLE_KP > 0.0f);
    assert(LOADER_SINGLE_REF_SLEW_DEG_PER_MS * 1000.0f <= LOADER_ANGLE_MAX_OUT);
    assert(LOADER_JAM_OUTPUT_RATIO > 0.0f &&
           LOADER_JAM_OUTPUT_RATIO <= 1.0f);

    puts("rm_robot deliver configuration tests passed");
    return 0;
}
