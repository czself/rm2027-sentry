#include "sentinel_deliver_auth.h"
#include "deliver_trigger.h"
#include "gimbal_antispin.h"
#include "robot_config.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(v) do { if (!(v)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #v); exit(1); \
} } while (0)

static const SentinelFireAuthConfig config = {2.0f, 2.0f, 200U};

static SentinelFireAuthInput Ready(void)
{
    return (SentinelFireAuthInput){
        .now_ms = 100U, .motors_healthy = true, .safety_armed = true,
        .auto_deliver_switch = (VISION_PHASE_FIRE_GATE_DEFAULT != 0U),
        .target_valid = true, .target_fresh = true,
        .target_deliver_advice = true, .target_stable = true,
        .gimbal_aligned = true, .referee_allows = true, .heat_allows = true,
        .pellets_allow = true, .friction_ready = true,
    };
}

static void TestAdaptiveWindow(void)
{
    const float distances[] = {1.5f, 2.3f, 4.0f, 5.0f};
    const float expected[] = {1.9092f, 1.2454f, 0.7162f, 0.5729f};
    for (size_t i = 0; i < sizeof(distances) / sizeof(distances[0]); ++i) {
        float yaw = SentinelFireAuth_AdaptiveErrorLimitDeg(distances[i], 0.05f, 0.55f, 2.0f);
        float pitch = SentinelFireAuth_AdaptiveErrorLimitDeg(distances[i], 0.045f, 0.55f, 2.0f);
        CHECK(fabsf(yaw - expected[i]) < 0.001f);
        CHECK(pitch <= yaw && pitch >= 0.55f);
        SentinelFireAuthInput input = Ready();
        SentinelFireAuthState state;
        SentinelFireAuth_Init(&state);
        input.gimbal_aligned = fabsf(1.0f) <= yaw;
        CHECK((SentinelFireAuth_Evaluate(&state, &config, &input) ==
               SENTINEL_DELIVER_AUTHORIZED) == (distances[i] < 4.0f));
    }
    CHECK(SentinelFireAuth_AdaptiveErrorLimitDeg(0.3f, 0.05f, 0.55f, 2.0f) == 2.0f);
    CHECK(SentinelFireAuth_AdaptiveErrorLimitDeg(100.0f, 0.05f, 0.55f, 2.0f) == 0.55f);
    const float invalid[] = {0.0f, -1.0f, 0.29f, NAN, INFINITY};
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        CHECK(SentinelFireAuth_AdaptiveErrorLimitDeg(invalid[i], 0.05f, 0.55f, 2.0f) == 0.55f);
    }
    CHECK(SentinelFireAuth_AdaptiveErrorLimitDeg(2.0f, NAN, 0.55f, 2.0f) == 0.55f);
    CHECK(SentinelFireAuth_AdaptiveErrorLimitDeg(2.0f, -0.05f, 0.55f, 2.0f) == 0.55f);
    CHECK(SentinelFireAuth_AdaptiveErrorLimitDeg(2.0f, 0.05f, 2.0f, 0.55f) == 2.0f);
    CHECK(isfinite(SentinelFireAuth_AdaptiveErrorLimitDeg(2.0f, 0.05f, NAN, NAN)));

    const float floor = SENTINEL_FA_ALIGNMENT_FLOOR_DEG;
    CHECK(floor == 0.35f);
    const float ranges[] = {1.5f, 2.3f, 4.0f, 5.0f, 5.5f, 6.0f, 6.5f, 8.0f};
    float previous_yaw = 3.0f, previous_pitch = 3.0f;
    for (size_t i = 0; i < sizeof(ranges) / sizeof(ranges[0]); ++i) {
        const float yaw = SentinelFireAuth_RangeErrorLimitDeg(ranges[i], 0.050f,
            floor, SENTINEL_FA_GIMBAL_YAW_ERROR_DEG,
            SENTINEL_FA_TIGHTEN_START_M, SENTINEL_FA_TIGHTEN_END_M);
        const float pitch = SentinelFireAuth_RangeErrorLimitDeg(ranges[i], 0.045f,
            floor, SENTINEL_FA_GIMBAL_PITCH_ERROR_DEG,
            SENTINEL_FA_TIGHTEN_START_M, SENTINEL_FA_TIGHTEN_END_M);
        CHECK(yaw >= floor && pitch >= floor && pitch <= yaw);
        CHECK(yaw <= previous_yaw && pitch <= previous_pitch);
        if (ranges[i] <= 5.0f) {
            CHECK(yaw == SentinelFireAuth_AdaptiveErrorLimitDeg(ranges[i], 0.050f, floor, 2));
            CHECK(pitch == SentinelFireAuth_AdaptiveErrorLimitDeg(ranges[i], 0.045f, floor, 2));
        }
        if (ranges[i] >= 6.5f) { CHECK(yaw == floor && pitch == floor); }
        previous_yaw = yaw; previous_pitch = pitch;
    }
    const float lateral_6_5_m = 6.5f * tanf(floor * 0.01745329251994329577f);
    const float plate_35_deg_budget = 0.0675f * cosf(35 * 0.01745329251994329577f) - 0.0085f;
    CHECK(lateral_6_5_m < 0.040f && lateral_6_5_m < plate_35_deg_budget);
    CHECK(Gimbal_ReferenceAligned((GimbalAimReference){0.35f, 0.35f}, true,
        0, 0, -13, 16.5f, floor, floor));
    CHECK(!Gimbal_ReferenceAligned((GimbalAimReference){0.36f, 0}, true,
        0, 0, -13, 16.5f, floor, floor));
    for (unsigned i = 0U; i < 2U; ++i) {
        const float edge = i == 0U ? 5.0f : 6.5f;
        const float left = SentinelFireAuth_RangeErrorLimitDeg(edge - 0.0001f,
            0.05f, floor, 2, 5, 6.5f);
        const float right = SentinelFireAuth_RangeErrorLimitDeg(edge + 0.0001f,
            0.05f, floor, 2, 5, 6.5f);
        CHECK(fabsf(left - right) < 0.0001f);
    }
}

static void TestUnclampedSolvedReference(void)
{
    SentinelFireAuthState state;
    SentinelFireAuth_Init(&state);
    const GimbalAimReference requests[] = {
        {0.0f, -13.01f}, {0.0f, 16.51f}, {5.0f, 0.0f}, {NAN, 0.0f},
    };
    const float measured_pitch[] = {-13.0f, 16.5f, 0.0f, 0.0f};
    for (size_t i = 0U; i < sizeof(requests) / sizeof(requests[0]); ++i) {
        SentinelFireAuthInput input = Ready();
        input.gimbal_aligned = Gimbal_ReferenceAligned(requests[i], true,
            0.0f, measured_pitch[i], -13.0f, 16.5f, 2.0f, 2.0f);
        CHECK(!input.gimbal_aligned);
        CHECK(SentinelFireAuth_Evaluate(&state, &config, &input) != SENTINEL_DELIVER_AUTHORIZED);
    }
    CHECK(Gimbal_ReferenceAligned((GimbalAimReference){0, -13}, true,
        0, -13, -13, 16.5f, 2, 2));
    CHECK(Gimbal_ReferenceAligned((GimbalAimReference){0, 16.5f}, true,
        0, 16.5f, -13, 16.5f, 2, 2));
    const GimbalBallisticSolution bad[] = {
        Gimbal_BallisticSolve(0, 0, 0, 0, 0, 15, 0, 15, 0),
        Gimbal_BallisticSolve(3, 0, 0, 0, 0, 15, 0, 0.1f, 0),
        /* Valid inputs, unreachable trajectory: iteration does not converge. */
        Gimbal_BallisticSolve(10, 0, 0, 0, 0, 5, 0, 90, 0),
    };
    CHECK(!bad[0].valid && bad[1].clamped && !bad[2].valid);
    for (size_t i = 0U; i < sizeof(bad) / sizeof(bad[0]); ++i) {
        SentinelFireAuthInput input = Ready();
        input.gimbal_aligned = Gimbal_ReferenceAligned((GimbalAimReference){0, 0},
            bad[i].valid && !bad[i].clamped, 0, 0, -13, 16.5f, 2, 2);
        CHECK(!input.gimbal_aligned);
        CHECK(SentinelFireAuth_Evaluate(&state, &config, &input) != SENTINEL_DELIVER_AUTHORIZED);
    }
}

int main(void)
{
    CHECK(VISION_PHASE_FIRE_GATE_DEFAULT == 1U);
    CHECK(SENTINEL_AUTO_DELIVER_ENABLED == 0U);
    TestAdaptiveWindow();
    TestUnclampedSolvedReference();
    SentinelFireAuthState state;
    SentinelFireAuth_Init(&state);
    CHECK(state.state == SENTINEL_DELIVER_BLOCKED);
    SentinelFireAuthInput input = Ready();
    CHECK(SentinelFireAuth_Evaluate(&state, &config, &input) == SENTINEL_DELIVER_AUTHORIZED);
    CHECK(Deliver_ContinuousRequested(true, true, true, true,
          state.state == SENTINEL_DELIVER_AUTHORIZED));
    const size_t required[] = {
        offsetof(SentinelFireAuthInput, motors_healthy),
        offsetof(SentinelFireAuthInput, safety_armed),
        offsetof(SentinelFireAuthInput, auto_deliver_switch),
        offsetof(SentinelFireAuthInput, target_valid),
        offsetof(SentinelFireAuthInput, target_fresh),
        offsetof(SentinelFireAuthInput, target_stable),
        offsetof(SentinelFireAuthInput, referee_allows),
        offsetof(SentinelFireAuthInput, heat_allows),
        offsetof(SentinelFireAuthInput, pellets_allow),
        offsetof(SentinelFireAuthInput, friction_ready),
        offsetof(SentinelFireAuthInput, gimbal_aligned),
        offsetof(SentinelFireAuthInput, target_deliver_advice),
    };
    for (size_t i = 0; i < sizeof(required) / sizeof(required[0]); ++i) {
        input = Ready();
        *(bool *)((unsigned char *)&input + required[i]) = false;
        CHECK(SentinelFireAuth_Evaluate(&state, &config, &input) != SENTINEL_DELIVER_AUTHORIZED);
        CHECK(!Deliver_ContinuousRequested(true, true, true, true,
               state.state == SENTINEL_DELIVER_AUTHORIZED));
    }
    input = Ready(); input.emergency_stop = true;
    CHECK(SentinelFireAuth_Evaluate(&state, &config, &input) == SENTINEL_DELIVER_BLOCKED);
    CHECK(!Deliver_ContinuousRequested(true, false, true, true, true)); /* SD released */
    CHECK(!Deliver_ContinuousRequested(false, true, true, true, true)); /* SC not continuous */
    CHECK(Deliver_ContinuousRequested(true, true, false, true, false)); /* manual Follow */
    CHECK(Deliver_ContinuousRequested(true, true, true, false, false)); /* AF0 legacy manual */
    CHECK(!Deliver_ContinuousRequested(false, true, false, true, true)); /* manual single unchanged */

    /* The phase window is a necessary gate even when the host advises fire. */
    const GimbalAntiSpinConfig spin_config = {
        1.5f, 1.0f, 2.5f, GIMBAL_ANTISPIN_MAX_PREDICT_S, 0.12f, 0.5f, 18.0f, 0.0f};
    GimbalAntiSpinState spin;
    GimbalAntiSpin_Reset(&spin);
    GimbalAntiSpinResult aim;
    GimbalAntiSpin_Solve(&spin, &spin_config, 1U, 3U, 4U,
        2.3f, 0.0f, 0.1f, 0.6f, 0.0f, 0.0f, 0.0f, 8.0f,
        0.176f, 0.176f, 0.0f, 0.0f, 0.0f, 0.0f, &aim);
    CHECK(aim.center_locked && !aim.fire_window_ok);
    input = Ready(); input.target_deliver_advice = aim.fire_window_ok;
    CHECK(SentinelFireAuth_Evaluate(&state, &config, &input) == SENTINEL_DELIVER_ALIGNED);
    CHECK(!Deliver_ContinuousRequested(true, true, true, true,
           state.state == SENTINEL_DELIVER_AUTHORIZED));
    SentinelFireAuth_Init(&state);
    CHECK(state.state == SENTINEL_DELIVER_BLOCKED);
    puts("PASS: SentinelFireAuth gates, phase window, operator controls, and manual bypass");
    return 0;
}
