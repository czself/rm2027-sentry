#include "sentinel_deliver_auth.h"
#include "deliver_trigger.h"
#include "gimbal_antispin.h"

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
        .auto_deliver_switch = true, .target_valid = true, .target_fresh = true,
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
}

int main(void)
{
    TestAdaptiveWindow();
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
    const GimbalAntiSpinConfig spin_config = {1.5f, 1.0f, 2.5f, 0.35f, 0.12f, 0.5f, 18.0f};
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
