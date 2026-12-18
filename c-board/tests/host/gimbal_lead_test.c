#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gimbal_lead.h"

static unsigned checks;
static unsigned failures;

#define CHECK(condition)                                                       \
    do {                                                                       \
        checks++;                                                              \
        if (!(condition)) {                                                    \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,            \
                    #condition);                                               \
            failures++;                                                        \
        }                                                                      \
    } while (false)

static bool Near(float actual, float expected, float tolerance)
{
    return fabsf(actual - expected) <= tolerance;
}

static GimbalTargetLeadConfig DefaultConfig(void)
{
    const GimbalTargetLeadConfig cfg = {
        .min_dt_ms = 5U,
        .max_dt_ms = 120U,
        .max_jump_deg = 6.0f,
        .vel_lpf_alpha = 0.30f,
        .vel_deadband_deg_s = 2.5f,
        .max_vel_yaw_deg_s = 150.0f,
        .max_vel_pitch_deg_s = 90.0f,
        .max_lead_yaw_deg = 8.0f,
        .max_lead_pitch_deg = 5.0f,
        .max_extrap_s = 0.050f,
    };
    return cfg;
}

static GimbalTargetLeadState MovingState(const GimbalTargetLeadConfig *cfg)
{
    GimbalTargetLeadState state;
    GimbalTargetLead_Reset(&state);
    CHECK(!GimbalTargetLead_Update(&state, cfg, 100U, 0.0f, 0.0f));
    CHECK(GimbalTargetLead_Update(&state, cfg, 120U, 0.6f, -0.3f));
    return state;
}

static void CheckZeroLead(const GimbalTargetLeadState *state,
                          const GimbalTargetLeadConfig *cfg)
{
    float yaw = 9.0f, pitch = 9.0f;
    GimbalTargetLead_ComputeOffsetDeg(state, cfg, 0.045f, &yaw, &pitch);
    CHECK(yaw == 0.0f && pitch == 0.0f);
}

static void CheckSameState(const GimbalTargetLeadState *actual,
                           const GimbalTargetLeadState *expected)
{
    CHECK(actual->has_sample == expected->has_sample);
    CHECK(actual->vel_valid == expected->vel_valid);
    CHECK(actual->last_ms == expected->last_ms);
    CHECK(actual->last_yaw_deg == expected->last_yaw_deg);
    CHECK(actual->last_pitch_deg == expected->last_pitch_deg);
    CHECK(actual->vel_yaw_deg_s == expected->vel_yaw_deg_s);
    CHECK(actual->vel_pitch_deg_s == expected->vel_pitch_deg_s);
}

static void CheckStationaryAndMotion(void)
{
    const GimbalTargetLeadConfig cfg = DefaultConfig();
    GimbalTargetLeadState state;
    const float jitter[] = {0.0f, 0.02f, 0.04f, 0.02f, 0.0f, -0.02f, -0.04f, -0.02f};
    uint32_t now_ms = 0U;
    float yaw, pitch;

    GimbalTargetLead_Reset(&state);
    CHECK(!state.has_sample && !state.vel_valid);
    CheckZeroLead(&state, &cfg);
    /* Amplitude <0.05 deg; adjacent 60Hz jitter is below 2.5 deg/s. */
    for (unsigned i = 0U; i < 120U; i++) {
        now_ms += i % 3U == 0U ? 16U : 17U;
        (void)GimbalTargetLead_Update(&state, &cfg, now_ms,
                                     720.0f + jitter[i % 8U],
                                     6.24f - jitter[i % 8U]);
        CheckZeroLead(&state, &cfg);
    }

    GimbalTargetLead_Reset(&state);
    now_ms = 1000U;
    CHECK(!GimbalTargetLead_Update(&state, &cfg, now_ms, 179.0f, 6.24f));
    const uint32_t start_ms = now_ms;
    for (unsigned i = 0U; i < 120U; i++) {
        now_ms += i % 3U == 0U ? 16U : 17U;
        const float elapsed_s = (float)(now_ms - start_ms) * 0.001f;
        CHECK(GimbalTargetLead_Update(&state, &cfg, now_ms,
                                       179.0f + 30.0f * elapsed_s,
                                       6.24f - 15.0f * elapsed_s));
    }
    CHECK(state.last_yaw_deg > 180.0f); /* Continuous world yaw, no wrapping. */
    CHECK(Near(state.vel_yaw_deg_s, 30.0f, 0.003f));
    CHECK(Near(state.vel_pitch_deg_s, -15.0f, 0.003f));
    GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, 0.045f, &yaw, &pitch);
    CHECK(Near(yaw, 1.35f, 0.0002f));
    CHECK(Near(pitch, -0.675f, 0.0002f));
    /* Prediction with flight time is intentionally longer than max_extrap_s. */
    GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, 0.245f, &yaw, &pitch);
    CHECK(Near(yaw, 7.35f, 0.001f));
    CHECK(Near(pitch, -3.675f, 0.001f));
    GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, cfg.max_extrap_s, &yaw, &pitch);
    CHECK(Near(yaw, 1.5f, 0.0002f));
    CHECK(Near(pitch, -0.75f, 0.0002f));
}

static void CheckDiscontinuities(void)
{
    const GimbalTargetLeadConfig cfg = DefaultConfig();
    GimbalTargetLeadState state = MovingState(&cfg);
    CHECK(!GimbalTargetLead_Update(&state, &cfg, 137U, 15.6f, -0.3f));
    CHECK(state.has_sample && !state.vel_valid && state.last_ms == 137U);
    CHECK(state.last_yaw_deg == 15.6f && state.vel_yaw_deg_s == 0.0f);
    CheckZeroLead(&state, &cfg);

    state = MovingState(&cfg);
    CHECK(!GimbalTargetLead_Update(&state, &cfg, 137U, 0.6f, 14.7f));
    CheckZeroLead(&state, &cfg);

    state = MovingState(&cfg);
    CHECK(!GimbalTargetLead_Update(&state, &cfg, 241U, 1.0f, 0.0f));
    CHECK(state.has_sample && !state.vel_valid && state.last_ms == 241U);
    CHECK(state.last_yaw_deg == 1.0f && state.last_pitch_deg == 0.0f);
    CheckZeroLead(&state, &cfg);

    state = MovingState(&cfg);
    const GimbalTargetLeadState saved = state;
    for (uint32_t duplicate_ms = 0U; duplicate_ms < 5U; duplicate_ms++) {
        CHECK(GimbalTargetLead_Update(&state, &cfg, 120U + duplicate_ms,
                                       -50.0f, 50.0f));
        CheckSameState(&state, &saved);
    }
    CHECK(GimbalTargetLead_Update(&state, &cfg, 125U, 0.75f, -0.375f));
    CHECK(Near(state.vel_yaw_deg_s, 30.0f, 0.001f));
    CHECK(Near(state.vel_pitch_deg_s, -15.0f, 0.001f));

    GimbalTargetLead_Reset(&state);
    CHECK(!GimbalTargetLead_Update(&state, &cfg, 10U, 0.0f, 0.0f));
    const GimbalTargetLeadState seeded = state;
    CHECK(!GimbalTargetLead_Update(&state, &cfg, 14U, 3.0f, 3.0f));
    CheckSameState(&state, &seeded);
    CHECK(GimbalTargetLead_Update(&state, &cfg, 130U, 6.0f, -6.0f));
    CHECK(Near(state.vel_yaw_deg_s, 50.0f, 0.001f));
    CHECK(Near(state.vel_pitch_deg_s, -50.0f, 0.001f));

    GimbalTargetLead_Reset(&state);
    CHECK(!GimbalTargetLead_Update(&state, &cfg, UINT32_MAX - 8U, 0.0f, 0.0f));
    CHECK(GimbalTargetLead_Update(&state, &cfg, 8U, 0.51f, -0.255f));
    CHECK(Near(state.vel_yaw_deg_s, 30.0f, 0.001f));
    CHECK(Near(state.vel_pitch_deg_s, -15.0f, 0.001f));

    state = MovingState(&cfg);
    CHECK(GimbalTargetLead_Update(&state, &cfg, 140U, 1.8f, -0.9f));
    CHECK(Near(state.vel_yaw_deg_s, 39.0f, 0.001f));
    CHECK(Near(state.vel_pitch_deg_s, -19.5f, 0.001f));
}

static void CheckClampsAndInvalidValues(void)
{
    const GimbalTargetLeadConfig cfg = DefaultConfig();
    GimbalTargetLeadState state;
    float yaw, pitch;
    const float nonfinite[] = {NAN, INFINITY, -INFINITY};

    for (int sign = -1; sign <= 1; sign += 2) {
        GimbalTargetLead_Reset(&state);
        CHECK(!GimbalTargetLead_Update(&state, &cfg, 0U, 0, 0));
        CHECK(GimbalTargetLead_Update(&state, &cfg, 5U, sign * 5.9f, sign * 5.9f));
        CHECK(state.vel_yaw_deg_s == sign * 150.0f);
        CHECK(state.vel_pitch_deg_s == sign * 90.0f);
        GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, 2.0f, &yaw, &pitch);
        CHECK(yaw == sign * 8.0f && pitch == sign * 5.0f);
        GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, FLT_MAX, &yaw, &pitch);
        CHECK(yaw == sign * 8.0f && pitch == sign * 5.0f);
    }
    state = MovingState(&cfg);
    state.vel_yaw_deg_s = cfg.vel_deadband_deg_s;
    state.vel_pitch_deg_s = -cfg.vel_deadband_deg_s;
    CheckZeroLead(&state, &cfg); /* Deadband comparison is inclusive. */

    state = MovingState(&cfg);
    for (unsigned i = 0U; i < sizeof(nonfinite) / sizeof(nonfinite[0]); i++) {
        const float bad = nonfinite[i];
        CHECK(!GimbalTargetLead_Update(&state, &cfg, 200U, bad, 0));
        CHECK(!state.has_sample && !state.vel_valid);
        CheckZeroLead(&state, &cfg);
        CHECK(!GimbalTargetLead_Update(&state, &cfg, 200U, 0, bad));
        CheckZeroLead(&state, &cfg);

        state = MovingState(&cfg);
        GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, bad, &yaw, &pitch);
        CHECK(yaw == 0.0f && pitch == 0.0f);
    }
    for (unsigned i = 0U; i < 2U; i++) {
        const float bad_time = i == 0U ? 0.0f : -0.01f;
        GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, bad_time, &yaw, &pitch);
        CHECK(yaw == 0.0f && pitch == 0.0f);
    }

    const size_t config_offsets[] = {
        offsetof(GimbalTargetLeadConfig, max_jump_deg),
        offsetof(GimbalTargetLeadConfig, vel_lpf_alpha),
        offsetof(GimbalTargetLeadConfig, vel_deadband_deg_s),
        offsetof(GimbalTargetLeadConfig, max_vel_yaw_deg_s),
        offsetof(GimbalTargetLeadConfig, max_vel_pitch_deg_s),
        offsetof(GimbalTargetLeadConfig, max_lead_yaw_deg),
        offsetof(GimbalTargetLeadConfig, max_lead_pitch_deg),
        offsetof(GimbalTargetLeadConfig, max_extrap_s),
    };
    for (unsigned field = 0U; field < sizeof(config_offsets) / sizeof(config_offsets[0]); field++) {
        for (unsigned i = 0U; i < sizeof(nonfinite) / sizeof(nonfinite[0]); i++) {
            GimbalTargetLeadConfig invalid = cfg;
            memcpy((unsigned char *)&invalid + config_offsets[field], &nonfinite[i], sizeof(float));
            state = MovingState(&cfg);
            GimbalTargetLead_ComputeOffsetDeg(&state, &invalid, 0.045f, &yaw, &pitch);
            CHECK(yaw == 0.0f && pitch == 0.0f);
            CHECK(!GimbalTargetLead_Update(&state, &invalid, 140U, 1.2f, -0.6f));
            CHECK(!state.has_sample && !state.vel_valid);
        }
    }
    const size_t state_offsets[] = {
        offsetof(GimbalTargetLeadState, last_yaw_deg),
        offsetof(GimbalTargetLeadState, last_pitch_deg),
        offsetof(GimbalTargetLeadState, vel_yaw_deg_s),
        offsetof(GimbalTargetLeadState, vel_pitch_deg_s),
    };
    for (unsigned field = 0U; field < sizeof(state_offsets) / sizeof(state_offsets[0]); field++) {
        for (unsigned i = 0U; i < sizeof(nonfinite) / sizeof(nonfinite[0]); i++) {
            state = MovingState(&cfg);
            memcpy((unsigned char *)&state + state_offsets[field], &nonfinite[i], sizeof(float));
            CheckZeroLead(&state, &cfg);
            CHECK(!GimbalTargetLead_Update(&state, &cfg, 140U, 1.2f, -0.6f));
            CHECK(!state.has_sample && !state.vel_valid);
        }
    }

    GimbalTargetLeadConfig invalid = cfg;
    invalid.min_dt_ms = 0U;
    CHECK(!GimbalTargetLead_Update(&state, &invalid, 0U, 0, 0));
    invalid = cfg;
    invalid.max_dt_ms = cfg.min_dt_ms - 1U;
    CHECK(!GimbalTargetLead_Update(&state, &invalid, 0U, 0, 0));
    invalid = cfg;
    invalid.vel_lpf_alpha = 1.01f;
    CHECK(!GimbalTargetLead_Update(&state, &invalid, 0U, 0, 0));
    invalid = cfg;
    invalid.vel_deadband_deg_s = -1.0f;
    CHECK(!GimbalTargetLead_Update(&state, &invalid, 0U, 0, 0));

    GimbalTargetLead_Reset(NULL);
    CHECK(!GimbalTargetLead_Update(NULL, &cfg, 0U, 0, 0));
    CHECK(!GimbalTargetLead_Update(&state, NULL, 0U, 0, 0));
    GimbalTargetLead_ComputeOffsetDeg(NULL, &cfg, 0.045f, &yaw, &pitch);
    CHECK(yaw == 0 && pitch == 0);
    GimbalTargetLead_ComputeOffsetDeg(&state, NULL, 0.045f, &yaw, &pitch);
    CHECK(yaw == 0 && pitch == 0);
    yaw = 9;
    GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, 0.045f, &yaw, NULL);
    CHECK(yaw == 0);
    pitch = 9;
    GimbalTargetLead_ComputeOffsetDeg(&state, &cfg, 0.045f, NULL, &pitch);
    CHECK(pitch == 0);
}

int main(void)
{
    CheckStationaryAndMotion();
    CheckDiscontinuities();
    CheckClampsAndInvalidValues();
    if (failures != 0U) {
        fprintf(stderr, "%u/%u gimbal-lead checks failed\n", failures, checks);
        return 1;
    }
    printf("%u gimbal-lead checks passed\n", checks);
    return 0;
}
