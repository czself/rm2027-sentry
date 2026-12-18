#ifndef ROBOT_GIMBAL_LEAD_H
#define ROBOT_GIMBAL_LEAD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

#include "gimbal_units.h"

typedef struct {
    uint32_t min_dt_ms;
    uint32_t max_dt_ms;
    float max_jump_deg;
    float vel_lpf_alpha;
    float vel_deadband_deg_s;
    float max_vel_yaw_deg_s;
    float max_vel_pitch_deg_s;
    float max_lead_yaw_deg;
    float max_lead_pitch_deg;
    float max_extrap_s;
} GimbalTargetLeadConfig;

typedef struct {
    bool has_sample;
    bool vel_valid;
    uint32_t last_ms;
    float last_yaw_deg;
    float last_pitch_deg;
    float vel_yaw_deg_s;
    float vel_pitch_deg_s;
} GimbalTargetLeadState;

/** Angles are capture-time, optical world references; yaw is never wrapped. */
static inline void GimbalTargetLead_Reset(GimbalTargetLeadState *state)
{
    if (state == NULL) {
        return;
    }
    state->has_sample = false;
    state->vel_valid = false;
    state->last_ms = 0U;
    state->last_yaw_deg = 0.0f;
    state->last_pitch_deg = 0.0f;
    state->vel_yaw_deg_s = 0.0f;
    state->vel_pitch_deg_s = 0.0f;
}

static inline bool GimbalTargetLead_ConfigValid(const GimbalTargetLeadConfig *cfg)
{
    return cfg != NULL && cfg->min_dt_ms > 0U &&
           cfg->max_dt_ms >= cfg->min_dt_ms &&
           Gimbal_FloatIsFinite(cfg->max_jump_deg) && cfg->max_jump_deg >= 0.0f &&
           Gimbal_FloatIsFinite(cfg->vel_lpf_alpha) &&
           cfg->vel_lpf_alpha >= 0.0f && cfg->vel_lpf_alpha <= 1.0f &&
           Gimbal_FloatIsFinite(cfg->vel_deadband_deg_s) &&
           cfg->vel_deadband_deg_s >= 0.0f &&
           Gimbal_FloatIsFinite(cfg->max_vel_yaw_deg_s) &&
           cfg->max_vel_yaw_deg_s >= 0.0f &&
           Gimbal_FloatIsFinite(cfg->max_vel_pitch_deg_s) &&
           cfg->max_vel_pitch_deg_s >= 0.0f &&
           Gimbal_FloatIsFinite(cfg->max_lead_yaw_deg) &&
           cfg->max_lead_yaw_deg >= 0.0f &&
           Gimbal_FloatIsFinite(cfg->max_lead_pitch_deg) &&
           cfg->max_lead_pitch_deg >= 0.0f &&
           Gimbal_FloatIsFinite(cfg->max_extrap_s) && cfg->max_extrap_s >= 0.0f;
}

static inline bool GimbalTargetLead_StateFinite(const GimbalTargetLeadState *state)
{
    return state != NULL && Gimbal_FloatIsFinite(state->last_yaw_deg) &&
           Gimbal_FloatIsFinite(state->last_pitch_deg) &&
           Gimbal_FloatIsFinite(state->vel_yaw_deg_s) &&
           Gimbal_FloatIsFinite(state->vel_pitch_deg_s);
}

static inline float GimbalTargetLead_Clamp(float value, float limit)
{
    return value > limit ? limit : value < -limit ? -limit : value;
}

static inline void GimbalTargetLead_Seed(GimbalTargetLeadState *state,
                                        uint32_t now_ms,
                                        float yaw_deg, float pitch_deg)
{
    GimbalTargetLead_Reset(state);
    state->has_sample = true;
    state->last_ms = now_ms;
    state->last_yaw_deg = yaw_deg;
    state->last_pitch_deg = pitch_deg;
}

/** Consume one new visual frame. Callers must exclude same-sequence re-solves.
 *  Short intervals do not overwrite history; stale gaps and jumps seed a fresh
 *  sample without velocity, so no prediction crosses a target discontinuity. */
static inline bool GimbalTargetLead_Update(GimbalTargetLeadState *state,
                                          const GimbalTargetLeadConfig *cfg,
                                          uint32_t now_ms,
                                          float raw_world_yaw_deg,
                                          float raw_world_pitch_deg)
{
    if (state == NULL) {
        return false;
    }
    if (!GimbalTargetLead_ConfigValid(cfg) ||
        !Gimbal_FloatIsFinite(raw_world_yaw_deg) ||
        !Gimbal_FloatIsFinite(raw_world_pitch_deg) ||
        (state->has_sample && !GimbalTargetLead_StateFinite(state))) {
        GimbalTargetLead_Reset(state);
        return false;
    }
    if (!state->has_sample) {
        GimbalTargetLead_Seed(state, now_ms, raw_world_yaw_deg, raw_world_pitch_deg);
        return false;
    }

    const uint32_t dt_ms = now_ms - state->last_ms;
    if (dt_ms < cfg->min_dt_ms) {
        return state->vel_valid;
    }
    const float dy = raw_world_yaw_deg - state->last_yaw_deg;
    const float dp = raw_world_pitch_deg - state->last_pitch_deg;
    if (dt_ms > cfg->max_dt_ms ||
        !Gimbal_FloatIsFinite(dy) || !Gimbal_FloatIsFinite(dp) ||
        fabsf(dy) > cfg->max_jump_deg || fabsf(dp) > cfg->max_jump_deg) {
        GimbalTargetLead_Seed(state, now_ms, raw_world_yaw_deg, raw_world_pitch_deg);
        return false;
    }

    const float dt_s = (float)dt_ms * 0.001f;
    const float raw_vy = GimbalTargetLead_Clamp(dy / dt_s, cfg->max_vel_yaw_deg_s);
    const float raw_vp = GimbalTargetLead_Clamp(dp / dt_s, cfg->max_vel_pitch_deg_s);
    if (!state->vel_valid) {
        state->vel_yaw_deg_s = raw_vy;
        state->vel_pitch_deg_s = raw_vp;
    } else {
        state->vel_yaw_deg_s += cfg->vel_lpf_alpha * (raw_vy - state->vel_yaw_deg_s);
        state->vel_pitch_deg_s += cfg->vel_lpf_alpha * (raw_vp - state->vel_pitch_deg_s);
    }
    if (!Gimbal_FloatIsFinite(state->vel_yaw_deg_s) ||
        !Gimbal_FloatIsFinite(state->vel_pitch_deg_s)) {
        GimbalTargetLead_Reset(state);
        return false;
    }
    state->vel_valid = true;
    state->last_ms = now_ms;
    state->last_yaw_deg = raw_world_yaw_deg;
    state->last_pitch_deg = raw_world_pitch_deg;
    return true;
}

/** Compute a bounded lead from optical-world velocity. max_extrap_s is for the
 *  caller's inter-frame age cap; total lead_time_s may also include flight time. */
static inline void GimbalTargetLead_ComputeOffsetDeg(
    const GimbalTargetLeadState *state, const GimbalTargetLeadConfig *cfg,
    float lead_time_s, float *yaw_lead_out, float *pitch_lead_out)
{
    if (yaw_lead_out != NULL) {
        *yaw_lead_out = 0.0f;
    }
    if (pitch_lead_out != NULL) {
        *pitch_lead_out = 0.0f;
    }
    if (yaw_lead_out == NULL || pitch_lead_out == NULL ||
        !GimbalTargetLead_ConfigValid(cfg) ||
        !GimbalTargetLead_StateFinite(state) || !state->vel_valid ||
        !Gimbal_FloatIsFinite(lead_time_s) || lead_time_s <= 0.0f) {
        return;
    }
    if (fabsf(state->vel_yaw_deg_s) > cfg->vel_deadband_deg_s) {
        *yaw_lead_out = GimbalTargetLead_Clamp(
            state->vel_yaw_deg_s * lead_time_s, cfg->max_lead_yaw_deg);
    }
    if (fabsf(state->vel_pitch_deg_s) > cfg->vel_deadband_deg_s) {
        *pitch_lead_out = GimbalTargetLead_Clamp(
            state->vel_pitch_deg_s * lead_time_s, cfg->max_lead_pitch_deg);
    }
}

#endif /* ROBOT_GIMBAL_LEAD_H */
