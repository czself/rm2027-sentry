#ifndef ROBOT_GIMBAL_ANTISPIN_H
#define ROBOT_GIMBAL_ANTISPIN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <math.h>

#include "gimbal_units.h"

/* Covers 6 m flight time plus perception/control and loader delay. */
#define GIMBAL_ANTISPIN_MAX_PREDICT_S 0.70f

typedef struct {
    float spin_enter_rad_s;
    float spin_exit_rad_s;
    float center_lock_rad_s;
    float max_predict_s;
    float min_radius_m;
    float max_radius_m;
    float fire_window_deg; /* Maximum half-window, further limited by geometry. */
    /* Zero preserves the legacy single-threshold behavior for old initializers. */
    float center_lock_exit_rad_s;
} GimbalAntiSpinConfig;

typedef struct {
    bool spinning;
    uint8_t last_target_id;
    bool center_locked;
} GimbalAntiSpinState;

typedef struct {
    float aim_x_m;
    float aim_y_m;
    float aim_z_m;
    /* Derivatives of WORLD yaw/IMU pitch (not tilted local Euler angles). */
    float aim_yaw_rate_deg_s;
    float aim_pitch_rate_deg_s;
    /* True for every valid center-to-plate solve, including stationary targets.
     * The caller must suppress optical angular lead whenever this is true. */
    bool ekf_reconstructed;
    bool spin_active;
    bool center_locked;
    bool fire_window_ok;
    float best_plate_angle_deg;
} GimbalAntiSpinResult;

static inline void GimbalAntiSpin_Reset(GimbalAntiSpinState *state)
{
    if (state != NULL) {
        state->spinning = false;
        state->center_locked = false;
        state->last_target_id = UINT8_MAX;
    }
}

static inline bool GimbalAntiSpin_ConfigValid(const GimbalAntiSpinConfig *cfg)
{
    return cfg != NULL &&
           Gimbal_FloatIsFinite(cfg->spin_enter_rad_s) &&
           Gimbal_FloatIsFinite(cfg->spin_exit_rad_s) &&
           Gimbal_FloatIsFinite(cfg->center_lock_rad_s) &&
           Gimbal_FloatIsFinite(cfg->center_lock_exit_rad_s) &&
           Gimbal_FloatIsFinite(cfg->max_predict_s) &&
           Gimbal_FloatIsFinite(cfg->min_radius_m) &&
           Gimbal_FloatIsFinite(cfg->max_radius_m) &&
           Gimbal_FloatIsFinite(cfg->fire_window_deg) &&
           cfg->spin_enter_rad_s > 0.0f && cfg->spin_exit_rad_s >= 0.0f &&
           cfg->spin_exit_rad_s < cfg->spin_enter_rad_s &&
           cfg->center_lock_rad_s >= cfg->spin_enter_rad_s &&
           (cfg->center_lock_exit_rad_s == 0.0f ||
            (cfg->center_lock_exit_rad_s >= cfg->spin_exit_rad_s &&
             cfg->center_lock_exit_rad_s < cfg->center_lock_rad_s)) &&
           cfg->max_predict_s >= 0.0f && cfg->min_radius_m > 0.0f &&
           cfg->max_radius_m >= cfg->min_radius_m &&
           cfg->fire_window_deg >= 0.0f && cfg->fire_window_deg <= 180.0f;
}

/* The wire has no armor-size bit: hero (target ID 1) and two-panel balance
 * robots use 225 mm; otherwise conservatively use 135 mm. For a center ray,
 * its intersection with the rotating plate is r*tan(phase) from plate center,
 * so |phase| <= atan(half_width/r). This includes plate foreshortening.
 * At the supported r=0.12..0.50 m, small armor gives 7.69..14 deg; large
 * armor is capped at 22 deg. Never widen a geometric bound to a fixed minimum. */
static inline float GimbalAntiSpin_FireHalfWindowDeg(
    uint8_t target_id, uint8_t panels_num, float radius_m, float max_deg)
{
    if (!Gimbal_FloatIsFinite(radius_m) || radius_m <= 0.0f ||
        !Gimbal_FloatIsFinite(max_deg) || max_deg < 0.0f) {
        return 0.0f;
    }
    const bool large_armor = target_id == 1U || panels_num == 2U;
    const float half_width_m = large_armor ? 0.1125f : 0.0675f;
    const float cap_deg = fminf(max_deg, large_armor ? 22.0f : 14.0f);
    return fminf(cap_deg, atanf(half_width_m / radius_m) * 57.29577951308232f);
}

/**
 * Choose a predicted plate from a target center in gimbal_link.
 * mode 0: disabled; 1: selected plate, or front face at high spin; 2: front face
 * whenever spinning. Valid non-spinning targets reconstruct only the observed
 * plate (i=0) with linear prediction; disabled/invalid targets pass through unchanged.
 * Only center lock gates fire_window_ok by rotor phase. It is geometric advice,
 * not an output authorization.
 *
 * The wire center and velocity are in tilted gimbal_link, while r1/r2/dz and
 * v_yaw describe a gravity-level rotor. INS pitch/roll are ROS FLU fixed-axis
 * angles in degrees (pitch nose-down positive, i.e. -wire_pitch). Remove tilt
 * with Ry(pitch)Rx(roll), solve in the yaw-aligned level frame, then restore
 * gimbal_link coordinates with the inverse rotation. The wire yaw is the XY
 * projection of a level rotor normal, so recover its level phase before use.
 * Reject pitch/roll at or beyond 85 degrees, where that recovery is ill-conditioned.
 */
static inline void GimbalAntiSpin_Solve(
    GimbalAntiSpinState *state, const GimbalAntiSpinConfig *cfg,
    uint8_t mode, uint8_t target_id, uint8_t panels_num,
    float x, float y, float z, float yaw_rad,
    float vx, float vy, float vz, float v_yaw_rad_s,
    float r1, float r2, float dz, float predict_s,
    float gimbal_pitch_deg, float gimbal_roll_deg,
    GimbalAntiSpinResult *out)
{
    const float two_pi = 6.28318530717958647693f;
    const float rad_to_deg = 57.29577951308232f;
    const float deg_to_rad = 0.01745329251994329577f;
    float t;
    float xc, yc, zc;
    float yaw_p;
    float los;
    float best_abs = 4.0f; /* Wrapped angular distance never exceeds pi. */
    float best_diff = 0.0f;
    float best_x = x, best_y = y, best_z = z, best_radius = r1;
    float best_angle = 0.0f;

    if (out == NULL) {
        GimbalAntiSpin_Reset(state);
        return;
    }
    *out = (GimbalAntiSpinResult){
        .aim_x_m = x, .aim_y_m = y, .aim_z_m = z,
        .ekf_reconstructed = false, .spin_active = false, .center_locked = false,
        .fire_window_ok = true, .best_plate_angle_deg = 0.0f,
    };
    if (state == NULL || !GimbalAntiSpin_ConfigValid(cfg) || mode == 0U || mode > 2U ||
        panels_num < 2U || panels_num > 4U ||
        !Gimbal_FloatIsFinite(x) || !Gimbal_FloatIsFinite(y) ||
        !Gimbal_FloatIsFinite(z) || !Gimbal_FloatIsFinite(yaw_rad) ||
        !Gimbal_FloatIsFinite(vx) || !Gimbal_FloatIsFinite(vy) ||
        !Gimbal_FloatIsFinite(vz) || !Gimbal_FloatIsFinite(v_yaw_rad_s) ||
        !Gimbal_FloatIsFinite(r1) || !Gimbal_FloatIsFinite(r2) ||
        !Gimbal_FloatIsFinite(dz) || !Gimbal_FloatIsFinite(predict_s) ||
        !Gimbal_FloatIsFinite(gimbal_pitch_deg) ||
        !Gimbal_FloatIsFinite(gimbal_roll_deg) ||
        fabsf(gimbal_pitch_deg) >= 85.0f || fabsf(gimbal_roll_deg) >= 85.0f ||
        r1 < cfg->min_radius_m || r1 > cfg->max_radius_m) {
        GimbalAntiSpin_Reset(state);
        return;
    }
    const float cp = cosf(gimbal_pitch_deg * deg_to_rad);
    const float sp = sinf(gimbal_pitch_deg * deg_to_rad);
    const float cr = cosf(gimbal_roll_deg * deg_to_rad);
    const float sr = sinf(gimbal_roll_deg * deg_to_rad);
    /* T = Ry(pitch)Rx(roll). Heights and radii must stay in this level
     * frame, including each alternate plate's dz and high-spin front face. */
    const float center_y_roll = cr * y - sr * z;
    const float center_z_roll = sr * y + cr * z;
    const float center_x_level = cp * x + sp * center_z_roll;
    const float center_z_level = -sp * x + cp * center_z_roll;
    const float velocity_y_roll = cr * vy - sr * vz;
    const float velocity_z_roll = sr * vy + cr * vz;
    const float velocity_x_level = cp * vx + sp * velocity_z_roll;
    const float velocity_z_level = -sp * vx + cp * velocity_z_roll;
    const float center_distance = hypotf(center_x_level, center_y_roll);
    if (!Gimbal_FloatIsFinite(center_y_roll) || !Gimbal_FloatIsFinite(center_z_roll) ||
        !Gimbal_FloatIsFinite(center_x_level) || !Gimbal_FloatIsFinite(center_z_level) ||
        !Gimbal_FloatIsFinite(velocity_y_roll) || !Gimbal_FloatIsFinite(velocity_z_roll) ||
        !Gimbal_FloatIsFinite(velocity_x_level) || !Gimbal_FloatIsFinite(velocity_z_level) ||
        !Gimbal_FloatIsFinite(center_distance) || center_distance <= 0.1f) {
        GimbalAntiSpin_Reset(state);
        return;
    }

    float level_yaw = yaw_rad;
    if (gimbal_pitch_deg != 0.0f || gimbal_roll_deg != 0.0f) {
        /* For a level normal u=(cos(a),sin(a),0), T^-1 gives
         * gx=cp*cos(a), gy=cr*sin(a)+sr*sp*cos(a).
         * Invert the projected wire azimuth beta=atan2(gy,gx):
         * (cos(beta)*cr, sin(beta)*cp-cos(beta)*sp*sr) is parallel to u.
         * cp/cr are positive inside the attitude guard, preserving direction. */
        const float cb = cosf(yaw_rad);
        const float sb = sinf(yaw_rad);
        const float ux = cb * cr;
        const float uy = sb * cp - cb * sp * sr;
        const float horizontal_norm_sq = ux * ux + uy * uy;
        if (!Gimbal_FloatIsFinite(ux) || !Gimbal_FloatIsFinite(uy) ||
            !Gimbal_FloatIsFinite(horizontal_norm_sq)) {
            GimbalAntiSpin_Reset(state);
            return;
        }
        /* Retain measured yaw if the recovered projection degenerates. */
        if (horizontal_norm_sq > 1e-12f) {
            level_yaw = atan2f(uy, ux);
        }
    }

    if (state->last_target_id != target_id) {
        state->spinning = false;
        state->center_locked = false;
        state->last_target_id = target_id;
    }
    const float spin_rate = fabsf(v_yaw_rad_s);
    if (state->spinning) {
        if (spin_rate < cfg->spin_exit_rad_s) {
            state->spinning = false;
        }
    } else if (spin_rate >= cfg->spin_enter_rad_s) {
        state->spinning = true;
    }
    t = predict_s < 0.0f ? 0.0f :
        predict_s > cfg->max_predict_s ? cfg->max_predict_s : predict_s;
    xc = center_x_level + velocity_x_level * t;
    yc = center_y_roll + velocity_y_roll * t;
    zc = center_z_level + velocity_z_level * t;
    /* Slow turns still lead the observed plate; stationary rotor noise does
     * not move its phase. Only the spin state permits selecting other plates. */
    const float phase_rate = (state->spinning || spin_rate >= 0.35f)
                                 ? v_yaw_rad_s : 0.0f;
    yaw_p = level_yaw + phase_rate * t;
    const float predicted_distance = hypotf(xc, yc);
    if (!Gimbal_FloatIsFinite(xc) || !Gimbal_FloatIsFinite(yc) ||
        !Gimbal_FloatIsFinite(zc) || !Gimbal_FloatIsFinite(yaw_p) ||
        !Gimbal_FloatIsFinite(predicted_distance) || predicted_distance <= 0.1f) {
        GimbalAntiSpin_Reset(state);
        return;
    }
    yaw_p = fmodf(yaw_p, two_pi);
    los = atan2f(yc, xc);
    /* Only a spinning target may switch to unobserved rotor plates. */
    const uint8_t plates_to_check = state->spinning ? panels_num : 1U;
    for (uint8_t i = 0U; i < plates_to_check; i++) {
        const bool alternate = panels_num == 4U && (i & 1U) != 0U;
        const bool r2_valid = r2 >= cfg->min_radius_m && r2 <= cfg->max_radius_m;
        const float radius = alternate && r2_valid ? r2 : r1;
        const float plate_z = alternate ? zc + dz : zc;
        const float angle = yaw_p + (float)i * (two_pi / (float)panels_num);
        const float plate_x = xc - radius * cosf(angle);
        const float plate_y = yc - radius * sinf(angle);
        const float diff = remainderf(angle - los, two_pi);
        if (!Gimbal_FloatIsFinite(plate_x) || !Gimbal_FloatIsFinite(plate_y) ||
            !Gimbal_FloatIsFinite(plate_z) || !Gimbal_FloatIsFinite(diff)) {
            GimbalAntiSpin_Reset(state);
            return;
        }
        if (fabsf(diff) < best_abs) {
            best_abs = fabsf(diff);
            best_diff = diff;
            best_x = plate_x;
            best_y = plate_y;
            best_z = plate_z;
            best_radius = radius;
            best_angle = angle;
        }
    }

    const float center_exit = cfg->center_lock_exit_rad_s > 0.0f
        ? cfg->center_lock_exit_rad_s : cfg->center_lock_rad_s;
    if (!state->spinning) {
        state->center_locked = false;
    } else if (mode == 2U || spin_rate >= cfg->center_lock_rad_s) {
        state->center_locked = true;
    } else if (spin_rate < center_exit) {
        state->center_locked = false;
    }
    const bool center_locked = state->center_locked;
    const float aim_x_level = center_locked ? xc - best_radius * cosf(los) : best_x;
    const float aim_y_level = center_locked ? yc - best_radius * sinf(los) : best_y;
    /* T^-1 = Rx(-roll)Ry(-pitch), returning the selected 3D plate point to
     * gimbal_link only after all gravity-level geometry has been applied. */
    const float aim_x = cp * aim_x_level - sp * best_z;
    const float aim_z_pitch = sp * aim_x_level + cp * best_z;
    const float aim_y = cr * aim_y_level + sr * aim_z_pitch;
    const float aim_z = -sr * aim_y_level + cr * aim_z_pitch;
    if (!Gimbal_FloatIsFinite(aim_x_level) || !Gimbal_FloatIsFinite(aim_y_level) ||
        !Gimbal_FloatIsFinite(aim_x) || !Gimbal_FloatIsFinite(aim_z_pitch) ||
        !Gimbal_FloatIsFinite(aim_y) || !Gimbal_FloatIsFinite(aim_z)) {
        GimbalAntiSpin_Reset(state);
        return;
    }
    out->aim_x_m = aim_x;
    out->aim_y_m = aim_y;
    out->aim_z_m = aim_z;
    /* Differentiate the SAME selected plate/mode, never re-run selection at
     * t+dt. A plate switch would create a fictitious angular-rate impulse. */
    if (velocity_x_level != 0.0f || velocity_y_roll != 0.0f ||
        velocity_z_level != 0.0f || (!center_locked && phase_rate != 0.0f)) {
        const float dt = 0.01f;
        const float next_xc = xc + velocity_x_level * dt;
        const float next_yc = yc + velocity_y_roll * dt;
        const float next_angle = center_locked ? atan2f(next_yc, next_xc)
                                                : best_angle + phase_rate * dt;
        const float next_x_level = next_xc - best_radius * cosf(next_angle);
        const float next_y_level = next_yc - best_radius * sinf(next_angle);
        const float next_z_level = best_z + velocity_z_level * dt;
        /* Reference derivatives belong to world angles too. Constant capture
         * yaw cancels; measure them before restoring gimbal pitch/roll. */
        const float horizontal = hypotf(aim_x_level, aim_y_level);
        const float next_horizontal = hypotf(next_x_level, next_y_level);
        if (Gimbal_FloatIsFinite(next_x_level) && Gimbal_FloatIsFinite(next_y_level) &&
            Gimbal_FloatIsFinite(next_z_level) && Gimbal_FloatIsFinite(horizontal) &&
            Gimbal_FloatIsFinite(next_horizontal) &&
            horizontal > 1e-6f && next_horizontal > 1e-6f) {
            const float yaw_rate = remainderf(
                atan2f(next_y_level, next_x_level) - atan2f(aim_y_level, aim_x_level),
                two_pi) * rad_to_deg / dt;
            const float pitch_rate = (atan2f(best_z, horizontal) -
                atan2f(next_z_level, next_horizontal)) * rad_to_deg / dt;
            if (Gimbal_FloatIsFinite(yaw_rate) && Gimbal_FloatIsFinite(pitch_rate)) {
                out->aim_yaw_rate_deg_s = fmaxf(-180.0f, fminf(180.0f, yaw_rate));
                out->aim_pitch_rate_deg_s = fmaxf(-180.0f, fminf(180.0f, pitch_rate));
            }
        }
    }
    out->ekf_reconstructed = true;
    out->spin_active = state->spinning;
    out->center_locked = center_locked;
    out->best_plate_angle_deg = best_diff * rad_to_deg;
    out->fire_window_ok = !center_locked ||
        fabsf(out->best_plate_angle_deg) <= GimbalAntiSpin_FireHalfWindowDeg(
            target_id, panels_num, best_radius, cfg->fire_window_deg);
}

/* Shared input for the coupled solver: kinematics remain in gimbal_link. */
typedef struct {
    uint8_t mode, target_id, panels_num;
    float x, y, z, yaw, vx, vy, vz, v_yaw, r1, r2, dz;
    float lead_s, pitch_deg, roll_deg;
} GimbalAntiSpinRequest;

typedef struct {
    bool enabled;
    float speed_mps, drag_k, max_comp_deg, mech_delay_s, muzzle_forward_m;
} GimbalAntiSpinBallistics;

/** Two fixed-point ToF updates for BC1; BC0 is exactly one optical solve.
 * The first pass uses scratch hysteresis; only the final pass updates state. */
static inline GimbalBallisticSolution GimbalAntiSpin_SolveWithBallistics(
    GimbalAntiSpinState *state, const GimbalAntiSpinConfig *cfg,
    const GimbalAntiSpinRequest *r, const GimbalAntiSpinBallistics *b,
    GimbalAntiSpinResult *out)
{
    GimbalBallisticSolution solution = {0};
    if (r == NULL || b == NULL || out == NULL) {
        GimbalAntiSpin_Reset(state);
        return solution;
    }
    GimbalAntiSpinState scratch;
    GimbalAntiSpin_Reset(&scratch);
    if (state != NULL) { scratch = *state; }
    float aim_x = r->x, aim_y = r->y, aim_z = r->z;
    const unsigned passes = b->enabled ? 2U : 1U;
    for (unsigned pass = 0U; pass < passes; ++pass) {
        if (b->enabled) {
            solution = Gimbal_BallisticSolve(aim_x, aim_y, aim_z, r->pitch_deg,
                r->roll_deg, b->speed_mps, b->drag_k, b->max_comp_deg, b->muzzle_forward_m);
        }
        const float predict = r->lead_s + solution.flight_time_s +
                              (b->enabled ? b->mech_delay_s : 0.0f);
        GimbalAntiSpin_Solve(pass + 1U == passes ? state : &scratch, cfg,
            r->mode, r->target_id, r->panels_num, r->x, r->y, r->z, r->yaw,
            r->vx, r->vy, r->vz, r->v_yaw, r->r1, r->r2, r->dz, predict,
            r->pitch_deg, r->roll_deg, out);
        aim_x = out->aim_x_m; aim_y = out->aim_y_m; aim_z = out->aim_z_m;
    }
    if (b->enabled) {
        solution = Gimbal_BallisticSolve(aim_x, aim_y, aim_z, r->pitch_deg,
            r->roll_deg, b->speed_mps, b->drag_k, b->max_comp_deg, b->muzzle_forward_m);
    }
    return solution;
}

/* Reuse the capture-frame kinematics, advancing the impact phase on EVERY
 * control tick. Never rebase an old packet on the current moving gimbal.
 * Age is the perception receipt age, not a NAV heartbeat or extrapolation cap. */
static inline bool GimbalAntiSpin_FireWindowAtAge(
    GimbalAntiSpinState *state, const GimbalAntiSpinConfig *cfg,
    const GimbalAntiSpinRequest *request, const GimbalAntiSpinBallistics *ballistics,
    uint32_t age_ms, uint32_t max_age_ms, GimbalAntiSpinResult *out)
{
    if (out == NULL) {
        return false;
    }
    *out = (GimbalAntiSpinResult){.fire_window_ok = false};
    if (request == NULL || ballistics == NULL || age_ms == UINT32_MAX ||
        age_ms > max_age_ms) {
        return false;
    }
    GimbalAntiSpinRequest aged = *request;
    aged.lead_s += (float)age_ms * 0.001f;
    const GimbalBallisticSolution solution = GimbalAntiSpin_SolveWithBallistics(
        state, cfg, &aged, ballistics, out);
    if (!out->ekf_reconstructed ||
        (ballistics->enabled && (!solution.valid || solution.clamped))) {
        out->fire_window_ok = false;
    }
    return out->fire_window_ok;
}

#endif /* ROBOT_GIMBAL_ANTISPIN_H */
