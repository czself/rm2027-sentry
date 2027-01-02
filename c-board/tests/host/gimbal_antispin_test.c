#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gimbal_antispin.h"

static unsigned checks;
static unsigned failures;
static unsigned tilted_cases;
static double max_facing_error_deg;
static const float pi = 3.14159265358979323846f;

#define CHECK(condition)                                                       \
    do {                                                                       \
        checks++;                                                              \
        if (!(condition)) {                                                    \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
            failures++;                                                        \
        }                                                                      \
    } while (false)

typedef struct {
    float x, y, z, yaw;
    float vx, vy, vz, v_yaw;
    float r1, r2, dz, predict_s;
    float gimbal_pitch_deg, gimbal_roll_deg;
    uint8_t mode, target_id, panels;
} Target;

static GimbalAntiSpinConfig DefaultConfig(void)
{
    return (GimbalAntiSpinConfig){
        .spin_enter_rad_s = 1.5f, .spin_exit_rad_s = 1.0f,
        .center_lock_rad_s = 6.0f, .max_predict_s = GIMBAL_ANTISPIN_MAX_PREDICT_S,
        .min_radius_m = 0.12f, .max_radius_m = 0.50f,
        .fire_window_deg = 22.0f,
    };
}

static Target DefaultTarget(void)
{
    return (Target){
        .x = 4.0f, .y = 0.0f, .z = 0.5f, .yaw = 0.0f,
        .vx = 0.0f, .vy = 0.0f, .vz = 0.0f, .v_yaw = 0.0f,
        .r1 = 0.26f, .r2 = 0.36f, .dz = 0.12f, .predict_s = 0.1f,
        .gimbal_pitch_deg = 0.0f, .gimbal_roll_deg = 0.0f,
        .mode = 1U, .target_id = 3U, .panels = 4U,
    };
}

static GimbalAntiSpinResult Solve(GimbalAntiSpinState *state,
                                  const GimbalAntiSpinConfig *cfg, Target t)
{
    GimbalAntiSpinResult out;
    GimbalAntiSpin_Solve(state, cfg, t.mode, t.target_id, t.panels,
        t.x, t.y, t.z, t.yaw, t.vx, t.vy, t.vz, t.v_yaw,
        t.r1, t.r2, t.dz, t.predict_s,
        t.gimbal_pitch_deg, t.gimbal_roll_deg, &out);
    return out;
}

static bool Near(float actual, float expected)
{
    return fabsf(actual - expected) <= 2e-5f;
}

static void CheckPoint(GimbalAntiSpinResult out, float x, float y, float z)
{
    CHECK(Near(out.aim_x_m, x));
    CHECK(Near(out.aim_y_m, y));
    CHECK(Near(out.aim_z_m, z));
}

static bool SameFloat(float a, float b)
{
    return a == b || (isnan(a) && isnan(b));
}

static void CheckPassthrough(GimbalAntiSpinResult out, Target t,
                             const GimbalAntiSpinState *state)
{
    CHECK(SameFloat(out.aim_x_m, t.x));
    CHECK(SameFloat(out.aim_y_m, t.y));
    CHECK(SameFloat(out.aim_z_m, t.z));
    CHECK(!out.ekf_reconstructed && !out.spin_active && !out.center_locked);
    CHECK(out.fire_window_ok && out.best_plate_angle_deg == 0.0f);
    CHECK(out.aim_yaw_rate_deg_s == 0.0f && out.aim_pitch_rate_deg_s == 0.0f);
    if (state != NULL) {
        CHECK(!state->spinning && state->last_target_id == UINT8_MAX);
    }
}

typedef struct {
    double x, y, z;
} Vec3;

typedef struct {
    double m[3][3];
} Rotation;

/* Independent double-precision ROS RPY matrix: Rz(yaw)*Ry(pitch)*Rx(roll).
 * Transposing this matrix mimics the serial driver's quaternion inverse,
 * without reusing any anti-spin tilt/phase helpers or their formulas. */
static Rotation WorldRotation(double yaw_deg, double pitch_deg, double roll_deg)
{
    const double d2r = acos(-1.0) / 180.0;
    const double cy = cos(yaw_deg * d2r), sy = sin(yaw_deg * d2r);
    const double cp = cos(pitch_deg * d2r), sp = sin(pitch_deg * d2r);
    const double cr = cos(roll_deg * d2r), sr = sin(roll_deg * d2r);
    return (Rotation){{
        {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
        {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
        {-sp, cp * sr, cp * cr},
    }};
}

static Vec3 WorldToGimbal(Rotation r, Vec3 v)
{
    return (Vec3){
        r.m[0][0] * v.x + r.m[1][0] * v.y + r.m[2][0] * v.z,
        r.m[0][1] * v.x + r.m[1][1] * v.y + r.m[2][1] * v.z,
        r.m[0][2] * v.x + r.m[1][2] * v.y + r.m[2][2] * v.z,
    };
}

static Vec3 GimbalToWorld(Rotation r, Vec3 v)
{
    return (Vec3){
        r.m[0][0] * v.x + r.m[0][1] * v.y + r.m[0][2] * v.z,
        r.m[1][0] * v.x + r.m[1][1] * v.y + r.m[1][2] * v.z,
        r.m[2][0] * v.x + r.m[2][1] * v.y + r.m[2][2] * v.z,
    };
}

static Target GimbalTargetFromWorld(Target world, double gimbal_yaw_deg,
                                    float pitch_deg, float roll_deg)
{
    const Rotation r = WorldRotation(gimbal_yaw_deg, pitch_deg, roll_deg);
    const Vec3 p = WorldToGimbal(r, (Vec3){world.x, world.y, world.z});
    const Vec3 v = WorldToGimbal(r, (Vec3){world.vx, world.vy, world.vz});
    const Vec3 heading = WorldToGimbal(r, (Vec3){cos(world.yaw), sin(world.yaw), 0.0});
    Target gimbal = world;
    gimbal.x = (float)p.x; gimbal.y = (float)p.y; gimbal.z = (float)p.z;
    gimbal.vx = (float)v.x; gimbal.vy = (float)v.y; gimbal.vz = (float)v.z;
    gimbal.yaw = (float)atan2(heading.y, heading.x);
    gimbal.gimbal_pitch_deg = pitch_deg;
    gimbal.gimbal_roll_deg = roll_deg;
    return gimbal;
}

typedef struct {
    Vec3 aim;
    double facing_deg;
    bool spinning, center_locked, fire_window_ok;
    uint8_t plate;
} WorldSolution;

/* Reconstruct the armor entirely in the inertial frame, where the EKF rotor
 * is horizontal. Only the completed aim point is rotated into gimbal_link.
 * This oracle catches both normalized-horizontal-radius errors and omitted
 * vertical offsets from the tilted rotor plane/alternate plate height. */
static WorldSolution SolveInWorld(Target w, const GimbalAntiSpinConfig *cfg)
{
    const double two_pi = 2.0 * acos(-1.0);
    const double t = fmax(0.0, fmin(w.predict_s, cfg->max_predict_s));
    const Vec3 center = {w.x + w.vx * t, w.y + w.vy * t, w.z + w.vz * t};
    WorldSolution out = {.spinning = fabs(w.v_yaw) >= cfg->spin_enter_rad_s};
    const double phase = w.yaw + ((out.spinning || fabs(w.v_yaw) >= 0.35) ? w.v_yaw * t : 0.0);
    const double los = atan2(center.y, center.x);
    double best = 4.0;
    double best_radius = w.r1, best_angle = phase, best_height = center.z;
    const unsigned plates = out.spinning ? w.panels : 1U;
    for (unsigned i = 0; i < plates; i++) {
        const double angle = phase + i * two_pi / w.panels;
        const double diff = remainder(angle - los, two_pi);
        if (fabs(diff) < best) {
            const bool alternate = w.panels == 4U && (i & 1U) != 0U;
            const bool valid_r2 = w.r2 >= cfg->min_radius_m && w.r2 <= cfg->max_radius_m;
            best = fabs(diff);
            out.facing_deg = diff * 180.0 / acos(-1.0);
            out.plate = (uint8_t)i;
            best_radius = alternate && valid_r2 ? w.r2 : w.r1;
            best_height = center.z + (alternate ? w.dz : 0.0);
            best_angle = angle;
        }
    }
    out.center_locked = out.spinning &&
        (w.mode == 2U || fabs(w.v_yaw) >= cfg->center_lock_rad_s);
    if (out.center_locked) {
        best_angle = los;
    }
    out.aim = (Vec3){center.x - best_radius * cos(best_angle),
                     center.y - best_radius * sin(best_angle), best_height};
    const bool large = w.target_id == 1U || w.panels == 2U;
    const double half_width = large ? 0.1125 : 0.0675;
    const double window = fmin(cfg->fire_window_deg,
        fmin(large ? 22.0 : 14.0, atan(half_width / best_radius) * 180.0 / acos(-1.0)));
    out.fire_window_ok = !out.center_locked || fabs(out.facing_deg) <= window;
    return out;
}

static GimbalAntiSpinResult CheckTiltedWorld(Target world, double gimbal_yaw_deg,
                                            float pitch_deg, float roll_deg)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    const Target gimbal = GimbalTargetFromWorld(world, gimbal_yaw_deg, pitch_deg, roll_deg);
    const WorldSolution expected = SolveInWorld(world, &cfg);
    const Rotation rotation = WorldRotation(gimbal_yaw_deg, pitch_deg, roll_deg);
    const Vec3 expected_gimbal = WorldToGimbal(rotation, expected.aim);
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    const GimbalAntiSpinResult out = Solve(&state, &cfg, gimbal);
    CheckPoint(out, (float)expected_gimbal.x, (float)expected_gimbal.y, (float)expected_gimbal.z);
    CHECK(out.ekf_reconstructed);
    CHECK(out.spin_active == expected.spinning);
    CHECK(out.center_locked == expected.center_locked);
    CHECK(out.fire_window_ok == expected.fire_window_ok);
    /* Single-precision phase wrapping can accumulate several float ulps at
     * +/-pi; use an angular tolerance separately from the 20-um point bound. */
    const double facing_error = fabs(out.best_plate_angle_deg - expected.facing_deg);
    max_facing_error_deg = fmax(max_facing_error_deg, facing_error);
    tilted_cases++;
    CHECK(facing_error < 1e-4);
    const Vec3 recovered = GimbalToWorld(rotation,
        (Vec3){out.aim_x_m, out.aim_y_m, out.aim_z_m});
    CHECK(fabs(recovered.x - expected.aim.x) < 2e-5);
    CHECK(fabs(recovered.y - expected.aim.y) < 2e-5);
    CHECK(fabs(recovered.z - expected.aim.z) < 2e-5);
    return out;
}

static void CheckLiveTiltedPitchRegression(void)
{
    Target world = DefaultTarget();
    world.x = 2.315f; world.y = -0.024f; world.z = -0.433f;
    world.r1 = 0.176f; world.yaw = -1.2f * pi / 180.0f;
    world.predict_s = 0.0f;
    const float pitch_deg = 10.38f;
    const GimbalAntiSpinResult out = CheckTiltedWorld(world, 0.0, pitch_deg, 0.0f);
    /* True armor=(2.1390386,-0.02031413,-0.433) in gimbal_odom. */
    CheckPoint(out, 2.18204812f, -0.02031413f, -0.04051071f);
    const double relative_pitch_deg = -atan2(out.aim_z_m,
        hypot(out.aim_x_m, out.aim_y_m)) * 180.0 / acos(-1.0);
    const double absolute_ins_pitch_deg = pitch_deg + relative_pitch_deg;
    CHECK(fabs(absolute_ins_pitch_deg - 11.4435537) < 1e-3);
    CHECK(absolute_ins_pitch_deg - pitch_deg > 1.0);
    printf("live tilt regression: absolute INS pitch %.7f deg (base %.2f deg)\n",
           absolute_ins_pitch_deg, (double)pitch_deg);

    /* A stationary yaw above the 45-degree plate bisector still reconstructs
     * observed i=0 under tilt, without inventing a neighboring r2/z+dz plate. */
    world = DefaultTarget(); world.yaw = 50.0f * pi / 180.0f;
    CheckTiltedWorld(world, 30.0, 20.0f, 10.0f);
    world.mode = 2U;
    CheckTiltedWorld(world, 30.0, 20.0f, 10.0f);
}

static void CheckTiltedMovingSpinAndFireWindow(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    Target world = DefaultTarget();
    world.x = 4.3f; world.y = 1.5f; world.z = 0.4f;
    world.vx = 0.4f; world.vy = -0.2f; world.vz = 0.07f;
    world.v_yaw = 4.0f;
    const float los = atan2f(world.y + world.vy * world.predict_s,
                             world.x + world.vx * world.predict_s);
    world.yaw = los - pi / 2.0f - world.v_yaw * world.predict_s + 0.12f;
    WorldSolution expected = SolveInWorld(world, &cfg);
    CHECK(expected.plate == 1U && !expected.center_locked);
    CheckTiltedWorld(world, 30.0, 20.0f, 10.0f);
    CheckTiltedWorld(world, -130.0, -20.0f, -10.0f);

    /* High-spin center window must use a horizontal LOS in the level frame,
     * then rotate the entire selected r2/dz point back into the tilted frame. */
    world.v_yaw = 8.0f;
    const float delta[] = {0.12f, 0.60f};
    for (unsigned i = 0; i < sizeof(delta) / sizeof(delta[0]); i++) {
        world.yaw = los - pi / 2.0f - world.v_yaw * world.predict_s + delta[i];
        expected = SolveInWorld(world, &cfg);
        CHECK(expected.plate == 1U && expected.center_locked);
        const GimbalAntiSpinResult out = CheckTiltedWorld(world, 30.0, 20.0f, 10.0f);
        CHECK(out.fire_window_ok == (i == 0U));
    }
    world.mode = 2U; world.v_yaw = -4.0f;
    world.yaw = los - pi / 2.0f - world.v_yaw * world.predict_s + 0.12f;
    CHECK(CheckTiltedWorld(world, 30.0, 20.0f, 10.0f).center_locked);

    /* Two/three plates keep r1 and reference height; neither consumes r2/dz. */
    world.mode = 1U;
    for (uint8_t panels = 2U; panels <= 3U; panels++) {
        world.panels = panels;
        world.yaw = los - 2.0f * pi / panels - world.v_yaw * world.predict_s + 0.12f;
        CHECK(SolveInWorld(world, &cfg).plate == 1U);
        CheckTiltedWorld(world, 30.0, 20.0f, 10.0f);
    }
}

static void CheckTiltedPhaseSweep(void)
{
    const float pitches[] = {-40.0f, -20.0f, 0.0f, 20.0f, 40.0f};
    const float rolls[] = {-25.0f, 0.0f, 25.0f};
    const double yaws[] = {-130.0, 30.0, 170.0};
    const float spins[] = {0.0f, 4.0f, 8.0f};
    for (unsigned p = 0; p < sizeof(pitches) / sizeof(pitches[0]); p++) {
        for (unsigned r = 0; r < sizeof(rolls) / sizeof(rolls[0]); r++) {
            for (unsigned y = 0; y < sizeof(yaws) / sizeof(yaws[0]); y++) {
                for (unsigned phase = 0; phase < 12U; phase++) {
                    for (unsigned s = 0; s < sizeof(spins) / sizeof(spins[0]); s++) {
                        for (uint8_t mode = 1U; mode <= 2U; mode++) {
                            Target world = DefaultTarget();
                            world.x = 3.4f; world.y = 1.2f; world.z = -0.4f;
                            world.vx = 0.4f; world.vy = -0.3f; world.vz = 0.2f;
                            world.yaw = (phase * 30.0f - 179.83f) * pi / 180.0f;
                            world.v_yaw = spins[s]; world.mode = mode;
                            CheckTiltedWorld(world, yaws[y], pitches[p], rolls[r]);
                        }
                    }
                }
            }
        }
    }
}

static void CheckAttitudeGuards(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    const float invalid[] = {NAN, INFINITY, -INFINITY, -90.0f, -85.0f, 85.0f, 90.0f};
    const size_t fields[] = {
        offsetof(Target, gimbal_pitch_deg), offsetof(Target, gimbal_roll_deg),
    };
    for (unsigned field = 0; field < sizeof(fields) / sizeof(fields[0]); field++) {
        for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
            for (uint8_t mode = 0U; mode <= 2U; mode++) {
                Target t = DefaultTarget(); t.mode = mode; t.v_yaw = 8.0f;
                memcpy((unsigned char *)&t + fields[field], &invalid[i], sizeof(float));
                GimbalAntiSpinState state = {.spinning = true, .last_target_id = t.target_id};
                CheckPassthrough(Solve(&state, &cfg, t), t, &state);
            }
        }
    }
    /* Accepted just inside either guard: no silent angle clamp or false raw
     * passthrough. Full-sweep geometric accuracy is checked away from singularity. */
    const float valid[] = {-84.999f, 84.999f};
    for (unsigned field = 0; field < sizeof(fields) / sizeof(fields[0]); field++) {
        for (unsigned i = 0; i < sizeof(valid) / sizeof(valid[0]); i++) {
            Target t = DefaultTarget();
            memcpy((unsigned char *)&t + fields[field], &valid[i], sizeof(float));
            GimbalAntiSpinState state;
            GimbalAntiSpin_Reset(&state);
            const GimbalAntiSpinResult out = Solve(&state, &cfg, t);
            CHECK(out.ekf_reconstructed && !out.spin_active && !out.center_locked);
            CHECK(isfinite(out.aim_x_m) && isfinite(out.aim_y_m) && isfinite(out.aim_z_m));
            CHECK(out.fire_window_ok && state.last_target_id == t.target_id);
        }
    }
    Target t = DefaultTarget();
    t.mode = 0U; t.x = NAN; t.y = INFINITY; t.z = -INFINITY;
    t.gimbal_pitch_deg = NAN; t.gimbal_roll_deg = INFINITY;
    GimbalAntiSpinState state = {.spinning = true, .last_target_id = t.target_id};
    CheckPassthrough(Solve(&state, &cfg, t), t, &state);
}

static void CheckStationaryAndTranslation(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    CHECK(!state.spinning && state.last_target_id == UINT8_MAX);
    Target t = DefaultTarget();
    GimbalAntiSpinResult out = Solve(&state, &cfg, t);
    CheckPoint(out, 3.74f, 0.0f, 0.5f);
    CHECK(out.ekf_reconstructed && !out.spin_active && !out.center_locked);
    CHECK(out.fire_window_ok && Near(out.best_plate_angle_deg, 0.0f));

    /* One observed plate at 30 deg still belongs to a four-plate EKF target.
     * Aim at that plate, not the center 26 cm behind it. panels=1 instead
     * denotes a legacy raw armor point and is tested as passthrough below. */
    t.yaw = pi / 6.0f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 4.0f - 0.26f * sqrtf(3.0f) / 2.0f, -0.13f, 0.5f);
    CHECK(out.ekf_reconstructed && !out.spin_active && out.fire_window_ok);
    CHECK(Near(out.best_plate_angle_deg, 30.0f));

    t.vx = 1.0f; t.vy = 0.5f; t.vz = 0.2f;
    t.v_yaw = 0.1f; /* Stationary rotor noise: translate without phase jitter. */
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 4.1f - 0.26f * sqrtf(3.0f) / 2.0f, -0.08f, 0.52f);
    CHECK(out.ekf_reconstructed && !out.spin_active);
    t.mode = 2U;
    out = Solve(&state, &cfg, t);
    CHECK(out.ekf_reconstructed && !out.center_locked && out.fire_window_ok);
    CheckPoint(out, 4.1f - 0.26f * sqrtf(3.0f) / 2.0f, -0.08f, 0.52f);
}

static void CheckStationaryTrackedPlateIdentity(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    /* A stationary EKF's yaw/r1/z identify the observed plate. Crossing the
     * 45-degree bisector must not substitute an unobserved neighboring plate,
     * whose different r2 and dz would shift both azimuth and elevation. */
    for (uint8_t mode = 1U; mode <= 2U; mode++) {
        GimbalAntiSpinState state;
        GimbalAntiSpin_Reset(&state);
        Target t = DefaultTarget();
        t.mode = mode;
        t.yaw = 50.0f * pi / 180.0f;
        GimbalAntiSpinResult out = Solve(&state, &cfg, t);
        CheckPoint(out, 4.0f - 0.26f * cosf(t.yaw),
                   -0.26f * sinf(t.yaw), 0.5f);
        CHECK(out.ekf_reconstructed && !out.spin_active && !out.center_locked);
        CHECK(out.fire_window_ok && Near(out.best_plate_angle_deg, 50.0f));

        /* Recorded failure geometry: yaw 97.4 deg, center LOS 48.7 deg.
         * Keep i=0 although the synthetic i=3 has a smaller facing angle. */
        const float los = 48.7f * pi / 180.0f;
        t.x = 4.0f * cosf(los);
        t.y = 4.0f * sinf(los);
        t.yaw = 97.4f * pi / 180.0f;
        out = Solve(&state, &cfg, t);
        CheckPoint(out, t.x - 0.26f * cosf(t.yaw),
                   t.y - 0.26f * sinf(t.yaw), 0.5f);
        CHECK(out.ekf_reconstructed && !out.spin_active && !out.center_locked);
        CHECK(out.fire_window_ok && Near(out.best_plate_angle_deg, 48.7f));

        /* Slow translation/turning still leads the SAME tracked plate,
         * including AS 2 below the spin entry threshold. */
        t.vx = 0.1f; t.vy = 0.05f; t.vz = 0.02f; t.v_yaw = 1.4f;
        out = Solve(&state, &cfg, t);
        const float phase = t.yaw + t.v_yaw * t.predict_s;
        CheckPoint(out, t.x + 0.01f - 0.26f * cosf(phase),
                   t.y + 0.005f - 0.26f * sinf(phase), 0.502f);
        CHECK(out.ekf_reconstructed && !out.spin_active && !out.center_locked);
        CHECK(out.fire_window_ok);
    }
}

static void CheckModerateSpinAndPlateGeometry(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    Target t = DefaultTarget();
    t.v_yaw = 4.0f;
    t.yaw = -pi / 2.0f - 0.4f + 0.2f;
    t.vx = 1.0f; t.vy = 0.5f; t.vz = 0.2f;
    GimbalAntiSpinResult out = Solve(&state, &cfg, t);
    /* At impact i=1 faces us: radius_2 and z+dz, phase=0.2 rad. */
    CheckPoint(out, 4.1f - 0.36f * cosf(0.2f),
               0.05f - 0.36f * sinf(0.2f), 0.64f);
    CHECK(out.ekf_reconstructed && out.spin_active && !out.center_locked);
    CHECK(out.fire_window_ok);
    CHECK(Near(out.best_plate_angle_deg,
               (0.2f - atan2f(0.05f, 4.1f)) * 180.0f / pi));

    t = DefaultTarget(); t.v_yaw = 4.0f; t.yaw = 0.1f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 4.0f - 0.26f * cosf(0.5f), -0.26f * sinf(0.5f), 0.5f);
    CHECK(out.best_plate_angle_deg > cfg.fire_window_deg);
    CHECK(out.fire_window_ok); /* Plate tracking fires at its actual center. */

    /* The closest plate changes from i=0 at capture (0.6 rad) to i=3
     * at impact (1.0 rad). Selection must use the predicted phase. */
    t.yaw = 0.6f;
    out = Solve(&state, &cfg, t);
    const float impact_angle = 1.0f - pi / 2.0f;
    CheckPoint(out, 4.0f - 0.36f * cosf(impact_angle),
               -0.36f * sinf(impact_angle), 0.62f);
    CHECK(Near(out.best_plate_angle_deg, impact_angle * 180.0f / pi));
    CHECK(out.spin_active && !out.center_locked && out.fire_window_ok);

    t.v_yaw = -4.0f; t.predict_s = 0.2f; t.yaw = 1.1f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 4.0f - 0.26f * cosf(0.3f), -0.26f * sinf(0.3f), 0.5f);
    CHECK(out.spin_active && !out.center_locked);

    /* The balance robot's opposite plate has r1 and the same height. */
    t = DefaultTarget(); t.panels = 2U; t.v_yaw = 4.0f;
    t.yaw = pi - 0.4f + 0.2f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 4.0f - 0.26f * cosf(0.2f), -0.26f * sinf(0.2f), 0.5f);
    CHECK(out.ekf_reconstructed && out.spin_active && !out.center_locked);
    /* Outpost: 120-degree spacing, r1 only, no alternating height. */
    t.panels = 3U; t.yaw = -2.0f * pi / 3.0f - 0.4f + 0.2f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 4.0f - 0.26f * cosf(0.2f), -0.26f * sinf(0.2f), 0.5f);
    CHECK(Near(out.best_plate_angle_deg, 0.2f * 180.0f / pi));

    /* Missing second radius may reuse r1, but valid dz still alternates. */
    t = DefaultTarget(); t.v_yaw = 4.0f; t.yaw = -pi / 2.0f - 0.4f;
    t.r2 = 0.0f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 3.74f, 0.0f, 0.62f);
}

static void CheckCenterLockAndWindow(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    Target t = DefaultTarget();
    t.v_yaw = 8.0f; t.yaw = 0.2f - 0.8f;
    GimbalAntiSpinResult out = Solve(&state, &cfg, t);
    CheckPoint(out, 3.74f, 0.0f, 0.5f);
    CHECK(out.ekf_reconstructed && out.spin_active && out.center_locked);
    CHECK(out.fire_window_ok && Near(out.best_plate_angle_deg, 0.2f * 180.0f / pi));
    t.yaw = 0.6f - 0.8f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 3.74f, 0.0f, 0.5f);
    CHECK(out.center_locked && !out.fire_window_ok);

    /* Center lock uses the selected alternate plate's radius and height. */
    t.yaw = -pi / 2.0f - 0.8f + 0.15f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 3.64f, 0.0f, 0.62f);
    CHECK(out.fire_window_ok);

    t.vx = 1.0f; t.vy = 2.0f; t.vz = 0.2f;
    const float los = atan2f(0.2f, 4.1f);
    t.yaw = los - pi / 2.0f - 0.8f + 0.15f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 4.1f - 0.36f * cosf(los), 0.2f - 0.36f * sinf(los), 0.64f);
    CHECK(out.fire_window_ok && out.center_locked);

    t = DefaultTarget(); t.mode = 2U; t.v_yaw = 4.0f; t.yaw = 0.6f - 0.4f;
    out = Solve(&state, &cfg, t);
    CheckPoint(out, 3.74f, 0.0f, 0.5f);
    CHECK(out.center_locked && !out.fire_window_ok);
    t = DefaultTarget(); t.v_yaw = -8.0f; t.yaw = -0.2f + 0.8f;
    out = Solve(&state, &cfg, t);
    CHECK(out.center_locked && out.fire_window_ok);
    CHECK(Near(out.best_plate_angle_deg, -0.2f * 180.0f / pi));

    /* Inclusive high-spin threshold and representable fire-window boundary.
     * The unadjusted deg/rad round trip yields 14.00000095 deg, outside 14. */
    t.v_yaw = cfg.center_lock_rad_s; t.predict_s = 0.0f;
    t.yaw = nextafterf(GimbalAntiSpin_FireHalfWindowDeg(t.target_id, t.panels, t.r1,
                                           cfg.fire_window_deg) * pi / 180.0f, 0.0f);
    out = Solve(&state, &cfg, t);
    CHECK(out.center_locked && out.fire_window_ok);
    t.yaw += 0.001f;
    CHECK(!Solve(&state, &cfg, t).fire_window_ok);

    /* Independent ray/plate intersection bound, both sizes and spin signs. */
    const float radii[] = {0.12f, 0.30f, 0.50f};
    for (unsigned kind = 0U; kind < 3U; ++kind) {
        for (unsigned i = 0U; i < sizeof(radii) / sizeof(radii[0]); ++i) {
            t = DefaultTarget(); t.predict_s = 0.0f; t.r1 = radii[i];
            t.target_id = kind == 1U ? 1U : 3U;
            t.panels = kind == 2U ? 2U : 4U;
            t.v_yaw = kind == 1U ? -8.0f : 8.0f;
            const float half_width = kind == 0U ? 0.0675f : 0.1125f;
            const float expected = fminf(kind == 0U ? 14.0f : 22.0f,
                atanf(half_width / t.r1) * 180.0f / pi);
            const float window = GimbalAntiSpin_FireHalfWindowDeg(
                t.target_id, t.panels, t.r1, cfg.fire_window_deg);
            CHECK(Near(window, expected));
            CHECK(t.r1 * tanf(window * pi / 180.0f) <= half_width + 1e-6f);
            for (int sign = -1; sign <= 1; sign += 2) {
                t.yaw = (float)sign * window * pi / 180.0f * 0.999f;
                out = Solve(&state, &cfg, t);
                CHECK(out.center_locked && out.fire_window_ok);
                t.yaw = (float)sign * window * pi / 180.0f * 1.001f;
                CHECK(!Solve(&state, &cfg, t).fire_window_ok);
            }
        }
    }
    t = DefaultTarget(); t.predict_s = 0; t.v_yaw = 8;
    t.r1 = 0.12f; t.r2 = 0.50f;
    t.yaw = -pi / 2 + 8 * pi / 180;
    CHECK(!Solve(&state, &cfg, t).fire_window_ok); /* Selected r2, not r1. */
    t.r1 = 0.30f; t.yaw = 18 * pi / 180;
    CHECK(!Solve(&state, &cfg, t).fire_window_ok); /* Former 18-degree window. */
    t.target_id = 1U;
    CHECK(Solve(&state, &cfg, t).fire_window_ok); /* 225 mm hero armor. */
    CHECK(GimbalAntiSpin_FireHalfWindowDeg(3, 4, 0.3f, 5.0f) == 5.0f);
    CHECK(GimbalAntiSpin_FireHalfWindowDeg(3, 4, NAN, 22) == 0);
    CHECK(GimbalAntiSpin_FireHalfWindowDeg(3, 4, 0, 22) == 0);
    CHECK(GimbalAntiSpin_FireHalfWindowDeg(3, 4, 0.3f, NAN) == 0);
}

static void CheckHysteresisAndIdentity(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    Target t = DefaultTarget();
    t.v_yaw = 1.49f;
    CHECK(!Solve(&state, &cfg, t).spin_active);
    t.v_yaw = cfg.spin_enter_rad_s;
    CHECK(Solve(&state, &cfg, t).spin_active);
    t.v_yaw = 1.2f;
    CHECK(Solve(&state, &cfg, t).spin_active);
    t.v_yaw = cfg.spin_exit_rad_s;
    CHECK(Solve(&state, &cfg, t).spin_active);
    t.v_yaw = 0.99f;
    GimbalAntiSpinResult out = Solve(&state, &cfg, t);
    CHECK(out.ekf_reconstructed && !out.spin_active);
    t.v_yaw = 4.0f;
    CHECK(Solve(&state, &cfg, t).spin_active);
    t.v_yaw = 1.2f; t.target_id++;
    out = Solve(&state, &cfg, t);
    CHECK(out.ekf_reconstructed && !out.spin_active);
    CHECK(state.last_target_id == t.target_id);
    t.v_yaw = -cfg.spin_enter_rad_s;
    CHECK(Solve(&state, &cfg, t).spin_active);
    t.mode = 0U;
    CheckPassthrough(Solve(&state, &cfg, t), t, &state);
    t.mode = 1U; t.v_yaw = 1.2f;
    CHECK(!Solve(&state, &cfg, t).spin_active);
}

static void CheckCenterLockHysteresis(void)
{
    GimbalAntiSpinConfig cfg = DefaultConfig();
    cfg.center_lock_rad_s = 2.0f;
    cfg.center_lock_exit_rad_s = 1.4f;
    CHECK(GimbalAntiSpin_ConfigValid(&cfg));
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    Target t = DefaultTarget();
    t.v_yaw = 1.9f;
    CHECK(!Solve(&state, &cfg, t).center_locked);
    t.v_yaw = 2.0f;
    CHECK(Solve(&state, &cfg, t).center_locked && state.center_locked);
    const float speeds[] = {2.576f, 2.276f, 2.876f, 1.9f, 1.4f};
    for (unsigned i = 0; i < sizeof(speeds) / sizeof(speeds[0]); ++i) {
        t.v_yaw = speeds[i];
        CHECK(Solve(&state, &cfg, t).center_locked);
    }
    t.v_yaw = 1.39f;
    CHECK(!Solve(&state, &cfg, t).center_locked && !state.center_locked);
    t.v_yaw = 1.8f;
    CHECK(!Solve(&state, &cfg, t).center_locked);
    t.v_yaw = -2.576f;
    CHECK(Solve(&state, &cfg, t).center_locked);
    t.v_yaw = -1.6f;
    CHECK(Solve(&state, &cfg, t).center_locked);
    ++t.target_id;
    CHECK(!Solve(&state, &cfg, t).center_locked); /* Identity clears the latch. */
    t.v_yaw = 2.576f;
    CHECK(Solve(&state, &cfg, t).center_locked);
    t.mode = 0;
    CHECK(!Solve(&state, &cfg, t).center_locked && !state.center_locked);
    t.mode = 1; t.v_yaw = 1.8f;
    CHECK(!Solve(&state, &cfg, t).center_locked);
    cfg.center_lock_exit_rad_s = 2.0f;
    CHECK(!GimbalAntiSpin_ConfigValid(&cfg));
    cfg.center_lock_exit_rad_s = 0.9f;
    CHECK(!GimbalAntiSpin_ConfigValid(&cfg));
    cfg.center_lock_exit_rad_s = -1.0f;
    CHECK(!GimbalAntiSpin_ConfigValid(&cfg));
    cfg.center_lock_exit_rad_s = 0.0f;
    CHECK(GimbalAntiSpin_ConfigValid(&cfg)); /* Old initializers retain their behavior. */
}

static void CheckClampsAndFallbacks(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    Target t = DefaultTarget(); t.vx = 1.0f;
    t.predict_s = -1.0f;
    CheckPoint(Solve(&state, &cfg, t), 3.74f, 0.0f, 0.5f);
    t.predict_s = 5.0f;
    CheckPoint(Solve(&state, &cfg, t), 3.74f + cfg.max_predict_s, 0.0f, 0.5f);
    t.r1 = cfg.min_radius_m;
    CHECK(Solve(&state, &cfg, t).ekf_reconstructed);
    t.r1 = cfg.max_radius_m;
    CHECK(Solve(&state, &cfg, t).ekf_reconstructed);

    const float nonfinite[] = {NAN, INFINITY, -INFINITY};
    const size_t offsets[] = {
        offsetof(Target, x), offsetof(Target, y), offsetof(Target, z),
        offsetof(Target, yaw), offsetof(Target, vx), offsetof(Target, vy),
        offsetof(Target, vz), offsetof(Target, v_yaw), offsetof(Target, r1),
        offsetof(Target, r2), offsetof(Target, dz), offsetof(Target, predict_s),
        offsetof(Target, gimbal_pitch_deg), offsetof(Target, gimbal_roll_deg),
    };
    for (unsigned field = 0U; field < sizeof(offsets) / sizeof(offsets[0]); field++) {
        for (unsigned i = 0U; i < sizeof(nonfinite) / sizeof(nonfinite[0]); i++) {
            t = DefaultTarget();
            memcpy((unsigned char *)&t + offsets[field], &nonfinite[i], sizeof(float));
            state.spinning = true;
            CheckPassthrough(Solve(&state, &cfg, t), t, &state);
        }
    }
    const float invalid_radius[] = {-1.0f, 0.0f, 0.119f, 0.501f};
    for (unsigned i = 0U; i < sizeof(invalid_radius) / sizeof(invalid_radius[0]); i++) {
        t = DefaultTarget(); t.r1 = invalid_radius[i];
        CheckPassthrough(Solve(&state, &cfg, t), t, &state);
    }
    const uint8_t invalid_panels[] = {0U, 1U, 5U, UINT8_MAX};
    for (unsigned i = 0U; i < sizeof(invalid_panels) / sizeof(invalid_panels[0]); i++) {
        t = DefaultTarget(); t.panels = invalid_panels[i];
        CheckPassthrough(Solve(&state, &cfg, t), t, &state);
    }
    const uint8_t disabled_modes[] = {0U, 3U, UINT8_MAX};
    for (unsigned i = 0U; i < sizeof(disabled_modes) / sizeof(disabled_modes[0]); i++) {
        t = DefaultTarget(); t.mode = disabled_modes[i];
        CheckPassthrough(Solve(&state, &cfg, t), t, &state);
    }
    t = DefaultTarget(); t.x = 0.05f;
    CheckPassthrough(Solve(&state, &cfg, t), t, &state);
    t = DefaultTarget(); t.vx = -40.0f;
    CheckPassthrough(Solve(&state, &cfg, t), t, &state);
    t = DefaultTarget(); t.x = FLT_MAX; t.vx = FLT_MAX;
    CheckPassthrough(Solve(&state, &cfg, t), t, &state);
    t = DefaultTarget(); t.z = FLT_MAX; t.vz = FLT_MAX;
    CheckPassthrough(Solve(&state, &cfg, t), t, &state);
    t = DefaultTarget(); t.yaw = FLT_MAX; t.v_yaw = FLT_MAX;
    CheckPassthrough(Solve(&state, &cfg, t), t, &state);

    const size_t cfg_offsets[] = {
        offsetof(GimbalAntiSpinConfig, spin_enter_rad_s),
        offsetof(GimbalAntiSpinConfig, spin_exit_rad_s),
        offsetof(GimbalAntiSpinConfig, center_lock_rad_s),
        offsetof(GimbalAntiSpinConfig, center_lock_exit_rad_s),
        offsetof(GimbalAntiSpinConfig, max_predict_s),
        offsetof(GimbalAntiSpinConfig, min_radius_m),
        offsetof(GimbalAntiSpinConfig, max_radius_m),
        offsetof(GimbalAntiSpinConfig, fire_window_deg),
    };
    t = DefaultTarget();
    for (unsigned field = 0U; field < sizeof(cfg_offsets) / sizeof(cfg_offsets[0]); field++) {
        for (unsigned i = 0U; i < sizeof(nonfinite) / sizeof(nonfinite[0]); i++) {
            GimbalAntiSpinConfig invalid = cfg;
            memcpy((unsigned char *)&invalid + cfg_offsets[field], &nonfinite[i], sizeof(float));
            CheckPassthrough(Solve(&state, &invalid, t), t, &state);
        }
    }
    GimbalAntiSpinConfig invalid = cfg;
    invalid.spin_enter_rad_s = 0.0f;
    CHECK(!GimbalAntiSpin_ConfigValid(&invalid));
    invalid = cfg; invalid.spin_exit_rad_s = cfg.spin_enter_rad_s;
    CHECK(!GimbalAntiSpin_ConfigValid(&invalid));
    invalid = cfg; invalid.center_lock_rad_s = 1.0f;
    CHECK(!GimbalAntiSpin_ConfigValid(&invalid));
    invalid = cfg; invalid.max_predict_s = -1.0f;
    CHECK(!GimbalAntiSpin_ConfigValid(&invalid));
    invalid = cfg; invalid.min_radius_m = 0.0f;
    CHECK(!GimbalAntiSpin_ConfigValid(&invalid));
    invalid = cfg; invalid.max_radius_m = 0.01f;
    CHECK(!GimbalAntiSpin_ConfigValid(&invalid));
    invalid = cfg; invalid.fire_window_deg = 181.0f;
    CHECK(!GimbalAntiSpin_ConfigValid(&invalid));
    invalid.fire_window_deg = -1.0f;
    CHECK(!GimbalAntiSpin_ConfigValid(&invalid));
    CheckPassthrough(Solve(&state, NULL, t), t, &state);
    CheckPassthrough(Solve(NULL, &cfg, t), t, NULL);
    GimbalAntiSpin_Reset(NULL);
    state.spinning = true;
    GimbalAntiSpin_Solve(&state, &cfg, 1U, 3U, 4U,
        4.0f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 4.0f,
        0.26f, 0.36f, 0.12f, 0.1f, 0.0f, 0.0f, NULL);
    CHECK(!state.spinning && state.last_target_id == UINT8_MAX);
}

/* Analytical d(atan2)/dt, independent of the solver's 10 ms finite difference. */
static void CheckAngularRates(GimbalAntiSpinResult out, Vec3 position, Vec3 velocity,
                               double tolerance)
{
    const double rho = hypot(position.x, position.y);
    const double yaw = (position.x * velocity.y - position.y * velocity.x) /
                        (rho * rho) * 180.0 / acos(-1.0);
    const double rho_dot = (position.x * velocity.x + position.y * velocity.y) / rho;
    const double pitch = (position.z * rho_dot - rho * velocity.z) /
                          (rho * rho + position.z * position.z) * 180.0 / acos(-1.0);
    if (fabs(out.aim_yaw_rate_deg_s - yaw) >= tolerance ||
        fabs(out.aim_pitch_rate_deg_s - pitch) >= tolerance) {
        fprintf(stderr, "rate actual=(%.6f,%.6f) analytical=(%.6f,%.6f) tolerance=%.4f\n",
            (double)out.aim_yaw_rate_deg_s, (double)out.aim_pitch_rate_deg_s, yaw, pitch, tolerance);
    }
    CHECK(fabs(out.aim_yaw_rate_deg_s - yaw) < tolerance);
    CHECK(fabs(out.aim_pitch_rate_deg_s - pitch) < tolerance);
}

static void CheckSlowPhaseAndRates(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    Target t = DefaultTarget();
    t.yaw = 50.0f * pi / 180.0f; t.v_yaw = 0.1f;
    GimbalAntiSpinResult out = Solve(&state, &cfg, t);
    CheckPoint(out, t.x - t.r1 * cosf(t.yaw), -t.r1 * sinf(t.yaw), t.z);
    CHECK(out.aim_yaw_rate_deg_s == 0.0f && out.aim_pitch_rate_deg_s == 0.0f);
    for (uint8_t mode = 1U; mode <= 2U; ++mode) {
        t.mode = mode; t.v_yaw = 0.8f;
        const float a = t.yaw + t.v_yaw * t.predict_s;
        out = Solve(&state, &cfg, t);
        CheckPoint(out, t.x - t.r1 * cosf(a), -t.r1 * sinf(a), t.z);
        CHECK(!out.spin_active && !out.center_locked);
        CHECK(Near(out.best_plate_angle_deg, a * 180.0f / pi));
    }
    /* Translating observed plate, angular-rate noise remains below the deadband. */
    t = DefaultTarget(); t.predict_s = 0.0f;
    t.vx = 0.2f; t.vy = 0.3f; t.vz = 0.15f;
    out = Solve(&state, &cfg, t);
    CheckAngularRates(out, (Vec3){t.x - t.r1, t.y, t.z},
                      (Vec3){t.vx, t.vy, t.vz}, 0.03);
    /* The same translating trajectory under combined RPY tilt. */
    const Target tilted = GimbalTargetFromWorld(t, 30.0, 20.0f, 10.0f);
    GimbalAntiSpin_Reset(&state);
    out = Solve(&state, &cfg, tilted);
    CheckAngularRates(out,
        (Vec3){t.x - t.r1 + t.vx * 0.005,
               t.y + t.vy * 0.005, t.z + t.vz * 0.005},
        (Vec3){t.vx, t.vy, t.vz}, 0.02);
    /* Rotor plate chasing, including sign of the optical yaw rate. */
    t = DefaultTarget(); t.predict_s = 0.0f; t.v_yaw = 4.0f;
    out = Solve(&state, &cfg, t);
    /* The 10 ms difference is an average rate: compare with the analytical
     * velocity at its midpoint, on the same plate. */
    double midpoint_phase = t.yaw + t.v_yaw * 0.005;
    CheckAngularRates(out,
        (Vec3){t.x - t.r1 * cos(midpoint_phase), -t.r1 * sin(midpoint_phase), t.z},
        (Vec3){t.r1 * t.v_yaw * sin(midpoint_phase), -t.r1 * t.v_yaw * cos(midpoint_phase), 0.0}, 0.01);
    /* A selection boundary at 45 deg must NOT change the differentiated plate. */
    t.yaw = 44.0f * pi / 180.0f;
    out = Solve(&state, &cfg, t);
    midpoint_phase = t.yaw + t.v_yaw * 0.005;
    CheckAngularRates(out,
        (Vec3){t.x - t.r1 * cos(midpoint_phase), -t.r1 * sin(midpoint_phase), t.z},
        (Vec3){t.r1 * t.v_yaw * sin(midpoint_phase), -t.r1 * t.v_yaw * cos(midpoint_phase), 0.0}, 0.01);
    /* Center lock follows the translating center LOS, independent of rotor rate. */
    t = DefaultTarget(); t.predict_s = 0.0f; t.v_yaw = 8.0f;
    t.vy = 0.3f; t.vz = 0.15f;
    out = Solve(&state, &cfg, t);
    CHECK(out.center_locked);
    CheckAngularRates(out, (Vec3){t.x - t.r1, 0.0, t.z},
        (Vec3){0.0, t.vy * (1.0 - t.r1 / t.x), t.vz}, 0.03);
    t.vy = 0.0f; t.vz = 0.0f;
    out = Solve(&state, &cfg, t);
    CHECK(out.aim_yaw_rate_deg_s == 0.0f && out.aim_pitch_rate_deg_s == 0.0f);
    t = DefaultTarget(); t.predict_s = 0.0f; t.vy = 100.0f; t.vz = -100.0f;
    out = Solve(&state, &cfg, t);
    CHECK(out.aim_yaw_rate_deg_s == 180.0f && out.aim_pitch_rate_deg_s == 180.0f);
}

static void CheckCoupledBallistics(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    GimbalAntiSpinRequest r = {.mode=2U, .target_id=3U, .panels_num=4U,
        .x=4.0f, .z=0.1f, .vx=2.0f, .v_yaw=8.0f, .r1=0.26f, .r2=0.26f,
        .lead_s=0.065f};
    GimbalAntiSpinBallistics b = {.enabled=false, .speed_mps=25.0f,
        .drag_k=0.0f, .max_comp_deg=15.0f, .mech_delay_s=0.035f};
    GimbalAntiSpinState optical, coupled;
    GimbalAntiSpin_Reset(&optical); GimbalAntiSpin_Reset(&coupled);
    GimbalAntiSpinResult direct, result;
    GimbalAntiSpin_Solve(&optical, &cfg, r.mode, r.target_id, r.panels_num,
        r.x,r.y,r.z,r.yaw,r.vx,r.vy,r.vz,r.v_yaw,r.r1,r.r2,r.dz,
        r.lead_s,r.pitch_deg,r.roll_deg,&direct);
    GimbalBallisticSolution solution = GimbalAntiSpin_SolveWithBallistics(&coupled,&cfg,&r,&b,&result);
    CheckPoint(result,direct.aim_x_m,direct.aim_y_m,direct.aim_z_m);
    CHECK(result.aim_yaw_rate_deg_s == direct.aim_yaw_rate_deg_s);
    CHECK(result.aim_pitch_rate_deg_s == direct.aim_pitch_rate_deg_s);
    CHECK(solution.comp_deg == 0.0f && solution.flight_time_s == 0.0f);
    CHECK(coupled.spinning == optical.spinning && coupled.last_target_id == optical.last_target_id);
    /* BC0 ignores mechanical delay completely. */
    b.mech_delay_s = 10.0f;
    GimbalAntiSpin_Reset(&coupled);
    GimbalAntiSpin_SolveWithBallistics(&coupled,&cfg,&r,&b,&result);
    CheckPoint(result,direct.aim_x_m,direct.aim_y_m,direct.aim_z_m);
    b.enabled = true; b.mech_delay_s = 0.035f;
    GimbalAntiSpin_Reset(&coupled);
    solution=GimbalAntiSpin_SolveWithBallistics(&coupled,&cfg,&r,&b,&result);
    CHECK(result.center_locked && coupled.spinning && coupled.last_target_id == r.target_id);
    CHECK(solution.flight_time_s > 0.0f);
    /* Two updates should approach the physical interception fixed point. */
    float expected_x=r.x+r.vx*(r.lead_s+solution.flight_time_s+b.mech_delay_s)-r.r1;
    CHECK(fabsf(result.aim_x_m-expected_x) < 0.005f);
    GimbalBallisticSolution final = Gimbal_BallisticSolve(result.aim_x_m,result.aim_y_m,
        result.aim_z_m,r.pitch_deg, 0.0f,b.speed_mps,b.drag_k,b.max_comp_deg, 0.0f);
    CHECK(solution.comp_deg == final.comp_deg && solution.flight_time_s == final.flight_time_s);
    float mechanical_x=result.aim_x_m;
    b.mech_delay_s=0.0f; GimbalAntiSpin_Reset(&coupled);
    GimbalAntiSpin_SolveWithBallistics(&coupled,&cfg,&r,&b,&result);
    CHECK(mechanical_x-result.aim_x_m > 0.065f);
}

static void CheckLongRangePrediction(void)
{
    const GimbalAntiSpinConfig cfg = DefaultConfig();
    CHECK(cfg.max_predict_s == 0.70f);
    GimbalAntiSpinState state;
    GimbalAntiSpin_Reset(&state);
    Target t = DefaultTarget();
    t.x = 6.0f; t.vx = 1.0f; t.vy = 0.4f; t.vz = 0.1f;
    t.predict_s = 0.428f;
    const GimbalAntiSpinResult out = Solve(&state, &cfg, t);
    CheckPoint(out, t.x+t.vx*t.predict_s-t.r1, t.vy*t.predict_s, t.z+t.vz*t.predict_s);
    CHECK(fabsf(out.aim_x_m-(t.x+t.vx*0.35f-t.r1)) > 0.07f);
    /* End-to-end coupled solve also retains flight+loader+lead >350 ms. */
    GimbalAntiSpinRequest r = {.mode=1U, .target_id=3U, .panels_num=4U,
        .x=6.0f, .vy=0.4f, .r1=0.26f, .r2=0.26f, .lead_s=0.065f};
    const GimbalAntiSpinBallistics b = {.enabled=true, .speed_mps=15.0f,
        .drag_k=0.025f, .max_comp_deg=15.0f, .mech_delay_s=0.035f,
        .muzzle_forward_m=0.1948f};
    GimbalAntiSpinResult predicted;
    GimbalAntiSpin_Reset(&state);
    const GimbalBallisticSolution solution = GimbalAntiSpin_SolveWithBallistics(
        &state,&cfg,&r,&b,&predicted);
    CHECK(solution.valid && !solution.clamped);
    const float horizon = r.lead_s + solution.flight_time_s + b.mech_delay_s;
    CHECK(horizon > 0.35f && horizon < cfg.max_predict_s);
    CHECK(fabsf(predicted.aim_y_m - r.vy*horizon) < 0.001f);
    printf("6.0 m / 428 ms prediction retained; coupled horizon=%.6f s (limit %.2f s)\n",
        (double)horizon,(double)cfg.max_predict_s);
}

int main(void)
{
    {
        GimbalAntiSpinConfig cfg = DefaultConfig();
        cfg.spin_enter_rad_s = 1.5f;
        cfg.spin_exit_rad_s = 1.0f;
        cfg.center_lock_rad_s = 2.0f;
        cfg.center_lock_exit_rad_s = 1.4f;
        GimbalAntiSpinState state;
        GimbalAntiSpin_Reset(&state);
        GimbalAntiSpinRequest request = {
            .mode = 1U, .target_id = 4U, .panels_num = 4U,
            .x = 3.14f, .r1 = 0.245f, .r2 = 0.253f,
            .v_yaw = 2.576f, .lead_s = 0.065f,
        };
        const GimbalAntiSpinBallistics optical = {0};
        GimbalAntiSpinResult out;
        request.yaw = 12.0f * pi / 180.0f - request.v_yaw * request.lead_s;
        CHECK(GimbalAntiSpin_FireWindowAtAge(&state, &cfg, &request, &optical, 0U, 200U, &out));
        CHECK(out.center_locked);
        CHECK(fabsf(out.best_plate_angle_deg - 12.0f) < 0.001f);
        /* Same packet: 20 ms later the phase has crossed the 14 degree edge. */
        CHECK(!GimbalAntiSpin_FireWindowAtAge(&state, &cfg, &request, &optical, 20U, 200U, &out));
        CHECK(!out.fire_window_ok);
        CHECK(fabsf(out.best_plate_angle_deg - (12.0f + 2.576f * 0.020f * 180.0f/pi)) < 0.001f);
        request.yaw = -request.v_yaw * (request.lead_s + 0.200f);
        CHECK(GimbalAntiSpin_FireWindowAtAge(&state, &cfg, &request, &optical, 200U, 200U, &out));
        CHECK(!GimbalAntiSpin_FireWindowAtAge(&state, &cfg, &request, &optical, 201U, 200U, &out));
        CHECK(!out.fire_window_ok && !out.ekf_reconstructed);
        CHECK(!GimbalAntiSpin_FireWindowAtAge(&state, &cfg, &request, &optical, UINT32_MAX, 200U, &out));
        const GimbalAntiSpinBallistics ballistic = {
            .enabled = true, .speed_mps = 21.1f, .drag_k = 0.020f,
            .max_comp_deg = 12.0f, .mech_delay_s = 0.150f, .muzzle_forward_m = 0.1948f,
        };
        const GimbalBallisticSolution flight = Gimbal_BallisticSolve(
            request.x - request.r1, 0.0f, 0.0f, 0.0f, 0.0f,
            ballistic.speed_mps, ballistic.drag_k, ballistic.max_comp_deg,
            ballistic.muzzle_forward_m);
        CHECK(flight.valid && !flight.clamped);
        request.yaw = 12.0f * pi / 180.0f - request.v_yaw *
            (request.lead_s + ballistic.mech_delay_s + flight.flight_time_s);
        CHECK(GimbalAntiSpin_FireWindowAtAge(&state, &cfg, &request, &ballistic, 0U, 200U, &out));
        CHECK(!GimbalAntiSpin_FireWindowAtAge(&state, &cfg, &request, &ballistic, 20U, 200U, &out));
        request.r1 = NAN;
        CHECK(!GimbalAntiSpin_FireWindowAtAge(&state, &cfg, &request, &optical, 0U, 200U, &out));
        CHECK(!out.fire_window_ok);
    }
    CheckCenterLockHysteresis();
    CheckLongRangePrediction();
    CheckCoupledBallistics();
    CheckSlowPhaseAndRates();
    CheckStationaryAndTranslation();
    CheckStationaryTrackedPlateIdentity();
    CheckModerateSpinAndPlateGeometry();
    CheckCenterLockAndWindow();
    CheckHysteresisAndIdentity();
    CheckClampsAndFallbacks();
    CheckLiveTiltedPitchRegression();
    CheckTiltedMovingSpinAndFireWindow();
    CheckTiltedPhaseSweep();
    CheckAttitudeGuards();
    printf("%u tilted world-oracle cases, max facing error %.8f deg\n",
           tilted_cases, max_facing_error_deg);
    if (failures != 0U) {
        fprintf(stderr, "%u/%u gimbal-antispin checks failed\n", failures, checks);
        return 1;
    }
    printf("%u gimbal-antispin checks passed\n", checks);
    return 0;
}
