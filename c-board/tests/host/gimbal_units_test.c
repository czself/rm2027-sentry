#include <float.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "gimbal_units.h"

static unsigned failures;
static unsigned checks;

#define CHECK(condition)                                                       \
    do {                                                                       \
        checks++;                                                              \
        if (!(condition)) {                                                    \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,          \
                    #condition);                                               \
            failures++;                                                        \
        }                                                                      \
    } while (false)

static bool Near(float lhs, float rhs)
{
    return fabsf(lhs - rhs) <= 0.001f;
}

static float BallisticFromInputs(const float values[7])
{
    return Gimbal_BallisticPitchCompDeg(values[0], values[1], values[2],
                                       values[3], values[4], values[5],
                                       values[6]);
}

static GimbalBallisticSolution BallisticSolveFromInputs(const float values[7])
{
    return Gimbal_BallisticSolve(values[0], values[1], values[2], values[3], 0.0f,
                                 values[4], values[5], values[6], 0.0f);
}

/* Independent low-arc vacuum solution in world coordinates, using doubles. */
static double VacuumCompDeg(double distance_m, double height_m, double speed_mps)
{
    const double gravity = 9.80665;
    const double v2 = speed_mps * speed_mps;
    const double discriminant = v2 * v2 -
        gravity * (gravity * distance_m * distance_m + 2.0 * height_m * v2);
    const double launch_rad = atan((v2 - sqrt(discriminant)) /
                                  (gravity * distance_m));

    return -(launch_rad - atan2(height_m, distance_m)) *
           57.2957795130823208768;
}

static void CheckBallisticInputs(void)
{
    const float valid[7] = {3.0f, 0.0f, 0.0f, 0.0f, 15.0f, 0.0f, 15.0f};
    const float nonfinite[] = {NAN, INFINITY, -INFINITY};
    float values[7];

    for (unsigned channel = 0U; channel < 7U; channel++) {
        for (unsigned j = 0U; j < sizeof(nonfinite) / sizeof(nonfinite[0]); j++) {
            memcpy(values, valid, sizeof(values));
            values[channel] = nonfinite[j];
            CHECK(BallisticFromInputs(values) == 0.0f);
            const GimbalBallisticSolution invalid = BallisticSolveFromInputs(values);
            CHECK(invalid.comp_deg == 0.0f);
            CHECK(invalid.flight_time_s == 0.0f);
        }
    }

    CHECK(Gimbal_BallisticPitchCompDeg(0, 0, 0, 0, 15, 0, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(0, 0, 3, 0, 15, 0, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(0.05f, 0, 0, 0, 15, 0, 15) == 0.0f);
    /* Local optical distance is valid, but the world horizontal D is <0.05. */
    CHECK(Gimbal_BallisticPitchCompDeg(0.06f, 0, 0, 60, 15, 0, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 180, 15, 0, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 86, 15, 0, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 0, 0, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 4.99f, 0, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 100.01f, 0, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, -0.01f, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0.5001f, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0, 0) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0, -1) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(4, 0, 0, 0, 15, 0.5f, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(80, 0, 0, 0, 15, 0.025f, 15) == 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(FLT_MAX, 0, 0, 0, 15, 0, 15) == 0.0f);

    /* Inclusive speed bounds and the near-vacuum drag branch remain usable. */
    CHECK(Gimbal_BallisticPitchCompDeg(0.5f, 0, 0, 0, 5, 0, 15) < 0.0f);
    CHECK(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 100, 0, 15) < 0.0f);
    CHECK(Near(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 1e-6f, 15),
               Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0, 15)));
}

static void CheckBallisticPhysics(void)
{
    const float vacuum = Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0, 15);
    const float drag = Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0.025f, 15);
    const float faster = Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 25, 0.025f, 15);
    const double horizontal_analytic = -0.5 * asin(9.80665 * 3.0 / (15.0 * 15.0)) *
                                         57.2957795130823208768;
    const double base_pitch_rad = 6.24 * 0.01745329251994329577;
    const double world_d = 2.68 * cos(-base_pitch_rad);
    const double world_h = 2.68 * sin(-base_pitch_rad);
    const float down_comp = Gimbal_BallisticPitchCompDeg(2.68f, 0, 0, 6.24f,
                                                       15, 0, 15);

    CHECK(vacuum < 0.0f);
    CHECK(fabs((double)vacuum - horizontal_analytic) < 0.02);
    CHECK(drag < vacuum);
    CHECK(drag > vacuum - 1.0f);
    CHECK(faster < 0.0f && fabsf(faster) < fabsf(drag));
    CHECK(fabs((double)down_comp - VacuumCompDeg(world_d, world_h, 15.0)) < 0.005);
    CHECK(Near(vacuum, Gimbal_BallisticPitchCompDeg(1.8f, 2.4f, 0, 0,
                                                  15, 0, 15)));
    CHECK(fabs((double)Gimbal_BallisticPitchCompDeg(3, 0, 1, 0, 15, 0, 15) -
               VacuumCompDeg(3.0, 1.0, 15.0)) < 0.005);
    CHECK(fabs((double)Gimbal_BallisticPitchCompDeg(3, 0, -1, 0, 15, 0, 15) -
               VacuumCompDeg(3.0, -1.0, 15.0)) < 0.005);
    CHECK(Near(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0, 2), -2.0f));
    CHECK(Near(Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0.025f, 0.1f), -0.1f));

    /* Across valid/unreachable trajectories the public output stays bounded. */
    const float ranges[] = {0.06f, 0.5f, 1, 3, 5, 10};
    const float speeds[] = {5, 15, 25, 100};
    const float drags[] = {0, 0.025f, 0.5f};
    const float limits[] = {0.1f, 2, 15};
    for (unsigned r = 0U; r < sizeof(ranges) / sizeof(ranges[0]); r++) {
        for (unsigned v = 0U; v < sizeof(speeds) / sizeof(speeds[0]); v++) {
            for (unsigned k = 0U; k < sizeof(drags) / sizeof(drags[0]); k++) {
                for (unsigned c = 0U; c < sizeof(limits) / sizeof(limits[0]); c++) {
                    const float comp = Gimbal_BallisticPitchCompDeg(
                        ranges[r], 0, 0, 0, speeds[v], drags[k], limits[c]);
                    CHECK(Gimbal_FloatIsFinite(comp) && comp <= 0.0f &&
                          comp >= -limits[c]);
                }
            }
        }
    }
    printf("ballistic vacuum=%.5f deg drag=%.5f deg faster=%.5f deg "
           "down=%.5f deg\n", (double)vacuum, (double)drag, (double)faster,
           (double)down_comp);
}

static void CheckBallisticFlightTime(void)
{
    const double gravity = 9.80665;
    const double rad_per_deg = 0.01745329251994329577;
    const double vacuum_launch = 0.5 * asin(gravity * 3.0 / 225.0);
    const double vacuum_time = 3.0 / (15.0 * cos(vacuum_launch));
    const GimbalBallisticSolution vacuum = Gimbal_BallisticSolve(
        3, 0, 0, 0, 0.0f, 15, 0, 15, 0.0f);
    const GimbalBallisticSolution drag = Gimbal_BallisticSolve(
        3, 0, 0, 0, 0.0f, 15, 0.025f, 15, 0.0f);
    const GimbalBallisticSolution faster = Gimbal_BallisticSolve(
        3, 0, 0, 0, 0.0f, 25, 0.025f, 15, 0.0f);
    const GimbalBallisticSolution clamped = Gimbal_BallisticSolve(
        3, 0, 0, 0, 0.0f, 15, 0.025f, 2, 0.0f);
    const GimbalBallisticSolution tilted = Gimbal_BallisticSolve(
        2.68f, 0, 0, 6.24f, 0.0f, 15, 0, 15, 0.0f);
    const GimbalBallisticSolution tiny_drag = Gimbal_BallisticSolve(
        0.0501f, 0, 0.01f, 0, 0.0f, 15, 1.01e-6f, 15, 0.0f);
    const double drag_launch = -(double)drag.comp_deg * rad_per_deg;
    const double drag_time = expm1(0.025 * 3.0) /
                             (0.025 * 15.0 * cos(drag_launch));
    const double drag_hit = 15.0 * sin(drag_launch) * drag.flight_time_s -
                            0.5 * gravity * drag.flight_time_s * drag.flight_time_s;
    const double tilted_launch = -(6.24 + (double)tilted.comp_deg) * rad_per_deg;
    const double tilted_d = 2.68 * cos(-6.24 * rad_per_deg);
    const double tilted_h = 2.68 * sin(-6.24 * rad_per_deg);
    const double tilted_hit = 15.0 * sin(tilted_launch) * tilted.flight_time_s -
                              0.5 * gravity * tilted.flight_time_s * tilted.flight_time_s;
    const float invalid_inputs[][7] = {
        {0, 0, 0, 0, 15, 0, 15},
        {0.05f, 0, 0, 0, 15, 0, 15},
        {3, 0, 0, 86, 15, 0, 15},
        {3, 0, 0, 0, 4.99f, 0, 15},
        {3, 0, 0, 0, 100.01f, 0, 15},
        {3, 0, 0, 0, 15, -0.01f, 15},
        {3, 0, 0, 0, 15, 0.5001f, 15},
        {3, 0, 0, 0, 15, 0, 0},
        {4, 0, 0, 0, 15, 0.5f, 15},
        {FLT_MAX, 0, 0, 0, 15, 0, 15},
    };

    CHECK(vacuum.comp_deg == Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0, 15));
    CHECK(drag.comp_deg == Gimbal_BallisticPitchCompDeg(3, 0, 0, 0, 15, 0.025f, 15));
    CHECK(fabs((double)vacuum.flight_time_s - vacuum_time) < 1e-6);
    CHECK(fabsf(vacuum.flight_time_s - 0.200f) < 0.001f);
    CHECK(fabs((double)drag.flight_time_s - drag_time) < 1e-6);
    CHECK(fabsf(drag.flight_time_s - 0.208f) < 0.001f);
    CHECK(drag.flight_time_s > vacuum.flight_time_s);
    CHECK(faster.flight_time_s > 0.0f && faster.flight_time_s < drag.flight_time_s);
    CHECK(fabs(drag_hit) < 1e-4);
    CHECK(fabs((double)tilted.flight_time_s - tilted_d / (15.0 * cos(tilted_launch))) < 1e-6);
    CHECK(fabs(tilted_hit - tilted_h) < 1e-4);
    CHECK(clamped.comp_deg == -2.0f);
    /* Flight time belongs to the solved trajectory, not its clipped command. */
    CHECK(clamped.flight_time_s == drag.flight_time_s);
    /* expf(k*D)-1 rounds to zero here: preserve the old correction even
     * though no positive flight time is available for target lead. */
    CHECK(tiny_drag.comp_deg == -15.0f);
    CHECK(tiny_drag.flight_time_s == 0.0f);
    CHECK(Gimbal_FloatIsFinite(tiny_drag.flight_time_s));
    CHECK(Gimbal_BallisticPitchCompDeg(0.0501f, 0, 0.01f, 0, 15, 1.01e-6f, 15)
          == tiny_drag.comp_deg);

    for (unsigned i = 0U; i < sizeof(invalid_inputs) / sizeof(invalid_inputs[0]); i++) {
        const GimbalBallisticSolution invalid = BallisticSolveFromInputs(invalid_inputs[i]);
        CHECK(invalid.comp_deg == 0.0f);
        CHECK(invalid.flight_time_s == 0.0f);
    }
    printf("ballistic flight vacuum=%.7f s drag=%.7f s faster=%.7f s\n",
           (double)vacuum.flight_time_s, (double)drag.flight_time_s,
           (double)faster.flight_time_s);
}

/* Independent expanded double-precision SO(3) matrix, not the production's
 * sequential axis rotations. */
static void RotateOracle(const double v[3], double yaw, double pitch, double roll,
                          double out[3])
{
    const double d2r = acos(-1.0) / 180.0;
    const double cy = cos(yaw*d2r), sy = sin(yaw*d2r);
    const double cp = cos(pitch*d2r), sp = sin(pitch*d2r);
    const double cr = cos(roll*d2r), sr = sin(roll*d2r);
    const double r[3][3] = {
        {cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr},
        {sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr},
        {-sp, cp*sr, cp*cr},
    };
    for (unsigned row = 0U; row < 3U; ++row) {
        out[row] = 0.0;
        for (unsigned col = 0U; col < 3U; ++col) { out[row] += r[row][col]*v[col]; }
    }
}

static void CheckFullWorldRotation(void)
{
    const float x = 3.0f*cosf(20.0f*0.01745329251994329577f);
    const float y = 3.0f*sinf(20.0f*0.01745329251994329577f);
    const GimbalAimReference ref = Gimbal_TargetReferenceDeg(0, -13, 0, x, y, 0, 0.05f);
    const double local[3] = {x, y, 0};
    double world[3];
    RotateOracle(local, 0, -13, 0, world);
    const double expected_pitch = -atan2(world[2], hypot(world[0], world[1])) * 180.0/acos(-1.0);
    const double error = ref.pitch_deg - expected_pitch;
    CHECK(fabs(error) < 0.0001);
    CHECK(fabs((-13.0 - expected_pitch) - (-0.796)) < 0.01);
    printf("SO(3) pitch=-13 yaw_relative=20: old_error=%.3f new_error=%.3f deg\n",
        -13.0-expected_pitch, fabs(error));

    const float attitudes[][3] = {{0,-13,0}, {170,16.5f,9}, {1080,-13,-7}, {-179,5,20}};
    const double vector[3] = {4, 0.8, -0.2};
    for (unsigned i = 0U; i < sizeof(attitudes)/sizeof(attitudes[0]); ++i) {
        const float *a = attitudes[i];
        RotateOracle(vector, a[0], a[1], a[2], world);
        const GimbalVector3 rotated = Gimbal_RotateGimbalToOdom(4, 0.8f, -0.2f, a[0], a[1], a[2]);
        CHECK(fabs(rotated.x-world[0]) < 2e-6);
        CHECK(fabs(rotated.y-world[1]) < 2e-6);
        CHECK(fabs(rotated.z-world[2]) < 2e-6);
        const GimbalAimReference aim = Gimbal_TargetReferenceDeg(a[0], a[1], a[2],
            4, 0.8f, -0.2f, 0.05f);
        const double yaw = atan2(world[1], world[0])*180.0/acos(-1.0);
        CHECK(fabs(remainder(aim.yaw_deg-yaw, 360.0)) < 0.0001);
        CHECK(fabs(aim.yaw_deg-a[0]) < 90.0);
        CHECK(fabs(aim.pitch_deg + atan2(world[2], hypot(world[0],world[1]))*180.0/acos(-1.0)) < 0.0001);
    }
    CHECK(!Gimbal_FloatIsFinite(Gimbal_TargetReferenceDeg(0,0,0,0,0,1,0.05f).pitch_deg));
    CHECK(!Gimbal_FloatIsFinite(Gimbal_TargetReferenceDeg(0,0,NAN,1,0,0,0.05f).yaw_deg));
}

static void CheckMuzzleGeometry(void)
{
    const float ranges[] = {1.5f, 3.0f, 6.0f};
    const float pitches[] = {-13.0f, 0.0f, 16.5f};
    const float drags[] = {0.0f, 0.025f};
    const double length = (double)0.1948f;
    const double speed = 19.8f;
    const double d2r = acos(-1.0)/180.0;
    for (unsigned i = 0U; i < sizeof(ranges)/sizeof(ranges[0]); ++i) {
        const float x = ranges[i]*cosf(20.0f*(float)d2r);
        const float y = ranges[i]*sinf(20.0f*(float)d2r);
        const double local[3] = {x, y, 0.1f};
        for (unsigned p = 0U; p < sizeof(pitches)/sizeof(pitches[0]); ++p) {
            double world[3];
            RotateOracle(local, 0, pitches[p], 7, world);
            const double distance = hypot(world[0], world[1]);
            const double height = world[2];
            for (unsigned k = 0U; k < sizeof(drags)/sizeof(drags[0]); ++k) {
                const GimbalBallisticSolution solution = Gimbal_BallisticSolve(
                    x,y,0.1f,pitches[p],7,(float)speed,drags[k],15,(float)length);
                const GimbalBallisticSolution pivot = Gimbal_BallisticSolve(
                    x,y,0.1f,pitches[p],7,(float)speed,drags[k],15,0);
                CHECK(solution.valid && !solution.clamped);
                CHECK(pivot.valid && !pivot.clamped);
                const double theta = atan2(height,distance) - solution.comp_deg*d2r;
                const double exit_distance = distance-length*cos(theta);
                const double expected_time = drags[k] == 0.0f
                    ? exit_distance/(speed*cos(theta))
                    : expm1(drags[k]*exit_distance)/(drags[k]*speed*cos(theta));
                const double height_hit = length*sin(theta) + speed*sin(theta)*expected_time -
                                          0.5*9.80665*expected_time*expected_time;
                CHECK(fabs(solution.flight_time_s-expected_time) < 2e-6);
                CHECK(fabs(height_hit-height) < 1e-4);
                CHECK(solution.flight_time_s < pivot.flight_time_s);
                CHECK(fabsf(solution.comp_deg) < fabsf(pivot.comp_deg));
            }
        }
        const GimbalBallisticSolution on_axis = Gimbal_BallisticSolve(ranges[i],0,0,0,0,
            (float)speed,0.025f,15,(float)length);
        printf("muzzle L=0.1948 m, pivot range=%.1f m: ToF=%.6f s comp=%.6f deg\n",
            (double)ranges[i], (double)on_axis.flight_time_s, (double)on_axis.comp_deg);
    }
    CHECK(!Gimbal_BallisticSolve(3,0,0,0,NAN,15,0,15,0.1948f).valid);
    CHECK(!Gimbal_BallisticSolve(3,0,0,0,0,15,0,15,NAN).valid);
    CHECK(!Gimbal_BallisticSolve(3,0,0,0,0,15,0,15,-0.1f).valid);
    CHECK(!Gimbal_BallisticSolve(0.2f,0,0,0,0,15,0,15,0.1948f).valid);
}

int main(void)
{
    CheckFullWorldRotation();
    CheckMuzzleGeometry();
    CheckBallisticInputs();
    CheckBallisticPhysics();
    CheckBallisticFlightTime();
    CHECK(Near(Gimbal_RadPerSecToDegPerSec(0.0f), 0.0f));
    CHECK(Near(Gimbal_RadPerSecToDegPerSec(1.0f), 57.2957795f));
    CHECK(Near(Gimbal_RadPerSecToDegPerSec(-3.14159265358979323846f),
               -180.0f));
    CHECK(Near(Gimbal_EstimateBaseRateRadS(1.0f, -7.0f),
               8.0f));
    CHECK(Near(Gimbal_EstimateBaseRateRadS(-1.0f, 7.0f),
               -8.0f));
    CHECK(Near(Gimbal_EstimateBaseRateRadS(NAN, 0.0f),
               0.0f));
    CHECK(Near(Gimbal_GravityFeedforward(0.0f, 0.0f,
                                                 2500.0f, 4000.0f),
               2500.0f));
    CHECK(Near(Gimbal_GravityFeedforward(90.0f, 0.0f,
                                                 2500.0f, 4000.0f),
               0.0f));
    CHECK(Near(Gimbal_GravityFeedforward(0.0f, 0.0f,
                                                 5000.0f, 4000.0f),
               4000.0f));
    CHECK(Near(Gimbal_GravityFeedforward(NAN, 0.0f,
                                                 2500.0f, 4000.0f),
               0.0f));
    CHECK(Near(Gimbal_GravitySpringFeedforward(0.0f, 0.0f,
                                               -4300.0f, 300.0f, 9000.0f),
               -4300.0f));
    CHECK(Near(Gimbal_GravitySpringFeedforward(-10.0f, 0.0f,
                                               -4300.0f, 300.0f, 9000.0f),
               -4300.0f * cosf(-10.0f * 0.01745329251994329577f) - 3000.0f));
    CHECK(Near(Gimbal_GravitySpringFeedforward(10.0f, 0.0f,
                                               -4300.0f, 300.0f, 9000.0f),
               -4300.0f * cosf(10.0f * 0.01745329251994329577f) + 3000.0f));
    CHECK(Near(Gimbal_GravitySpringFeedforward(-25.0f, 0.0f,
                                               -4300.0f, 300.0f, 9000.0f),
               -9000.0f));
    CHECK(Near(Gimbal_GravitySpringFeedforward(0.0f, 0.0f,
                                               -4300.0f, NAN, 9000.0f),
               0.0f));
    CHECK(Near(Gimbal_BaseRateCurrentFeedforward(
                   8.0f, 800.0f, 0.2f, 10000.0f),
               -6400.0f));
    CHECK(Near(Gimbal_BaseRateCurrentFeedforward(
                   -8.0f, 800.0f, 0.2f, 10000.0f),
               6400.0f));
    CHECK(Near(Gimbal_BaseRateCurrentFeedforward(
                   -0.1f, 800.0f, 0.2f, 10000.0f),
               0.0f));
    CHECK(Near(Gimbal_BaseRateCurrentFeedforward(
                   20.0f, 800.0f, 0.2f, 10000.0f),
               -10000.0f));
    CHECK(Near(Gimbal_BaseRateCurrentFeedforward(
                   NAN, 800.0f, 0.2f, 10000.0f),
               0.0f));

    if (failures != 0U) {
        fprintf(stderr, "%u gimbal-unit checks failed\n", failures);
        return 1;
    }

    printf("%u gimbal-unit checks passed\n", checks);
    return 0;
}
