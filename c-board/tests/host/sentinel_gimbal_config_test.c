#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "robot_config.h"
#include "gimbal_units.h"
#include "controller.h"

#define CHECK(v) do { if (!(v)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #v); exit(1); \
} } while (0)

float DWT_GetDeltaT(uint32_t *last)
{
    if (last != NULL) { ++*last; }
    return 0.005f;
}

static void TestSpinYaw(void)
{
    CHECK(YAW_BASE_RATE_CURRENT_FF_K == 960.0f);
    /* Fresh-battery bench gains; reserve 7500 for spin feedforward. */
    CHECK(YAW_ANGLE_KP == 32.0f && YAW_ANGLE_KI == 0.0f && YAW_ANGLE_KD == 0.95f);
    CHECK(YAW_SPEED_KP == 200.0f && YAW_SPEED_KI == 15.0f && YAW_SPEED_KD == 0.0f);
    CHECK(YAW_SPEED_MAX_OUT == 22500.0f && YAW_BASE_RATE_CURRENT_FF_MAX == 7500.0f);
    CHECK(YAW_SPEED_MAX_OUT + YAW_BASE_RATE_CURRENT_FF_MAX <= GM6020_COMMAND_LIMIT);
    CHECK(YAW_SPEED_I_MAX <= YAW_SPEED_MAX_OUT);
    /* +/-7.5 rad/s needs 7200, leaving 300 below the 7500 cap without clipping. */
    const float rates[] = {-7.5f, -5.66f, -5.5f, 5.5f, 5.66f, 7.5f};
    const float cap = fminf(YAW_BASE_RATE_CURRENT_FF_MAX,
                           GM6020_COMMAND_LIMIT - YAW_SPEED_MAX_OUT);
    for (size_t i = 0U; i < sizeof(rates) / sizeof(rates[0]); ++i) {
        const float ff = Gimbal_BaseRateCurrentFeedforward(rates[i],
            YAW_BASE_RATE_CURRENT_FF_K, YAW_BASE_RATE_FF_DEADBAND_RAD_S, cap);
        CHECK(ff == -YAW_BASE_RATE_CURRENT_FF_K * rates[i]);
        CHECK(fabsf(ff) > 5000.0f && fabsf(ff) < cap);
        CHECK(fabsf(ff) + YAW_SPEED_MAX_OUT <= GM6020_COMMAND_LIMIT);
    }
    /* axisy2: total demand approx -5382 at base_rate +5.625 rad/s.
     * Rounded K=960 leaves only 18 command units for the speed PID. */
    CHECK(fabsf(YAW_BASE_RATE_CURRENT_FF_K * 5.625f - 5382.0f) < 20.0f);
    CHECK(Gimbal_BaseRateCurrentFeedforward(100, YAW_BASE_RATE_CURRENT_FF_K,
        YAW_BASE_RATE_FF_DEADBAND_RAD_S, cap) == -cap);
    CHECK(Gimbal_BaseRateCurrentFeedforward(-100, YAW_BASE_RATE_CURRENT_FF_K,
        YAW_BASE_RATE_FF_DEADBAND_RAD_S, cap) == cap);
    CHECK(Gimbal_BaseRateCurrentFeedforward(0, YAW_BASE_RATE_CURRENT_FF_K,
        YAW_BASE_RATE_FF_DEADBAND_RAD_S, cap) == 0);

    const float tau_ms = -(float)MAIN_LOOP_PERIOD_MS / logf(YAW_BASE_RATE_FF_LPF);
    CHECK(tau_ms >= 20 && tau_ms <= 30);
    float filtered = 0.0f, old_filtered = 0.0f;
    for (unsigned i = 0U; i < 3U; ++i) {
        filtered = Gimbal_BaseRateLowPassStep(filtered, 7.5f, YAW_BASE_RATE_FF_LPF);
        old_filtered = Gimbal_BaseRateLowPassStep(old_filtered, 7.5f, 0.85f);
    }
    CHECK(filtered > 0.90f * 7.5f && filtered < 7.5f);
    CHECK(old_filtered < 0.40f * 7.5f);
    /* Alternating +/- half of one CAN RPM quantization bin is attenuated,
     * not amplified; the calibrated gain leaves under 23 command. */
    const float half_bin = 0.5f * 6.283185307179586f / 60.0f;
    filtered = 5.66f;
    for (unsigned i = 0U; i < 20U; ++i) {
        filtered = Gimbal_BaseRateLowPassStep(filtered, 5.66f + half_bin,
                                             YAW_BASE_RATE_FF_LPF);
        filtered = Gimbal_BaseRateLowPassStep(filtered, 5.66f - half_bin,
                                             YAW_BASE_RATE_FF_LPF);
    }
    CHECK(fabsf(filtered - 5.66f) < half_bin);
    CHECK(fabsf(filtered - 5.66f) * YAW_BASE_RATE_CURRENT_FF_K < 23.0f);
    printf("yaw FF K=%.0f cap=%.0f PID=%.0f tau=%.3f ms, 60ms step=%.3f%%\n",
        (double)YAW_BASE_RATE_CURRENT_FF_K, (double)cap, (double)YAW_SPEED_MAX_OUT,
        (double)tau_ms, (double)(100.0f * (1.0f - powf(YAW_BASE_RATE_FF_LPF, 3))));
}

int main(void)
{
    /* af1_test1 calibrated defaults; runtime PT/YT still override these. */
    CHECK(VISION_PITCH_TRIM_DEFAULT_DEG == 5.90f);
    CHECK(VISION_YAW_TRIM_DEFAULT_DEG == 1.25f);
    CHECK(VISION_FIRE_MECH_DELAY_MS == 40.0f);
    TestSpinYaw();
    /* Fresh-battery bench gains suppress the measured 10.9 Hz pitch buzz. */
    CHECK(PITCH_ANGLE_KP == 60.0f && PITCH_ANGLE_KI == 0.0f && PITCH_ANGLE_KD == 0.60f);
    CHECK(PITCH_SPEED_KP == 55.0f && PITCH_SPEED_KI == 75.0f && PITCH_SPEED_KD == 0.0f);
    const float pitch = 1.83f;
    const float above_demand = -2975.0f;
    const float below_demand = -7199.0f;
    const float demand = 0.5f * (above_demand + below_demand);
    const float friction = 0.5f * (above_demand - below_demand);
    const float ff = Gimbal_GravitySpringFeedforward(pitch, PITCH_GRAVITY_HORIZONTAL_DEG,
        PITCH_GRAVITY_FF_K, PITCH_SPRING_FF_K, PITCH_GRAVITY_FF_MAX);
    CHECK(PITCH_GRAVITY_FF_K == -5600.0f);
    CHECK(PITCH_GRAVITY_FF_MAX == 9000.0f);
    CHECK(PITCH_SPEED_MAX_OUT == 15000.0f);
    CHECK(PITCH_SPEED_I_MAX == 12000.0f);
    CHECK(PITCH_SPRING_FF_K == 260.0f);
    CHECK(PITCH_GRAVITY_HORIZONTAL_DEG == 0.0f);
    CHECK(GIMBAL_PITCH_MIN_DEG == -13.0f);
    CHECK(GIMBAL_PITCH_MAX_DEG == 16.5f);
    CHECK(PITCH_SPEED_I_MAX <= PITCH_SPEED_MAX_OUT);
    CHECK(PITCH_SPEED_MAX_OUT + PITCH_GRAVITY_FF_MAX == 24000.0f);
    CHECK(PITCH_SPEED_MAX_OUT + PITCH_GRAVITY_FF_MAX <= 30000.0f);
    CHECK(demand == -5087.0f);
    CHECK(fabsf(friction - 2100.0f) < 25.0f);
    /* Rounded K_g leaves under 50 units at the bidirectional midpoint;
     * either friction branch fits comfortably inside the integral budget. */
    CHECK(fabsf(demand - ff) < 50.0f);
    CHECK(fabsf(above_demand - ff) < PITCH_SPEED_I_MAX);
    CHECK(fabsf(below_demand - ff) < PITCH_SPEED_I_MAX);
    CHECK(GIMBAL_MUZZLE_FORWARD_M == 0.1948f);

    PID_Init_Config_s cfg = {
        .Kp = PITCH_SPEED_KP, .Ki = PITCH_SPEED_KI, .Kd = PITCH_SPEED_KD,
        .IntegralLimit = PITCH_SPEED_I_MAX, .MaxOut = PITCH_SPEED_MAX_OUT,
        .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit |
                   PID_Derivative_On_Measurement,
    };
    PIDInstance pid;
    PIDInit(&pid, &cfg);
    const float hold_deg = pitch;
    float modeled_ff = ff;
    float static_error = hold_deg - pitch;
    /* Constant-load quasi-static equilibrium, using the real firmware PID.
     * This checks saturation removal, not the unknown real motor dynamics. */
    for (unsigned step = 0U; step < 400U; ++step) {
        static_error = (demand - modeled_ff - pid.Iout) /
                       (PITCH_ANGLE_KP * PITCH_SPEED_KP);
        (void)PIDCalculate(&pid, 0.0f, static_error * PITCH_ANGLE_KP);
        modeled_ff = Gimbal_GravitySpringFeedforward(hold_deg - static_error,
            PITCH_GRAVITY_HORIZONTAL_DEG, PITCH_GRAVITY_FF_K,
            PITCH_SPRING_FF_K, PITCH_GRAVITY_FF_MAX);
        CHECK(fabsf(pid.Iout) < PITCH_SPEED_I_MAX);
    }
    CHECK(fabsf(static_error) < 0.05f);

    const float angles[] = {GIMBAL_PITCH_MIN_DEG, 0.0f, pitch, GIMBAL_PITCH_MAX_DEG};
    float peak_ff = 0.0f;
    for (unsigned i = 0U; i < sizeof(angles) / sizeof(angles[0]); ++i) {
        const float a = angles[i] - PITCH_GRAVITY_HORIZONTAL_DEG;
        const float raw = PITCH_GRAVITY_FF_K * cosf(a * 0.01745329251994329577f) +
                          PITCH_SPRING_FF_K * a;
        const float bounded = Gimbal_GravitySpringFeedforward(angles[i],
            PITCH_GRAVITY_HORIZONTAL_DEG, PITCH_GRAVITY_FF_K,
            PITCH_SPRING_FF_K, PITCH_GRAVITY_FF_MAX);
        CHECK(fabsf(raw) < PITCH_GRAVITY_FF_MAX);
        CHECK(bounded == raw);
        CHECK(PITCH_SPEED_MAX_OUT + fabsf(raw) <= 30000.0f);
        peak_ff = fmaxf(peak_ff, fabsf(raw));
        printf("pitch=%+7.3f ff=%+10.3f worst_command=%9.3f margin=%8.3f\n",
            (double)angles[i], (double)raw,
            (double)(PITCH_SPEED_MAX_OUT + fabsf(raw)),
            (double)(30000.0f - PITCH_SPEED_MAX_OUT - fabsf(raw)));
    }
    /* d(FF)/d(pitch)>0 throughout this interval: sin is increasing there,
     * and -K_g is positive. Thus the endpoint bound covers the FULL range. */
    const float min_slope = -PITCH_GRAVITY_FF_K * 0.01745329251994329577f *
        sinf((GIMBAL_PITCH_MIN_DEG - PITCH_GRAVITY_HORIZONTAL_DEG) * 0.01745329251994329577f) +
        PITCH_SPRING_FF_K;
    CHECK(min_slope > 0.0f);
    CHECK(peak_ff < PITCH_GRAVITY_FF_MAX);
    CHECK(PITCH_GRAVITY_FF_MAX - peak_ff > 160.0f);
    printf("midpoint=%.3f ff=%.3f residual_I=%.3f friction=+/-%.3f "
           "full_range_ff_margin=%.3f quasi_static_error=%.6f deg, I=%.3f / %.0f\n",
        (double)demand, (double)ff, (double)(demand - ff), (double)friction,
        (double)(PITCH_GRAVITY_FF_MAX - peak_ff),
        (double)static_error, (double)pid.Iout, (double)PITCH_SPEED_I_MAX);
    return 0;
}
