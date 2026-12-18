#include <float.h>
#include <stdbool.h>
#include <math.h>
#include <stdio.h>

#include "chassis_follow.h"
#include "chassis_kinematics.h"

static unsigned failures;

#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,           \
                    #condition);                                               \
            failures++;                                                        \
        }                                                                      \
    } while (false)

static bool Near(float lhs, float rhs)
{
    float error = lhs - rhs;
    if (error < 0.0f) {
        error = -error;
    }
    return error <= 0.0002f;
}

static void TestCoordinateRotation(void)
{
    float vx;
    float vy;
    const float half_pi = 1.57079632679489661923f;

    Chassis_RotateToBody(1.0f, 2.0f, 0.0f, &vx, &vy);
    CHECK(Near(vx, 1.0f));
    CHECK(Near(vy, 2.0f));

    /* 云台相对底盘左转 90°：云台前方就是底盘左方。 */
    Chassis_RotateToBody(0.0f, 1.0f, half_pi, &vx, &vy);
    CHECK(Near(vx, 1.0f));
    CHECK(Near(vy, 0.0f));

    /* 此时云台左方就是底盘后方。 */
    Chassis_RotateToBody(1.0f, 0.0f, half_pi, &vx, &vy);
    CHECK(Near(vx, 0.0f));
    CHECK(Near(vy, -1.0f));

    /* 云台相对底盘右转 90° 时方向应严格反对称。 */
    Chassis_RotateToBody(0.0f, 1.0f, -half_pi, &vx, &vy);
    CHECK(Near(vx, -1.0f));
    CHECK(Near(vy, 0.0f));
    Chassis_RotateToBody(1.0f, 0.0f, -half_pi, &vx, &vy);
    CHECK(Near(vx, 0.0f));
    CHECK(Near(vy, 1.0f));
}

static void TestTranslationVectorLimit(void)
{
    float vx = 3.0f;
    float vy = 4.0f;

    Chassis_LimitTranslation(&vx, &vy, 0.75f);
    CHECK(Near(vx, 0.45f));
    CHECK(Near(vy, 0.60f));

    Chassis_LimitTranslation(&vx, &vy, 0.0f);
    CHECK(Near(vx, 0.0f));
    CHECK(Near(vy, 0.0f));
}

static void TestOmniInverseAndNormalization(void)
{
    float speeds[4];

    Chassis_OmniInverse(1.0f, 0.0f, 0.0f, 0.34f, 0.1f,
                                speeds);
    CHECK(Near(speeds[0], 10.0f));
    CHECK(Near(speeds[1], 10.0f));
    CHECK(Near(speeds[2], -10.0f));
    CHECK(Near(speeds[3], -10.0f));

    /* 执行层统一定义 +vy 为车体向前。 */
    Chassis_OmniInverse(0.0f, 1.0f, 0.0f, 0.34f, 0.1f,
                                speeds);
    CHECK(Near(speeds[0], -10.0f));
    CHECK(Near(speeds[1], 10.0f));
    CHECK(Near(speeds[2], -10.0f));
    CHECK(Near(speeds[3], 10.0f));

    speeds[0] = 20.0f;
    speeds[1] = -10.0f;
    speeds[2] = 5.0f;
    speeds[3] = -2.0f;
    Chassis_NormalizeWheelSpeeds(speeds, 10.0f);
    CHECK(Near(speeds[0], 10.0f));
    CHECK(Near(speeds[1], -5.0f));
    CHECK(Near(speeds[2], 2.5f));
    CHECK(Near(speeds[3], -1.0f));
}

static void TestFollowControllerSignAndDamping(void)
{
    ChassisFollowOutput output;
    const float two_pi = 6.28318530717958647692f;

    CHECK(Chassis_CalculateFollowOutput(
        0.2f, 0.0f, 0.0f, 5.0f, 0.0f, 0.1f, 2.5f, &output));
    CHECK(Near(output.p_rad_s, 1.0f));
    CHECK(Near(output.limited_wz_rad_s, 1.0f));

    /* 正误差正在减小时 e_dot<0，正 Kd 必须降低追赶角速度。 */
    CHECK(Chassis_CalculateFollowOutput(
        0.2f, -2.0f, 0.0f, 5.0f, 0.0f, 0.1f, 2.5f, &output));
    CHECK(Near(output.d_rad_s, -0.2f));
    CHECK(Near(output.raw_wz_rad_s, 0.8f));
    CHECK(Near(output.limited_wz_rad_s, 0.8f));

    CHECK(Chassis_CalculateFollowOutput(
        1.0f, 0.0f, 0.0f, 5.0f, 0.0f, 0.1f, 2.5f, &output));
    CHECK(Near(output.limited_wz_rad_s, 2.5f));

    /* 累计角跨过整圈后仍必须走到零位的最近方向。 */
    CHECK(Chassis_CalculateFollowOutput(
        two_pi + 0.2f, 0.0f, 0.0f, 5.0f, 0.0f, 0.1f, 2.5f, &output));
    CHECK(Near(output.p_rad_s, 1.0f));
    CHECK(Chassis_CalculateFollowOutput(
        -two_pi - 0.2f, 0.0f, 0.0f, 5.0f, 0.0f, 0.1f, 2.5f, &output));
    CHECK(Near(output.p_rad_s, -1.0f));

    CHECK(!Chassis_CalculateFollowOutput(
        NAN, 0.0f, 0.0f, 5.0f, 0.0f, 0.1f, 2.5f, &output));
    CHECK(Near(output.limited_wz_rad_s, 0.0f));
}

static void TestFollowRateFeedforward(void)
{
    const float two_pi = 6.28318530717958647692f;
    ChassisFollowOutput output;
    ChassisFollowOutput legacy;

    for (int direction = -1; direction <= 1; direction += 2) {
        const float sign = (float)direction;

        /* 零跟随误差时，单独验证参考角速度的方向与增益。 */
        CHECK(Chassis_CalculateFollowOutputWithRateFeedforward(
            0.0f, 0.0f, 0.0f, 4.0f, 2.0f, 1.0f, 2.5f,
            sign * 3.0f, 0.5f, &output));
        CHECK(Near(output.feedforward_rad_s, sign * 1.5f));
        CHECK(Near(output.raw_wz_rad_s, sign * 1.5f));
        CHECK(Near(output.limited_wz_rad_s, sign * 1.5f));

        /* 跨周后的反馈为 ±4，反向前馈抵消后为 ±1.5，不能先截断反馈。 */
        CHECK(Chassis_CalculateFollowOutputWithRateFeedforward(
            sign * (two_pi + 0.75f), sign * 0.5f, sign * 0.25f,
            4.0f, 2.0f, 1.0f, 2.5f, -sign * 5.0f, 0.5f, &output));
        CHECK(Near(output.p_rad_s, sign * 3.0f));
        CHECK(Near(output.i_rad_s, sign * 0.5f));
        CHECK(Near(output.d_rad_s, sign * 0.5f));
        CHECK(Near(output.feedforward_rad_s, -sign * 2.5f));
        CHECK(Near(output.raw_wz_rad_s, sign * 1.5f));
        CHECK(Near(output.limited_wz_rad_s, sign * 1.5f));

        /* 两项单独都未饱和，只有相加后超过限幅。 */
        CHECK(Chassis_CalculateFollowOutputWithRateFeedforward(
            sign * 0.25f, 0.0f, 0.0f, 4.0f, 2.0f, 1.0f, 2.5f,
            sign * 2.0f, 1.0f, &output));
        CHECK(Near(output.raw_wz_rad_s, sign * 3.0f));
        CHECK(Near(output.limited_wz_rad_s, sign * 2.5f));
    }

    CHECK(Chassis_CalculateFollowOutput(
        0.75f, -0.25f, 0.125f, 4.0f, 2.0f, 1.0f, 2.5f, &legacy));
    CHECK(Chassis_CalculateFollowOutputWithRateFeedforward(
        0.75f, -0.25f, 0.125f, 4.0f, 2.0f, 1.0f, 2.5f,
        -FLT_MAX, 0.0f, &output));
    CHECK(output.p_rad_s == legacy.p_rad_s);
    CHECK(output.i_rad_s == legacy.i_rad_s);
    CHECK(output.d_rad_s == legacy.d_rad_s);
    CHECK(output.raw_wz_rad_s == legacy.raw_wz_rad_s);
    CHECK(output.limited_wz_rad_s == legacy.limited_wz_rad_s);
    CHECK(output.feedforward_rad_s == 0.0f);
    CHECK(legacy.feedforward_rad_s == 0.0f);
}

static void TestInvalidFollowRateFeedforward(void)
{
    static const struct {
        float error;
        float kp;
        float limit;
        float rate;
        float gain;
    } invalid[] = {
        {NAN, 1.0f, 2.5f, 1.0f, 1.0f},
        {1.0f, 1.0f, 0.0f, 1.0f, 1.0f},
        {1.0f, 1.0f, 2.5f, NAN, 0.0f},
        {1.0f, 1.0f, 2.5f, -INFINITY, 1.0f},
        {1.0f, 1.0f, 2.5f, 1.0f, NAN},
        {1.0f, 1.0f, 2.5f, 1.0f, INFINITY},
        {1.0f, 1.0f, 2.5f, FLT_MAX, 2.0f},     /* 前馈乘积溢出 */
        {1.0f, FLT_MAX, 2.5f, FLT_MAX, 1.0f},  /* 合并后溢出 */
    };

    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        ChassisFollowOutput output = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};
        CHECK(!Chassis_CalculateFollowOutputWithRateFeedforward(
            invalid[i].error, 0.0f, 0.0f, invalid[i].kp, 0.0f, 0.0f,
            invalid[i].limit, invalid[i].rate, invalid[i].gain, &output));
        CHECK(output.p_rad_s == 0.0f && output.i_rad_s == 0.0f &&
              output.d_rad_s == 0.0f && output.feedforward_rad_s == 0.0f &&
              output.raw_wz_rad_s == 0.0f && output.limited_wz_rad_s == 0.0f);
    }
    CHECK(!Chassis_CalculateFollowOutputWithRateFeedforward(
        0.0f, 0.0f, 0.0f, 4.0f, 2.0f, 1.0f, 2.5f, 1.0f, 1.0f, NULL));
}

static void TestFullTranslationUsesConfiguredMotorRange(void)
{
    const float motor_max_rad_s = 523.5987756f;
    const float reduction = 19.20320856f;
    const float wheel_radius = 0.075f;
    const float max_translation =
        motor_max_rad_s * wheel_radius / reduction;
    float wheel_speeds[4];

    Chassis_OmniInverse(max_translation, 0.0f, 0.0f,
                                0.34f, wheel_radius, wheel_speeds);
    for (unsigned index = 0U; index < 4U; ++index) {
        const float motor_rad_s = Chassis_WheelToMotorSpeedRadS(
            wheel_speeds[index], reduction);
        CHECK(Near(fabsf(motor_rad_s), motor_max_rad_s));
    }
    CHECK(Near(Chassis_WheelToMotorSpeedRadS(NAN, reduction), 0.0f));
    CHECK(Near(Chassis_WheelToMotorSpeedRadS(1.0f, 0.0f), 0.0f));
}

static void TestSpinPreservesRotationAndScalesTranslation(void)
{
    const float translation[4] = {400.0f, -400.0f, 400.0f, -400.0f};
    const float rotation[4] = {300.0f, 300.0f, 300.0f, 300.0f};
    float output[4];
    float scale;

    CHECK(Chassis_CombineWheelSpeedsPreserveRotation(
        translation, rotation, 500.0f, output, &scale));
    CHECK(Near(scale, 0.5f));
    CHECK(Near(output[0], 500.0f));
    CHECK(Near(output[1], 100.0f));
    CHECK(Near(output[2], 500.0f));
    CHECK(Near(output[3], 100.0f));

    {
        const float full_rotation[4] = {
            500.0f, 500.0f, 500.0f, 500.0f,
        };
        CHECK(Chassis_CombineWheelSpeedsPreserveRotation(
            translation, full_rotation, 500.0f, output, &scale));
        CHECK(Near(scale, 0.0f));
        for (unsigned index = 0U; index < 4U; ++index) {
            CHECK(Near(output[index], 500.0f));
        }
    }

    {
        const float reverse_rotation[4] = {
            -300.0f, -300.0f, -300.0f, -300.0f,
        };
        CHECK(Chassis_CombineWheelSpeedsPreserveRotation(
            translation, reverse_rotation, 500.0f, output, &scale));
        CHECK(Near(scale, 0.5f));
        CHECK(Near(output[0], -100.0f));
        CHECK(Near(output[1], -500.0f));
    }

    {
        const float invalid_translation[4] = {
            NAN, 0.0f, 0.0f, 0.0f,
        };
        CHECK(!Chassis_CombineWheelSpeedsPreserveRotation(
            invalid_translation, rotation, 500.0f, output, &scale));
        CHECK(Near(scale, 0.0f));
        for (unsigned index = 0U; index < 4U; ++index) {
            CHECK(Near(output[index], 0.0f));
        }
    }
}

static void TestInvalidNumbersFailClosed(void)
{
    float vx = NAN;
    float vy = 1.0f;
    float speeds[4] = {1.0f, 2.0f, NAN, 4.0f};

    Chassis_LimitTranslation(&vx, &vy, 0.75f);
    CHECK(Near(vx, 0.0f));
    CHECK(Near(vy, 0.0f));

    Chassis_RotateToBody(1.0f, 2.0f, INFINITY, &vx, &vy);
    CHECK(Near(vx, 0.0f));
    CHECK(Near(vy, 0.0f));

    Chassis_NormalizeWheelSpeeds(speeds, 10.0f);
    CHECK(Near(speeds[0], 0.0f));
    CHECK(Near(speeds[1], 0.0f));
    CHECK(Near(speeds[2], 0.0f));
    CHECK(Near(speeds[3], 0.0f));
}

static void TestNavCommandToBody(void)
{
    float vx;
    float vy;
    const float half_pi = 1.57079632679489661923f;

    /* 车体系直通：0xA6 +X 前进 0.2、+Y 左移 0.1 -> C 板 vx=0.1, vy=0.2。 */
    Chassis_NavToBody(0.2f, 0.1f, 0.0f, false, 1.0f, &vx, &vy);
    CHECK(Near(vx, 0.1f));
    CHECK(Near(vy, 0.2f));

    /* 云台左转 90°：云台前方 = 底盘左方。 */
    Chassis_NavToBody(0.2f, 0.0f, half_pi, true, 1.0f, &vx, &vy);
    CHECK(Near(vx, 0.2f));
    CHECK(Near(vy, 0.0f));

    /* 云台左转 90°：云台左方 = 底盘后方。 */
    Chassis_NavToBody(0.0f, 0.1f, half_pi, true, 1.0f, &vx, &vy);
    CHECK(Near(vx, 0.0f));
    CHECK(Near(vy, -0.1f));

    /* 对角输入：云台系 (左 0.1, 前 0.1) 左转 90° -> 车体 (左 0.1, 后 0.1)。 */
    Chassis_NavToBody(0.1f, 0.1f, half_pi, true, 1.0f, &vx, &vy);
    CHECK(Near(vx, 0.1f));
    CHECK(Near(vy, -0.1f));

    /*
     * 与 chassis.c NAV 分支一致：先按分量限幅，再做向量等比例限幅。
     * 0.6/0.8、max=0.5 -> 分量先变 0.5/0.5，再缩放到 0.3536/0.3536。
     */
    Chassis_NavToBody(0.6f, 0.8f, 0.0f, false, 0.5f, &vx, &vy);
    CHECK(Near(vx, 0.35355338f));
    CHECK(Near(vy, 0.35355338f));

    /* 非法输入或非正限幅必须失效关闭。 */
    Chassis_NavToBody(0.2f, 0.1f, 0.0f, false, 0.0f, &vx, &vy);
    CHECK(Near(vx, 0.0f));
    CHECK(Near(vy, 0.0f));
    Chassis_NavToBody(NAN, 0.1f, 0.0f, false, 1.0f, &vx, &vy);
    CHECK(Near(vx, 0.0f));
    CHECK(Near(vy, 0.0f));
}

static void TestNavDeadzoneSelection(void)
{
    /* NAV 必须使用细小死区，手动模式保持原手感死区。 */
    CHECK(Near(Chassis_SelectDeadzone(false, 0.005f, 0.08f), 0.08f));
    CHECK(Near(Chassis_SelectDeadzone(true, 0.005f, 0.08f), 0.005f));

    /* NAV 使用跟随模式的小轮速死区，避免低速指令被 2.094 rad/s 清零。 */
    CHECK(Near(Chassis_SelectMotorDeadzone(false, false, 0.349f, 2.094f),
               2.094f));
    CHECK(Near(Chassis_SelectMotorDeadzone(false, true, 0.349f, 2.094f),
               0.349f));
    CHECK(Near(Chassis_SelectMotorDeadzone(true, false, 0.349f, 2.094f),
               0.349f));
}

int main(void)
{
    TestCoordinateRotation();
    TestTranslationVectorLimit();
    TestOmniInverseAndNormalization();
    TestFullTranslationUsesConfiguredMotorRange();
    TestSpinPreservesRotationAndScalesTranslation();
    TestInvalidNumbersFailClosed();
    TestFollowControllerSignAndDamping();
    TestFollowRateFeedforward();
    TestInvalidFollowRateFeedforward();
    TestNavCommandToBody();
    TestNavDeadzoneSelection();

    if (failures != 0U) {
        fprintf(stderr, "%u chassis-kinematics checks failed\n", failures);
        return 1;
    }
    puts("chassis-kinematics checks passed");
    return 0;
}
