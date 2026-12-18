/**
 * @file nav_command_test.c
 * @brief 上位机 NAV 接管仲裁主机测试
 * @date 2026-12-02
 *
 * 覆盖：入口条件、去抖、摇杆接管、链路失效锁存、SB 重新选择解锁、
 * 速度限幅与非法输入安全。
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "nav_command_core.h"
#include "robot_config.h"

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, ...)                                \
    do {                                                \
        g_checks++;                                     \
        if (!(cond)) {                                  \
            g_failures++;                               \
            printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                        \
            printf("\n");                               \
        }                                               \
    } while (0)

static Input_Data_t MakeInput(RobotControlMode_e mode)
{
    Input_Data_t in;

    memset(&in, 0, sizeof(in));
    in.online = 1U;
    in.data_valid = 1U;
    in.operator_enable_request = 1U;
    in.control_mode = mode;
    return in;
}

static RmVisionNav MakeNav(float vx, float vy, float wz)
{
    RmVisionNav nav;

    memset(&nav, 0, sizeof(nav));
    nav.flags = RM_VISION_NAV_FLAG_ENABLE;
    nav.seq = 1U;
    nav.vx = vx;
    nav.vy = vy;
    nav.wz = wz;
    return nav;
}

static void Step(NavCommandState *state, const Input_Data_t *in,
                 const RmVisionNav *nav, bool fresh, uint32_t now_ms,
                 Input_Data_t *out)
{
    NavCommand_Step(state, in, nav, fresh, now_ms, out);
}

static void Test_EngageAndClamp(void)
{
    NavCommandState state;
    Input_Data_t in = MakeInput(ROBOT_CONTROL_AUTO_ALIGN);
    Input_Data_t out;
    RmVisionNav nav = MakeNav(0.4f, -0.3f, 0.5f);

    NavCommand_Reset(&state);

    Step(&state, &in, &nav, true, 1000U, &out);
    CHECK(out.nav_active == 0U,
          "must debounce before engaging, active=%u",
          (unsigned)out.nav_active);

    Step(&state, &in, &nav, true, 1080U, &out);
    CHECK(out.nav_active == 1U, "engages after stable window");
    CHECK(fabsf(out.nav_vx_m_s - 0.4f) < 1e-6f, "vx passthrough");
    CHECK(fabsf(out.nav_vy_m_s + 0.3f) < 1e-6f, "vy passthrough");
    CHECK(fabsf(out.nav_wz_rad_s - 0.5f) < 1e-6f, "wz passthrough");

    nav.vx = 100.0f;
    nav.vy = -100.0f;
    nav.wz = 100.0f;
    Step(&state, &in, &nav, true, 1090U, &out);
    CHECK(out.nav_vx_m_s <= CHASSIS_MAX_TRANSLATION_SPEED + 1e-5f,
          "vx clamped");
    CHECK(out.nav_vy_m_s >= -CHASSIS_MAX_TRANSLATION_SPEED - 1e-5f,
          "vy clamped");
    CHECK(out.nav_wz_rad_s <= CHASSIS_MAX_ROTATION_SPEED_RAD_S + 1e-5f,
          "wz clamped");
}

static void Test_WrongModeRejected(void)
{
    NavCommandState state;
    Input_Data_t in = MakeInput(ROBOT_CONTROL_FOLLOW);
    Input_Data_t out;
    RmVisionNav nav = MakeNav(0.2f, 0.0f, 0.0f);

    NavCommand_Reset(&state);
    Step(&state, &in, &nav, true, 1000U, &out);
    Step(&state, &in, &nav, true, 1100U, &out);
    CHECK(out.nav_active == 0U, "NAV rejected outside SB middle");
}

static void Test_HostDisableRejected(void)
{
    NavCommandState state;
    Input_Data_t in = MakeInput(ROBOT_CONTROL_AUTO_ALIGN);
    Input_Data_t out;
    RmVisionNav nav = MakeNav(0.2f, 0.0f, 0.0f);

    nav.flags = 0U;
    NavCommand_Reset(&state);
    Step(&state, &in, &nav, true, 1000U, &out);
    Step(&state, &in, &nav, true, 1100U, &out);
    CHECK(out.nav_active == 0U, "ENABLE=0 must not engage");
}

static void Test_StaleFrameRejected(void)
{
    NavCommandState state;
    Input_Data_t in = MakeInput(ROBOT_CONTROL_AUTO_ALIGN);
    Input_Data_t out;
    RmVisionNav nav = MakeNav(0.2f, 0.0f, 0.0f);

    NavCommand_Reset(&state);
    Step(&state, &in, &nav, false, 1000U, &out);
    Step(&state, &in, &nav, false, 1100U, &out);
    CHECK(out.nav_active == 0U, "stale frame must not engage");
}

static void Test_StickOverrideLatchesUntilReselect(void)
{
    NavCommandState state;
    Input_Data_t in = MakeInput(ROBOT_CONTROL_AUTO_ALIGN);
    Input_Data_t out;
    RmVisionNav nav = MakeNav(0.2f, 0.0f, 0.0f);

    NavCommand_Reset(&state);
    Step(&state, &in, &nav, true, 1000U, &out);
    Step(&state, &in, &nav, true, 1080U, &out);
    CHECK(out.nav_active == 1U, "baseline engages");

    /* 操作者推左摇杆：立即退出并锁存 */
    in.chassis_y_intent = 0.5f;
    Step(&state, &in, &nav, true, 1090U, &out);
    CHECK(out.nav_active == 0U, "stick override exits immediately");
    CHECK(state.locked_out == 1U, "override latches lockout");

    /* 松开摇杆、条件恢复也不能自动恢复 */
    in.chassis_y_intent = 0.0f;
    Step(&state, &in, &nav, true, 1200U, &out);
    Step(&state, &in, &nav, true, 1400U, &out);
    CHECK(out.nav_active == 0U, "lockout must not auto-recover");

    /* SB 拨离中位：清除锁存，但当前不接管 */
    in.control_mode = ROBOT_CONTROL_FOLLOW;
    Step(&state, &in, &nav, true, 1410U, &out);
    CHECK(state.locked_out == 0U, "leaving middle clears lockout");
    CHECK(out.nav_active == 0U, "no NAV outside middle");

    /* 回到中位并重新满足条件：去抖后重新接管 */
    in.control_mode = ROBOT_CONTROL_AUTO_ALIGN;
    Step(&state, &in, &nav, true, 1500U, &out);
    Step(&state, &in, &nav, true, 1580U, &out);
    CHECK(out.nav_active == 1U, "re-select middle re-engages");
}

static void Test_SafetyInputsRejected(void)
{
    NavCommandState state;
    Input_Data_t in = MakeInput(ROBOT_CONTROL_AUTO_ALIGN);
    Input_Data_t out;
    RmVisionNav nav = MakeNav(0.2f, 0.0f, 0.0f);

    NavCommand_Reset(&state);
    in.emergency_stop = 1U;
    Step(&state, &in, &nav, true, 1000U, &out);
    Step(&state, &in, &nav, true, 1100U, &out);
    CHECK(out.nav_active == 0U, "emergency stop rejected");

    NavCommand_Reset(&state);
    in = MakeInput(ROBOT_CONTROL_AUTO_ALIGN);
    in.operator_enable_request = 0U;
    Step(&state, &in, &nav, true, 1000U, &out);
    Step(&state, &in, &nav, true, 1100U, &out);
    CHECK(out.nav_active == 0U, "SA not enabled rejected");

    NavCommand_Reset(&state);
    in = MakeInput(ROBOT_CONTROL_AUTO_ALIGN);
    in.online = 0U;
    Step(&state, &in, &nav, true, 1000U, &out);
    Step(&state, &in, &nav, true, 1100U, &out);
    CHECK(out.nav_active == 0U, "remote offline rejected");
}

static void Test_NullOutputsSafe(void)
{
    NavCommandState state;
    Input_Data_t in = MakeInput(ROBOT_CONTROL_AUTO_ALIGN);
    RmVisionNav nav = MakeNav(0.2f, 0.0f, 0.0f);

    NavCommand_Reset(&state);
    NavCommand_Step(&state, &in, &nav, true, 1000U, NULL); /* 必须安全 */
    NavCommand_Step(NULL, &in, &nav, true, 1000U, NULL);  /* 必须安全 */
    NavCommand_Reset(NULL);                               /* 必须安全 */
}

int main(void)
{
    Test_EngageAndClamp();
    Test_WrongModeRejected();
    Test_HostDisableRejected();
    Test_StaleFrameRejected();
    Test_StickOverrideLatchesUntilReselect();
    Test_SafetyInputsRejected();
    Test_NullOutputsSafe();

    printf("nav_command: %d checks, %d failures\n", g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}