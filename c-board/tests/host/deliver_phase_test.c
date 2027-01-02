/* Exercise the production deliver.c command path without hardware. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "deliver.h"
#include "robot_config.h"

CAN_HandleTypeDef hcan1, hcan2;
Robot_Context_t g_robot;
static DJIMotorInstance motors[3];
static unsigned motor_count;
static uint32_t now_ms = 1000U;
static bool af_enabled = (VISION_PHASE_FIRE_GATE_DEFAULT != 0U);
static bool authorized, phase_window_open;
static uint8_t allow_shoot = 1U, allow_loader = 1U;

uint32_t RmTime_NowMs(void) { return now_ms; }
uint8_t MinimalReferee_AllowShoot(void) { return allow_shoot; }
uint8_t MinimalReferee_AllowLoader(void) { return allow_loader; }
float MinimalReferee_FrictionSpeedScale(void) { return 1.0f; }
bool Gimbal_IsSentinelAutoDeliverEnabled(void) { return af_enabled; }
bool Gimbal_IsSentinelFireAuthorized(void) { return authorized; }
bool Gimbal_IsSentinelFireWindowOpen(void) { return phase_window_open; }
bool DJIMotorGlobalOutputEnabled(void) { return true; }
bool DJIMotorIsOnline(const DJIMotorInstance *motor) { return motor != NULL; }

DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    assert(motor_count < 3U);
    DJIMotorInstance *motor = &motors[motor_count++];
    motor->motor_type = config->motor_type;
    motor->motor_settings = config->controller_setting_init_config;
    motor->command_mailbox.settings = config->controller_setting_init_config;
    return motor;
}

bool DJIMotorGetCommand(const DJIMotorInstance *motor, DJIMotorCommand *command)
{
    *command = motor->command_mailbox;
    command->pid_reset_mask = DJI_MOTOR_PID_RESET_NONE;
    return true;
}

bool DJIMotorPublishCommand(DJIMotorInstance *motor, const DJIMotorCommand *command)
{
    motor->command_mailbox = *command;
    return true;
}

bool DJIMotorGetMeasure(const DJIMotorInstance *motor, DJI_Motor_Measure_s *measure)
{
    *measure = motor->measure;
    return true;
}

bool DJIMotorGetControlSnapshot(const DJIMotorInstance *motor, DJIMotorControlSnapshot *snapshot)
{
    *snapshot = motor->control_snapshot;
    return true;
}

static void TickAfter(Input_Data_t *input, uint32_t elapsed_ms)
{
    now_ms += elapsed_ms;
    g_robot.input = *input;
    Deliver_Update(input);
}

static void Tick(Input_Data_t *input)
{
    TickAfter(input, 20U);
}

static void SetLoaderOutAngle(float out_angle_deg)
{
    motors[2].measure.total_angle = out_angle_deg * LOADER_GEAR_RATIO;
}

static ShootTuningSnapshot Snapshot(void)
{
    ShootTuningSnapshot snapshot;
    assert(Deliver_GetTuningSnapshot(&snapshot));
    return snapshot;
}

static void AssertLoader(Motor_Working_Type_e state, Closeloop_Type_e loop, float reference)
{
    assert(motors[2].command_mailbox.working_state == state);
    assert(motors[2].command_mailbox.settings.outer_loop_type == loop);
    assert(fabsf(motors[2].command_mailbox.reference - reference) < 0.001f);
}

static Input_Data_t Ready(void)
{
    Deliver_Stop();
    af_enabled = (VISION_PHASE_FIRE_GATE_DEFAULT != 0U);
    phase_window_open = authorized = false;
    allow_shoot = allow_loader = 1U;
    memset(&motors[2].measure, 0, sizeof(motors[2].measure));
    motors[2].control_snapshot.final_output = 0.0f;
    motors[0].measure.speed_rad_s = motors[1].measure.speed_rad_s = FRICTION_TARGET_SPEED_RAD_S;
    Input_Data_t input = {0};
    input.online = 1U;
    input.control_mode = ROBOT_CONTROL_AUTO_ALIGN;
    input.deliver_mode = ROBOT_DELIVER_CONTINUOUS;
    for (unsigned tick = 0U; tick < 90U; ++tick) {
        Tick(&input);
    }
    assert(Snapshot().friction_ready == 1U);
    return input;
}

static void TestHeldTriggerWindows(void)
{
    Input_Data_t input = Ready();
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input.deliver_trigger_down = 1U;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    assert(motors[2].command_mailbox.pid_reset_mask == DJI_MOTOR_PID_RESET_ALL);
    Tick(&input);
    assert(motors[2].command_mailbox.pid_reset_mask == DJI_MOTOR_PID_RESET_NONE);

    phase_window_open = authorized = true;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    assert(Snapshot().deliver_state == DELIVER_CONTINUOUS);
    assert(LOADER_SPEED_MAX_OUT == 6000.0f);
    phase_window_open = authorized = false;
    motors[2].measure.speed_aps = 3000.0f; /* Moving when the window closes. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    assert(Snapshot().friction_ready == 1U);
    input.deliver_trigger_down = 0U;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);

    /* AF1 never synthesizes a trigger, even with authorization true. */
    phase_window_open = authorized = true;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input.deliver_trigger_down = 1U;
    input.control_mode = ROBOT_CONTROL_SPIN_ALIGN;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
}

static void TestOneToothIn210MsWindow(void)
{
    Input_Data_t input = Ready();
    /* Continuous output angle crosses two full turns; never use encoder modulo. */
    const float start = 715.0f;
    SetLoaderOutAngle(start);
    input.deliver_trigger_down = 1U;
    Tick(&input);
    phase_window_open = authorized = true;
    Tick(&input);
    const uint32_t opened_ms = now_ms;
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    for (unsigned step = 1U; step <= 5U; ++step) {
        SetLoaderOutAngle(start + 6.0f * (float)step);
        Tick(&input);
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    }
    SetLoaderOutAngle(start + 31.99f);
    TickAfter(&input, 10U);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(start + 32.0f);
    TickAfter(&input, 10U);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    assert(motors[2].command_mailbox.pid_reset_mask == DJI_MOTOR_PID_RESET_ALL);
    assert(Snapshot().single_active == 0U && Snapshot().pending_deliveries == 0U);
    for (unsigned tick = 0U; tick < 4U; ++tick) {
        /* Measured braking coast and feedback recoil cannot rearm the window. */
        SetLoaderOutAngle(start + (tick % 2U == 0U ? 40.5f : 31.0f));
        Tick(&input);
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
        assert(motors[2].command_mailbox.pid_reset_mask == DJI_MOTOR_PID_RESET_NONE);
    }
    TickAfter(&input, 10U);
    assert(now_ms - opened_ms == 210U);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    assert(Snapshot().friction_ready == 1U);
    assert(Snapshot().loader_jam_state == DELIVER_LOADER_JAM_IDLE);

    /* Five windows reanchor from feedback, including the measured coast. */
    for (unsigned window = 1U; window < 5U; ++window) {
        phase_window_open = authorized = false;
        Tick(&input);
        const float next_start = start + 40.5f * (float)window;
        SetLoaderOutAngle(next_start);
        phase_window_open = authorized = true;
        Tick(&input);
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
        SetLoaderOutAngle(next_start + 31.99f);
        Tick(&input);
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
        SetLoaderOutAngle(next_start + 32.0f);
        Tick(&input);
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
        SetLoaderOutAngle(next_start + 40.5f);
        Tick(&input);
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    }
}

static void TestEarlyCloseAndAbsoluteTravel(void)
{
    Input_Data_t input = Ready();
    input.deliver_trigger_down = 1U;
    SetLoaderOutAngle(-1080.0f);
    phase_window_open = authorized = true;
    Tick(&input);
    SetLoaderOutAngle(-1055.0f); /* Close after only 25 output degrees. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    phase_window_open = authorized = false;
    motors[2].measure.speed_aps = LOADER_CONTINUOUS_SPEED_DEG_S;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    phase_window_open = authorized = true;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(-1024.0f); /* New window: 31, not the previous window's 56. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(-1021.0f); /* A sample can pass the threshold: 34 >= 32. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);

    phase_window_open = authorized = false;
    Tick(&input);
    phase_window_open = authorized = true;
    Tick(&input);
    SetLoaderOutAngle(-1053.0f); /* Absolute displacement, including negative angles. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
}

static void TestTriggerEntryAndRepress(void)
{
    Input_Data_t input = Ready();
    phase_window_open = authorized = true;
    SetLoaderOutAngle(500.0f);
    Tick(&input); /* Window already open; no operator trigger. */
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input.deliver_trigger_down = 1U;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(520.0f);
    Tick(&input);
    input.deliver_trigger_down = 0U;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input.deliver_trigger_down = 1U;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(532.0f); /* Repress resumes the original 32-degree budget. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    input.deliver_trigger_down = 0U;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input.deliver_trigger_down = 1U;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f); /* Never a second tooth. */

    input.deliver_trigger_down = 0U;
    phase_window_open = authorized = false;
    Tick(&input); /* Close while the trigger is released. */
    phase_window_open = authorized = true;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input.deliver_trigger_down = 1U;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(564.0f);
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);

    /* SC off/on also must not manufacture another budget in an open window. */
    input.deliver_mode = ROBOT_DELIVER_DISABLED;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input.deliver_mode = ROBOT_DELIVER_CONTINUOUS;
    for (unsigned tick = 0U; tick < 90U; ++tick) {
        Tick(&input);
    }
    assert(Snapshot().friction_ready == 1U);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
}

static void TestManualContinuousBypass(void)
{
    const RobotControlMode_e modes[] = {
        ROBOT_CONTROL_FOLLOW, ROBOT_CONTROL_AUTO_ALIGN, ROBOT_CONTROL_SPIN_ALIGN,
    };
    for (unsigned mode = 0U; mode < sizeof(modes) / sizeof(modes[0]); ++mode) {
        Input_Data_t input = Ready();
        input.control_mode = modes[mode];
        af_enabled = mode == 0U; /* FOLLOW with AF1; auto-aim modes with AF0. */
        input.deliver_trigger_down = 1U;
        Tick(&input); /* Unchanged manual ramp starts from zero. */
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
        Tick(&input);
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 2000.0f);
        for (unsigned tick = 0U; tick < 12U; ++tick) {
            authorized = tick % 2U != 0U;
            SetLoaderOutAngle(200.0f * (float)(tick + 1U));
            Tick(&input);
        }
        AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 12960.0f);
        assert(Snapshot().deliver_state == DELIVER_CONTINUOUS);
        assert(LOADER_CONTINUOUS_DELIVERIES_PER_S == 9.0f);
    }
}

static void TestAuthorizationDropWithinOpenWindow(void)
{
    Input_Data_t input = Ready();
    input.deliver_trigger_down = 1U;
    phase_window_open = authorized = true;
    Tick(&input);
    SetLoaderOutAngle(20.0f);
    Tick(&input);
    authorized = false; /* Friction/alignment dropout, but phase has not closed. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    SetLoaderOutAngle(25.0f);
    authorized = true;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(32.0f); /* Original start survives the authorization dropout. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    authorized = false;
    Tick(&input);
    authorized = true;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f); /* Completed stays completed. */
    phase_window_open = authorized = false;
    Tick(&input);
    phase_window_open = authorized = true;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
}

static void TestBenchSingleShotUnchanged(void)
{
    Input_Data_t input = Ready();
    input.deliver_mode = ROBOT_DELIVER_SINGLE;
    Tick(&input);
    const uint32_t before = Snapshot().single_start_count;
    assert(Deliver_RequestBenchSingleShot()); /* AF1, no vision permission. */
    Tick(&input);
    assert(Snapshot().single_start_count == before + 1U);
    assert(Snapshot().single_active == 1U);
    assert(motors[2].command_mailbox.settings.outer_loop_type == ANGLE_LOOP);
    assert(!Deliver_RequestBenchSingleShot());
    for (unsigned tick = 0U; tick < 45U; ++tick) {
        motors[2].measure.total_angle = motors[2].command_mailbox.reference;
        Tick(&input);
    }
    assert(Snapshot().single_active == 0U);
    assert(Snapshot().single_start_count == before + 1U);
    assert(Snapshot().single_timeout_count == 0U);
    assert(Deliver_RequestBenchSingleShot());
    Deliver_Stop();
}

static void TestJamRecoveryCompletesInsideWindow(void)
{
    Input_Data_t input = Ready();
    input.deliver_trigger_down = 1U;
    phase_window_open = authorized = true;
    motors[2].control_snapshot.final_output = LOADER_SPEED_MAX_OUT;
    for (unsigned tick = 0U; tick < 7U; ++tick) {
        Tick(&input);
        SetLoaderOutAngle(25.0f);
    }
    assert(Snapshot().loader_jam_state == DELIVER_LOADER_JAM_REVERSING);
    assert(Snapshot().loader_jam_retry_count == 1U);
    /* Reverse may exceed 32 degrees; the cap must not cancel recovery. */
    SetLoaderOutAngle(-45.0f);
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_JAM_REVERSE_SPEED_DEG_S);
    TickAfter(&input, LOADER_JAM_REVERSE_MS - 20U);
    assert(Snapshot().loader_jam_state == DELIVER_LOADER_JAM_IDLE);
    assert(Snapshot().loader_jam_retry_count == 1U);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
    motors[2].control_snapshot.final_output = 0.0f;
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(-13.01f); /* Recovery reanchors at -45, so this is 31.99. */
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, LOADER_CONTINUOUS_SPEED_DEG_S);
    SetLoaderOutAngle(-13.0f);
    Tick(&input);
    AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
}

static void TestJamAndHardStops(void)
{
    Input_Data_t input = Ready();
    input.deliver_trigger_down = 1U;
    motors[2].control_snapshot.final_output = LOADER_SPEED_MAX_OUT;
    /* Each window contains a stall. Window closure cannot erase retries. */
    for (unsigned attempt = 1U; attempt <= 3U; ++attempt) {
        phase_window_open = authorized = true;
        for (unsigned tick = 0U; tick < 7U; ++tick) {
            Tick(&input);
        }
        const ShootTuningSnapshot jam = Snapshot();
        if (attempt < 3U) {
            assert(jam.loader_jam_state == DELIVER_LOADER_JAM_REVERSING);
            assert(jam.loader_jam_retry_count == attempt);
        } else {
            assert(jam.loader_jam_state == DELIVER_LOADER_JAM_LOCKED);
        }
        phase_window_open = authorized = false;
        Tick(&input);
        if (attempt < 3U) {
            AssertLoader(MOTOR_ENALBED, SPEED_LOOP, 0.0f);
            assert(Snapshot().loader_jam_retry_count == attempt);
        } else {
            AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
            assert(Snapshot().loader_jam_state == DELIVER_LOADER_JAM_LOCKED);
        }
    }
    input.deliver_trigger_down = 0U;
    Tick(&input);
    assert(Snapshot().loader_jam_state == DELIVER_LOADER_JAM_IDLE);
    assert(Snapshot().loader_jam_retry_count == 0U);

    input = Ready();
    input.deliver_trigger_down = 1U;
    allow_loader = 0U;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    allow_loader = 1U;
    allow_shoot = 0U;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input = Ready();
    input.deliver_trigger_down = 1U;
    motors[0].measure.speed_rad_s = motors[1].measure.speed_rad_s = 0.0f;
    for (unsigned tick = 0U; tick < 20U; ++tick) {
        Tick(&input);
    }
    assert(Snapshot().friction_ready == 0U);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
    input.online = 0U;
    Tick(&input);
    AssertLoader(MOTOR_STOP, SPEED_LOOP, 0.0f);
}

int main(void)
{
    assert(VISION_PHASE_FIRE_GATE_DEFAULT == 1U);
    assert(Gimbal_IsSentinelAutoDeliverEnabled());
    assert(SENTINEL_AUTO_DELIVER_ENABLED == 0U);
    assert(Deliver_Init());
    assert(LOADER_PHASE_WINDOW_STEP_DEG == 32.0f);
    assert(LOADER_OUTPUT_STEP_DEG == 40.0f);
    TestHeldTriggerWindows();
    TestOneToothIn210MsWindow();
    TestEarlyCloseAndAbsoluteTravel();
    TestTriggerEntryAndRepress();
    TestAuthorizationDropWithinOpenWindow();
    TestManualContinuousBypass();
    TestBenchSingleShotUnchanged();
    TestJamRecoveryCompletesInsideWindow();
    TestJamAndHardStops();
    assert(VISION_FIRE_MECH_DELAY_MS == 40.0f);
    puts("deliver_phase: 32-degree coast-compensated cutoff, trigger edges, FOLLOW, AF0, FS, jam and hard stops PASS");
    return 0;
}
