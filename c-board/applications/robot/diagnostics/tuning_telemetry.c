#include "tuning_telemetry.h"

#include <string.h>

#include "chassis.h"
#include "robot_config.h"
#include "gimbal.h"
#include "input.h"
#include "robot_app.h"
#include "shoot.h"
#include "rm_critical.h"
#include "rm_time.h"
#include "usart.h"

enum {
    TUNING_MAX_CHANNEL_COUNT = 64U,
    TUNING_TAIL_SIZE = 4U,
    TUNING_MAX_FRAME_SIZE =
        (TUNING_MAX_CHANNEL_COUNT * (uint32_t)sizeof(float)) +
        TUNING_TAIL_SIZE,
};

static uint8_t tuning_tx_frame[TUNING_MAX_FRAME_SIZE]
    __attribute__((aligned(4)));
static bool tuning_initialized;
static uint32_t tuning_sent_count;
static uint32_t tuning_dropped_count;

#if ROBOT_TUNING_TELEMETRY_ENABLE
#define TUNING_CMD_LINE_MAX 64U
#define TUNING_RX_DMA_SIZE  256U
static uint8_t tuning_rx_dma[TUNING_RX_DMA_SIZE];
static uint16_t tuning_rx_last_pos;
static volatile char tuning_rx_line[TUNING_CMD_LINE_MAX];
static volatile uint16_t tuning_rx_len;
static volatile uint8_t tuning_rx_overflowed;
static volatile char tuning_cmd_line[TUNING_CMD_LINE_MAX];
static volatile uint8_t tuning_cmd_ready;
static bool tuning_rx_started;
static bool tuning_axis_yaw;
#endif

static uint16_t GetGimbalAxisChannels(bool pitch_axis, float channels[])
{
    ChassisTuningSnapshot chassis = {0};
    GimbalTuningSnapshot gimbal = {0};
    const GimbalAxisTuningSnapshot *axis;
    uint16_t index = 0U;

    if (channels == NULL) {
        return 0U;
    }
    (void)Chassis_GetTuningSnapshot(&chassis);
    (void)Gimbal_GetTuningSnapshot(&gimbal);
    axis = pitch_axis ? &gimbal.pitch : &gimbal.yaw;

    channels[index++] = (float)RmTime_NowMs();
    channels[index++] = (float)axis->control_mode;
    channels[index++] = axis->operator_speed_command_deg_s;
    channels[index++] = axis->hold_target_deg;
    channels[index++] = axis->imu_angle_deg;
    channels[index++] = axis->angle_error_deg;
    channels[index++] = axis->imu_gyro_deg_s;
    channels[index++] = axis->angle_p_deg_s;
    channels[index++] = axis->angle_i_deg_s;
    channels[index++] = axis->angle_d_deg_s;
    channels[index++] = axis->angle_output_deg_s;
    channels[index++] = axis->angle_output_limit_ratio;
    channels[index++] = axis->speed_reference_deg_s;
    channels[index++] = axis->speed_feedback_deg_s;
    channels[index++] = axis->speed_error_deg_s;
    channels[index++] = axis->speed_p_current;
    channels[index++] = axis->speed_i_current;
    channels[index++] = axis->speed_d_current;
    channels[index++] = axis->speed_output_current;
    channels[index++] = axis->speed_output_limit_ratio;
    channels[index++] = (float)axis->motor_current_feedback;
    channels[index++] = (float)axis->encoder_ecd;
    channels[index++] = axis->current_feedforward;
    channels[index++] = gimbal.yaw_offset_logic_deg;
    channels[index++] = chassis.command_wz_rad_s;
    channels[index++] = gimbal.yaw_base_rate_estimate_rad_s;
    channels[index++] = chassis.input_x_intent;
    channels[index++] = chassis.input_y_intent;
    channels[index++] = chassis.command_vx_m_s;
    channels[index++] = chassis.command_vy_m_s;
    channels[index++] = chassis.spin_translation_scale;
    return index;
}

static uint16_t GetDjiSpeedMotorChannels(
    const DJIMotorTuningSnapshot *motor,
    Motor_Speed_Unit_e expected_unit,
    float channels[])
{
    uint16_t index = 0U;

    if (motor == NULL || channels == NULL ||
        motor->control.settings.speed_unit != expected_unit) {
        return 0U;
    }

    channels[index++] = (float)RmTime_NowMs();
    channels[index++] = (float)motor->control.output_active;
    channels[index++] = motor->control.speed.reference;
    channels[index++] = motor->control.speed.measure;
    channels[index++] = motor->control.speed.error;
    channels[index++] = motor->control.speed.p_output;
    channels[index++] = motor->control.speed.i_output;
    channels[index++] = motor->control.speed.d_output;
    channels[index++] = motor->control.speed.output;
    channels[index++] = motor->control.final_output;
    channels[index++] = (float)motor->measure.real_current;
    return index;
}

static uint16_t GetDjiCascadeMotorChannels(
    const DJIMotorTuningSnapshot *motor,
    Motor_Speed_Unit_e expected_unit,
    float channels[])
{
    bool angle_active;
    uint16_t index = 0U;

    if (motor == NULL || channels == NULL ||
        motor->control.settings.speed_unit != expected_unit) {
        return 0U;
    }
    angle_active = motor->control.settings.outer_loop_type == ANGLE_LOOP;

    channels[index++] = (float)RmTime_NowMs();
    channels[index++] = (float)motor->control.output_active;
    channels[index++] = (float)motor->control.settings.outer_loop_type;
    channels[index++] = angle_active ? motor->control.angle.reference : 0.0f;
    channels[index++] = angle_active ? motor->control.angle.measure
                                     : motor->measure.total_angle;
    channels[index++] = angle_active ? motor->control.angle.error : 0.0f;
    channels[index++] = angle_active ? motor->control.angle.p_output : 0.0f;
    channels[index++] = angle_active ? motor->control.angle.i_output : 0.0f;
    channels[index++] = angle_active ? motor->control.angle.d_output : 0.0f;
    channels[index++] = angle_active ? motor->control.angle.output : 0.0f;
    channels[index++] = motor->control.speed.reference;
    channels[index++] = motor->control.speed.measure;
    channels[index++] = motor->control.speed.error;
    channels[index++] = motor->control.speed.p_output;
    channels[index++] = motor->control.speed.i_output;
    channels[index++] = motor->control.speed.d_output;
    channels[index++] = motor->control.speed.output;
    channels[index++] = motor->control.final_output;
    channels[index++] = (float)motor->measure.real_current;
    return index;
}

uint16_t TuningTelemetry_GetYawChannels(float channels[])
{
    return GetGimbalAxisChannels(false, channels);
}

uint16_t TuningTelemetry_GetPitchChannels(float channels[])
{
    return GetGimbalAxisChannels(true, channels);
}

uint16_t TuningTelemetry_GetPitchTuningChannels(float channels[])
{
    uint16_t index;
    float angle_kp = 0.0f;
    float angle_ki = 0.0f;
    float angle_kd = 0.0f;
    float speed_kp = 0.0f;
    float speed_ki = 0.0f;
    float speed_kd = 0.0f;
    float trim_pitch = 0.0f;
    float trim_yaw = 0.0f;
    RemoteControlState remote = {0};
    const Robot_Context_t *robot_context;

    if (channels == NULL) {
        return 0U;
    }
#if ROBOT_TUNING_TELEMETRY_ENABLE
    index = GetGimbalAxisChannels(!tuning_axis_yaw, channels);
#else
    index = GetGimbalAxisChannels(true, channels);
#endif
    if (index == 0U) {
        return 0U;
    }

#if ROBOT_TUNING_TELEMETRY_ENABLE
    if (tuning_axis_yaw) {
        (void)Gimbal_GetYawPidGains(&angle_kp, &angle_ki, &angle_kd,
                                    &speed_kp, &speed_ki, &speed_kd);
    } else
#endif
    {
        (void)Gimbal_GetPitchPidGains(&angle_kp, &angle_ki, &angle_kd,
                                      &speed_kp, &speed_ki, &speed_kd);
    }
    (void)Gimbal_GetVisionAimTrim(&trim_pitch, &trim_yaw);
    (void)Input_GetRemoteState(&remote);
    robot_context = RobotApp_GetContext();

    channels[index++] = angle_kp;
    channels[index++] = angle_ki;
    channels[index++] = angle_kd;
    channels[index++] = speed_kp;
    channels[index++] = speed_ki;
    channels[index++] = speed_kd;
    channels[index++] = trim_pitch;
    channels[index++] = trim_yaw;

    /* Remote input and output-gate state for diagnosing RC no-response. */
    channels[index++] = (float)remote.link_online;
    channels[index++] = (float)remote.data_valid;
    channels[index++] = (float)remote.failsafe;
    channels[index++] = (float)remote.frame_lost;
    channels[index++] = (float)remote.switch_valid_mask;
    channels[index++] = (float)remote.switches[0]; /* SA */
    channels[index++] = (float)remote.switches[1]; /* SB */
    channels[index++] = robot_context != NULL
                            ? (float)robot_context->input.operator_enable_request
                            : 0.0f;
    channels[index++] = robot_context != NULL
                            ? (float)robot_context->emergency_stop
                            : 1.0f;
    channels[index++] = (float)RobotApp_GetSafetyState();
    channels[index++] = (float)RobotApp_GetSafetyReasons();
    channels[index++] = remote.axis_normalized[REMOTE_AXIS_LEFT_X];
    channels[index++] = remote.axis_normalized[REMOTE_AXIS_LEFT_Y];
    channels[index++] = remote.axis_normalized[REMOTE_AXIS_RIGHT_X];
    channels[index++] = remote.axis_normalized[REMOTE_AXIS_RIGHT_Y];
    return index;
}

uint16_t TuningTelemetry_GetLoaderChannels(float channels[])
{
    DJIMotorTuningSnapshot motor;

    if (!Shoot_GetMotorTuningSnapshot(SHOOT_MOTOR_LOADER, &motor)) {
        return 0U;
    }
    return GetDjiCascadeMotorChannels(&motor, MOTOR_SPEED_DEG_PER_SEC,
                                      channels);
}

uint16_t TuningTelemetry_GetFrictionLeftChannels(float channels[])
{
    DJIMotorTuningSnapshot motor;

    if (!Shoot_GetMotorTuningSnapshot(SHOOT_MOTOR_FRICTION_LEFT, &motor)) {
        return 0U;
    }
    return GetDjiSpeedMotorChannels(&motor, MOTOR_SPEED_RAD_PER_SEC, channels);
}

uint16_t TuningTelemetry_GetFrictionRightChannels(float channels[])
{
    DJIMotorTuningSnapshot motor;

    if (!Shoot_GetMotorTuningSnapshot(SHOOT_MOTOR_FRICTION_RIGHT, &motor)) {
        return 0U;
    }
    return GetDjiSpeedMotorChannels(&motor, MOTOR_SPEED_RAD_PER_SEC, channels);
}

uint16_t TuningTelemetry_GetShootStateChannels(float channels[])
{
    ShootTuningSnapshot shoot;
    uint16_t index = 0U;

    if (channels == NULL || !Shoot_GetTuningSnapshot(&shoot)) {
        return 0U;
    }

    channels[index++] = (float)RmTime_NowMs();
    channels[index++] = (float)shoot.input_fire_mode;
    channels[index++] = (float)shoot.fire_trigger_down;
    channels[index++] = (float)shoot.fire_trigger_pressed;
    channels[index++] = (float)shoot.single_trigger_consumed;
    channels[index++] = (float)shoot.single_trigger_activation_count;
    channels[index++] = (float)shoot.shoot_state;
    channels[index++] = (float)shoot.friction_ready;
    channels[index++] = (float)shoot.single_active;
    channels[index++] = (float)shoot.pending_shots;
    channels[index++] = (float)shoot.single_start_count;
    channels[index++] = (float)shoot.single_timeout_count;
    channels[index++] = (float)shoot.loader_jam_state;
    channels[index++] = (float)shoot.loader_jam_retry_count;
    channels[index++] = (float)shoot.loader_jam_fault_count;
    return index;
}

#if ROBOT_TUNING_TELEMETRY_ENABLE
/* Minimal decimal parser: avoids newlib strtof/stdio, which pulls malloc
 * and would fail the formal-firmware no-heap audit. */
static bool ParseFloatToken(const char **cursor, float *out)
{
    const char *p = *cursor;
    bool negative = false;
    bool has_digit = false;
    float value = 0.0f;
    int exponent = 0;

    while (*p == ' ' || *p == '\t' || *p == ',') {
        p++;
    }
    if (*p == '+' || *p == '-') {
        negative = (*p == '-');
        p++;
    }
    while (*p >= '0' && *p <= '9') {
        has_digit = true;
        value = value * 10.0f + (float)(*p - '0');
        p++;
    }
    if (*p == '.') {
        float scale = 0.1f;
        p++;
        while (*p >= '0' && *p <= '9') {
            has_digit = true;
            value += (float)(*p - '0') * scale;
            scale *= 0.1f;
            p++;
        }
    }
    if (!has_digit) {
        return false;
    }
    if (*p == 'e' || *p == 'E') {
        bool exp_negative = false;
        bool exp_has_digit = false;
        int e = 0;
        p++;
        if (*p == '+' || *p == '-') {
            exp_negative = (*p == '-');
            p++;
        }
        while (*p >= '0' && *p <= '9') {
            exp_has_digit = true;
            if (e > 38) {
                return false;
            }
            e = e * 10 + (*p - '0');
            p++;
        }
        if (!exp_has_digit || e > 38) {
            return false;
        }
        exponent = exp_negative ? -e : e;
    }
    while (exponent > 0) {
        value *= 10.0f;
        exponent--;
    }
    while (exponent < 0) {
        value *= 0.1f;
        exponent++;
    }
    *out = negative ? -value : value;
    *cursor = p;
    return true;
}

static bool ParseOneFloat(const char *line, const char *prefix, float *out)
{
    size_t prefix_len = strlen(prefix);
    const char *cursor;

    if (line == NULL || prefix == NULL || out == NULL ||
        strncmp(line, prefix, prefix_len) != 0) {
        return false;
    }
    cursor = line + prefix_len;
    if (!ParseFloatToken(&cursor, out)) {
        return false;
    }
    while (*cursor == ' ' || *cursor == '\t' || *cursor == ',') {
        cursor++;
    }
    return *cursor == '\0';
}

static bool ParseTwoFloats(const char *line, const char *prefix, float out[2])
{
    size_t prefix_len = strlen(prefix);
    const char *cursor;

    if (line == NULL || prefix == NULL || out == NULL ||
        strncmp(line, prefix, prefix_len) != 0) {
        return false;
    }
    cursor = line + prefix_len;
    for (uint32_t i = 0U; i < 2U; i++) {
        if (!ParseFloatToken(&cursor, &out[i])) {
            return false;
        }
    }
    while (*cursor == ' ' || *cursor == '\t' || *cursor == ',') {
        cursor++;
    }
    return *cursor == '\0';
}

static bool ParseThreeFloats(const char *line, const char *prefix, float out[3])
{
    size_t prefix_len = strlen(prefix);
    const char *cursor;

    if (line == NULL || prefix == NULL || out == NULL ||
        strncmp(line, prefix, prefix_len) != 0) {
        return false;
    }
    cursor = line + prefix_len;
    for (uint32_t i = 0U; i < 3U; i++) {
        if (!ParseFloatToken(&cursor, &out[i])) {
            return false;
        }
    }
    while (*cursor == ' ' || *cursor == '\t' || *cursor == ',') {
        cursor++;
    }
    return *cursor == '\0';
}

static void TuningTelemetry_ProcessCommands(void)
{
    char line[TUNING_CMD_LINE_MAX];
    RmCriticalState state;
    bool ready;
    float values[3];
    float pitch_trim;
    float yaw_trim;

    state = RmCritical_Enter();
    ready = tuning_cmd_ready != 0U;
    if (ready) {
        memcpy(line, (const void *)tuning_cmd_line, sizeof(line));
        tuning_cmd_ready = 0U;
    }
    RmCritical_Exit(state);

    if (!ready) {
        return;
    }

    if (ParseThreeFloats(line, "PA", values)) {
        (void)Gimbal_SetPitchAnglePid(values[0], values[1], values[2]);
        return;
    }
    if (ParseThreeFloats(line, "PS", values)) {
        (void)Gimbal_SetPitchSpeedPid(values[0], values[1], values[2]);
        return;
    }
    if (ParseThreeFloats(line, "YA", values)) {
        (void)Gimbal_SetYawAnglePid(values[0], values[1], values[2]);
        return;
    }
    if (ParseThreeFloats(line, "YS", values)) {
        (void)Gimbal_SetYawSpeedPid(values[0], values[1], values[2]);
        return;
    }
    if (ParseOneFloat(line, "VD", &values[0])) {
        (void)Gimbal_SetVisionLatencyMs(values[0]);
        return;
    }
    if (ParseThreeFloats(line, "PF", values)) {
        (void)Gimbal_SetPitchGravityFf(values[0], values[1], values[2]);
        return;
    }
    if (ParseTwoFloats(line, "PF", values)) {
        float ff_gain = 0.0f;
        float ff_horizontal_deg = 0.0f;
        float ff_spring_k = 0.0f;
        if (Gimbal_GetPitchGravityFf(&ff_gain, &ff_horizontal_deg,
                                     &ff_spring_k)) {
            (void)Gimbal_SetPitchGravityFf(values[0], values[1], ff_spring_k);
        }
        return;
    }
    if (ParseOneFloat(line, "PF", &values[0])) {
        float ff_gain = 0.0f;
        float ff_horizontal_deg = 0.0f;
        float ff_spring_k = 0.0f;
        if (Gimbal_GetPitchGravityFf(&ff_gain, &ff_horizontal_deg,
                                     &ff_spring_k)) {
            (void)Gimbal_SetPitchGravityFf(values[0], ff_horizontal_deg,
                                           ff_spring_k);
        }
        return;
    }
    if (strcmp(line, "PR") == 0) {
        (void)Gimbal_ResetPitchPid();
        return;
    }
    if (ParseOneFloat(line, "PT", &values[0]) &&
        Gimbal_GetVisionAimTrim(&pitch_trim, &yaw_trim)) {
        (void)Gimbal_SetVisionAimTrim(values[0], yaw_trim);
        return;
    }
    if (ParseOneFloat(line, "YT", &values[0]) &&
        Gimbal_GetVisionAimTrim(&pitch_trim, &yaw_trim)) {
        (void)Gimbal_SetVisionAimTrim(pitch_trim, values[0]);
        return;
    }
    if (ParseOneFloat(line, "PG", &values[0])) {
        (void)Gimbal_SetBenchPitchReference(values[0]);
        return;
    }
    if (strcmp(line, "PGR") == 0) {
        Gimbal_ClearBenchPitchReference();
        return;
    }
    if (ParseOneFloat(line, "YG", &values[0])) {
        (void)Gimbal_SetBenchYawDeltaReference(values[0]);
        return;
    }
    if (strcmp(line, "YGR") == 0) {
        Gimbal_ClearBenchYawReference();
        return;
    }
    if (strcmp(line, "AXIS Y") == 0) {
        tuning_axis_yaw = true;
        return;
    }
    if (strcmp(line, "AXIS P") == 0) {
        tuning_axis_yaw = false;
        return;
    }
}

static void TuningTelemetry_HandleRxByte(uint8_t byte)
{
    if (byte == '\n' || byte == '\r') {
        if (tuning_rx_len > 0U) {
            if (tuning_rx_overflowed == 0U) {
                tuning_rx_line[tuning_rx_len] = '\0';
                memcpy((void *)tuning_cmd_line, (const void *)tuning_rx_line,
                       (size_t)tuning_rx_len + 1U);
                tuning_cmd_ready = 1U;
            }
            tuning_rx_len = 0U;
            tuning_rx_overflowed = 0U;
        }
    } else if (tuning_rx_len < (TUNING_CMD_LINE_MAX - 1U)) {
        tuning_rx_line[tuning_rx_len++] = (char)byte;
    } else {
        tuning_rx_overflowed = 1U;
    }
}

/*
 * Poll the normal-mode RX DMA from the 20 ms task.  Using RXNE interrupts here
 * is unsafe on the bench: if the DAP UART TX is disconnected/low, the floating
 * RX pin fires RXNE continuously and starves the HAL time base, so the app
 * never reaches RobotTasks_Create().  DMA keeps the interrupt load at the
 * completion level and the task can always make progress.
 */
static void TuningTelemetry_PollRx(UART_HandleTypeDef *uart)
{
    uint16_t remaining;
    uint16_t received;

    if (uart->hdmarx == NULL) {
        return;
    }
    remaining = (uint16_t)__HAL_DMA_GET_COUNTER(uart->hdmarx);
    if (remaining > sizeof(tuning_rx_dma)) {
        remaining = (uint16_t)sizeof(tuning_rx_dma);
    }
    received = (uint16_t)(sizeof(tuning_rx_dma) - remaining);
    if (received < tuning_rx_last_pos) {
        tuning_rx_last_pos = received;
    }
    while (tuning_rx_last_pos < received) {
        TuningTelemetry_HandleRxByte(tuning_rx_dma[tuning_rx_last_pos++]);
    }
    if (remaining == 0U ||
        (remaining < TUNING_CMD_LINE_MAX && tuning_rx_len == 0U)) {
        (void)HAL_UART_AbortReceive(uart);
        tuning_rx_last_pos = 0U;
        (void)HAL_UART_Receive_DMA(uart, tuning_rx_dma,
                                   sizeof(tuning_rx_dma));
        __HAL_UART_DISABLE_IT(uart, UART_IT_ERR);
    }
}

static uint16_t TuningTelemetry_FillChannels(float channels[])
{
    return TuningTelemetry_GetPitchTuningChannels(channels);
}
#endif

bool TuningTelemetry_Init(void)
{
#if ROBOT_TUNING_TELEMETRY_ENABLE
    UART_HandleTypeDef *const uart = &ROBOT_TUNING_UART_HANDLE;

    tuning_initialized = false;
    tuning_sent_count = 0U;
    tuning_dropped_count = 0U;
    memset(tuning_tx_frame, 0, sizeof(tuning_tx_frame));

    if (uart->Instance == NULL || uart->hdmatx == NULL) {
        return false;
    }

    /* MX_USART6_UART_Init() already configured 115200 8N1.  Re-running
     * HAL_UART_Init() here hangs on the bench because the DAP UART is already
     * attached to USART6; keep the generated handle as-is. */

    tuning_rx_len = 0U;
    tuning_rx_overflowed = 0U;
    tuning_cmd_ready = 0U;
    tuning_rx_last_pos = 0U;
    tuning_rx_started = false;
    tuning_initialized = true;
    return true;
#else
    tuning_initialized = false;
    return true;
#endif
}

void TuningTelemetry_Publish(uint32_t now_ms)
{
#if ROBOT_TUNING_TELEMETRY_ENABLE
    static const uint8_t just_float_tail[TUNING_TAIL_SIZE] = {
        0x00U, 0x00U, 0x80U, 0x7FU,
    };
    UART_HandleTypeDef *const uart = &ROBOT_TUNING_UART_HANDLE;
    float channels[TUNING_MAX_CHANNEL_COUNT];
    uint16_t channel_count;
    uint16_t payload_size;
    uint16_t frame_size;

    (void)now_ms;

    if (!tuning_initialized) {
        return;
    }

    /* Start RX DMA from the telemetry task, after the scheduler is stable.
     * Keep UART error interrupts disabled: a disconnected/noisy RX wire must
     * not starve the HAL tick or the motor-control tasks. */
    if (!tuning_rx_started) {
        if (uart->hdmarx != NULL &&
            HAL_UART_Receive_DMA(uart, tuning_rx_dma,
                                 sizeof(tuning_rx_dma)) == HAL_OK) {
            tuning_rx_started = true;
            __HAL_UART_DISABLE_IT(uart, UART_IT_ERR);
        }
    } else {
        TuningTelemetry_PollRx(uart);
        TuningTelemetry_ProcessCommands();
    }

    if (uart->gState != HAL_UART_STATE_READY) {
        tuning_dropped_count++;
        return;
    }

    channel_count = TuningTelemetry_FillChannels(channels);
    if (channel_count == 0U || channel_count > TUNING_MAX_CHANNEL_COUNT) {
        tuning_dropped_count++;
        return;
    }
    payload_size = (uint16_t)(channel_count * sizeof(float));
    frame_size = (uint16_t)(payload_size + TUNING_TAIL_SIZE);
    memcpy(tuning_tx_frame, channels, payload_size);
    memcpy(tuning_tx_frame + payload_size,
           just_float_tail,
           sizeof(just_float_tail));

    if (HAL_UART_Transmit_DMA(uart,
                              tuning_tx_frame,
                              frame_size) == HAL_OK) {
        tuning_sent_count++;
    } else {
        tuning_dropped_count++;
    }
#else
    (void)now_ms;
#endif
}

uint32_t TuningTelemetry_GetSentCount(void)
{
    return tuning_sent_count;
}

uint32_t TuningTelemetry_GetDroppedCount(void)
{
    return tuning_dropped_count;
}
