#include "tuning_telemetry.h"

#include <stddef.h>
#include <string.h>

_Static_assert((TUNING_RX_DMA_SIZE & (TUNING_RX_DMA_SIZE - 1U)) == 0U,
               "Ring indexing must survive uint32_t counter rollover");

void TuningTelemetry_RxDrain(TuningTelemetryRx *rx,
                             const uint8_t ring[TUNING_RX_DMA_SIZE],
                             uint32_t before, uint32_t after,
                             void (*on_line)(const char *))
{
    /* Only [after - capacity, before) was stable throughout the copy. */
    const uint32_t advanced = after - before;
    if (advanced >= TUNING_RX_DMA_SIZE ||
        before - rx->consumed > TUNING_RX_DMA_SIZE - advanced) {
        rx->consumed = after - TUNING_RX_DMA_SIZE;
        rx->length = 0U;
        rx->discarding = true;
        if (advanced >= TUNING_RX_DMA_SIZE) {
            return;
        }
    }

    while (rx->consumed != before) {
        uint8_t byte = ring[rx->consumed++ % TUNING_RX_DMA_SIZE];
        if (byte == '\r' || byte == '\n') {
            if (!rx->discarding && rx->length != 0U) {
                rx->line[rx->length] = '\0';
                on_line(rx->line);
            }
            rx->length = 0U;
            rx->discarding = false;
        } else if (byte == '\0' || rx->length == sizeof(rx->line) - 1U) {
            /* Never execute a truncated prefix or suffix as a command. */
            rx->discarding = true;
        } else if (!rx->discarding) {
            rx->line[rx->length++] = (char)byte;
        }
    }
}

bool TuningTelemetry_IsBenchSingleShotCommand(const char *line)
{
    return line != NULL && strcmp(line, "FS") == 0;
}

bool TuningTelemetry_ParseFireCommand(const char *line)
{
    return line != NULL && strcmp(line, "FIRE") == 0;
}

bool TuningTelemetry_ParseAutoFireCommand(const char *line, bool *enabled)
{
    if (line == NULL || enabled == NULL || line[0] != 'A' || line[1] != 'F') {
        return false;
    }
    const char *p = line + 2;
    if (*p != ' ' && *p != '\t') {
        return false;
    }
    while (*p == ' ' || *p == '\t') { p++; }
    if (*p != '0' && *p != '1') {
        return false;
    }
    bool value = *p++ == '1';
    while (*p == ' ' || *p == '\t') { p++; }
    if (*p != '\0') {
        return false;
    }
    *enabled = value;
    return true;
}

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

bool TuningTelemetry_ParseVisionSpeedFfCommand(const char *line, float *gain)
{
    float value;
    if (line == NULL || gain == NULL || line[0] != 'V' || line[1] != 'F' ||
        (line[2] != ' ' && line[2] != '\t') || !ParseOneFloat(line, "VF", &value) ||
        !(value >= 0.0f && value <= 2.0f)) {
        return false;
    }
    *gain = value;
    return true;
}

bool TuningTelemetry_ParseAxisCommand(const char *line, TuningTelemetryAxis *axis)
{
    if (line == NULL || axis == NULL) {
        return false;
    }
    if (strcmp(line, "AXIS P") == 0) {
        *axis = TUNING_AXIS_PITCH;
    } else if (strcmp(line, "AXIS Y") == 0) {
        *axis = TUNING_AXIS_YAW;
    } else if (strcmp(line, "AXIS L") == 0) {
        *axis = TUNING_AXIS_LOADER;
    } else {
        return false;
    }
    return true;
}

#ifndef TUNING_TELEMETRY_RX_ONLY

#include "chassis.h"
#include "robot_config.h"
#include "gimbal.h"
#include "gimbal_units.h"
#include "input.h"
#include "robot_app.h"
#include "deliver.h"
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
_Static_assert(TUNING_CHANNEL_COUNT <= TUNING_MAX_CHANNEL_COUNT,
               "Axis payload must fit the JustFloat DMA buffer");

static uint8_t tuning_tx_frame[TUNING_MAX_FRAME_SIZE]
    __attribute__((aligned(4)));
static bool tuning_initialized;
static uint32_t tuning_sent_count;
static uint32_t tuning_dropped_count;

#if ROBOT_TUNING_TELEMETRY_ENABLE
static uint8_t tuning_rx_dma[TUNING_RX_DMA_SIZE];
static volatile uint32_t tuning_rx_completed;
static TuningTelemetryRx tuning_rx;
static bool tuning_rx_started;
static TuningTelemetryAxis tuning_axis = TUNING_AXIS_PITCH;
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

/* All AXIS modes share exactly the same last 15 RC/safety channels. */
static uint16_t AppendRemoteSafetyChannels(float channels[], uint16_t index)
{
    RemoteControlState remote = {0};
    const Robot_Context_t *robot_context;

    (void)Input_GetRemoteState(&remote);
    robot_context = RobotApp_GetContext();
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

    if (channels == NULL) {
        return 0U;
    }
#if ROBOT_TUNING_TELEMETRY_ENABLE
    index = GetGimbalAxisChannels(tuning_axis != TUNING_AXIS_YAW, channels);
#else
    index = GetGimbalAxisChannels(true, channels);
#endif
    if (index == 0U) {
        return 0U;
    }

#if ROBOT_TUNING_TELEMETRY_ENABLE
    if (tuning_axis == TUNING_AXIS_YAW) {
        (void)Gimbal_GetYawPidGains(&angle_kp, &angle_ki, &angle_kd,
                                    &speed_kp, &speed_ki, &speed_kd);
    } else
#endif
    {
        (void)Gimbal_GetPitchPidGains(&angle_kp, &angle_ki, &angle_kd,
                                      &speed_kp, &speed_ki, &speed_kd);
    }
    (void)Gimbal_GetVisionAimTrim(&trim_pitch, &trim_yaw);

    channels[index++] = angle_kp;
    channels[index++] = angle_ki;
    channels[index++] = angle_kd;
    channels[index++] = speed_kp;
    channels[index++] = speed_ki;
    channels[index++] = speed_kd;
    channels[index++] = trim_pitch;
    channels[index++] = trim_yaw;

    return AppendRemoteSafetyChannels(channels, index);
}

uint16_t TuningTelemetry_GetDeliverTuningChannels(float channels[])
{
    DJIMotorTuningSnapshot loader = {0}, fl = {0}, fr = {0};
    ShootTuningSnapshot deliver = {0};

    if (channels == NULL) {
        return 0U;
    }
    (void)Deliver_GetMotorTuningSnapshot(DELIVER_MOTOR_LOADER, &loader);
    (void)Deliver_GetMotorTuningSnapshot(DELIVER_MOTOR_FRICTION_LEFT, &fl);
    (void)Deliver_GetMotorTuningSnapshot(DELIVER_MOTOR_FRICTION_RIGHT, &fr);
    (void)Deliver_GetTuningSnapshot(&deliver);

    channels[0] = (float)RmTime_NowMs();
    channels[1] = (float)loader.online;
    channels[2] = (float)loader.measure.ecd;
    channels[3] = loader.measure.total_angle;
    channels[4] = loader.measure.total_angle / LOADER_GEAR_RATIO;
    channels[5] = loader.measure.speed_aps;
    channels[6] = (float)loader.measure.real_current;
    channels[7] = loader.control.command_reference;
    channels[8] = loader.control.angle.error;
    channels[9] = loader.control.speed.reference;
    channels[10] = loader.control.speed.measure;
    channels[11] = loader.control.final_output;
    channels[12] = LOADER_ANGLE_STEP;

    /* Both friction speed PIDs use rad/s; keep raw feedback and PID signs. */
    channels[13] = (float)fl.online;
    channels[14] = fl.measure.speed_rad_s;
    channels[15] = fl.control.speed.reference;
    channels[16] = (float)fl.measure.real_current;
    channels[17] = fl.control.final_output;
    channels[18] = (float)fr.online;
    channels[19] = fr.measure.speed_rad_s;
    channels[20] = fr.control.speed.reference;
    channels[21] = (float)fr.measure.real_current;
    channels[22] = fr.control.final_output;

    channels[23] = (float)deliver.deliver_state;
    channels[24] = (float)deliver.friction_ready;
    channels[25] = (float)deliver.single_active;
    channels[26] = (float)deliver.pending_deliveries;
    channels[27] = (float)deliver.single_start_count;
    channels[28] = (float)deliver.single_timeout_count;
    channels[29] = (float)deliver.loader_jam_state;
    channels[30] = (float)deliver.loader_jam_retry_count;
    channels[31] = (float)deliver.loader_jam_fault_count;
    channels[32] = (float)deliver.input_deliver_mode;
    channels[33] = (float)deliver.deliver_trigger_down;
    channels[34] = (float)deliver.single_trigger_activation_count;
#if ROBOT_PROFILE_SENTINEL
    channels[35] = (float)Gimbal_IsSentinelAutoDeliverEnabled();
    channels[36] = (float)Gimbal_IsSentinelFireAuthorized();
#else
    channels[35] = 0.0f;
    channels[36] = 0.0f;
#endif
    channels[37] = 0.0f;
    channels[38] = 0.0f;
    return AppendRemoteSafetyChannels(channels, 39U);
}

uint16_t TuningTelemetry_GetLoaderChannels(float channels[])
{
    DJIMotorTuningSnapshot motor;

    if (!Deliver_GetMotorTuningSnapshot(DELIVER_MOTOR_LOADER, &motor)) {
        return 0U;
    }
    return GetDjiCascadeMotorChannels(&motor, MOTOR_SPEED_DEG_PER_SEC,
                                      channels);
}

uint16_t TuningTelemetry_GetFrictionLeftChannels(float channels[])
{
    DJIMotorTuningSnapshot motor;

    if (!Deliver_GetMotorTuningSnapshot(DELIVER_MOTOR_FRICTION_LEFT, &motor)) {
        return 0U;
    }
    return GetDjiSpeedMotorChannels(&motor, MOTOR_SPEED_RAD_PER_SEC, channels);
}

uint16_t TuningTelemetry_GetFrictionRightChannels(float channels[])
{
    DJIMotorTuningSnapshot motor;

    if (!Deliver_GetMotorTuningSnapshot(DELIVER_MOTOR_FRICTION_RIGHT, &motor)) {
        return 0U;
    }
    return GetDjiSpeedMotorChannels(&motor, MOTOR_SPEED_RAD_PER_SEC, channels);
}

uint16_t TuningTelemetry_GetShootStateChannels(float channels[])
{
    ShootTuningSnapshot deliver;
    uint16_t index = 0U;

    if (channels == NULL || !Deliver_GetTuningSnapshot(&deliver)) {
        return 0U;
    }

    channels[index++] = (float)RmTime_NowMs();
    channels[index++] = (float)deliver.input_deliver_mode;
    channels[index++] = (float)deliver.deliver_trigger_down;
    channels[index++] = (float)deliver.deliver_trigger_pressed;
    channels[index++] = (float)deliver.single_trigger_consumed;
    channels[index++] = (float)deliver.single_trigger_activation_count;
    channels[index++] = (float)deliver.deliver_state;
    channels[index++] = (float)deliver.friction_ready;
    channels[index++] = (float)deliver.single_active;
    channels[index++] = (float)deliver.pending_deliveries;
    channels[index++] = (float)deliver.single_start_count;
    channels[index++] = (float)deliver.single_timeout_count;
    channels[index++] = (float)deliver.loader_jam_state;
    channels[index++] = (float)deliver.loader_jam_retry_count;
    channels[index++] = (float)deliver.loader_jam_fault_count;
    return index;
}

#if ROBOT_TUNING_TELEMETRY_ENABLE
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

static void TuningTelemetry_ProcessCommand(const char *line)
{
    float values[3];
    float pitch_trim;
    float yaw_trim;
    bool auto_deliver_enabled;
    float speed_ff_gain;
    TuningTelemetryAxis axis;

    if (TuningTelemetry_ParseVisionSpeedFfCommand(line, &speed_ff_gain)) {
        (void)Gimbal_SetVisionSpeedFfGain(speed_ff_gain);
        return;
    }
    if (TuningTelemetry_IsBenchSingleShotCommand(line)) {
        (void)Deliver_RequestBenchSingleShot();
        return;
    }
    if (TuningTelemetry_ParseFireCommand(line)) {
        (void)Deliver_RequestDebugSingleShot();
        return;
    }
    if (TuningTelemetry_ParseAutoFireCommand(line, &auto_deliver_enabled)) {
        (void)Gimbal_SetSentinelAutoDeliverEnabled(auto_deliver_enabled);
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
    if (ParseOneFloat(line, "VL", &values[0])) {
        (void)Gimbal_SetVisionTargetLeadMs(values[0]);
        return;
    }
    /* AS <mode>: accept only the exact integer modes before narrowing to u8. */
    if (ParseOneFloat(line, "AS", &values[0])) {
        if (values[0] == 0.0f || values[0] == 1.0f || values[0] == 2.0f) {
            (void)Gimbal_SetVisionAntiSpinMode((uint8_t)values[0]);
        }
        return;
    }
    /* BC <enable> [speed_override_mps [drag_k_per_m]]: omitted values retain
     * their runtime settings. Zero speed selects live referee/fallback speed. */
    if (ParseThreeFloats(line, "BC", values)) {
        if (Gimbal_FloatIsFinite(values[0])) {
            (void)Gimbal_SetVisionBallisticComp(values[0] != 0.0f,
                                               values[1], values[2]);
        }
        return;
    }
    if (ParseTwoFloats(line, "BC", values)) {
        bool enabled = false;
        float speed_override_mps = 0.0f;
        float drag_k_per_m = 0.0f;
        if (Gimbal_FloatIsFinite(values[0]) &&
            Gimbal_GetVisionBallisticComp(&enabled, &speed_override_mps,
                                          &drag_k_per_m)) {
            (void)Gimbal_SetVisionBallisticComp(values[0] != 0.0f,
                                               values[1], drag_k_per_m);
        }
        return;
    }
    if (ParseOneFloat(line, "BC", &values[0])) {
        bool enabled = false;
        float speed_override_mps = 0.0f;
        float drag_k_per_m = 0.0f;
        if (Gimbal_FloatIsFinite(values[0]) &&
            Gimbal_GetVisionBallisticComp(&enabled, &speed_override_mps,
                                          &drag_k_per_m)) {
            (void)Gimbal_SetVisionBallisticComp(values[0] != 0.0f,
                                               speed_override_mps,
                                               drag_k_per_m);
        }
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
    if (TuningTelemetry_ParseAxisCommand(line, &axis)) {
        tuning_axis = axis;
        return;
    }
}

/* Count complete laps on this RX stream only. No parsing or UART RXNE IRQ. */
static void TuningTelemetry_RxComplete(DMA_HandleTypeDef *dma)
{
    (void)dma;
    tuning_rx_completed += TUNING_RX_DMA_SIZE;
}

static bool TuningTelemetry_RxActive(const UART_HandleTypeDef *uart)
{
    return uart->RxState == HAL_UART_STATE_BUSY_RX &&
           (uart->Instance->CR3 & USART_CR3_DMAR) != 0U &&
           (uart->hdmarx->Instance->CR & DMA_SxCR_EN) != 0U &&
           uart->hdmarx->ErrorCode == HAL_DMA_ERROR_NONE &&
           (uart->Instance->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) == 0U;
}

/*
 * Keep RXNE interrupts off. When the DAP UART TX is disconnected or low, the floating
 * RX pin delivers RXNE continuously and starves the HAL time base, so the app
 * never reaches RobotTasks_Create().
 */
static bool TuningTelemetry_StartRx(UART_HandleTypeDef *uart)
{
    DMA_HandleTypeDef *dma = uart->hdmarx;
    if ((uart->RxState != HAL_UART_STATE_READY ||
         (uart->Instance->CR3 & USART_CR3_DMAR) != 0U) &&
        HAL_UART_AbortReceive(uart) != HAL_OK) {
        return false;
    }

    /* Override the generated normal mode only for this dedicated RX stream.
     * Direct mode keeps short lines visible in RAM when NDTR advances. */
    dma->Init.Mode = DMA_CIRCULAR;
    dma->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(dma) != HAL_OK) {
        return false;
    }

    /* HAL briefly enables error interrupts even on a noisy, floating RX pin. */
    RmCriticalState state = RmCritical_Enter();
    tuning_rx_completed = 0U;
    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(uart, tuning_rx_dma,
                                                    sizeof(tuning_rx_dma));
    __HAL_UART_DISABLE_IT(uart, UART_IT_ERR);
    if (status == HAL_OK) {
        __HAL_DMA_DISABLE_IT(dma, DMA_IT_HT);
        dma->XferCpltCallback = TuningTelemetry_RxComplete;
    }
    RmCritical_Exit(state);
    return status == HAL_OK && TuningTelemetry_RxActive(uart);
}

static bool TuningTelemetry_RxPosition(DMA_HandleTypeDef *dma, uint32_t *position)
{
    uint32_t completed = tuning_rx_completed;
    uint32_t remaining = __HAL_DMA_GET_COUNTER(dma);

    /* Defer a sample straddling reload or a pending completion IRQ. */
    if (remaining == 0U || remaining > TUNING_RX_DMA_SIZE ||
        __HAL_DMA_GET_FLAG(dma, __HAL_DMA_GET_TC_FLAG_INDEX(dma)) != RESET ||
        completed != tuning_rx_completed) {
        return false;
    }
    *position = completed + TUNING_RX_DMA_SIZE - remaining;
    return true;
}

static void TuningTelemetry_PollRx(UART_HandleTypeDef *uart)
{
    static uint8_t snapshot[TUNING_RX_DMA_SIZE];
    uint32_t before, after;

    if (uart->hdmarx == NULL || uart->hdmarx->Instance == NULL) {
        return;
    }
    if (!tuning_rx_started || !TuningTelemetry_RxActive(uart)) {
        if (tuning_rx_started) {
            /* A gap may split a line. Resynchronize at the next delimiter. */
            tuning_rx = (TuningTelemetryRx){.discarding = true};
        }
        tuning_rx_started = TuningTelemetry_StartRx(uart);
        return;
    }
    if (!TuningTelemetry_RxPosition(uart->hdmarx, &before) ||
        before == tuning_rx.consumed) {
        return;
    }

    /* Keep the DMA running while commands execute in the telemetry task. */
    __DMB();
    memcpy(snapshot, tuning_rx_dma, sizeof(snapshot));
    __DMB();
    if (TuningTelemetry_RxPosition(uart->hdmarx, &after) &&
        TuningTelemetry_RxActive(uart)) {
        TuningTelemetry_RxDrain(&tuning_rx, snapshot, before, after,
                                TuningTelemetry_ProcessCommand);
    }
}

static uint16_t TuningTelemetry_FillChannels(float channels[])
{
    if (tuning_axis == TUNING_AXIS_LOADER) {
        return TuningTelemetry_GetDeliverTuningChannels(channels);
    }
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

    tuning_rx = (TuningTelemetryRx){0};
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

    /* Defer RX startup until the scheduler is running, independent of TX. */
    TuningTelemetry_PollRx(uart);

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
#endif /* TUNING_TELEMETRY_RX_ONLY */
