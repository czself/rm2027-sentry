/**
 * @file minimal_gimbal.c
 * @brief 云台控制模块实现
 *
 * 迁移基准:
 * - Yaw 使用“IMU速度控制 -> 主动制动 -> IMU角度保持”三态
 * - Pitch 始终使用 IMU 角度串级，速度意图按时间推进有限角度目标
 * - 底盘通过公开接口读取云台相对底盘夹角，不再直接耦合电机对象
 */

#include "gimbal.h"

#include <math.h>
#include <string.h>

#include "can.h"
#include "dji_motor.h"
#include "ins_task.h"
#include "robot_config.h"
#include "debug.h"
#include "gimbal_axis_state.h"
#include "gimbal_limits.h"
#include "gimbal_units.h"
#include "robot_types.h"
#include "rm_critical.h"
#include "rm_time.h"
#include "user_lib.h"
#include "vision_link.h"

#if ROBOT_PROFILE_SENTINEL
#include "sentinel_config.h"
#include "sentinel_target_policy.h"
#include "sentinel_referee.h"
#include "sentinel_fire_auth.h"
#include "shoot.h"
#endif

static DJIMotorInstance *motor_yaw = NULL;
static DJIMotorInstance *motor_pitch = NULL;
static uint8_t gimbal_imu_initialized = 0U;

static RobotControlMode_e current_mode = ROBOT_CONTROL_FOLLOW;
static RobotControlMode_e last_mode_logged = ROBOT_CONTROL_FOLLOW;
static uint8_t gimbal_enabled = 0U;
static uint32_t gimbal_debug_last_tick = 0U;

static float yaw_speed_ref_last = 0.0f;
static float pitch_speed_ref_last = 0.0f;
static float yaw_hold_ref = 0.0f;
static float pitch_hold_ref = 0.0f;
/* Bench-only camera-optical-axis aim trim (degrees). */
static float vision_pitch_trim_deg = 0.0f;
static float vision_yaw_trim_deg = 0.0f;
/* Bench-only absolute pitch reference (PG command, IMU deg). */
static float bench_pitch_ref_deg = 0.0f;
static bool bench_pitch_ref_valid = false;
/* Bench-only absolute yaw reference (YG command, IMU total deg). */
static float bench_yaw_ref_deg = 0.0f;
static bool bench_yaw_ref_valid = false;
static float yaw_current_ff = 0.0f;
static float yaw_base_rate_estimate_rad_s = 0.0f;
static uint8_t yaw_base_rate_initialized = 0U;
static float pitch_current_ff = 0.0f;
static float pitch_gravity_ff_k = PITCH_GRAVITY_FF_K;
static float pitch_spring_ff_k = PITCH_SPRING_FF_K;
static float pitch_gravity_horizontal_deg = PITCH_GRAVITY_HORIZONTAL_DEG;
static uint32_t pitch_target_last_update_ms = 0U;

/*
 * 自瞄接管：视觉在线且 TRACKING=1 时，角度目标改由视觉下发。
 * 链路本身做自瞄开关门控（VISION_ENABLE=0 时 RmVisionLink_IsOnline()
 * 恒为 false），因此这里再并联一个编译期判断，关闭视觉时整段逻辑
 * 不参与优化，也不影响现有手动路径。
 */
/* 本周期是否采纳了视觉角度目标。VISION_ENABLE=0 时恒为 0。 */
static uint8_t vision_held = 0U;
/* 上一周期是否仍由视觉拥有角度参考，用于检测降级边沿。 */
static uint8_t vision_owner_last = 0U;

#if VISION_ENABLE
/*
 * 视觉角度参考锁存：目标 (x, y) 是相对“收到该帧时”云台指向的方位，
 * 控制周期通常快于视觉帧率，同一帧会被重复传入。若每周期都用当前
 * IMU 角重算绝对参考，就会把同一个相对方位反复加到已经转动的姿态上，
 * 越追越过。因此只在 seq 变化（新帧）时锁存一次绝对参考。
 */
static uint16_t vision_abs_ref_seq = 0U;
static bool vision_abs_ref_valid = false;
static float vision_abs_yaw_ref_deg = 0.0f;
static float vision_abs_pitch_ref_deg = 0.0f;
static float vision_latency_comp_ms = (float)VISION_LATENCY_COMP_MS;
#endif

/* 200 Hz (5 ms) IMU attitude history buffer (32 samples = 160 ms depth) for
 * aligning delayed vision target frames back to capture-time gimbal attitude. */
#define GIMBAL_IMU_HISTORY_CAP 32U
typedef struct {
    uint32_t timestamp_ms;
    float yaw_deg;
    float pitch_deg;
} GimbalImuHistorySample;

static GimbalImuHistorySample imu_history[GIMBAL_IMU_HISTORY_CAP];
static uint32_t imu_history_head = 0U;
static uint32_t imu_history_count = 0U;

#if ROBOT_PROFILE_SENTINEL
static SentinelTargetPolicyState sentinel_policy_state;
static const SentinelTargetPolicyConfig sentinel_policy_config = {
    .enemy_only        = (SENTINEL_TARGET_POLICY == SENTINEL_TARGET_POLICY_ENEMY_ONLY),
    .min_armors_num    = SENTINEL_TARGET_MIN_ARMORS_NUM,
    .max_armors_num    = SENTINEL_TARGET_MAX_ARMORS_NUM,
    .min_distance_m    = SENTINEL_TARGET_MIN_DISTANCE_M,
    .max_distance_m    = SENTINEL_TARGET_MAX_DISTANCE_M,
    .switch_lock_frames = SENTINEL_TARGET_SWITCH_LOCK_FRAMES,
    .hold_timeout_ms   = SENTINEL_TARGET_HOLD_TIMEOUT_MS,
};
static bool sentinel_hold_active = false;
static bool sentinel_referee_online = false;
static uint8_t sentinel_referee_color = 0U;  /* 0=红 1=蓝 */
static float sentinel_bullet_speed_mps = SENTINEL_FALLBACK_BULLET_SPEED_MPS;
static SentinelFireAuthState sentinel_fire_auth_state;
static const SentinelFireAuthConfig sentinel_fire_auth_config = {
    .gimbal_yaw_error_deg   = SENTINEL_FA_GIMBAL_YAW_ERROR_DEG,
    .gimbal_pitch_error_deg  = SENTINEL_FA_GIMBAL_PITCH_ERROR_DEG,
    .target_stale_ms         = SENTINEL_FA_TARGET_STALE_MS,
};
#endif
/* These three values are written and consumed only by the 5 ms motor task. */
static float motor_yaw_imu_angle_fdb = 0.0f;
static float motor_yaw_imu_speed_fdb = 0.0f;
static float motor_pitch_imu_angle_fdb = 0.0f;
static float motor_pitch_imu_speed_fdb = 0.0f;
static AxisCtrlMode_e last_yaw_ctrl_mode = AXIS_CTRL_ANGLE;
static GimbalAxisState yaw_control_state = {
    .mode = AXIS_CTRL_ANGLE,
};
static uint8_t yaw_pid_reset_request = DJI_MOTOR_PID_RESET_NONE;
static uint8_t pitch_pid_reset_request = DJI_MOTOR_PID_RESET_NONE;

static const GimbalPitchLimitConfig pitch_limit_config = {
    .min_angle_deg = GIMBAL_PITCH_MIN_DEG,
    .max_angle_deg = GIMBAL_PITCH_MAX_DEG,
};

static const GimbalAxisStateConfig yaw_control_config = {
    .brake_speed_epsilon = YAW_BRAKE_SPEED_EPS,
    .brake_stable_count_required = YAW_BRAKE_STABLE_COUNT,
    .brake_timeout_ms = YAW_BRAKE_TIMEOUT_MS,
};

static float MotorTotalAngle(const DJIMotorInstance *motor)
{
    DJI_Motor_Measure_s measure;

    return (motor != NULL && DJIMotorGetMeasure(motor, &measure))
               ? measure.total_angle
               : 0.0f;
}

static float MotorSingleRoundAngle(const DJIMotorInstance *motor)
{
    DJI_Motor_Measure_s measure;

    return (motor != NULL && DJIMotorGetMeasure(motor, &measure))
               ? measure.angle_single_round
               : 0.0f;
}

static float MotorSpeed(const DJIMotorInstance *motor)
{
    DJI_Motor_Measure_s measure;

    return (motor != NULL && DJIMotorGetMeasure(motor, &measure))
               ? measure.speed_aps
               : 0.0f;
}

static float MotorSpeedRadS(const DJIMotorInstance *motor)
{
    DJI_Motor_Measure_s measure;

    return (motor != NULL && DJIMotorGetMeasure(motor, &measure))
               ? measure.speed_rad_s
               : 0.0f;
}

static float ClampFloat(float value, float min_value, float max_value)
{
    if (!Gimbal_FloatIsFinite(value) ||
        !Gimbal_FloatIsFinite(min_value) ||
        !Gimbal_FloatIsFinite(max_value) ||
        min_value > max_value) {
        return 0.0f;
    }
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static float OutputLimitRatio(float output, float max_abs_output)
{
    if (!Gimbal_FloatIsFinite(output) ||
        !Gimbal_FloatIsFinite(max_abs_output) ||
        max_abs_output <= 0.0f) {
        return 0.0f;
    }
    return ClampFloat(output / max_abs_output, -1.0f, 1.0f);
}

static float WrapAngleDeg180(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static bool ReadAttitude(attitude_t *attitude)
{
    return (gimbal_imu_initialized != 0U) && INS_Read(attitude);
}

static void RequestYawPidReset(uint8_t mask)
{
    yaw_pid_reset_request |= mask & DJI_MOTOR_PID_RESET_ALL;
}

static void RequestPitchPidReset(uint8_t mask)
{
    pitch_pid_reset_request |= mask & DJI_MOTOR_PID_RESET_ALL;
}

static bool PublishYawCommand(Closeloop_Type_e outer_loop,
                              float reference,
                              Motor_Working_Type_e working_state,
                              bool imu_available)
{
    DJIMotorCommand command;

    if (!DJIMotorGetCommand(motor_yaw, &command)) {
        return false;
    }
    command.settings.angle_feedback_source =
        imu_available ? OTHER_FEED : MOTOR_FEED;
    command.settings.speed_feedback_source =
        imu_available ? OTHER_FEED : MOTOR_FEED;
    command.settings.outer_loop_type = outer_loop;
    command.reference = reference;
    command.current_feedforward = yaw_current_ff;
    command.external_input_mask |= DJI_MOTOR_EXTERNAL_CURRENT_FF;
    command.working_state = working_state;
    command.pid_reset_mask = yaw_pid_reset_request;
    if (!DJIMotorPublishCommand(motor_yaw, &command)) {
        return false;
    }

    yaw_pid_reset_request = DJI_MOTOR_PID_RESET_NONE;
    return true;
}

static bool PublishPitchCommand(Closeloop_Type_e outer_loop,
                                float reference,
                                Motor_Working_Type_e working_state,
                                bool imu_available)
{
    DJIMotorCommand command;

    if (!DJIMotorGetCommand(motor_pitch, &command)) {
        return false;
    }
    command.settings.angle_feedback_source =
        imu_available ? OTHER_FEED : MOTOR_FEED;
    command.settings.speed_feedback_source =
        imu_available ? OTHER_FEED : MOTOR_FEED;
    command.settings.outer_loop_type = outer_loop;
    command.reference = reference;
    command.current_feedforward = pitch_current_ff;
    command.external_input_mask |= DJI_MOTOR_EXTERNAL_CURRENT_FF;
    command.working_state = working_state;
    command.pid_reset_mask = pitch_pid_reset_request;
    if (!DJIMotorPublishCommand(motor_pitch, &command)) {
        return false;
    }

    pitch_pid_reset_request = DJI_MOTOR_PID_RESET_NONE;
    return true;
}

static void ResetYawState(void)
{
    GimbalAxisState_Init(&yaw_control_state);
    last_yaw_ctrl_mode = AXIS_CTRL_ANGLE;
}

static float GetYawSpeedFeedback(void)
{
    attitude_t attitude = {0};

    if (ReadAttitude(&attitude)) {
        return Gimbal_RadPerSecToDegPerSec(attitude.Gyro[2]);
    }
    return (motor_yaw != NULL) ? MotorSpeed(motor_yaw) : 0.0f;
}

static float GetYawAngleFeedback(bool imu_available,
                                 const attitude_t *attitude)
{
    if (imu_available && attitude != NULL &&
        Gimbal_FloatIsFinite(attitude->YawTotalAngle)) {
        return attitude->YawTotalAngle;
    }
    return MotorTotalAngle(motor_yaw);
}

static void UpdateYawControlMode(const Input_Data_t *input,
                                 uint32_t now_ms,
                                 bool imu_available,
                                 const attitude_t *attitude)
{
    float angle_feedback;
    float speed_feedback;
    GimbalAxisTransition transition;

    if (input == NULL) {
        return;
    }

    angle_feedback = GetYawAngleFeedback(imu_available, attitude);
    speed_feedback = imu_available && attitude != NULL
                         ? Gimbal_RadPerSecToDegPerSec(
                               attitude->Gyro[2])
                         : MotorSpeed(motor_yaw);

    if (!GimbalAxisState_Update(
            &yaw_control_state,
            &yaw_control_config,
            input->yaw_control_active != 0U,
            speed_feedback,
            now_ms,
            &transition)) {
        GimbalAxisState_Init(&yaw_control_state);
        yaw_hold_ref = angle_feedback;
        RequestYawPidReset(DJI_MOTOR_PID_RESET_ALL);
        return;
    }

    /* 速度/制动阶段持续跟随当前角，进入角度保持时不会产生位置阶跃。 */
    if (yaw_control_state.mode != AXIS_CTRL_ANGLE || transition.changed) {
        yaw_hold_ref = angle_feedback;
    }

    if (transition.changed) {
        if (transition.current_mode == AXIS_CTRL_BRAKE) {
            RequestYawPidReset(DJI_MOTOR_PID_RESET_SPEED);
        } else {
            RequestYawPidReset(DJI_MOTOR_PID_RESET_ALL);
        }
    }
}

static void UpdatePitchGravityFeedforward(bool imu_available,
                                          float pitch_imu_deg)
{
    RmCriticalState state;
    float ff_k;
    float ff_spring_k;
    float ff_horizontal_deg;
    float pitch_ff_raw;

    if (motor_pitch == NULL || !imu_available ||
        !Gimbal_FloatIsFinite(pitch_imu_deg)) {
        pitch_current_ff = 0.0f;
        return;
    }

    state = RmCritical_Enter();
    ff_k = pitch_gravity_ff_k;
    ff_spring_k = pitch_spring_ff_k;
    ff_horizontal_deg = pitch_gravity_horizontal_deg;
    RmCritical_Exit(state);

    pitch_ff_raw = Gimbal_GravitySpringFeedforward(
        pitch_imu_deg, ff_horizontal_deg,
        ff_k, ff_spring_k, PITCH_GRAVITY_FF_MAX);
    pitch_current_ff = pitch_current_ff * PITCH_FF_LPF +
                       pitch_ff_raw * (1.0f - PITCH_FF_LPF);
}

static void UpdateYawBaseRateFeedforward(bool imu_available,
                                         float imu_yaw_rate_rad_s,
                                         bool spin_mode)
{
    float motor_relative_rate_rad_s;
    float raw_base_rate_rad_s;

    if (!spin_mode || !imu_available || motor_yaw == NULL ||
        !Gimbal_FloatIsFinite(imu_yaw_rate_rad_s)) {
        yaw_current_ff = 0.0f;
        yaw_base_rate_estimate_rad_s = 0.0f;
        yaw_base_rate_initialized = 0U;
        return;
    }

    motor_relative_rate_rad_s = MotorSpeedRadS(motor_yaw);
    raw_base_rate_rad_s = Gimbal_EstimateBaseRateRadS(
        imu_yaw_rate_rad_s, motor_relative_rate_rad_s);
    if (!Gimbal_FloatIsFinite(raw_base_rate_rad_s)) {
        yaw_current_ff = 0.0f;
        yaw_base_rate_estimate_rad_s = 0.0f;
        yaw_base_rate_initialized = 0U;
        return;
    }

    if (yaw_base_rate_initialized == 0U) {
        yaw_base_rate_estimate_rad_s = raw_base_rate_rad_s;
        yaw_base_rate_initialized = 1U;
    } else {
        yaw_base_rate_estimate_rad_s =
            yaw_base_rate_estimate_rad_s * YAW_BASE_RATE_FF_LPF +
            raw_base_rate_rad_s * (1.0f - YAW_BASE_RATE_FF_LPF);
    }
    yaw_current_ff = Gimbal_BaseRateCurrentFeedforward(
        yaw_base_rate_estimate_rad_s,
        YAW_BASE_RATE_CURRENT_FF_K,
        YAW_BASE_RATE_FF_DEADBAND_RAD_S,
        YAW_BASE_RATE_CURRENT_FF_MAX);
}

static float GetPitchSpeedFeedback(void)
{
    attitude_t attitude = {0};

    if (ReadAttitude(&attitude)) {
        return Gimbal_RadPerSecToDegPerSec(attitude.Gyro[0]);
    }
    /* Pitch 控制坐标固定为 IMU，禁止在运行时静默切换到反向电机坐标。 */
    return 0.0f;
}

bool Gimbal_Init(void)
{
    Motor_Init_Config_s yaw_config;
    Motor_Init_Config_s pitch_config;
    attitude_t attitude;

    if (!GimbalPitchLimit_IsConfigValid(&pitch_limit_config)) {
        MDBG_GMB("invalid pitch limit config");
        return false;
    }

#if ROBOT_PROFILE_SENTINEL
    SentinelTargetPolicy_Init(&sentinel_policy_state);
    SentinelFireAuth_Init(&sentinel_fire_auth_state);
    sentinel_hold_active = false;
#endif

    if (!Gimbal_FloatIsFinite(YAW_BASE_RATE_CURRENT_FF_K) ||
        YAW_BASE_RATE_CURRENT_FF_K < 0.0f ||
        !Gimbal_FloatIsFinite(YAW_BASE_RATE_CURRENT_FF_MAX) ||
        YAW_BASE_RATE_CURRENT_FF_MAX < 0.0f ||
        !Gimbal_FloatIsFinite(YAW_BASE_RATE_FF_LPF) ||
        YAW_BASE_RATE_FF_LPF < 0.0f ||
        YAW_BASE_RATE_FF_LPF >= 1.0f ||
        !Gimbal_FloatIsFinite(YAW_BASE_RATE_FF_DEADBAND_RAD_S) ||
        YAW_BASE_RATE_FF_DEADBAND_RAD_S < 0.0f ||
        !Gimbal_FloatIsFinite(YAW_SPEED_I_MAX) || YAW_SPEED_I_MAX < 0.0f ||
        YAW_SPEED_I_MAX > YAW_SPEED_MAX_OUT ||
        !Gimbal_FloatIsFinite(PITCH_SPEED_I_MAX) ||
        PITCH_SPEED_I_MAX < 0.0f ||
        PITCH_SPEED_I_MAX > PITCH_SPEED_MAX_OUT ||
        !Gimbal_FloatIsFinite(PITCH_GRAVITY_FF_K) ||
        !Gimbal_FloatIsFinite(PITCH_SPRING_FF_K) ||
        !Gimbal_FloatIsFinite(PITCH_GRAVITY_FF_MAX) ||
        PITCH_GRAVITY_FF_MAX < 0.0f ||
        !Gimbal_FloatIsFinite(PITCH_FF_LPF) || PITCH_FF_LPF < 0.0f ||
        PITCH_FF_LPF >= 1.0f ||
        PITCH_MOTOR_OUTPUT_REVERSED > 1U ||
        (YAW_SPEED_MAX_OUT + YAW_BASE_RATE_CURRENT_FF_MAX) >
            GM6020_COMMAND_LIMIT ||
        (PITCH_SPEED_MAX_OUT + PITCH_GRAVITY_FF_MAX) >
            GM6020_COMMAND_LIMIT) {
        MDBG_GMB("invalid gimbal control config");
        return false;
    }

    gimbal_imu_initialized =
        (INS_InitWithTimeout(ROBOT_IMU_INIT_TIMEOUT_MS) != NULL) ? 1U : 0U;
    motor_yaw_imu_angle_fdb = 0.0f;
    motor_yaw_imu_speed_fdb = 0.0f;
    motor_pitch_imu_angle_fdb = 0.0f;
    motor_pitch_imu_speed_fdb = 0.0f;

    if (gimbal_imu_initialized == 0U) {
        MDBG_SYS("INS init failed status=%u sensor_error=0x%02x",
                 (unsigned)INS_GetInitStatus(),
                 (unsigned)INS_GetSensorInitError());
        return false;
    }

    yaw_config = (Motor_Init_Config_s){
        .motor_type = GM6020,
        .can_init_config = {
            .can_handle = &YAW_CAN,
            .tx_id = YAW_MOTOR_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = YAW_ANGLE_KP,
                .Ki = YAW_ANGLE_KI,
                .Kd = YAW_ANGLE_KD,
                .IntegralLimit = 500.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = YAW_ANGLE_MAX_OUT,
            },
            .speed_PID = {
                .Kp = YAW_SPEED_KP,
                .Ki = YAW_SPEED_KI,
                .Kd = YAW_SPEED_KD,
                .IntegralLimit = YAW_SPEED_I_MAX,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = YAW_SPEED_MAX_OUT,
            },
            .other_angle_feedback_ptr = (gimbal_imu_initialized != 0U)
                                            ? &motor_yaw_imu_angle_fdb
                                            : NULL,
            .other_speed_feedback_ptr = (gimbal_imu_initialized != 0U)
                                            ? &motor_yaw_imu_speed_fdb
                                            : NULL,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .speed_unit = MOTOR_SPEED_DEG_PER_SEC,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
    };

    pitch_config = (Motor_Init_Config_s){
        .motor_type = GM6020,
        .can_init_config = {
            .can_handle = &PITCH_CAN,
            .tx_id = PITCH_MOTOR_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = PITCH_ANGLE_KP,
                .Ki = PITCH_ANGLE_KI,
                .Kd = PITCH_ANGLE_KD,
                .IntegralLimit = 500.0f,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = PITCH_ANGLE_MAX_OUT,
            },
            .speed_PID = {
                .Kp = PITCH_SPEED_KP,
                .Ki = PITCH_SPEED_KI,
                .Kd = PITCH_SPEED_KD,
                .IntegralLimit = PITCH_SPEED_I_MAX,
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                .MaxOut = PITCH_SPEED_MAX_OUT,
            },
            .other_angle_feedback_ptr = (gimbal_imu_initialized != 0U)
                                            ? &motor_pitch_imu_angle_fdb
                                            : NULL,
            .other_speed_feedback_ptr = (gimbal_imu_initialized != 0U)
                                            ? &motor_pitch_imu_speed_fdb
                                            : NULL,
        },
        .controller_setting_init_config = {
            .angle_feedback_source = OTHER_FEED,
            .speed_feedback_source = OTHER_FEED,
            .speed_unit = MOTOR_SPEED_DEG_PER_SEC,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP | SPEED_LOOP,
            .feedforward_flag = CURRENT_FEEDFORWARD,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
            .feedback_reverse_flag = PITCH_MOTOR_OUTPUT_REVERSED
                                         ? FEEDBACK_DIRECTION_REVERSE
                                         : FEEDBACK_DIRECTION_NORMAL,
        },
    };

    motor_yaw = DJIMotorInit(&yaw_config);
    motor_pitch = DJIMotorInit(&pitch_config);

    if ((motor_yaw == NULL) || (motor_pitch == NULL)) {
        MDBG_SYS("gimbal motor registration failed yaw=%u pitch=%u",
                 motor_yaw != NULL ? 1U : 0U,
                 motor_pitch != NULL ? 1U : 0U);
    }

    ResetYawState();
    vision_held = 0U;
    vision_owner_last = 0U;
#if VISION_ENABLE
    vision_abs_ref_valid = false;
#endif
    if (motor_yaw != NULL) {
        bool imu_available = ReadAttitude(&attitude);

        yaw_hold_ref = imu_available ? attitude.YawTotalAngle
                                     : MotorTotalAngle(motor_yaw);
        RequestYawPidReset(DJI_MOTOR_PID_RESET_ALL);
        (void)PublishYawCommand(ANGLE_LOOP, yaw_hold_ref, MOTOR_STOP,
                                imu_available);
    }

    if (motor_pitch != NULL) {
        bool imu_available = ReadAttitude(&attitude);

        pitch_hold_ref = GimbalPitchLimit_ClampAngleReference(
            PITCH_STARTUP_CENTER_DEG, imu_available,
            imu_available ? attitude.Pitch : 0.0f,
            &pitch_limit_config);
        RequestPitchPidReset(DJI_MOTOR_PID_RESET_ALL);
        (void)PublishPitchCommand(ANGLE_LOOP, pitch_hold_ref, MOTOR_STOP,
                                  imu_available);
    }

    current_mode = ROBOT_CONTROL_FOLLOW;
    last_mode_logged = current_mode;
    MDBG_GMB("limits yaw_dps=%ld pitch_dps=%ld gravity_k=%ld gravity_max=%ld horizontal_x10=%ld",
             (long)GIMBAL_YAW_MAX_SPEED_DEG_S,
             (long)GIMBAL_PITCH_MAX_SPEED_DEG_S,
             (long)PITCH_GRAVITY_FF_K,
             (long)PITCH_GRAVITY_FF_MAX,
             (long)(PITCH_GRAVITY_HORIZONTAL_DEG * 10.0f));
    return (gimbal_imu_initialized != 0U) && (motor_yaw != NULL) &&
           (motor_pitch != NULL);
}

void Gimbal_MotorStep(void)
{
    attitude_t attitude;
    RmCriticalState state;
    uint32_t now_ms;

    if (!ReadAttitude(&attitude)) {
        return;
    }

    motor_yaw_imu_angle_fdb = attitude.YawTotalAngle;
    motor_yaw_imu_speed_fdb =
        Gimbal_RadPerSecToDegPerSec(attitude.Gyro[2]);
    motor_pitch_imu_angle_fdb = attitude.Pitch;
    motor_pitch_imu_speed_fdb =
        Gimbal_RadPerSecToDegPerSec(attitude.Gyro[0]);

    if (Gimbal_FloatIsFinite(attitude.YawTotalAngle) &&
        Gimbal_FloatIsFinite(attitude.Pitch)) {
        now_ms = RmTime_NowMs();
        state = RmCritical_Enter();
        imu_history[imu_history_head].timestamp_ms = now_ms;
        imu_history[imu_history_head].yaw_deg = attitude.YawTotalAngle;
        imu_history[imu_history_head].pitch_deg = attitude.Pitch;
        imu_history_head = (imu_history_head + 1U) % GIMBAL_IMU_HISTORY_CAP;
        if (imu_history_count < GIMBAL_IMU_HISTORY_CAP) {
            imu_history_count++;
        }
        RmCritical_Exit(state);
    }
}

#if VISION_ENABLE
static bool LookupImuAttitudeAt(uint32_t target_ms,
                                float *yaw_deg,
                                float *pitch_deg)
{
    GimbalImuHistorySample copy[GIMBAL_IMU_HISTORY_CAP];
    RmCriticalState state;
    uint32_t head;
    uint32_t count;
    uint32_t oldest;

    if (yaw_deg == NULL || pitch_deg == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    head = imu_history_head;
    count = imu_history_count;
    if (count > 0U) {
        memcpy(copy, imu_history, sizeof(copy));
    }
    RmCritical_Exit(state);

    if (count == 0U) {
        return false;
    }

    oldest = (head + GIMBAL_IMU_HISTORY_CAP - count) % GIMBAL_IMU_HISTORY_CAP;
    if ((int32_t)(target_ms - copy[oldest].timestamp_ms) <= 0) {
        *yaw_deg = copy[oldest].yaw_deg;
        *pitch_deg = copy[oldest].pitch_deg;
        return true;
    }

    for (uint32_t i = 0U; i + 1U < count; i++) {
        uint32_t idx0 = (oldest + i) % GIMBAL_IMU_HISTORY_CAP;
        uint32_t idx1 = (oldest + i + 1U) % GIMBAL_IMU_HISTORY_CAP;
        uint32_t t0 = copy[idx0].timestamp_ms;
        uint32_t t1 = copy[idx1].timestamp_ms;

        if ((int32_t)(target_ms - t1) <= 0) {
            uint32_t span = t1 - t0;
            float alpha = (span > 0U)
                              ? (float)(target_ms - t0) / (float)span
                              : 1.0f;
            if (alpha < 0.0f) {
                alpha = 0.0f;
            } else if (alpha > 1.0f) {
                alpha = 1.0f;
            }
            *yaw_deg = copy[idx0].yaw_deg +
                       alpha * (copy[idx1].yaw_deg - copy[idx0].yaw_deg);
            *pitch_deg = copy[idx0].pitch_deg +
                         alpha * (copy[idx1].pitch_deg - copy[idx0].pitch_deg);
            return true;
        }
    }

    {
        uint32_t newest =
            (head + GIMBAL_IMU_HISTORY_CAP - 1U) % GIMBAL_IMU_HISTORY_CAP;
        *yaw_deg = copy[newest].yaw_deg;
        *pitch_deg = copy[newest].pitch_deg;
    }
    return true;
}
#endif

#if VISION_ENABLE
/*
 * 自瞄状态打印，用来回答实板联调时唯一真正要紧的问题：
 * "为什么没接管"。计数按**每秒增量**打印而不是累计值——累计值要靠人工
 * 做差才知道当前还在不在收帧，而这恰恰是最常需要看的一条。
 * 各字段的含义（均为最近一个统计周期内的增量）：
 *   rx   = 0          → 一个字节都没收到：接线 / 波特率 / 上位机没在发
 *   crc/fmt > 0       → 收到了但帧不同步：协议版本或长度字段不一致
 *   tgt > 0 但 idle   → 目标帧正常，是 TRACKING=0 或云台不在角度保持态
 *   rej > 0           → 目标被判为非有限值（NaN/Inf），算法侧发散了
 * 非自瞄模式下不打印，但基线仍跟随更新，避免刚切进自瞄时把历史计数
 * 当成"这一秒收到的帧"打出来。
 */
static void LogVisionStatus(uint32_t now_ms, bool target_ready,
                            float yaw_err_deg, float pitch_err_deg)
{
    static uint32_t last_log_ms = 0U;
    static RmVisionLinkStats last = {0};
    RmVisionLinkStats stats;
    bool report;

    if (!RmVisionLink_GetStats(&stats)) {
        return;
    }

    report = RobotControl_IsAutoAim(current_mode) &&
             ((now_ms - last_log_ms) >= VISION_STATUS_LOG_PERIOD_MS);
    if (report) {
        uint32_t reject_now =
            stats.rejected_not_armed + stats.rejected_nonfinite;
        uint32_t reject_last =
            last.rejected_not_armed + last.rejected_nonfinite;

        last_log_ms = now_ms;
#if ROBOT_PROFILE_SENTINEL
        {
            RefereeCombatSnapshot combat;
            if (SentinelReferee_GetCombatSnapshot(&combat, now_ms)) {
                sentinel_referee_online = true;
                sentinel_referee_color = combat.enemy_color;
                sentinel_bullet_speed_mps = combat.bullet_speed_mps;
            } else {
                sentinel_referee_online = false;
                sentinel_bullet_speed_mps = SENTINEL_FALLBACK_BULLET_SPEED_MPS;
            }
        }
        MDBG_GMB("aim %s online=%u rx=%u crc=%u fmt=%u tgt=%u rej=%u id=%u n=%u sto=%s"
                 " ref=%c bs=%.0f ye=%.1f pe=%.1f fa=%s far=%s",
                 target_ready ? "ACTIVE" : "idle",
                 RmVisionLink_IsOnline() ? 1U : 0U,
                 (unsigned)(stats.rx_frames - last.rx_frames),
                 (unsigned)(stats.crc_errors - last.crc_errors),
                 (unsigned)(stats.format_errors - last.format_errors),
                 (unsigned)(stats.target_frames - last.target_frames),
                 (unsigned)(reject_now - reject_last),
                 (unsigned)stats.last_target_id,
                 (unsigned)stats.last_armors_num,
                 SentinelTargetPolicy_RejectString(
                     sentinel_policy_state.last_reject_reason),
                 sentinel_referee_online ? (
                     sentinel_referee_color ? 'B' : 'R') : '-',
                 (double)sentinel_bullet_speed_mps,
                 (double)yaw_err_deg,
                 (double)pitch_err_deg,
                 SentinelFireAuth_StateString(
                     sentinel_fire_auth_state.state),
                 SentinelFireAuth_RejectString(
                     sentinel_fire_auth_state.reject_reason));
#else
        MDBG_GMB("aim %s online=%u rx=%u crc=%u fmt=%u tgt=%u rej=%u id=%u n=%u"
                 " ye=%.1f pe=%.1f",
                 target_ready ? "ACTIVE" : "idle",
                 RmVisionLink_IsOnline() ? 1U : 0U,
                 (unsigned)(stats.rx_frames - last.rx_frames),
                 (unsigned)(stats.crc_errors - last.crc_errors),
                 (unsigned)(stats.format_errors - last.format_errors),
                 (unsigned)(stats.target_frames - last.target_frames),
                 (unsigned)(reject_now - reject_last),
                 (unsigned)stats.last_target_id,
                 (unsigned)stats.last_armors_num,
                 (double)yaw_err_deg,
                 (double)pitch_err_deg);
#endif
        last = stats;
    } else if (!RobotControl_IsAutoAim(current_mode)) {
        last = stats;
        last_log_ms = now_ms;
    }
}
#endif

void Gimbal_Update(Input_Data_t *input)
{
    uint32_t now_ms;
    uint32_t pitch_target_elapsed_ms;
    float yaw_speed_cmd;
    float yaw_reference;
    float pitch_target_rate_cmd;
    float pitch_intent;
    float pitch_reference;
    float vision_yaw_error_deg = 0.0f;
    float vision_pitch_error_deg = 0.0f;
    Closeloop_Type_e yaw_outer_loop;
    attitude_t attitude = {0};
    bool imu_available;
    Gimbal_Cmd_t cmd = {0};

    if (input == NULL || !input->online || input->emergency_stop) {
        MDBG_GMB("stop by input offline/estop");
        Gimbal_Stop();
        return;
    }

    if (motor_yaw == NULL || motor_pitch == NULL) {
        return;
    }

    now_ms = RmTime_NowMs();
    imu_available = ReadAttitude(&attitude);
    if (!imu_available || !Gimbal_FloatIsFinite(attitude.Pitch) ||
        !Gimbal_FloatIsFinite(attitude.YawTotalAngle) ||
        !Gimbal_FloatIsFinite(attitude.Gyro[0]) ||
        !Gimbal_FloatIsFinite(attitude.Gyro[2])) {
        MDBG_GMB("stop by invalid IMU feedback");
        Gimbal_Stop();
        return;
    }

    if (!gimbal_enabled) {
        gimbal_enabled = 1U;
        yaw_hold_ref = attitude.YawTotalAngle;
        ResetYawState();
        RequestYawPidReset(DJI_MOTOR_PID_RESET_ALL);
        pitch_hold_ref = GimbalPitchLimit_ClampAngleReference(
            PITCH_STARTUP_CENTER_DEG, true, attitude.Pitch,
            &pitch_limit_config);
        pitch_target_last_update_ms = now_ms;
        RequestPitchPidReset(DJI_MOTOR_PID_RESET_ALL);
    }

    current_mode = input->control_mode;
    if (current_mode != last_mode_logged) {
        if (RobotControl_IsSpin(current_mode) ||
            RobotControl_IsSpin(last_mode_logged)) {
            RequestYawPidReset(DJI_MOTOR_PID_RESET_SPEED);
        }
        MDBG_GMB("mode switch %u -> %u", (unsigned)last_mode_logged, (unsigned)current_mode);
        last_mode_logged = current_mode;
    }

    UpdateYawBaseRateFeedforward(
        imu_available,
        imu_available ? attitude.Gyro[2] : 0.0f,
        RobotControl_IsSpin(current_mode));
    UpdatePitchGravityFeedforward(imu_available, attitude.Pitch);

    yaw_speed_cmd = ClampFloat(input->gimbal_yaw_intent, -1.0f, 1.0f) *
                    GIMBAL_YAW_MAX_SPEED_DEG_S;
    if (input->yaw_control_active == 0U) {
        yaw_speed_cmd = 0.0f;
    }
    UpdateYawControlMode(input, now_ms, imu_available, &attitude);

    /* 自瞄接管只在角度保持态发生：速度态仍由操作手主导（见 §1.2）。 */
    vision_held = 0U;
#if VISION_ENABLE
    {
        RmVisionTarget target = {0};
        bool target_ready;

        /*
         * RmVisionLink_HasTarget() 已包含全部安全门：链路在线、自瞄已开启、
         * TRACKING=1、浮点状态有限。这里只需再确认云台处于角度保持态。
         */
        target_ready = RobotControl_IsAutoAim(current_mode) &&
                       (yaw_control_state.mode == AXIS_CTRL_ANGLE) &&
                       RmVisionLink_HasTarget() &&
                       RmVisionLink_GetTarget(&target) &&
                       RmVisionTarget_HasFiniteState(&target);

#if ROBOT_PROFILE_SENTINEL
        sentinel_hold_active = false;
        if (target_ready) {
            SentinelTargetDecision decision = SentinelTargetPolicy_Evaluate(
                &sentinel_policy_state, &sentinel_policy_config,
                &target, now_ms);
            if (decision == SENTINEL_TARGET_REJECT) {
                target_ready = false;
            } else if (decision == SENTINEL_TARGET_HOLD) {
                target_ready = false;
                sentinel_hold_active = true;
            }
        } else if (sentinel_policy_state.locked) {
            if ((uint32_t)(now_ms - sentinel_policy_state.last_accept_ms)
                < sentinel_policy_config.hold_timeout_ms) {
                sentinel_hold_active = true;
            } else {
                sentinel_policy_state.locked = false;
                sentinel_policy_state.locked_target_id =
                    RM_VISION_TARGET_COUNT;
            }
        }
#endif

        if (target_ready) {
            /*
             * 解算复用 gimbal_units.h 中已由主机测试覆盖的两个函数，
             * 避免同一套符号换算在 gimbal.c 里再抄一遍。
             * 退化输入（水平距离过小、非有限值）返回 NaN，此处据此放弃本帧。
             *
             * 方向开关只作用于 Yaw 推进量，不作用于解算本身：关掉 Yaw 跟随
             * 仍需要 target_ready 为真，Pitch 跟随与日志行为都不受影响。
             *
             * 关键：目标 (x, y) 是相对“收到该帧时”云台指向的方位，而控制
             * 周期通常快于视觉帧率，同一帧会被重复传入。若每个周期都用**当前**
             * IMU 角重算绝对参考，就会把同一个相对方位反复加到已经转动的
             * 姿态上，造成越追越过。因此只在 seq 变化（新帧）时锁存一次绝对
             * 参考，之后各周期只朝这个固定参考按限速收敛。
             */
            if (!vision_abs_ref_valid || target.seq != vision_abs_ref_seq) {
                RmCriticalState delay_state = RmCritical_Enter();
                float delay_ms = vision_latency_comp_ms;
                RmCritical_Exit(delay_state);

                float base_yaw_deg = attitude.YawTotalAngle;
                float base_pitch_deg = attitude.Pitch;
                if (delay_ms > 0.0f) {
                    uint32_t capture_ms = now_ms - (uint32_t)(delay_ms + 0.5f);
                    float hist_yaw = base_yaw_deg;
                    float hist_pitch = base_pitch_deg;
                    if (LookupImuAttitudeAt(capture_ms, &hist_yaw,
                                            &hist_pitch)) {
                        base_yaw_deg = hist_yaw;
                        base_pitch_deg = hist_pitch;
                    }
                }

                float yaw_ref_deg = Gimbal_TargetYawReferenceDeg(
                    base_yaw_deg, target.x, target.y);
                float pitch_delta_deg = Gimbal_TargetPitchReferenceDeg(
                    target.x, target.y, target.z,
                    VISION_MIN_HORIZONTAL_DIST_M);
                float pitch_ref_deg = base_pitch_deg + pitch_delta_deg;

                /* 视觉中心对准 trim：让相机光轴（红圈）落在装甲板中心。 */
                yaw_ref_deg += vision_yaw_trim_deg;
                pitch_ref_deg += vision_pitch_trim_deg;

                if (Gimbal_FloatIsFinite(yaw_ref_deg) &&
                    Gimbal_FloatIsFinite(pitch_ref_deg)) {
                    vision_abs_yaw_ref_deg = yaw_ref_deg;
                    vision_abs_pitch_ref_deg = pitch_ref_deg;
                    vision_abs_ref_seq = target.seq;
                    vision_abs_ref_valid = true;
                }
            }

            if (vision_abs_ref_valid) {
                float yaw_delta_deg = vision_abs_yaw_ref_deg - yaw_hold_ref;
                float pitch_delta_deg = vision_abs_pitch_ref_deg -
                                        pitch_hold_ref;
                float control_period_s =
                    (float)MAIN_LOOP_PERIOD_MS * 0.001f;
                float yaw_limit = VISION_MAX_RATE_DEG_S *
                                  control_period_s;
                float pitch_limit = VISION_MAX_RATE_PITCH_DEG_S *
                                    control_period_s;

                vision_yaw_error_deg = vision_abs_yaw_ref_deg -
                                       attitude.YawTotalAngle;
                vision_pitch_error_deg = vision_abs_pitch_ref_deg -
                                         attitude.Pitch;

                if (VISION_YAW_FOLLOW_ENABLE == 0U) {
                    yaw_delta_deg = 0.0f;
                }

                /*
                 * 单周期限幅：避免目标跳变或跟踪器重收敛时把角度参考甩到
                 * 极限。按标称控制周期计算，任务延迟时步长偏小，只慢不猛。
                 */
                if (yaw_limit > GIMBAL_YAW_MAX_SPEED_DEG_S *
                                control_period_s) {
                    yaw_limit = GIMBAL_YAW_MAX_SPEED_DEG_S *
                                control_period_s;
                }
                if (pitch_limit > GIMBAL_PITCH_MAX_SPEED_DEG_S *
                                  control_period_s) {
                    pitch_limit = GIMBAL_PITCH_MAX_SPEED_DEG_S *
                                  control_period_s;
                }

                /*
                 * yaw_hold_ref 与 attitude.YawTotalAngle 同为多圈累计角，
                 * 这里**不能**用 WrapAngleDeg180，否则跨 ±180° 时产生 360°
                 * 阶跃。
                 */
                yaw_hold_ref = Gimbal_AdvanceAngleRefDeg(
                    yaw_hold_ref, yaw_delta_deg, yaw_limit);
                pitch_hold_ref = GimbalPitchLimit_ClampAngleReference(
                    Gimbal_AdvanceAngleRefDeg(pitch_hold_ref, pitch_delta_deg,
                                              pitch_limit),
                    true, attitude.Pitch, &pitch_limit_config);
                vision_held = 1U;
            }
        }

        /*
         * 视觉接管结束后必须把角度参考对齐到当前姿态。否则 target_usable
         * 虽然已经清零，角度环仍会继续追上一帧视觉目标，无法真正降级到
         * 当前角度保持。该边沿同时覆盖 TRACKING 清零、链路超时和离开自瞄。
         *
         * 哨兵 HOLD：目标短暂丢失时保持角度引用，不做弹回。
         * 超时后策略层自动返回 REJECT，本周期才会执行弹回。
         */
        if (vision_owner_last != 0U && vision_held == 0U
#if ROBOT_PROFILE_SENTINEL
            && !sentinel_hold_active
#endif
            ) {
            yaw_hold_ref = GetYawAngleFeedback(imu_available, &attitude);
            pitch_hold_ref = GimbalPitchLimit_ClampAngleReference(
                attitude.Pitch, true, attitude.Pitch, &pitch_limit_config);
            RequestYawPidReset(DJI_MOTOR_PID_RESET_ALL);
            RequestPitchPidReset(DJI_MOTOR_PID_RESET_ALL);
            /* 释放后下一帧（无论 seq 是否巧合相同）必须重新锁存。 */
            vision_abs_ref_valid = false;
        }
#if ROBOT_PROFILE_SENTINEL
        /*
         * HOLD 期间 vision_held 为 0，但角度参考仍由视觉保持。把 HOLD 也
         * 计入“视觉曾拥有参考”，否则 HOLD 超时退出时 vision_owner_last 已为 0，
         * 上面的降级边沿不会触发，云台会卡在上一目标角度不释放。
         */
        vision_owner_last =
            (vision_held != 0U || sentinel_hold_active) ? 1U : 0U;
#else
        vision_owner_last = vision_held;
#endif

#if ROBOT_PROFILE_SENTINEL
        {
            /*
             * 火控授权门控评估 —— 每控制周期运行，输入均来自本帧快照。
             * 只做诊断（SENTINEL_AUTO_FIRE_ENABLED=0），不驱动拨弹。
             */
            SentinelFireAuthInput fa_input;
            ShootTuningSnapshot shoot_snap;
            float yaw_err_deg, pitch_err_deg;

            memset(&fa_input, 0, sizeof(fa_input));
            fa_input.now_ms       = now_ms;
            fa_input.emergency_stop   = (input->emergency_stop != 0U);
            fa_input.motors_healthy   = Shoot_IsHealthy()
                                        && DJIMotorIsOnline(motor_yaw)
                                        && DJIMotorIsOnline(motor_pitch);
            fa_input.safety_armed     = true;
            fa_input.auto_fire_switch = (SENTINEL_AUTO_FIRE_ENABLED != 0U);
            fa_input.target_valid     = target_ready;
            fa_input.target_fresh     = true;
            fa_input.target_fire_advice =
                (target.flags & RM_VISION_TARGET_FLAG_FIRE_ADVICE) != 0U;
            fa_input.target_stable    =
                !sentinel_hold_active
                && (sentinel_policy_state.last_reject_reason
                    & SENTINEL_REJECT_SWITCH_LOCK) == 0U;

            /* 瞄准误差：参考 vs IMU 朝向 */
            yaw_err_deg   = (float)(yaw_hold_ref - attitude.YawTotalAngle);
            pitch_err_deg = (float)(pitch_hold_ref - attitude.Pitch);
            fa_input.gimbal_aimed =
                (fabsf(yaw_err_deg) <= SENTINEL_FA_GIMBAL_YAW_ERROR_DEG)
                && (fabsf(pitch_err_deg) <= SENTINEL_FA_GIMBAL_PITCH_ERROR_DEG);

            {
                RefereeCombatSnapshot combat;
                if (SentinelReferee_GetCombatSnapshot(&combat, now_ms)) {
                    fa_input.referee_allows = combat.allow_shoot;
                    fa_input.heat_allows =
                        (combat.heat_limit > 0.0f)
                        ? (combat.heat_current / combat.heat_limit
                           < SENTINEL_HEAT_STOP_RATIO)
                        : true;
                    fa_input.projectiles_allow =
                        (combat.projectile_remaining > 0U);
                } else {
                    fa_input.referee_allows    = true;
                    fa_input.heat_allows       = true;
                    fa_input.projectiles_allow = true;
                }
            }

            if (Shoot_GetTuningSnapshot(&shoot_snap)) {
                fa_input.friction_ready =
                    (shoot_snap.friction_ready != 0U);
            }

            SentinelFireAuth_Evaluate(&sentinel_fire_auth_state,
                                      &sentinel_fire_auth_config,
                                      &fa_input);
        }
#endif

        LogVisionStatus(now_ms, target_ready, vision_yaw_error_deg,
                        vision_pitch_error_deg);
    }
#endif

    if (input->yaw_control_active != 0U) {
        Gimbal_ClearBenchYawReference();
    }
    if (yaw_control_state.mode == AXIS_CTRL_SPEED) {
        yaw_outer_loop = SPEED_LOOP;
        yaw_reference = yaw_speed_cmd;
        yaw_hold_ref = GetYawAngleFeedback(imu_available, &attitude);
    } else if (yaw_control_state.mode == AXIS_CTRL_BRAKE) {
        yaw_outer_loop = SPEED_LOOP;
        yaw_reference = 0.0f;
    } else {
        float bench_yaw_deg;
        if (Gimbal_GetBenchYawReference(&bench_yaw_deg)) {
            yaw_hold_ref = bench_yaw_deg;
        }
        yaw_outer_loop = ANGLE_LOOP;
        yaw_reference = yaw_hold_ref;
    }
    (void)PublishYawCommand(yaw_outer_loop, yaw_reference,
                            MOTOR_ENALBED, imu_available);

    pitch_target_elapsed_ms = now_ms - pitch_target_last_update_ms;
    pitch_target_last_update_ms = now_ms;
    if (pitch_target_elapsed_ms > PITCH_TARGET_INTEGRATION_MAX_DT_MS) {
        pitch_target_elapsed_ms = PITCH_TARGET_INTEGRATION_MAX_DT_MS;
    }
    pitch_intent = input->pitch_control_active != 0U
                       ? ClampFloat(input->gimbal_pitch_intent, -1.0f, 1.0f)
                       : 0.0f;
    pitch_target_rate_cmd = pitch_intent * GIMBAL_PITCH_MAX_SPEED_DEG_S;
    /*
     * 自瞄采纳时 pitch_hold_ref 已由视觉推进，这里不得再按手动意图积分，
     * 否则操作手残留的摇杆量会与视觉目标叠加。
     */
    /*
     * 台架 PG 参考：绝对 IMU Pitch。任何摇杆输入都取消它，操作手随时能接管；
     * 视觉接管（vision_held）优先级更高，PG 只在视觉未接管时生效。
     */
    if (pitch_intent > GIMBAL_BENCH_REF_STICK_CANCEL ||
        pitch_intent < -GIMBAL_BENCH_REF_STICK_CANCEL) {
        Gimbal_ClearBenchPitchReference();
    }
    {
        float bench_ref_deg;
        if (Gimbal_GetBenchPitchReference(&bench_ref_deg)) {
            /* 台架 PG 优先：视觉链路正在跟踪时也要能被脚本精确给定参考。
             * PG 只在带在线调参命令的台架固件里存在，且摇杆/PGR 立即取消。 */
            pitch_hold_ref = bench_ref_deg;
        } else if (vision_held == 0U) {
            pitch_hold_ref = GimbalPitchLimit_AdvanceAngleReference(
                pitch_hold_ref, pitch_intent, GIMBAL_PITCH_MAX_SPEED_DEG_S,
                (float)pitch_target_elapsed_ms * 0.001f, &pitch_limit_config);
        }
    }
    pitch_reference = GimbalPitchLimit_ClampAngleReference(
        pitch_hold_ref, true, attitude.Pitch, &pitch_limit_config);
    pitch_hold_ref = pitch_reference;
    (void)PublishPitchCommand(ANGLE_LOOP, pitch_reference,
                              MOTOR_ENALBED, imu_available);

    if (yaw_control_state.mode != last_yaw_ctrl_mode) {
        MDBG_GMB("yaw loop -> %u", (unsigned)yaw_control_state.mode);
        last_yaw_ctrl_mode = yaw_control_state.mode;
    }
    yaw_speed_ref_last = yaw_speed_cmd;
    pitch_speed_ref_last = pitch_target_rate_cmd;

    cmd.yaw_speed = yaw_speed_cmd;
    cmd.pitch_speed = pitch_target_rate_cmd;
    cmd.yaw_angle = yaw_hold_ref;
    cmd.pitch_angle = pitch_hold_ref;
    cmd.mode = current_mode;
    cmd.yaw_ctrl_mode = yaw_control_state.mode;
    cmd.manual_pitch = input->pitch_control_active != 0U ? 1U : 0U;
    cmd.pitch_ctrl_mode = AXIS_CTRL_ANGLE;
    cmd.control_mode = CTRL_ENABLE;
    cmd.ref_type = yaw_control_state.mode != AXIS_CTRL_ANGLE
                       ? REF_SPEED
                       : REF_ANGLE;
    g_robot.gimbal = cmd;

    if ((now_ms - gimbal_debug_last_tick) >= GIMBAL_DEBUG_DETAIL_PERIOD_MS) {
        gimbal_debug_last_tick = now_ms;
        MDBG_GMB("mode=%u yaw_loop=%u pitch_loop=%u yaw_ref=%ld yaw_imu=%ld off=%ld pitch_ref=%ld pitch_enc=%ld pitch_imu=%ld pitch_spd=%ld ff=%ld",
                 (unsigned)current_mode,
                 (unsigned)yaw_control_state.mode,
                 (unsigned)AXIS_CTRL_ANGLE,
                 (long)(yaw_hold_ref * 10.0f),
                 (long)(Gimbal_GetYawIMUAngle() * 10.0f),
                 (long)(Gimbal_GetYawOffsetLogicDeg() * 10.0f),
                 (long)(pitch_hold_ref * 10.0f),
                 (long)(Gimbal_GetPitchEncoderAngle() * 10.0f),
                 (long)(attitude.Pitch * 10.0f),
                 (long)(GetPitchSpeedFeedback() * 10.0f),
                 (long)pitch_current_ff);
    }
}

void Gimbal_Stop(void)
{
    gimbal_enabled = 0U;
    Gimbal_ClearBenchPitchReference();
    Gimbal_ClearBenchYawReference();
    {
        RmCriticalState hist_state = RmCritical_Enter();
        imu_history_count = 0U;
        imu_history_head = 0U;
        RmCritical_Exit(hist_state);
    }
    vision_held = 0U;
    vision_owner_last = 0U;
    gimbal_debug_last_tick = 0U;
    yaw_speed_ref_last = 0.0f;
    pitch_speed_ref_last = 0.0f;
    pitch_target_last_update_ms = 0U;
    yaw_current_ff = 0.0f;
    yaw_base_rate_estimate_rad_s = 0.0f;
    yaw_base_rate_initialized = 0U;
    pitch_current_ff = 0.0f;
    ResetYawState();
    RequestYawPidReset(DJI_MOTOR_PID_RESET_ALL);
    RequestPitchPidReset(DJI_MOTOR_PID_RESET_ALL);

    g_robot.gimbal = (Gimbal_Cmd_t){
        .mode = current_mode,
        .yaw_ctrl_mode = AXIS_CTRL_ANGLE,
        .pitch_ctrl_mode = AXIS_CTRL_ANGLE,
        .control_mode = CTRL_ZERO_FORCE,
        .ref_type = REF_ANGLE,
    };

    if (motor_yaw != NULL) {
        (void)PublishYawCommand(ANGLE_LOOP, yaw_hold_ref, MOTOR_STOP,
                                INS_IsReady());
    }
    if (motor_pitch != NULL) {
        (void)PublishPitchCommand(ANGLE_LOOP, pitch_hold_ref, MOTOR_STOP,
                                  INS_IsReady());
    }
}

RobotControlMode_e Gimbal_GetMode(void)
{
    return current_mode;
}

float Gimbal_GetYawSpeedRef(void)
{
    return yaw_speed_ref_last;
}

float Gimbal_GetYawSpeedFdb(void)
{
    return GetYawSpeedFeedback();
}

float Gimbal_GetPitchSpeedRef(void)
{
    return pitch_speed_ref_last;
}

float Gimbal_GetPitchSpeedFdb(void)
{
    return GetPitchSpeedFeedback();
}

float Gimbal_GetPitchTargetAngle(void)
{
    return pitch_hold_ref;
}

float Gimbal_GetYawTargetAngle(void)
{
    return yaw_hold_ref;
}

float Gimbal_GetYawEncoderAngle(void)
{
    if (motor_yaw == NULL) {
        return 0.0f;
    }
    return MotorTotalAngle(motor_yaw);
}

float Gimbal_GetPitchEncoderAngle(void)
{
    if (motor_pitch == NULL) {
        return 0.0f;
    }
    return MotorTotalAngle(motor_pitch);
}

float Gimbal_GetYawIMUAngle(void)
{
    attitude_t attitude;

    return ReadAttitude(&attitude) ? attitude.YawTotalAngle : 0.0f;
}

float Gimbal_GetPitchIMUAngle(void)
{
    attitude_t attitude;

    return ReadAttitude(&attitude) ? attitude.Pitch : 0.0f;
}

float Gimbal_GetPitchGravityFeedforward(void)
{
    return pitch_current_ff;
}

float Gimbal_GetYawOffsetRawDeg(void)
{
    if (motor_yaw == NULL) {
        return 0.0f;
    }
    return WrapAngleDeg180(MotorSingleRoundAngle(motor_yaw) -
                           YAW_ALIGN_ANGLE_DEG);
}

float Gimbal_GetYawOffsetLogicDeg(void)
{
    return WrapAngleDeg180(Gimbal_GetYawOffsetRawDeg() - YAW_OFFSET_LOGIC_ZERO_DEG);
}

float Gimbal_GetYawOffsetLogicRad(void)
{
    return Gimbal_GetYawOffsetLogicDeg() * ((float)M_PI / 180.0f);
}

float Gimbal_GetYawRelativeSpeedRadS(void)
{
    DJI_Motor_Measure_s measure;

    if (motor_yaw == NULL) {
        return 0.0f;
    }
    return DJIMotorGetMeasure(motor_yaw, &measure) ? measure.speed_rad_s
                                                   : 0.0f;
}

float Gimbal_GetYawLogicAngle(void)
{
    attitude_t attitude;

    if (!ReadAttitude(&attitude)) {
        return 0.0f;
    }
    return WrapAngleDeg180(attitude.YawTotalAngle -
                           IMU_YAW_LOGIC_ZERO_TOTAL_DEG);
}

bool Gimbal_AreMotorsHealthy(void)
{
    return DJIMotorIsOnline(motor_yaw) && DJIMotorIsOnline(motor_pitch);
}

bool Gimbal_IsHealthy(void)
{
    return (gimbal_imu_initialized != 0U) && INS_IsReady() &&
           Gimbal_AreMotorsHealthy();
}

AxisCtrlMode_e Gimbal_GetPitchCtrlMode(void)
{
    return AXIS_CTRL_ANGLE;
}

AxisCtrlMode_e Gimbal_GetYawCtrlMode(void)
{
    return yaw_control_state.mode;
}

static void FillAxisTuningSnapshot(
    GimbalAxisTuningSnapshot *axis,
    const DJI_Motor_Measure_s *measure,
    const DJIMotorControlSnapshot *control)
{
    if (axis == NULL || measure == NULL || control == NULL) {
        return;
    }

    axis->encoder_ecd = measure->ecd;
    axis->motor_current_feedback = measure->real_current;
    axis->encoder_single_deg = measure->angle_single_round;
    axis->encoder_total_deg = measure->total_angle;
    axis->encoder_speed_deg_s = measure->speed_aps;
    axis->angle_reference_deg = control->angle.reference;
    axis->angle_feedback_deg = control->angle.measure;
    axis->angle_error_deg = control->angle.error;
    axis->angle_p_deg_s = control->angle.p_output;
    axis->angle_i_deg_s = control->angle.i_output;
    axis->angle_d_deg_s = control->angle.d_output;
    axis->angle_output_deg_s = control->angle.output;
    axis->angle_output_limit_ratio = OutputLimitRatio(
        control->angle.output, control->angle.max_output);
    axis->speed_reference_deg_s = control->speed.reference;
    axis->speed_feedback_deg_s = control->speed.measure;
    axis->speed_error_deg_s = control->speed.error;
    axis->speed_p_current = control->speed.p_output;
    axis->speed_i_current = control->speed.i_output;
    axis->speed_d_current = control->speed.d_output;
    axis->speed_output_current = control->speed.output;
    axis->speed_output_limit_ratio = OutputLimitRatio(
        control->speed.output, control->speed.max_output);
}

bool Gimbal_GetTuningSnapshot(GimbalTuningSnapshot *snapshot)
{
    DJI_Motor_Measure_s yaw_measure = {0};
    DJI_Motor_Measure_s pitch_measure = {0};
    DJIMotorControlSnapshot yaw_control = {0};
    DJIMotorControlSnapshot pitch_control = {0};
    attitude_t attitude = {0};
    RmCriticalState critical_state;
    bool yaw_valid;
    bool pitch_valid;
    bool imu_valid;

    if (snapshot == NULL) {
        return false;
    }
    memset(snapshot, 0, sizeof(*snapshot));

    yaw_valid = motor_yaw != NULL &&
                DJIMotorGetMeasure(motor_yaw, &yaw_measure) &&
                DJIMotorGetControlSnapshot(motor_yaw, &yaw_control);
    pitch_valid = motor_pitch != NULL &&
                  DJIMotorGetMeasure(motor_pitch, &pitch_measure) &&
                  DJIMotorGetControlSnapshot(motor_pitch, &pitch_control);
    imu_valid = ReadAttitude(&attitude);

    critical_state = RmCritical_Enter();
    snapshot->yaw.control_mode = yaw_control_state.mode;
    snapshot->yaw.operator_speed_command_deg_s = yaw_speed_ref_last;
    snapshot->yaw.hold_target_deg = yaw_hold_ref;
    snapshot->yaw.current_feedforward = yaw_current_ff;
    snapshot->pitch.control_mode = AXIS_CTRL_ANGLE;
    snapshot->pitch.operator_speed_command_deg_s = pitch_speed_ref_last;
    snapshot->pitch.hold_target_deg = pitch_hold_ref;
    snapshot->pitch.current_feedforward = pitch_current_ff;
    snapshot->yaw_base_rate_estimate_rad_s =
        yaw_base_rate_estimate_rad_s;
    RmCritical_Exit(critical_state);

    if (yaw_valid) {
        FillAxisTuningSnapshot(&snapshot->yaw, &yaw_measure, &yaw_control);
        snapshot->yaw_offset_raw_deg = WrapAngleDeg180(
            yaw_measure.angle_single_round - YAW_ALIGN_ANGLE_DEG);
        snapshot->yaw_offset_logic_deg = WrapAngleDeg180(
            snapshot->yaw_offset_raw_deg - YAW_OFFSET_LOGIC_ZERO_DEG);
        snapshot->yaw_relative_speed_rad_s = yaw_measure.speed_rad_s;
    }
    if (pitch_valid) {
        FillAxisTuningSnapshot(&snapshot->pitch, &pitch_measure,
                               &pitch_control);
    }
    if (imu_valid) {
        snapshot->yaw.imu_angle_deg = attitude.YawTotalAngle;
        snapshot->yaw.imu_gyro_rad_s = attitude.Gyro[2];
        snapshot->yaw.imu_gyro_deg_s =
            Gimbal_RadPerSecToDegPerSec(attitude.Gyro[2]);
        snapshot->pitch.imu_angle_deg = attitude.Pitch;
        snapshot->pitch.imu_gyro_rad_s = attitude.Gyro[0];
        snapshot->pitch.imu_gyro_deg_s =
            Gimbal_RadPerSecToDegPerSec(attitude.Gyro[0]);
    }

    return yaw_valid && pitch_valid && imu_valid;
}

/*============================================================================
 * Online pitch PID / vision-trim tuning (bench only)
 *============================================================================*/
static bool PitchPidGainsValid(float kp, float ki, float kd,
                               float max_kp, float max_ki, float max_kd)
{
    return isfinite(kp) && isfinite(ki) && isfinite(kd) &&
           kp >= 0.0f && ki >= 0.0f && kd >= 0.0f &&
           kp <= max_kp && ki <= max_ki && kd <= max_kd;
}

bool Gimbal_GetPitchPidGains(float *angle_kp, float *angle_ki, float *angle_kd,
                             float *speed_kp, float *speed_ki, float *speed_kd)
{
    RmCriticalState state;

    if (angle_kp == NULL || angle_ki == NULL || angle_kd == NULL ||
        speed_kp == NULL || speed_ki == NULL || speed_kd == NULL ||
        motor_pitch == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    *angle_kp = motor_pitch->motor_controller.angle_PID.Kp;
    *angle_ki = motor_pitch->motor_controller.angle_PID.Ki;
    *angle_kd = motor_pitch->motor_controller.angle_PID.Kd;
    *speed_kp = motor_pitch->motor_controller.speed_PID.Kp;
    *speed_ki = motor_pitch->motor_controller.speed_PID.Ki;
    *speed_kd = motor_pitch->motor_controller.speed_PID.Kd;
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_SetPitchAnglePid(float kp, float ki, float kd)
{
    RmCriticalState state;
    PIDInstance *pid;

    if (motor_pitch == NULL ||
        !PitchPidGainsValid(kp, ki, kd, 1000.0f, 100.0f, 100.0f)) {
        return false;
    }

    state = RmCritical_Enter();
    pid = &motor_pitch->motor_controller.angle_PID;
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    PIDReset(pid);
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_SetPitchSpeedPid(float kp, float ki, float kd)
{
    RmCriticalState state;
    PIDInstance *pid;

    if (motor_pitch == NULL ||
        !PitchPidGainsValid(kp, ki, kd, 200.0f, 200.0f, 100.0f)) {
        return false;
    }

    state = RmCritical_Enter();
    pid = &motor_pitch->motor_controller.speed_PID;
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    PIDReset(pid);
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_ResetPitchPid(void)
{
    RmCriticalState state;

    if (motor_pitch == NULL) {
        return false;
    }
    state = RmCritical_Enter();
    PIDReset(&motor_pitch->motor_controller.angle_PID);
    PIDReset(&motor_pitch->motor_controller.speed_PID);
    PIDReset(&motor_pitch->motor_controller.current_PID);
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_GetYawPidGains(float *angle_kp, float *angle_ki, float *angle_kd,
                           float *speed_kp, float *speed_ki, float *speed_kd)
{
    RmCriticalState state;

    if (angle_kp == NULL || angle_ki == NULL || angle_kd == NULL ||
        speed_kp == NULL || speed_ki == NULL || speed_kd == NULL ||
        motor_yaw == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    *angle_kp = motor_yaw->motor_controller.angle_PID.Kp;
    *angle_ki = motor_yaw->motor_controller.angle_PID.Ki;
    *angle_kd = motor_yaw->motor_controller.angle_PID.Kd;
    *speed_kp = motor_yaw->motor_controller.speed_PID.Kp;
    *speed_ki = motor_yaw->motor_controller.speed_PID.Ki;
    *speed_kd = motor_yaw->motor_controller.speed_PID.Kd;
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_SetYawAnglePid(float kp, float ki, float kd)
{
    RmCriticalState state;
    PIDInstance *pid;

    if (motor_yaw == NULL ||
        !PitchPidGainsValid(kp, ki, kd, 1000.0f, 100.0f, 100.0f)) {
        return false;
    }

    state = RmCritical_Enter();
    pid = &motor_yaw->motor_controller.angle_PID;
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    PIDReset(pid);
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_SetYawSpeedPid(float kp, float ki, float kd)
{
    RmCriticalState state;
    PIDInstance *pid;

    if (motor_yaw == NULL ||
        !PitchPidGainsValid(kp, ki, kd, 200.0f, 200.0f, 100.0f)) {
        return false;
    }

    state = RmCritical_Enter();
    pid = &motor_yaw->motor_controller.speed_PID;
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    PIDReset(pid);
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_SetVisionLatencyMs(float delay_ms)
{
#if VISION_ENABLE
    RmCriticalState state;

    if (!Gimbal_FloatIsFinite(delay_ms) || delay_ms < 0.0f ||
        delay_ms > 150.0f) {
        return false;
    }

    state = RmCritical_Enter();
    vision_latency_comp_ms = delay_ms;
    vision_abs_ref_valid = false;
    RmCritical_Exit(state);
    return true;
#else
    (void)delay_ms;
    return false;
#endif
}

bool Gimbal_GetVisionLatencyMs(float *delay_ms)
{
#if VISION_ENABLE
    RmCriticalState state;

    if (delay_ms == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    *delay_ms = vision_latency_comp_ms;
    RmCritical_Exit(state);
    return true;
#else
    (void)delay_ms;
    return false;
#endif
}

bool Gimbal_SetPitchGravityFf(float gravity_gain,
                              float horizontal_deg,
                              float spring_gain_per_deg)
{
    RmCriticalState state;

    if (!Gimbal_FloatIsFinite(gravity_gain) ||
        !Gimbal_FloatIsFinite(horizontal_deg) ||
        !Gimbal_FloatIsFinite(spring_gain_per_deg) ||
        fabsf(gravity_gain) > PITCH_GRAVITY_FF_MAX ||
        fabsf(horizontal_deg) > 45.0f ||
        fabsf(spring_gain_per_deg) > 1000.0f) {
        return false;
    }

    state = RmCritical_Enter();
    pitch_gravity_ff_k = gravity_gain;
    pitch_gravity_horizontal_deg = horizontal_deg;
    pitch_spring_ff_k = spring_gain_per_deg;
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_GetPitchGravityFf(float *gravity_gain,
                              float *horizontal_deg,
                              float *spring_gain_per_deg)
{
    RmCriticalState state;

    if (gravity_gain == NULL || horizontal_deg == NULL ||
        spring_gain_per_deg == NULL) {
        return false;
    }

    state = RmCritical_Enter();
    *gravity_gain = pitch_gravity_ff_k;
    *horizontal_deg = pitch_gravity_horizontal_deg;
    *spring_gain_per_deg = pitch_spring_ff_k;
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_SetVisionAimTrim(float pitch_deg, float yaw_deg)
{
    RmCriticalState state;

    if (!isfinite(pitch_deg) || !isfinite(yaw_deg) ||
        fabsf(pitch_deg) > 10.0f || fabsf(yaw_deg) > 10.0f) {
        return false;
    }

    state = RmCritical_Enter();
    vision_pitch_trim_deg = pitch_deg;
    vision_yaw_trim_deg = yaw_deg;
#if VISION_ENABLE
    vision_abs_ref_valid = false;
#endif
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_GetVisionAimTrim(float *pitch_deg, float *yaw_deg)
{
    RmCriticalState state;

    if (pitch_deg == NULL || yaw_deg == NULL) {
        return false;
    }
    state = RmCritical_Enter();
    *pitch_deg = vision_pitch_trim_deg;
    *yaw_deg = vision_yaw_trim_deg;
    RmCritical_Exit(state);
    return true;
}

bool Gimbal_SetBenchPitchReference(float pitch_deg)
{
    RmCriticalState state;

    if (!isfinite(pitch_deg) ||
        pitch_deg < GIMBAL_PITCH_MIN_DEG - 2.0f ||
        pitch_deg > GIMBAL_PITCH_MAX_DEG + 2.0f) {
        return false;
    }
    state = RmCritical_Enter();
    if (gimbal_enabled == 0U || !DJIMotorGlobalOutputEnabled()) {
        RmCritical_Exit(state);
        return false;
    }
    bench_pitch_ref_deg = pitch_deg;
    bench_pitch_ref_valid = true;
    RmCritical_Exit(state);
    return true;
}

void Gimbal_ClearBenchPitchReference(void)
{
    RmCriticalState state;

    state = RmCritical_Enter();
    bench_pitch_ref_valid = false;
    RmCritical_Exit(state);
}

bool Gimbal_GetBenchPitchReference(float *pitch_deg)
{
    RmCriticalState state;
    bool valid;

    if (pitch_deg == NULL) {
        return false;
    }
    state = RmCritical_Enter();
    valid = bench_pitch_ref_valid;
    if (valid) {
        *pitch_deg = bench_pitch_ref_deg;
    }
    RmCritical_Exit(state);
    return valid;
}

bool Gimbal_SetBenchYawDeltaReference(float delta_deg)
{
    RmCriticalState state;
    attitude_t attitude = {0};

    if (!Gimbal_FloatIsFinite(delta_deg) || fabsf(delta_deg) > 60.0f) {
        return false;
    }
    if (!ReadAttitude(&attitude) ||
        !Gimbal_FloatIsFinite(attitude.YawTotalAngle)) {
        return false;
    }
    state = RmCritical_Enter();
    if (gimbal_enabled == 0U || !DJIMotorGlobalOutputEnabled()) {
        RmCritical_Exit(state);
        return false;
    }
    bench_yaw_ref_deg = attitude.YawTotalAngle + delta_deg;
    bench_yaw_ref_valid = true;
    RmCritical_Exit(state);
    return true;
}

void Gimbal_ClearBenchYawReference(void)
{
    RmCriticalState state;

    state = RmCritical_Enter();
    bench_yaw_ref_valid = false;
    RmCritical_Exit(state);
}

bool Gimbal_GetBenchYawReference(float *yaw_deg)
{
    RmCriticalState state;
    bool valid;

    if (yaw_deg == NULL) {
        return false;
    }
    state = RmCritical_Enter();
    valid = bench_yaw_ref_valid;
    if (valid) {
        *yaw_deg = bench_yaw_ref_deg;
    }
    RmCritical_Exit(state);
    return valid;
}
