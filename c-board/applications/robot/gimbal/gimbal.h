/**
 * @file gimbal.h
 * @brief 云台执行控制模块
 */

#ifndef ROBOT_GIMBAL_H
#define ROBOT_GIMBAL_H

#include <stdbool.h>

#include "robot_types.h"

typedef struct {
    AxisCtrlMode_e control_mode;
    uint16_t encoder_ecd;
    int16_t motor_current_feedback;
    float encoder_single_deg;
    float encoder_total_deg;
    float encoder_speed_deg_s;
    float operator_speed_command_deg_s;
    float hold_target_deg;
    float imu_angle_deg;
    float imu_gyro_rad_s;
    float imu_gyro_deg_s;
    float current_feedforward;
    float angle_reference_deg;
    float angle_feedback_deg;
    float angle_error_deg;
    float angle_p_deg_s;
    float angle_i_deg_s;
    float angle_d_deg_s;
    float angle_output_deg_s;
    float angle_output_limit_ratio;
    float speed_reference_deg_s;
    float speed_feedback_deg_s;
    float speed_error_deg_s;
    float speed_p_current;
    float speed_i_current;
    float speed_d_current;
    float speed_output_current;
    float speed_output_limit_ratio;
} GimbalAxisTuningSnapshot;

typedef struct {
    GimbalAxisTuningSnapshot yaw;
    GimbalAxisTuningSnapshot pitch;
    float yaw_offset_raw_deg;
    float yaw_offset_logic_deg;
    float yaw_relative_speed_rad_s;
    float yaw_base_rate_estimate_rad_s;
} GimbalTuningSnapshot;

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 云台初始化
 */
bool Gimbal_Init(void);

/** Refresh high-rate IMU angle/rate feedback before motor PID execution. */
void Gimbal_MotorStep(void);

/**
 * @brief 云台更新
 * @param input 输入数据
 */
void Gimbal_Update(Input_Data_t *input);

/**
 * @brief 云台停止
 */
void Gimbal_Stop(void);
/** True only when both yaw and pitch motor feedback links are online. */
bool Gimbal_AreMotorsHealthy(void);
bool Gimbal_IsHealthy(void);

/**
 * @brief 获取当前云台模式
 * @return 云台模式
 */
RobotControlMode_e Gimbal_GetMode(void);
float Gimbal_GetYawSpeedRef(void);
float Gimbal_GetYawSpeedFdb(void);
/** Pitch operator-requested angle-target rate, not the inner-loop reference. */
float Gimbal_GetPitchSpeedRef(void);
float Gimbal_GetPitchSpeedFdb(void);
float Gimbal_GetPitchTargetAngle(void);
float Gimbal_GetYawTargetAngle(void);
float Gimbal_GetYawEncoderAngle(void);
float Gimbal_GetPitchEncoderAngle(void);
float Gimbal_GetYawIMUAngle(void);
float Gimbal_GetPitchIMUAngle(void);
float Gimbal_GetPitchGravityFeedforward(void);
float Gimbal_GetYawOffsetRawDeg(void);
float Gimbal_GetYawOffsetLogicDeg(void);
float Gimbal_GetYawOffsetLogicRad(void);
float Gimbal_GetYawRelativeSpeedRadS(void);
float Gimbal_GetYawLogicAngle(void);
AxisCtrlMode_e Gimbal_GetPitchCtrlMode(void);
AxisCtrlMode_e Gimbal_GetYawCtrlMode(void);

/** Copy task-safe diagnostic views of both GM6020 control chains. */
bool Gimbal_GetTuningSnapshot(GimbalTuningSnapshot *snapshot);

/** Online pitch PID tuning (bench only; gains are not persisted). */
bool Gimbal_GetPitchPidGains(float *angle_kp, float *angle_ki, float *angle_kd,
                             float *speed_kp, float *speed_ki, float *speed_kd);
bool Gimbal_SetPitchAnglePid(float kp, float ki, float kd);
bool Gimbal_SetPitchSpeedPid(float kp, float ki, float kd);
bool Gimbal_ResetPitchPid(void);

/** Online yaw PID tuning (bench only; gains are not persisted). */
bool Gimbal_GetYawPidGains(float *angle_kp, float *angle_ki, float *angle_kd,
                           float *speed_kp, float *speed_ki, float *speed_kd);
bool Gimbal_SetYawAnglePid(float kp, float ki, float kd);
bool Gimbal_SetYawSpeedPid(float kp, float ki, float kd);

/** Bench-only yaw reference offset from current IMU yaw (YG command, +-60 deg).
 *  Stop, yaw stick input, or YGR clears the reference. */
bool Gimbal_SetBenchYawDeltaReference(float delta_deg);
void Gimbal_ClearBenchYawReference(void);
bool Gimbal_GetBenchYawReference(float *yaw_deg);

/** Vision end-to-end latency compensation in ms (0..150 ms, VD command). */
bool Gimbal_SetVisionLatencyMs(float delay_ms);
bool Gimbal_GetVisionLatencyMs(float *delay_ms);

/** Target world-angle velocity lead (VL, 0..150 ms; not persisted).
 *  Zero disables optical angular lead and inter-frame extrapolation.
 *  Independently enabled AS prediction can still use ballistic flight time
 *  and kinematic inter-frame extrapolation.
 *  Updates invalidate the latched reference without sampling the frame again. */
bool Gimbal_SetVisionTargetLeadMs(float lead_ms);
bool Gimbal_GetVisionTargetLeadMs(float *lead_ms);

/** VF gain: speed-reference feedforward for active vision angle tracking,
 * RAM-only, finite [0,2]. VF 0 disables this feedforward. */
bool Gimbal_SetVisionSpeedFfGain(float gain);
bool Gimbal_GetVisionSpeedFfGain(float *gain);

/** AF 0/1: RAM-only operator-triggered phase gating.
 * Sentinel boots with VISION_PHASE_FIRE_GATE_DEFAULT; SC/SD remain required.
 * Toggling resets authorization. Unsupported profiles return false. */
bool Gimbal_SetSentinelAutoDeliverEnabled(bool enabled);
bool Gimbal_IsSentinelAutoDeliverEnabled(void);
bool Gimbal_IsSentinelFireAuthorized(void);
/** Target phase window only; independent of friction/alignment/AF authorization. */
bool Gimbal_IsSentinelFireWindowOpen(void);

/** AS 0/1/2: disabled / automatic plate selection / spinning center-lock.
 *  Off by default until host TF and EKF rotor-center output are configured.
 *  Updates reset anti-spin hysteresis and invalidate the visual reference. */
bool Gimbal_SetVisionAntiSpinMode(uint8_t mode);
bool Gimbal_GetVisionAntiSpinMode(uint8_t *mode);

/** Online projectile elevation compensation (BC command; not persisted).
 *  Disabled by default for optical alignment. speed_override_mps=0 uses the
 *  current referee/fallback speed; otherwise accepts 5..100 m/s. Drag is 0..0.5
 *  per metre. Updating these values invalidates the latched visual reference.
 *  Returns false on invalid arguments or when vision is compiled out. */
bool Gimbal_SetVisionBallisticComp(bool enable, float speed_override_mps,
                                   float drag_k_per_m);
bool Gimbal_GetVisionBallisticComp(bool *enable, float *speed_override_mps,
                                   float *drag_k_per_m);

/** Online pitch static torque feedforward tuning (bench only; not persisted).
 *  ff = clamp(gravity_gain * cos(pitch - horizontal_deg)
 *             + spring_gain_per_deg * (pitch - horizontal_deg),
 *             +-PITCH_GRAVITY_FF_MAX).
 *  gravity_gain is bounded by [-PITCH_GRAVITY_FF_MAX, +PITCH_GRAVITY_FF_MAX],
 *  horizontal_deg is bounded by [-45, +45] deg,
 *  spring_gain_per_deg is bounded by [-1000, +1000] command/deg. */
bool Gimbal_SetPitchGravityFf(float gravity_gain,
                              float horizontal_deg,
                              float spring_gain_per_deg);
bool Gimbal_GetPitchGravityFf(float *gravity_gain,
                              float *horizontal_deg,
                              float *spring_gain_per_deg);

/** Vision align trim in degrees: shifts the latched vision target to center the
 *  camera optical axis (red principal-point marker) on the panel center.
 *  Bench-only; positive pitch looks down, positive yaw looks right. */
bool Gimbal_SetVisionAimTrim(float pitch_deg, float yaw_deg);
bool Gimbal_GetVisionAimTrim(float *pitch_deg, float *yaw_deg);

/** Bench-only absolute pitch reference in IMU degrees (PG command).
 * Accepts commands while outputs are enabled. Stop, pitch stick input above
 * the cancel threshold, or PGR clears the reference. */
bool Gimbal_SetBenchPitchReference(float pitch_deg);
void Gimbal_ClearBenchPitchReference(void);
bool Gimbal_GetBenchPitchReference(float *pitch_deg);


#ifdef __cplusplus
}
#endif

#endif /* ROBOT_GIMBAL_H */
