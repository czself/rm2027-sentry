#ifndef ROBOT_CHASSIS_KINEMATICS_H
#define ROBOT_CHASSIS_KINEMATICS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 将云台坐标系平移指令旋转到底盘坐标系。 */
void Chassis_RotateToBody(float gimbal_vx,
                                  float gimbal_vy,
                                  float yaw_offset_rad,
                                  float *body_vx,
                                  float *body_vy);

/** 按向量等比例限制平移速度，避免对角输入超过执行层总速度。 */
void Chassis_LimitTranslation(float *vx,
                                      float *vy,
                                      float max_speed);

/**
 * @brief 把 0xA6 NAV 速度映射到底盘车体系。
 *
 * 0xA6 使用 ROS 水平系：+vx 前进、+vy 左移。C 板内部 vx=左移、vy=前进，
 * 因此先交叉赋值；in_gimbal_frame 非 0 时再按 yaw_offset_rad 从云台系
 * 旋转到车体系。max_speed 同时用于分量限幅与向量等比例限幅。
 */
void Chassis_NavToBody(float nav_vx_m_s,
                       float nav_vy_m_s,
                       float yaw_offset_rad,
                       bool in_gimbal_frame,
                       float max_speed,
                       float *body_vx,
                       float *body_vy);

/** @brief NAV 与手动模式的平移/旋转死区选择（nav_active 非 0 用 NAV 值）。 */
float Chassis_SelectDeadzone(bool nav_active,
                             float nav_deadzone,
                             float manual_deadzone);

/**
 * @brief 轮速死区选择。
 *
 * NAV 使用与跟随模式相同的小额死区，避免 0.005 m/s 低速指令被
 * 2.094 rad/s 的手动轮速死区清零；手动非跟随模式保持原值。
 */
float Chassis_SelectMotorDeadzone(bool nav_active,
                                  bool follow_mode,
                                  float follow_deadzone,
                                  float manual_deadzone);

/** 当前四全向轮布置的逆运动学，输出轮端 rad/s。 */
void Chassis_OmniInverse(float vx,
                                 float vy,
                                 float wz,
                                 float wheel_base,
                                 float wheel_radius,
                                 float output[4]);

/** 将轮端 rad/s 按减速比换算为电机转子 rad/s。 */
float Chassis_WheelToMotorSpeedRadS(float wheel_speed_rad_s,
                                            float reduction_ratio);

/** 四轮共同等比例缩放，保持合成运动方向不被逐轮削顶破坏。 */
void Chassis_NormalizeWheelSpeeds(float speeds[4],
                                          float max_abs_speed);

/**
 * 保留旋转轮速，并按四轮剩余余量统一缩放平移轮速。
 * translation_scale 返回实际保留的平移比例，范围 0~1。
 */
bool Chassis_CombineWheelSpeedsPreserveRotation(
    const float translation[4],
    const float rotation[4],
    float max_abs_speed,
    float output[4],
    float *translation_scale);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_CHASSIS_KINEMATICS_H */
