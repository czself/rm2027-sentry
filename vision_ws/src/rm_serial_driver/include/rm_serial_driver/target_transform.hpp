// Copyright (c) 2026
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__TARGET_TRANSFORM_HPP_
#define RM_SERIAL_DRIVER__TARGET_TRANSFORM_HPP_

#include <cmath>
#include <limits>
#include <string>

// Humble uses .h; newer tf2 releases use .hpp.
#if __has_include(<tf2/LinearMath/Quaternion.hpp>)
#include <tf2/LinearMath/Quaternion.hpp>
#else
#include <tf2/LinearMath/Quaternion.h>
#endif

namespace rm_serial_driver
{
constexpr double kTelemetryDegToRad = 0.017453292519943295;

inline bool TelemetryToOrientation(
  double wire_roll_deg, double wire_pitch_deg, double wire_yaw_deg,
  tf2::Quaternion & q_odom_to_gimbal)
{
  if (!std::isfinite(wire_roll_deg) || !std::isfinite(wire_pitch_deg) ||
    !std::isfinite(wire_yaw_deg))
  {
    return false;
  }
  // C-board: wire_pitch = -INS.Pitch, so wire pitch is nose-UP positive.
  // ROS FLU fixed-axis +Y pitch is nose-DOWN positive: Ry(p) * X has z=-sin(p).
  // yaw/roll pass through unchanged. Do not change the existing wire convention.
  q_odom_to_gimbal.setRPY(
    wire_roll_deg * kTelemetryDegToRad, -wire_pitch_deg * kTelemetryDegToRad,
    wire_yaw_deg * kTelemetryDegToRad);
  q_odom_to_gimbal.normalize();
  return true;
}

inline bool FiniteVector(const tf2::Vector3 & v)
{
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

// Coordinates in the wire packet must always be gimbal_link coordinates.
// A Target yaw describes a horizontal direction in its SOURCE frame. Rotate that
// direction in 3D, then project it into gimbal_link's XY plane. Subtracting just
// IMU yaw is generally incorrect when pitch/roll are nonzero.
// Projection discards elevation: yaw alone cannot encode a full 3D direction.
// Likewise, unchanged r1/r2/dz/v_yaw retain the wire's planar rotor model; they
// do not make every reconstructed armor position exact under nonzero tilt.
inline bool TransformTargetCoordinates(
  const std::string & source_frame, const std::string & inertial_frame, bool have_imu,
  const tf2::Quaternion & q_odom_to_gimbal, tf2::Vector3 & position,
  tf2::Vector3 & velocity, double & yaw)
{
  if (source_frame == "gimbal_link") {
    return true;  // Preserve the original passthrough, including before IMU startup.
  }
  if (source_frame == inertial_frame && have_imu && FiniteVector(position) &&
    FiniteVector(velocity) && std::isfinite(yaw))
  {
    const auto q_inv = q_odom_to_gimbal.inverse();
    const auto p = tf2::quatRotate(q_inv, position);
    const auto v = tf2::quatRotate(q_inv, velocity);
    const auto direction = tf2::quatRotate(q_inv, tf2::Vector3(std::cos(yaw), std::sin(yaw), 0));
    if (FiniteVector(p) && FiniteVector(v) && FiniteVector(direction) &&
      direction.x() * direction.x() + direction.y() * direction.y() > 1e-12)
    {
      position = p;
      velocity = v;
      yaw = std::atan2(direction.y(), direction.x());
      return true;
    }
  }
  // Even TRACKING=0 packets must never contain untransformed world coordinates.
  position.setZero();
  velocity.setZero();
  yaw = 0;
  return false;
}
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__TARGET_TRANSFORM_HPP_
