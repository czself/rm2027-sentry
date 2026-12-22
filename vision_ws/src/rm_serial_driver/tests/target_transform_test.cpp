// Copyright (c) 2026
// Licensed under the Apache-2.0 License.
// Standalone, real tf2 (no ROS node/serial hardware or test doubles):
// g++ -std=c++14 -Wall -Wextra -Werror -I../include -I<tf2 include root>
//   target_transform_test.cpp -o /tmp/target_transform_test

#include "rm_serial_driver/target_transform.hpp"
#include "rm_serial_driver/packet.hpp"

#include <cstring>

#include <array>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace
{
using rm_serial_driver::TelemetryToOrientation;
using rm_serial_driver::TransformTargetCoordinates;
constexpr double kTolerance = 2e-12;

void Require(bool condition, const char * description)
{
  if (!condition) {
    std::cerr << "FAIL: " << description << '\n';
    std::exit(1);
  }
}

void Near(double actual, double expected, const char * description)
{
  Require(std::isfinite(actual) && std::abs(actual - expected) < kTolerance, description);
}

void VectorNear(const tf2::Vector3 & actual, const tf2::Vector3 & expected)
{
  Near(actual.x(), expected.x(), "vector x");
  Near(actual.y(), expected.y(), "vector y");
  Near(actual.z(), expected.z(), "vector z");
}

// Independent Rz(yaw)*Ry(pitch)*Rx(roll), without any tf2 quaternion operation.
std::array<std::array<double, 3>, 3> Rotation(double r, double p, double y)
{
  const double cr = std::cos(r), sr = std::sin(r);
  const double cp = std::cos(p), sp = std::sin(p);
  const double cy = std::cos(y), sy = std::sin(y);
  return {{{{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr}},
    {{sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr}},
    {{-sp, cp * sr, cp * cr}}}};
}

tf2::Vector3 MatrixRotate(
  const std::array<std::array<double, 3>, 3> & matrix, const tf2::Vector3 & v, bool inverse)
{
  std::array<double, 3> result{};
  for (size_t i = 0; i < 3; ++i) {
    for (size_t j = 0; j < 3; ++j) {
      result[i] += (inverse ? matrix[j][i] : matrix[i][j]) * v[j];
    }
  }
  return {result[0], result[1], result[2]};
}

void TestFireAdviceWireBit()
{
  rm_serial_driver::SendPacket packet;
  packet.set_tracking(true); packet.set_id(5); packet.set_armors_num(4);
  const auto original = packet.flags;
  packet.set_fire_advice(true);
  Require(packet.fire_advice(), "advice accessor");
  const auto bytes = rm_serial_driver::toVector(packet);
  Require(bytes.size() == 52 && (bytes[2] & 0x80U) != 0, "advice is wire bit 7");
  rm_serial_driver::SendPacket decoded;
  std::memcpy(&decoded, bytes.data(), sizeof(decoded));
  Require(decoded.fire_advice() && decoded.tracking() && decoded.id() == 5 &&
    decoded.armors_num() == 4, "advice round trip preserves other flags");
  packet.set_fire_advice(false);
  Require(!packet.fire_advice() && packet.flags == original, "clearing only advice bit");
  std::cout << "PASS: DELIVER_ADVICE bit 7 round trip and flag preservation\n";
}

void TestPitchConvention()
{
  tf2::Quaternion q;
  // The board's INS pitch=-30 (up) becomes wire pitch=+30. Forward must point up.
  Require(TelemetryToOrientation(0, 30, 0, q), "finite orientation");
  const auto forward = tf2::quatRotate(q, tf2::Vector3(1, 0, 0));
  Near(forward.x(), std::sqrt(3.0) / 2, "nose-up forward x");
  Near(forward.z(), 0.5, "nose-up forward z must be positive");
  Require(TelemetryToOrientation(0, -30, 0, q), "nose-down orientation");
  Near(tf2::quatRotate(q, tf2::Vector3(1, 0, 0)).z(), -0.5, "nose-down z");
  Require(TelemetryToOrientation(0, 0, 90, q), "yaw orientation");
  VectorNear(tf2::quatRotate(q, tf2::Vector3(1, 0, 0)), tf2::Vector3(0, 1, 0));
  Require(TelemetryToOrientation(90, 0, 0, q), "roll orientation");
  VectorNear(tf2::quatRotate(q, tf2::Vector3(0, 1, 0)), tf2::Vector3(0, 0, 1));
  for (const double invalid : {std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
  {
    Require(!TelemetryToOrientation(invalid, 0, 0, q), "reject invalid roll");
    Require(!TelemetryToOrientation(0, invalid, 0, q), "reject invalid pitch");
    Require(!TelemetryToOrientation(0, 0, invalid, q), "reject invalid yaw");
  }
}

void TestTransforms()
{
  unsigned cases = 0;
  const tf2::Vector3 original_position(4.3, -1.4, 0.75);
  const tf2::Vector3 original_velocity(-0.7, 2.1, -0.35);
  for (const double roll_deg : {-24., -7., 0., 15., 37.}) {
    for (const double pitch_deg : {-31., -9., 0., 18., 42.}) {
      for (const double yaw_deg : {-173., -67., 0., 84., 179.}) {
        tf2::Quaternion q;
        Require(TelemetryToOrientation(roll_deg, pitch_deg, yaw_deg, q), "orientation valid");
        const double to_rad = rm_serial_driver::kTelemetryDegToRad;
        const auto matrix = Rotation(roll_deg * to_rad, -pitch_deg * to_rad, yaw_deg * to_rad);
        // Forward leg uses an independent matrix, inverse leg the actual production helper.
        auto position = MatrixRotate(matrix, original_position, false);
        auto velocity = MatrixRotate(matrix, original_velocity, false);
        const double source_yaw = 0.72;
        double projected_yaw = source_yaw;
        Require(TransformTargetCoordinates(
            "gimbal_odom", "gimbal_odom", true, q, position, velocity, projected_yaw),
          "world coordinates transform");
        VectorNear(position, original_position);
        VectorNear(velocity, original_velocity);
        // Direction projected in the destination frame matches the independent inverse matrix.
        const auto expected_heading = MatrixRotate(
          matrix, tf2::Vector3(std::cos(source_yaw), std::sin(source_yaw), 0), true);
        Near(projected_yaw, std::atan2(expected_heading.y(), expected_heading.x()),
          "projected target heading");
        // A full 3D heading vector also makes an exact round trip under nonzero tilt.
        const tf2::Vector3 local_heading(std::cos(0.42), std::sin(0.42), 0);
        const auto world_heading = MatrixRotate(matrix, local_heading, false);
        VectorNear(tf2::quatRotate(q.inverse(), world_heading), local_heading);
        ++cases;
      }
    }
  }
  std::cout << "PASS: " << cases << " nonzero/zero RPY vector round trips and projected headings\n";
}

void TestPassthroughAndFailure()
{
  tf2::Quaternion q;
  Require(TelemetryToOrientation(17, 25, 71, q), "tilted orientation");
  const tf2::Vector3 raw_position(3.1, -0.8, 0.42), raw_velocity(1.2, 0.3, -0.1);
  auto position = raw_position;
  auto velocity = raw_velocity;
  double yaw = 7.2;  // Passthrough must not wrap or modify it.
  Require(TransformTargetCoordinates(
      "gimbal_link", "gimbal_odom", false, q, position, velocity, yaw), "passthrough without IMU");
  Require(position == raw_position && velocity == raw_velocity && yaw == 7.2,
    "bit-preserving gimbal_link passthrough");
  for (const auto & frame : {std::string("gimbal_odom"), std::string("odom"), std::string("")}) {
    for (const bool have_imu : {false, true}) {
      if (frame == "gimbal_odom" && have_imu) {
        continue;
      }
      position = raw_position;
      velocity = raw_velocity;
      yaw = 0.42;
      Require(!TransformTargetCoordinates(
          frame, "gimbal_odom", have_imu, q, position, velocity, yaw), "unsafe frame rejected");
      Require(position.isZero() && velocity.isZero() && yaw == 0,
        "rejected world coordinates are cleared");
    }
  }
  position = tf2::Vector3(std::numeric_limits<double>::infinity(), 0, 0);
  velocity = raw_velocity;
  yaw = 0;
  Require(!TransformTargetCoordinates(
      "gimbal_odom", "gimbal_odom", true, q, position, velocity, yaw), "nonfinite world data rejected");
  position = raw_position;
  velocity = tf2::Vector3(0, std::numeric_limits<double>::quiet_NaN(), 0);
  Require(!TransformTargetCoordinates(
      "gimbal_odom", "gimbal_odom", true, q, position, velocity, yaw), "nonfinite velocity rejected");
  position = raw_position;
  velocity = raw_velocity;
  yaw = std::numeric_limits<double>::infinity();
  Require(!TransformTargetCoordinates(
      "gimbal_odom", "gimbal_odom", true, q, position, velocity, yaw), "nonfinite heading rejected");

  tf2::Quaternion vertical_q;
  Require(TelemetryToOrientation(0, 90, 0, vertical_q), "vertical orientation");
  position = raw_position;
  velocity = raw_velocity;
  yaw = 0;
  Require(!TransformTargetCoordinates(
      "gimbal_odom", "gimbal_odom", true, vertical_q, position, velocity, yaw),
    "vertical heading has no valid XY azimuth");
  Require(position.isZero() && velocity.isZero() && yaw == 0, "degenerate heading clears coordinates");

  // Regression against treating a scalar yaw as a lossless 3D orientation.
  const tf2::Vector3 local_heading(std::cos(0.42), std::sin(0.42), 0);
  const auto world_heading = tf2::quatRotate(q, local_heading);
  yaw = std::atan2(world_heading.y(), world_heading.x());  // Here elevation is discarded.
  position = raw_position;
  velocity = raw_velocity;
  Require(TransformTargetCoordinates(
      "gimbal_odom", "gimbal_odom", true, q, position, velocity, yaw), "projected scalar yaw valid");
  Require(std::abs(yaw - 0.42) > 1e-3, "discarding heading elevation is NOT an exact round trip");
  std::cout << "PASS: pitch sign, startup/unknown-frame rejection, passthrough and yaw projection limits\n";
}
}  // namespace

int main()
{
  TestFireAdviceWireBit();
  TestPitchConvention();
  TestTransforms();
  TestPassthroughAndFailure();
  return 0;
}
