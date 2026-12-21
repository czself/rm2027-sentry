// Copyright 2025 Lihan Chen
// Copyright 2026 RM2027 Sentry Navigation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// New pure-C++ helpers for the NAV2027 straight-cruise trial.
// No ROS headers or types are used in this file.

#include "pb_omni_pid_pursuit_controller/straight_cruise_math.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace pb_omni_pid_pursuit_controller
{
namespace straight_cruise
{
namespace
{

constexpr double kHalfChord = 0.20;
constexpr double kSampleStart = 0.20;
constexpr double kSampleEnd = 0.65;
constexpr double kSampleStep = 0.05;
constexpr double kAngleMinDeg = 12.0;
constexpr double kAngleMaxDeg = 40.0;
constexpr double kDirectionBase = 0.35;
constexpr double kDirectionBendReduction = 0.15;
constexpr double kApproachRampLength = 0.4;
constexpr double kMinChordLength = 1e-6;
constexpr double kArcEpsilon = 1e-9;
constexpr double kPi = 3.14159265358979323846;
constexpr double kSteeringPoseAgeMax = 0.15;
constexpr double kSteeringHorizonMin = 0.08;
constexpr double kSteeringHorizonMax = 0.36;
constexpr double kSteeringTangentHalfSpan = 0.105;
constexpr double kSteeringMinChord = 0.03;
constexpr double kSteeringMaxAngleDeg = 12.0;
constexpr double kSteeringAngleGain = 0.50;
constexpr double kSteeringSpeedStart = 0.10;
constexpr double kSteeringSpeedRange = 0.20;
constexpr double kSteeringDeltaStartDeg = 15.0;
constexpr double kSteeringDeltaRangeDeg = 20.0;
constexpr double kSteeringSuppressGain = 0.5;
constexpr double kSteeringSuppressSpeedStart = 0.15;
constexpr double kSteeringSuppressSpeedRange = 0.15;
constexpr double kVectorEpsilon = 1e-9;

double clampUnit(const double value)
{
  if (!(value > 0.0)) {
    return 0.0;
  }
  if (value > 1.0) {
    return 1.0;
  }
  return value;
}

bool buildArcTable(
  const std::vector<Point2D> & path, std::vector<double> & cumulative,
  double & total_length)
{
  if (path.empty()) {
    return false;
  }
  cumulative.assign(path.size(), 0.0);
  for (const auto & point : path) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      return false;
    }
  }
  for (size_t i = 1; i < path.size(); ++i) {
    const double dx = path[i].x - path[i - 1].x;
    const double dy = path[i].y - path[i - 1].y;
    const double segment = std::hypot(dx, dy);
    if (!std::isfinite(segment)) {
      return false;
    }
    cumulative[i] = cumulative[i - 1] + segment;
  }
  total_length = cumulative.back();
  return std::isfinite(total_length);
}

Point2D pointAtArcLength(
  const std::vector<Point2D> & path, const std::vector<double> & cumulative,
  const double total_length, const double arc_length)
{
  if (arc_length <= 0.0) {
    return path.front();
  }
  if (arc_length >= total_length) {
    return path.back();
  }
  auto it = std::lower_bound(cumulative.begin(), cumulative.end(), arc_length);
  size_t hi = static_cast<size_t>(it - cumulative.begin());
  if (hi == 0) {
    return path.front();
  }
  const size_t lo = hi - 1;
  const double span = cumulative[hi] - cumulative[lo];
  if (span <= kArcEpsilon) {
    return path[hi];
  }
  const double ratio = (arc_length - cumulative[lo]) / span;
  return {
    path[lo].x + ratio * (path[hi].x - path[lo].x),
    path[lo].y + ratio * (path[hi].y - path[lo].y)};
}

}  // namespace

double previewCorrection(
  const std::vector<Point2D> & path, Point2D predicted, double pursuit_angle,
  double speed, double cte_kp, double max_lateral_speed, double approach_distance)
{
  if (!(cte_kp > 0.0 && max_lateral_speed > 0.0 && speed > 0.15) ||
    !std::isfinite(predicted.x) || !std::isfinite(predicted.y) ||
    !std::isfinite(pursuit_angle) || !std::isfinite(speed))
  {
    return 0.0;
  }
  std::vector<double> arc;
  double length = 0.0;
  if (!buildArcTable(path, arc, length) || length <= 0.5 * approach_distance) {
    return 0.0;
  }

  // Project onto nearby segments only, so a later branch of a hairpin cannot
  // become the reference. Use a centred tangent to smooth grid-scale corners.
  double best = std::numeric_limits<double>::infinity();
  double s = 0.0;
  for (size_t i = 1; i < path.size() && arc[i - 1] < 0.8; ++i) {
    const auto & a = path[i - 1];
    const double ds = arc[i] - arc[i - 1];
    if (ds <= kArcEpsilon) {
      continue;
    }
    const double tx = (path[i].x - a.x) / ds;
    const double ty = (path[i].y - a.y) / ds;
    const double x = predicted.x - a.x;
    const double y = predicted.y - a.y;
    const double along = std::clamp(x * tx + y * ty, 0.0, std::min(ds, 0.8 - arc[i - 1]));
    const double d = std::hypot(x - along * tx, y - along * ty);
    if (d < best) {
      best = d;
      s = arc[i - 1] + along;
    }
  }
  const auto a = pointAtArcLength(path, arc, length, s - 0.15);
  const auto b = pointAtArcLength(path, arc, length, s + 0.15);
  const auto target = pointAtArcLength(path, arc, length, s);
  const double len = std::hypot(b.x - a.x, b.y - a.y);
  if (!std::isfinite(best) || len < 0.03) {
    return 0.0;
  }
  const double tx = (b.x - a.x) / len;
  const double ty = (b.y - a.y) / len;
  const double error = tx * (target.y - predicted.y) - ty * (target.x - predicted.x);
  const double lateral = std::clamp(cte_kp * error, -max_lateral_speed, max_lateral_speed);
  const double desired = std::atan2(ty, tx) + std::atan2(lateral, speed);
  const double delta = std::remainder(desired - pursuit_angle, 2.0 * kPi);
  const double limit = std::min(0.40, std::asin(std::min(1.0, max_lateral_speed / speed)));
  const double fade = clampUnit((speed - 0.15) / 0.22) *
    clampUnit((length - 0.5 * approach_distance) / std::max(0.01, 0.5 * approach_distance));
  return fade * std::clamp(delta, -limit, limit);
}

double computePathLength(const std::vector<Point2D> & path)
{
  std::vector<double> cumulative;
  double total_length = 0.0;
  if (!buildArcTable(path, cumulative, total_length)) {
    return 0.0;
  }
  return total_length;
}

double computeBend(const std::vector<Point2D> & path)
{
  std::vector<double> cumulative;
  double total_length = 0.0;
  if (!buildArcTable(path, cumulative, total_length) || total_length <= 0.0) {
    return 0.0;
  }

  bool found_sample = false;
  double max_angle_deg = 0.0;
  const int sample_count =
    static_cast<int>(std::lround((kSampleEnd - kSampleStart) / kSampleStep));
  for (int i = 0; i <= sample_count; ++i) {
    const double s = kSampleStart + kSampleStep * static_cast<double>(i);
    if (s - kHalfChord < -kArcEpsilon || s + kHalfChord > total_length + kArcEpsilon) {
      continue;
    }
    const Point2D before =
      pointAtArcLength(path, cumulative, total_length, std::max(0.0, s - kHalfChord));
    const Point2D at = pointAtArcLength(path, cumulative, total_length, s);
    const Point2D after =
      pointAtArcLength(path, cumulative, total_length, s + kHalfChord);

    const double v1x = at.x - before.x;
    const double v1y = at.y - before.y;
    const double v2x = after.x - at.x;
    const double v2y = after.y - at.y;
    const double len1 = std::hypot(v1x, v1y);
    const double len2 = std::hypot(v2x, v2y);
    if (!std::isfinite(len1) || !std::isfinite(len2) ||
      len1 <= kMinChordLength || len2 <= kMinChordLength)
    {
      continue;
    }
    const double cross = std::fabs(v1x * v2y - v1y * v2x);
    const double dot = v1x * v2x + v1y * v2y;
    const double angle_deg = std::atan2(cross, dot) * 180.0 / kPi;
    if (!std::isfinite(angle_deg)) {
      continue;
    }
    found_sample = true;
    max_angle_deg = std::max(max_angle_deg, angle_deg);
  }
  if (!found_sample) {
    return 0.0;
  }
  return clampUnit((max_angle_deg - kAngleMinDeg) / (kAngleMaxDeg - kAngleMinDeg));
}

double directionLookaheadDistance(const double original_lookahead, const double bend)
{
  const double preview = kDirectionBase - kDirectionBendReduction * clampUnit(bend);
  return std::min(original_lookahead, preview);
}

double applyStraightCruise(
  const double pid_linear_vel, const double v_linear_max,
  const double straight_cruise_speed, const double bend,
  const double remaining_arc_length, const double approach_velocity_scaling_dist)
{
  if (!(pid_linear_vel > 0.0) || !(straight_cruise_speed > 0.0) ||
    !(v_linear_max > 0.0))
  {
    return pid_linear_vel;
  }
  const double target_speed = std::min(straight_cruise_speed, v_linear_max);
  if (!(target_speed > pid_linear_vel)) {
    return pid_linear_vel;
  }
  if (!std::isfinite(remaining_arc_length) ||
    !std::isfinite(approach_velocity_scaling_dist))
  {
    return pid_linear_vel;
  }
  const double ramp = clampUnit(
    (remaining_arc_length - approach_velocity_scaling_dist) / kApproachRampLength);
  const double weight = (1.0 - clampUnit(bend)) * ramp;
  const double boosted = pid_linear_vel + (target_speed - pid_linear_vel) * weight;
  return std::min(boosted, v_linear_max);
}

double steeringLookaheadHorizon(
  const double measured_speed, const double nominal_linear_vel,
  const double steering_response_s, const double pose_age_s)
{
  if (!std::isfinite(measured_speed) || !std::isfinite(nominal_linear_vel) ||
    !std::isfinite(steering_response_s) || !std::isfinite(pose_age_s))
  {
    return 0.0;
  }
  const double age = std::max(0.0, std::min(kSteeringPoseAgeMax, pose_age_s));
  const double raw =
    (0.55 * measured_speed + 0.45 * nominal_linear_vel) *
    (steering_response_s + age);
  return std::max(kSteeringHorizonMin, std::min(kSteeringHorizonMax, raw));
}

double steeringDirectionCorrection(
  const std::vector<Point2D> & path, const Point2D direction_point,
  const double measured_vx, const double measured_vy,
  const double nominal_linear_vel, const double steering_response_s,
  const double pose_age_s, const double remaining_arc_length,
  const double approach_velocity_scaling_dist)
{
  if (!std::isfinite(direction_point.x) || !std::isfinite(direction_point.y) ||
    !std::isfinite(measured_vx) || !std::isfinite(measured_vy) ||
    !std::isfinite(nominal_linear_vel) || !std::isfinite(steering_response_s) ||
    !std::isfinite(pose_age_s) || !std::isfinite(remaining_arc_length) ||
    !std::isfinite(approach_velocity_scaling_dist))
  {
    return 0.0;
  }
  const double measured_speed = std::hypot(measured_vx, measured_vy);
  if (!std::isfinite(measured_speed) || !(measured_speed > 0.0) ||
    !(nominal_linear_vel > 0.0) || !(steering_response_s > 0.0) ||
    remaining_arc_length <= approach_velocity_scaling_dist)
  {
    return 0.0;
  }
  std::vector<double> cumulative;
  double total_length = 0.0;
  if (!buildArcTable(path, cumulative, total_length) || total_length <= 0.0) {
    return 0.0;
  }
  const double horizon = steeringLookaheadHorizon(
    measured_speed, nominal_linear_vel, steering_response_s, pose_age_s);
  if (!(horizon > 0.0) || total_length < horizon + kSteeringTangentHalfSpan) {
    return 0.0;
  }
  const Point2D behind = pointAtArcLength(
    path, cumulative, total_length,
    std::max(0.0, horizon - kSteeringTangentHalfSpan));
  const Point2D ahead = pointAtArcLength(
    path, cumulative, total_length, horizon + kSteeringTangentHalfSpan);
  const Point2D tangent{ahead.x - behind.x, ahead.y - behind.y};
  const Point2D chord{
    direction_point.x - path.front().x, direction_point.y - path.front().y};
  const double tangent_len = std::hypot(tangent.x, tangent.y);
  const double chord_len = std::hypot(chord.x, chord.y);
  if (!std::isfinite(tangent_len) || !std::isfinite(chord_len) ||
    tangent_len < kSteeringMinChord || chord_len < kSteeringMinChord)
  {
    return 0.0;
  }
  const double cross = chord.x * tangent.y - chord.y * tangent.x;
  const double dot = chord.x * tangent.x + chord.y * tangent.y;
  const double raw_angle = std::atan2(cross, dot);
  const double max_angle = kSteeringMaxAngleDeg * kPi / 180.0;
  const double clamped_angle = std::max(-max_angle, std::min(max_angle, raw_angle));
  const double speed_weight =
    clampUnit((measured_speed - kSteeringSpeedStart) / kSteeringSpeedRange);
  const double approach_weight = clampUnit(
    (remaining_arc_length - approach_velocity_scaling_dist) / kApproachRampLength);
  return kSteeringAngleGain * clamped_angle * speed_weight * approach_weight;
}

double suppressStraightCruiseIncrement(
  const double nominal_linear_vel, const double pid_linear_vel,
  const Point2D direction_point, const double measured_vx, const double measured_vy)
{
  if (!std::isfinite(nominal_linear_vel) || !std::isfinite(pid_linear_vel) ||
    !std::isfinite(direction_point.x) || !std::isfinite(direction_point.y) ||
    !std::isfinite(measured_vx) || !std::isfinite(measured_vy))
  {
    return nominal_linear_vel;
  }
  if (!(nominal_linear_vel > 0.0)) {
    return nominal_linear_vel;
  }
  const double measured_speed = std::hypot(measured_vx, measured_vy);
  const double direction_norm = std::hypot(direction_point.x, direction_point.y);
  if (!std::isfinite(measured_speed) || !std::isfinite(direction_norm) ||
    measured_speed <= kVectorEpsilon || direction_norm <= kVectorEpsilon)
  {
    return nominal_linear_vel;
  }
  const double cross =
    direction_point.x * measured_vy - direction_point.y * measured_vx;
  const double dot =
    direction_point.x * measured_vx + direction_point.y * measured_vy;
  const double delta_deg =
    std::fabs(std::atan2(cross, dot)) * 180.0 / kPi;
  const double delta_weight = clampUnit(
    (delta_deg - kSteeringDeltaStartDeg) / kSteeringDeltaRangeDeg);
  const double speed_weight = clampUnit(
    (measured_speed - kSteeringSuppressSpeedStart) / kSteeringSuppressSpeedRange);
  const double weight = kSteeringSuppressGain * delta_weight * speed_weight;
  const double cruise_increment =
    std::max(0.0, nominal_linear_vel - pid_linear_vel);
  return nominal_linear_vel - weight * cruise_increment;
}

}  // namespace straight_cruise
}  // namespace pb_omni_pid_pursuit_controller
