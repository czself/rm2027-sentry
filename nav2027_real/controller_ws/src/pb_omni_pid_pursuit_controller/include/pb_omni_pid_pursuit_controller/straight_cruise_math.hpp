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

#ifndef PB_OMNI_PID_PURSUIT_CONTROLLER__STRAIGHT_CRUISE_MATH_HPP_
#define PB_OMNI_PID_PURSUIT_CONTROLLER__STRAIGHT_CRUISE_MATH_HPP_

#include <vector>

namespace pb_omni_pid_pursuit_controller
{
namespace straight_cruise
{

struct Point2D
{
  double x;
  double y;
};

// Direction-only correction for a holonomic drive. The pose and path are in
// base_link. A zero gain or limit preserves the pursuit direction.
double previewCorrection(
  const std::vector<Point2D> & path, Point2D predicted, double pursuit_angle,
  double speed, double cte_kp, double max_lateral_speed, double approach_distance);

// Local path starts at arc length 0. Returns bend in [0, 1] from the maximum
// chord angle at s=0.20..0.65 m (0.05 m step), mapped linearly from 12..40 deg.
double computeBend(const std::vector<Point2D> & path);

// Polyline arc length from the first point; invalid/empty paths return 0.
double computePathLength(const std::vector<Point2D> & path);

// min(original lookahead, 0.35 - 0.15 * bend).
double directionLookaheadDistance(double original_lookahead, double bend);

// Raise a positive PID output toward straight-cruise speed with weight
// (1 - bend) * ramp(remaining_arc_length), capped by v_linear_max.
// Zero or negative PID outputs and the approach region are left unchanged.
double applyStraightCruise(
  double pid_linear_vel, double v_linear_max, double straight_cruise_speed,
  double bend, double remaining_arc_length, double approach_velocity_scaling_dist);

// Predicted steering horizon h (metres) for the steering-response trial.
double steeringLookaheadHorizon(
  double measured_speed, double nominal_linear_vel,
  double steering_response_s, double pose_age_s);

// Additional heading correction in radians for theta_dist (no angular rate change).
// Returns 0 on short chords, invalid data, short path, no positive translation,
// or inside the approach zone.
double steeringDirectionCorrection(
  const std::vector<Point2D> & path, Point2D direction_point,
  double measured_vx, double measured_vy, double nominal_linear_vel,
  double steering_response_s, double pose_age_s,
  double remaining_arc_length, double approach_velocity_scaling_dist);

// Suppress only the extra straight-cruise increment while measured translation
// lags the original direction point; the PID base request is never touched.
double suppressStraightCruiseIncrement(
  double nominal_linear_vel, double pid_linear_vel, Point2D direction_point,
  double measured_vx, double measured_vy);

}  // namespace straight_cruise
}  // namespace pb_omni_pid_pursuit_controller

#endif  // PB_OMNI_PID_PURSUIT_CONTROLLER__STRAIGHT_CRUISE_MATH_HPP_
