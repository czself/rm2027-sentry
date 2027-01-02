// Copyright 2022 Chen Jun

#include "armor_tracker/tracker.hpp"

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <rclcpp/logger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// STD
#include <cfloat>
#include <cmath>
#include <memory>
#include <string>

namespace rm_auto_aim
{
namespace
{
constexpr double kMinRadius = 0.12;
constexpr double kMaxRadius = 0.4;
}  // namespace

Tracker::Tracker(double max_match_distance, double max_match_yaw_diff)
: tracker_state(LOST),
  tracked_id(std::string("")),
  measurement(Eigen::VectorXd::Zero(4)),
  target_state(Eigen::VectorXd::Zero(9)),
  max_match_distance_(max_match_distance),
  max_match_yaw_diff_(max_match_yaw_diff)
{
}

void Tracker::init(const Armors::SharedPtr & armors_msg)
{
  if (armors_msg->armors.empty()) {
    return;
  }

  // Simply choose the armor that is closest to image center
  double min_distance = DBL_MAX;
  tracked_armor = armors_msg->armors[0];
  for (const auto & armor : armors_msg->armors) {
    if (armor.distance_to_image_center < min_distance) {
      min_distance = armor.distance_to_image_center;
      tracked_armor = armor;
    }
  }

  initEKF(tracked_armor);
  last_update_consistent_ = false;
  // A new target must not inherit confirmation/loss counts from the last one.
  detect_count_ = 0;
  lost_count_ = 0;
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "Init EKF!");

  tracked_id = tracked_armor.number;
  tracker_state = DETECTING;

  updateArmorsNum(tracked_armor);
}

void Tracker::update(const Armors::SharedPtr & armors_msg)
{
  // KF predict
  Eigen::VectorXd ekf_prediction = ekf.predict();
  RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "EKF predict");

  // Radius is constant in prediction. An invalid prior remains untrusted
  // even if the posterior projection brings its radius back into bounds.
  const bool valid_prior =
    ekf_prediction.allFinite() &&
    ekf_prediction(8) >= kMinRadius && ekf_prediction(8) <= kMaxRadius;

  bool matched = false;
  // Use KF prediction as default target state if no matched armor is found
  target_state = ekf_prediction;

  if (!armors_msg->armors.empty()) {
    // Associate a candidate AND its discrete plate index. A simultaneous
    // second plate is a normal handoff, not a reason to suppress jump handling.
    const double step = 2 * std::acos(-1.0) / static_cast<int>(tracked_armors_num);
    double best_score = DBL_MAX;
    long best_jump = 0;
    bool found = false;
    for (const auto & armor : armors_msg->armors) {
      if (armor.number != tracked_id) {
        continue;
      }
      const double yaw = orientationToYaw(armor.pose.orientation);
      const long jump = std::lround((yaw - ekf_prediction(6)) / step);
      const double phase = ekf_prediction(6) + jump * step;
      const bool alternate = tracked_armors_num == ArmorsNum::NORMAL_4 && jump % 2 != 0;
      const double radius = alternate ? another_r : ekf_prediction(8);
      const Eigen::Vector3d predicted(
        ekf_prediction(0) - radius * std::cos(phase), ekf_prediction(2) - radius * std::sin(phase),
        ekf_prediction(4) + (alternate ? dz : 0));
      const auto & p = armor.pose.position;
      const double position_diff = (predicted - Eigen::Vector3d(p.x, p.y, p.z)).norm();
      const double yaw_diff = std::abs(angles::shortest_angular_distance(phase, yaw));
      if (position_diff >= max_match_distance_ || yaw_diff >= max_match_yaw_diff_) {
        continue;
      }
      const double los = std::atan2(p.y, p.x);
      const double facing = angles::shortest_angular_distance(los, yaw);
      const double score =
        position_diff * position_diff / (max_match_distance_ * max_match_distance_) +
        yaw_diff * yaw_diff / (max_match_yaw_diff_ * max_match_yaw_diff_) + 0.2 * facing * facing;
      if (score < best_score) {
        best_score = score;
        best_jump = jump;
        tracked_armor = armor;
        found = true;
        info_position_diff = position_diff;
        info_yaw_diff = yaw_diff;
      }
    }
    if (found) {
      matched = true;
      if (best_jump != 0) {
        handleArmorJump(tracked_armor);
      } else {
        const auto & p = tracked_armor.pose.position;
        measurement =
          Eigen::Vector4d(p.x, p.y, p.z, orientationToYaw(tracked_armor.pose.orientation));
        target_state = ekf.update(measurement);
      }
      last_yaw_ = target_state(6);
    } else {
      info_position_diff = info_yaw_diff = DBL_MAX;
    }
  }

  constrainRadius();

  // Association checked the prior. Keep the independent posterior check
  // before allowing this estimate or predictions based on it.
  if (!valid_prior) {
    last_update_consistent_ = false;
  } else if (matched) {
    last_update_consistent_ =
      measurement.allFinite() && target_state.allFinite() &&
      (getArmorPositionFromState(target_state) - measurement.head<3>()).norm() <
      max_match_distance_;
  }

  // Tracking state machine
  if (tracker_state == DETECTING) {
    if (matched) {
      detect_count_++;
      if (detect_count_ > tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      detect_count_ = 0;
      tracker_state = LOST;
    }
  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_count_++;
    }
  } else if (tracker_state == TEMP_LOST) {
    if (!matched) {
      lost_count_++;
      if (lost_count_ > lost_thres) {
        lost_count_ = 0;
        tracker_state = LOST;
      }
    } else {
      tracker_state = TRACKING;
      lost_count_ = 0;
    }
  }
}

void Tracker::constrainRadius()
{
  const double radius = target_state(8);
  if (!std::isfinite(radius) || (radius >= kMinRadius && radius <= kMaxRadius)) {
    return;
  }

  // The observation is center - radius * direction. Changing only the
  // radius would introduce an artificial residual in the next prediction.
  const double bound = radius < kMinRadius ? kMinRadius : kMaxRadius;
  const double delta = bound - radius;
  const double c = std::cos(target_state(6));
  const double s = std::sin(target_state(6));
  target_state(0) += delta * c;
  target_state(2) += delta * s;
  target_state(8) = bound;

  // Jacobian of the same map. On the clipped side the radius is constant.
  // The next prediction adds the normal process noise again.
  Eigen::Matrix<double, 9, 9> jacobian = Eigen::Matrix<double, 9, 9>::Identity();
  jacobian(0, 6) = -delta * s;
  jacobian(2, 6) = delta * c;
  jacobian(0, 8) = -c;
  jacobian(2, 8) = -s;
  jacobian(8, 8) = 0.0;
  ekf.projectState(target_state, jacobian);
}

bool Tracker::hasValidEstimate(bool allow_prediction) const
{
  return last_update_consistent_ && target_state.allFinite() &&
         (tracker_state == TRACKING || (allow_prediction && tracker_state == TEMP_LOST));
}

void Tracker::initEKF(const Armor & a)
{
  double xa = a.pose.position.x;
  double ya = a.pose.position.y;
  double za = a.pose.position.z;
  last_yaw_ = 0;
  double yaw = orientationToYaw(a.pose.orientation);
  last_yaw_ = yaw;

  // Set initial position at 0.2m behind the target
  target_state = Eigen::VectorXd::Zero(9);
  double r = 0.26;
  double xc = xa + r * cos(yaw);
  double yc = ya + r * sin(yaw);
  dz = 0, another_r = r;
  target_state << xc, 0, yc, 0, za, 0, yaw, 0, r;

  ekf.reset(target_state);
}

void Tracker::updateArmorsNum(const Armor & armor)
{
  if (armor.type == "large" && (tracked_id == "3" || tracked_id == "4" || tracked_id == "5")) {
    tracked_armors_num = ArmorsNum::BALANCE_2;
  } else if (tracked_id == "outpost") {
    tracked_armors_num = ArmorsNum::OUTPOST_3;
  } else {
    tracked_armors_num = ArmorsNum::NORMAL_4;
  }
}

void Tracker::handleArmorJump(const Armor & current_armor)
{
  const double measured_yaw = orientationToYaw(current_armor.pose.orientation);
  updateArmorsNum(current_armor);

  // Re-index the predicted plate by a discrete phase offset, leaving the
  // continuous yaw residual available to correct v_yaw in this frame.
  const double plate_step = 2 * std::acos(-1.0) / static_cast<int>(tracked_armors_num);
  const auto plate_jump = std::lround((measured_yaw - target_state(6)) / plate_step);
  target_state(6) += plate_jump * plate_step;
  const double previous_za = target_state(4);
  const bool switched_pair = tracked_armors_num == ArmorsNum::NORMAL_4 && plate_jump % 2 != 0;
  if (switched_pair) {
    // dz is alternate height minus current height. Predict the new height
    // before using this observation; an opposite plate stays on the same pair.
    target_state(4) += dz;
    std::swap(target_state(8), another_r);
  }
  RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "Armor jump!");

  // A large remaining position error is a divergence, not just a plate switch.
  auto p = current_armor.pose.position;
  Eigen::Vector3d current_p(p.x, p.y, p.z);
  Eigen::Vector3d infer_p = getArmorPositionFromState(target_state);
  if ((current_p - infer_p).norm() > max_match_distance_) {
    double r = target_state(8), yaw = target_state(6);
    target_state(0) = p.x + r * cos(yaw);  // xc
    target_state(1) = 0;                   // vxc
    target_state(2) = p.y + r * sin(yaw);  // yc
    target_state(3) = 0;                   // vyc
    target_state(4) = p.z;                 // za
    target_state(5) = 0;                   // vza
    ekf.reset(target_state);
    RCLCPP_ERROR(rclcpp::get_logger("armor_tracker"), "Reset State!");
  } else {
    ekf.setState(target_state);
  }

  // Add variances: 5 cm height/radius, 0.1 rad phase, 0.5 rad/s spin rate.
  // Keep velocity means and cross-covariances; do not interpret plate spacing
  // as angular motion or make the newly selected plate artificially certain.
  Eigen::VectorXd jump_variance = Eigen::VectorXd::Zero(9);
  jump_variance(4) = 0.05 * 0.05;
  jump_variance(6) = 0.1 * 0.1;
  jump_variance(7) = 0.5 * 0.5;
  jump_variance(8) = 0.05 * 0.05;
  ekf.inflateCovariance(jump_variance);

  // setState/inflateCovariance synchronize the prior consumed by update().
  // Fuse this frame exactly once, against the re-indexed predicted plate.
  measurement = Eigen::Vector4d(p.x, p.y, p.z, measured_yaw);
  target_state = ekf.update(measurement);
  if (switched_pair) {
    dz = previous_za - target_state(4);
  }
}

double Tracker::orientationToYaw(const geometry_msgs::msg::Quaternion & q)
{
  // Get armor yaw
  tf2::Quaternion tf_q;
  tf2::fromMsg(q, tf_q);
  double roll, pitch, yaw;
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);
  // Make yaw change continuous (-pi~pi to -inf~inf)
  yaw = last_yaw_ + angles::shortest_angular_distance(last_yaw_, yaw);
  return yaw;
}

Eigen::Vector3d Tracker::getArmorPositionFromState(const Eigen::VectorXd & x)
{
  // Calculate predicted position of the current armor
  double xc = x(0), yc = x(2), za = x(4);
  double yaw = x(6), r = x(8);
  double xa = xc - r * cos(yaw);
  double ya = yc - r * sin(yaw);
  return Eigen::Vector3d(xa, ya, za);
}

}  // namespace rm_auto_aim
