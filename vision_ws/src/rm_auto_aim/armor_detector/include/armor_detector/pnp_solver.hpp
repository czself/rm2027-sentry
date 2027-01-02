// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#ifndef ARMOR_DETECTOR__PNP_SOLVER_HPP_
#define ARMOR_DETECTOR__PNP_SOLVER_HPP_

#include <geometry_msgs/msg/point.hpp>
#include <opencv2/core.hpp>

// STD
#include <array>
#include <vector>

#include "armor_detector/armor.hpp"

namespace rm_auto_aim
{
class PnPSolver
{
public:
  PnPSolver(
    const std::array<double, 9> & camera_matrix,
    const std::vector<double> & distortion_coefficients);

  // LED IPPE, or joint sticker translation/yaw using capture-time gravity.
  bool solvePnP(const Armor & armor, cv::Mat & rvec, cv::Mat & tvec,
    const cv::Matx33d * odom_to_camera = nullptr);

  // Gravity-constrained 1-DOF yaw refinement. odom_to_camera maps inertial
  // vectors into the image optical frame. LED translation stays fixed; sticker
  // translation is refitted with its ink landmarks. False preserves the input.
  // Ground ROS pitch=+15deg, outpost=-15deg.
  bool optimizeYawInOdom(
    const Armor & armor, const cv::Matx33d & odom_to_camera,
    cv::Mat & rvec, cv::Mat & tvec);

  // Calculate the distance between armor center and image center
  float calculateDistanceToCenter(const cv::Point2f & image_point);

private:
  bool solveStickerPose(
    const Armor & armor, const cv::Matx33d & odom_to_camera, cv::Mat & rvec, cv::Mat & tvec);

  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;

  // Unit: mm
  static constexpr float SMALL_ARMOR_WIDTH = 135;
  static constexpr float SMALL_ARMOR_HEIGHT = 55;
  static constexpr float LARGE_ARMOR_WIDTH = 225;
  static constexpr float LARGE_ARMOR_HEIGHT = 55;

  // Four vertices of armor in 3d
  std::vector<cv::Point3f> small_armor_points_;
  std::vector<cv::Point3f> large_armor_points_;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_DETECTOR__PNP_SOLVER_HPP_
