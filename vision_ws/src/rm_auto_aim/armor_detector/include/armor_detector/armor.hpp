// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#ifndef ARMOR_DETECTOR__ARMOR_HPP_
#define ARMOR_DETECTOR__ARMOR_HPP_

#include <opencv2/core.hpp>

// STL
#include <algorithm>
#include <array>
#include <string>

namespace rm_auto_aim
{
const int RED = 0;
const int BLUE = 1;

enum class ArmorType { SMALL, LARGE, INVALID };
const std::string ARMOR_TYPE_STR[3] = {"small", "large", "invalid"};

struct Light : public cv::RotatedRect
{
  Light() = default;
  explicit Light(cv::RotatedRect box) : cv::RotatedRect(box)
  {
    cv::Point2f p[4];
    box.points(p);
    std::sort(p, p + 4, [](const cv::Point2f & a, const cv::Point2f & b) { return a.y < b.y; });
    top = (p[0] + p[1]) / 2;
    bottom = (p[2] + p[3]) / 2;

    length = cv::norm(top - bottom);
    width = cv::norm(p[0] - p[1]);

    tilt_angle = std::atan2(std::abs(top.x - bottom.x), std::abs(top.y - bottom.y));
    tilt_angle = tilt_angle / CV_PI * 180;
  }

  int color;
  cv::Point2f top, bottom;
  double length;
  double width;
  float tilt_angle;
};

struct Armor
{
  Armor() = default;
  Armor(const Light & l1, const Light & l2)
  {
    if (l1.center.x < l2.center.x) {
      left_light = l1, right_light = l2;
    } else {
      left_light = l2, right_light = l1;
    }
    center = (left_light.center + right_light.center) / 2;
  }

  // Light pairs part
  Light left_light, right_light;
  cv::Point2f center;
  ArmorType type;

  // Four measured ink landmarks on the calibrated unlit #4 sticker.
  bool sticker_pose = false;
  std::array<cv::Point2f,4> sticker_points;
  double sticker_digit_height_m = 0.0;  // Positive also marks a sticker with rejected geometry.
  cv::Rect sticker_digit_rect;  // Measured ink bounds, independent of extrapolated card corners.

  // Number part
  cv::Mat number_img;
  double roi_gray_mean = 255.0;
  double roi_gray_std = 255.0;
  std::string number;
  float confidence;
  std::string classfication_result;
};

// Calibrated printed #4: 76 x 97 mm ink bounds, right stem at 80% width,
// crossbar bottom at 78% height. Scale follows the measured digit-height parameter.
inline std::array<cv::Vec3d, 4> stickerModelPoints(double height)
{
  const double width = height * (0.076 / 0.097);
  return {cv::Vec3d(0, -0.30 * width, 0.5 * height),
    cv::Vec3d(0, -0.30 * width, -0.5 * height),
    cv::Vec3d(0, 0.5 * width, -0.28 * height),
    cv::Vec3d(0, -0.5 * width, -0.28 * height)};
}

}  // namespace rm_auto_aim

#endif  // ARMOR_DETECTOR__ARMOR_HPP_
