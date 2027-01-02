// Copyright 2026 RM2027 Sentry contributors
// Licensed under the MIT License.

#include "armor_detector/pnp_solver.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace
{
constexpr double rad = CV_PI / 180.;
const std::array<double, 9> k = {{1774.223036, 0, 740.431218,
  0, 1772.694834, 569.488977, 0, 0, 1}};
const std::vector<double> distortion = {-.134265, .143253, .00213, -.000347, 0};
const cv::Matx33d optical(0, -1, 0, 0, 0, -1, 1, 0, 0);

cv::Matx33d rpy(double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll), sr = std::sin(roll), cp = std::cos(pitch);
  const double sp = std::sin(pitch), cy = std::cos(yaw), sy = std::sin(yaw);
  return {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, -sp, cp * sr, cp * cr};
}

rm_auto_aim::Armor project(
  const cv::Matx33d & camera, double yaw, const cv::Vec3d & t)
{
  rm_auto_aim::Armor armor{};
  armor.type = rm_auto_aim::ArmorType::SMALL;
  armor.number = "4";
  armor.sticker_pose = true;
  armor.sticker_digit_height_m = .097;
  const auto model = rm_auto_aim::stickerModelPoints(.097);
  std::vector<cv::Point3d> points;
  for (const auto & p : model) points.emplace_back(p[0], p[1], p[2]);
  cv::Mat r;
  cv::Rodrigues(cv::Mat(camera * rpy(0, 15 * rad, yaw)), r);
  std::vector<cv::Point2d> image;
  cv::projectPoints(points, r, t, cv::Mat(k).reshape(1, 3), distortion, image);
  std::copy(image.begin(), image.end(), armor.sticker_points.begin());
  armor.sticker_digit_rect = cv::boundingRect(std::vector<cv::Point2f>(image.begin(), image.end()));
  const std::vector<cv::Point3d> card = {{0, .0675, -.0625}, {0, .0675, .0625},
    {0, -.0675, .0625}, {0, -.0675, -.0625}};
  cv::projectPoints(card, r, t, cv::Mat(k).reshape(1, 3), distortion, image);
  armor.left_light.bottom = image[0];
  armor.left_light.top = image[1];
  armor.right_light.top = image[2];
  armor.right_light.bottom = image[3];
  return armor;
}

void require(bool ok, const char * message, double roll, double pitch, double yaw)
{
  if (ok) return;
  std::cerr << message << ": roll=" << roll << " pitch=" << pitch << " yaw=" << yaw << '\n';
  std::exit(1);
}
}  // namespace

int main()
{
  cv::setNumThreads(1);
  rm_auto_aim::PnPSolver solver(k, distortion);
  const auto install = rpy(-.049895, -.0623, -.034033920414);
  unsigned count = 0;
  double maximum_error = 0, maximum_depth_error = 0, maximum_step = 0;
  for (double pitch : {-15., 0., 5.4, 7.8, 12., 18.}) {
    for (double roll : {-6., 0., 4.5, 6.}) {
      const auto camera = optical * install.t() * rpy(roll * rad, pitch * rad, -1.14 * rad).t();
      {
        double previous = -100, previous_truth = -100;
        for (double yaw : {-30., -15., -5., -2., -1., 0., 1., 2., 5., 15., 30.}) {
          const cv::Vec3d expected_t(.02, .03, 3.14);
          const auto armor = project(camera, yaw * rad, expected_t);
          cv::Mat r, t, matrix;
          require(solver.solvePnP(armor, r, t, &camera), "Pose rejected", roll, pitch, yaw);
          cv::Rodrigues(r, matrix);
          cv::Matx33d rotation;
          matrix.copyTo(cv::Mat(rotation, false));
          rotation = camera.t() * rotation;
          const double estimated = std::atan2(rotation(1, 0), rotation(0, 0)) / rad;
          const double error = std::abs(estimated - yaw);
          const double translation_error = cv::norm(t - cv::Mat(expected_t));
          require(error < .03, "Yaw error", roll, pitch, yaw);
          require(translation_error < .001,
            "Translation error", roll, pitch, yaw);
          require(estimated > previous, "Yaw is not monotonic", roll, pitch, yaw);
          if (std::abs(yaw) <= 2 && std::abs(previous_truth) <= 2) {
            maximum_step = std::max(maximum_step, estimated - previous);
            require(estimated - previous < 1.05, "Frontal deadzone", roll, pitch, yaw);
          }
          previous = estimated;
          previous_truth = yaw;
          maximum_error = std::max(maximum_error, error);
          maximum_depth_error = std::max(maximum_depth_error, translation_error);
          ++count;
        }
      }
    }
  }
  std::cout << "Sticker tilted-camera regression: " << count << " poses, max yaw error "
            << maximum_error << " deg, translation error " << maximum_depth_error
            << " m, near-zero step " << maximum_step << " deg\n";
  return 0;
}
