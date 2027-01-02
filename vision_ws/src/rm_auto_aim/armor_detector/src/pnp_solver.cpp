// Copyright 2022 Chen Jun

#include "armor_detector/pnp_solver.hpp"
#include "armor_detector/sticker_geometry.hpp"

#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace rm_auto_aim
{
PnPSolver::PnPSolver(
  const std::array<double, 9> & camera_matrix, const std::vector<double> & dist_coeffs)
: camera_matrix_(cv::Mat(3, 3, CV_64F, const_cast<double *>(camera_matrix.data())).clone()),
  dist_coeffs_(cv::Mat(1, static_cast<int>(dist_coeffs.size()), CV_64F,
    const_cast<double *>(dist_coeffs.data())).clone())
{
  // Unit: m
  constexpr double small_half_y = SMALL_ARMOR_WIDTH / 2.0 / 1000.0;
  constexpr double small_half_z = SMALL_ARMOR_HEIGHT / 2.0 / 1000.0;
  constexpr double large_half_y = LARGE_ARMOR_WIDTH / 2.0 / 1000.0;
  constexpr double large_half_z = LARGE_ARMOR_HEIGHT / 2.0 / 1000.0;

  // Start from bottom left in clockwise order
  // Model coordinate: x forward, y left, z up
  small_armor_points_.emplace_back(cv::Point3f(0, small_half_y, -small_half_z));
  small_armor_points_.emplace_back(cv::Point3f(0, small_half_y, small_half_z));
  small_armor_points_.emplace_back(cv::Point3f(0, -small_half_y, small_half_z));
  small_armor_points_.emplace_back(cv::Point3f(0, -small_half_y, -small_half_z));

  large_armor_points_.emplace_back(cv::Point3f(0, large_half_y, -large_half_z));
  large_armor_points_.emplace_back(cv::Point3f(0, large_half_y, large_half_z));
  large_armor_points_.emplace_back(cv::Point3f(0, -large_half_y, large_half_z));
  large_armor_points_.emplace_back(cv::Point3f(0, -large_half_y, -large_half_z));
}

bool PnPSolver::solvePnP(
  const Armor & armor, cv::Mat & rvec, cv::Mat & tvec, const cv::Matx33d * odom_to_camera)
{
  // Dedicated sticker geometry; LED armor dimensions stay unchanged.
  if (armor.sticker_digit_height_m > 0 && !armor.sticker_pose) {
    return false;
  }
  if (armor.sticker_pose) {
    return solveStickerPose(
      armor, odom_to_camera ? *odom_to_camera : cv::Matx33d(0, -1, 0, 0, 0, -1, 1, 0, 0), rvec,
      tvec);
  }

  // Solve pnp
  const std::array<cv::Point2f, 4> image_armor_points = {
    armor.left_light.bottom, armor.left_light.top, armor.right_light.top, armor.right_light.bottom};
  const auto & object_points =
    armor.type == ArmorType::SMALL ? small_armor_points_ : large_armor_points_;
  return cv::solvePnP(
    object_points, image_armor_points, camera_matrix_, dist_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);
}

bool PnPSolver::solveStickerPose(
  const Armor & armor, const cv::Matx33d & odom_to_camera, cv::Mat & rvec, cv::Mat & tvec)
{
  if (!stickerQuadIsSane(armor) || !stickerLandmarksAreSane(armor)) return false;
  std::vector<cv::Point2f> pixels(armor.sticker_points.begin(), armor.sticker_points.end()), points;
  cv::undistortPoints(pixels, points, camera_matrix_, dist_coeffs_);
  if (
    !std::isfinite(armor.sticker_digit_height_m) || armor.sticker_digit_height_m <= 0 ||
    !cv::checkRange(points) || !cv::checkRange(cv::Mat(odom_to_camera)) ||
    cv::norm(odom_to_camera * odom_to_camera.t() - cv::Matx33d::eye()) > 1e-3 ||
    std::abs(cv::determinant(odom_to_camera) - 1.0) > 1e-3) {
    return false;
  }
  const auto model = stickerModelPoints(armor.sticker_digit_height_m);
  const double fx = camera_matrix_.at<double>(0, 0), fy = camera_matrix_.at<double>(1, 1);
  constexpr double pitch = 15.0 * CV_PI / 180.0;
  const double sp = std::sin(pitch), cp = std::cos(pitch);
  auto rotation = [&](double yaw) {
    double c = std::cos(yaw), s = std::sin(yaw);
    return odom_to_camera * cv::Matx33d(c * cp, -s, c * sp, s * cp, c, s * sp, -sp, 0, cp);
  };
  cv::Matx<double, 8, 3> A;
  cv::Vec<double, 8> rhs;
  for (int i = 0; i < 4; ++i) {
    A(i * 2, 0) = 1;
    A(i * 2, 1) = 0;
    A(i * 2, 2) = -points[i].x;
    A(i * 2 + 1, 0) = 0;
    A(i * 2 + 1, 1) = 1;
    A(i * 2 + 1, 2) = -points[i].y;
  }
  cv::Matx<double, 3, 8> inverse;
  cv::invert(A, inverse, cv::DECOMP_SVD);
  auto cost = [&](double yaw, cv::Vec3d * output) {
    auto R = rotation(yaw);
    std::array<cv::Vec3d, 4> rotated;
    for (int i = 0; i < 4; ++i) {
      auto q = R * model[i];
      rotated[i] = q;
      rhs[2 * i] = points[i].x * q[2] - q[0];
      rhs[2 * i + 1] = points[i].y * q[2] - q[1];
    }
    cv::Vec3d t = inverse * rhs;
    if (t[2] < .1 || t[2] > 20) return 1e9;
    double sum = 0;
    for (int i = 0; i < 4; ++i) {
      auto q = rotated[i] + t;
      double u = q[0] / q[2] - points[i].x, v = q[1] / q[2] - points[i].y;
      sum += fx * fx * u * u + fy * fy * v * v;
    }
    if (output) {
      *output = t;
    }
    return sum;
  };
  cv::Vec3d ray = odom_to_camera.t() * cv::Vec3d(points[0].x, points[0].y, 1);
  double los = std::atan2(ray[1], ray[0]), best = los, value = 1e9;
  constexpr double step = 5.0 * CV_PI / 180.;
  for (int i = -16; i <= 16; ++i) {
    double y = los + i * step, c = cost(y, nullptr);
    if (c < value) {
      value = c;
      best = y;
    }
  }
  double a = best - step, b = best + step;
  for (int i = 0; i < 20; ++i) {
    double u = a + (b - a) / 3, v = b - (b - a) / 3;
    if (cost(u, nullptr) < cost(v, nullptr))
      b = v;
    else
      a = u;
  }
  best = (a + b) * .5;
  cv::Vec3d t;
  double error = cost(best, &t);
  if (!std::isfinite(error) || error > 25.0) return false;
  cv::Rodrigues(cv::Mat(rotation(best)), rvec);
  tvec = cv::Mat(t).clone();
  return true;
}

bool PnPSolver::optimizeYawInOdom(
  const Armor & armor, const cv::Matx33d & odom_to_camera, cv::Mat & rvec, cv::Mat & tvec)
{
  if (armor.sticker_pose) {
    return solveStickerPose(armor, odom_to_camera, rvec, tvec);
  }
  constexpr double pi = 3.14159265358979323846;
  constexpr double rad = pi / 180.0;
  const double infinity = std::numeric_limits<double>::infinity();
  if (
    (armor.type != ArmorType::SMALL && armor.type != ArmorType::LARGE) || rvec.total() != 3 ||
    tvec.total() != 3 || rvec.channels() != 1 || tvec.channels() != 1 || !cv::checkRange(rvec) ||
    !cv::checkRange(tvec) || !cv::checkRange(camera_matrix_) ||
    (!dist_coeffs_.empty() && !cv::checkRange(dist_coeffs_))) {
    return false;
  }
  for (double value : odom_to_camera.val) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  if (cv::norm(odom_to_camera * odom_to_camera.t() - cv::Matx33d::eye()) > 1e-3 ||
    std::abs(cv::determinant(odom_to_camera) - 1.0) > 1e-3)
  {
    return false;
  }
  const size_t count = dist_coeffs_.total();
  // OpenCV plumb-bob/rational/thin-prism models. Tilted-sensor models retain IPPE.
  if (count != 0 && count != 4 && count != 5 && count != 8 && count != 12) {return false;}
  double d[12] = {};
  for (size_t i = 0; i < count; ++i) {d[i] = dist_coeffs_.ptr<double>()[i];}
  const double fx = camera_matrix_.at<double>(0, 0), fy = camera_matrix_.at<double>(1, 1);
  const double cx = camera_matrix_.at<double>(0, 2), cy = camera_matrix_.at<double>(1, 2);
  if (fx <= 0 || fy <= 0) {return false;}
  cv::Mat r64, t64, raw_rotation;
  rvec.convertTo(r64, CV_64F); tvec.convertTo(t64, CV_64F);
  cv::Rodrigues(r64, raw_rotation);
  const cv::Vec3d t(t64.ptr<double>()[0], t64.ptr<double>()[1], t64.ptr<double>()[2]);
  if (t[2] <= 0.05) {return false;}
  const cv::Vec3d center = odom_to_camera.t() * t;
  if (std::hypot(center[0], center[1]) < 0.1) {return false;}
  const double los = std::atan2(center[1], center[0]);
  // Tracker uses armor=center-r*normal: model +X points inward. With ground
  // ROS pitch +15deg, +X tilts DOWN, so the outward -X normal tilts UP.
  const double pitch = (armor.number == "outpost" ? -15.0 : 15.0) * rad;
  const double sp = std::sin(pitch), cp = std::cos(pitch);
  const auto & model = armor.type == ArmorType::SMALL ? small_armor_points_ : large_armor_points_;
  const std::array<cv::Point2d, 4> measured = {{armor.left_light.bottom,
    armor.left_light.top, armor.right_light.top, armor.right_light.bottom}};
  for (const auto & point : measured) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {return false;}
  }
  const cv::Point2d left = measured[1] - measured[0], right = measured[2] - measured[3];
  const double left_norm2 = left.dot(left), right_norm2 = right.dot(right);
  if (left_norm2 < 1e-6 || right_norm2 < 1e-6) {return false;}
  struct Terms {double xc, xs, xt, yc, ys, yt, zc, zs, zt;} terms[4];
  for (unsigned i = 0; i < 4; ++i) {
    // For x_model=0, Rz(yaw)Ry(pitch)*point is affine in cos/sin(yaw).
    const cv::Vec3d a = odom_to_camera * cv::Vec3d(model[i].z * sp, model[i].y, 0);
    const cv::Vec3d b = odom_to_camera * cv::Vec3d(-model[i].y, model[i].z * sp, 0);
    const cv::Vec3d c = t + odom_to_camera * cv::Vec3d(0, 0, model[i].z * cp);
    terms[i] = {a[0], b[0], c[0], a[1], b[1], c[1], a[2], b[2], c[2]};
  }
  auto project = [&](double x, double y, double z, double & u, double & v) {
      if (!std::isfinite(z) || z <= 1e-6) {return false;}
      x /= z; y /= z;
      const double r2 = x*x + y*y, r4 = r2*r2, r6 = r4*r2;
      const double denominator = 1 + d[5]*r2 + d[6]*r4 + d[7]*r6;
      if (std::abs(denominator) < 1e-12) {return false;}
      const double scale = (1 + d[0]*r2 + d[1]*r4 + d[4]*r6) / denominator;
      const double xd = x*scale + 2*d[2]*x*y + d[3]*(r2+2*x*x) + d[8]*r2+d[9]*r4;
      const double yd = y*scale + d[2]*(r2+2*y*y) + 2*d[3]*x*y + d[10]*r2+d[11]*r4;
      u = fx*xd + cx; v = fy*yd + cy;
      return std::isfinite(u) && std::isfinite(v);
    };
  auto error = [&](const double pixels[4][2], double * sse_out) {
      double sse = 0;
      for (unsigned i = 0; i < 4; ++i) {
        const double ex = pixels[i][0]-measured[i].x, ey = pixels[i][1]-measured[i].y;
        sse += ex*ex + ey*ey;
      }
      if (sse_out) {*sse_out = sse;}
      const double lc = (pixels[1][0]-pixels[0][0])*left.y -
        (pixels[1][1]-pixels[0][1])*left.x;
      const double rc = (pixels[2][0]-pixels[3][0])*right.y -
        (pixels[2][1]-pixels[3][1])*right.x;
      return sse + 0.5*(lc*lc/left_norm2 + rc*rc/right_norm2);
    };
  auto cost = [&](double yaw, double * sse) {
      const double c = std::cos(yaw), s = std::sin(yaw);
      double pixels[4][2];
      for (unsigned i = 0; i < 4; ++i) {
        const auto & q = terms[i];
        if (!project(q.xc*c+q.xs*s+q.xt, q.yc*c+q.ys*s+q.yt,
            q.zc*c+q.zs*s+q.zt, pixels[i][0], pixels[i][1])) {return infinity;}
      }
      return error(pixels, sse);
    };
  const double step = 150.0*rad/24.0, low = los-75.0*rad;
  double best_yaw = low, best_cost = infinity;
  unsigned best_index = 0;
  for (unsigned i = 0; i < 25; ++i) {
    const double yaw = low+i*step, value = cost(yaw, nullptr);
    if (value < best_cost) {best_cost = value; best_yaw = yaw; best_index = i;}
  }
  double a = low+(best_index == 0 ? 0 : best_index-1)*step;
  double b = low+std::min(24U, best_index+1)*step;
  constexpr double golden = 0.6180339887498948482;
  double x1 = b-golden*(b-a), x2 = a+golden*(b-a);
  double f1 = cost(x1, nullptr), f2 = cost(x2, nullptr);
  for (unsigned i = 0; i < 12; ++i) {
    if (f1 < f2) {
      b=x2; x2=x1; f2=f1; x1=b-golden*(b-a); f1=cost(x1,nullptr);
    } else {
      a=x1; x1=x2; f1=f2; x2=a+golden*(b-a); f2=cost(x2,nullptr);
    }
  }
  if (f1 < best_cost) {best_yaw=x1; best_cost=f1;}
  if (f2 < best_cost) {best_yaw=x2; best_cost=f2;}
  double sse = infinity;
  cost(best_yaw, &sse);
  if (!std::isfinite(best_cost) || std::sqrt(sse/4) > 3.0) {return false;}
  cv::Matx33d raw;
  for (int row=0; row<3; ++row) for (int col=0; col<3; ++col) {
    raw(row,col)=raw_rotation.at<double>(row,col);
  }
  double raw_pixels[4][2], raw_sse = infinity, raw_cost = infinity;
  bool raw_valid = true;
  for (unsigned i=0; i<4; ++i) {
    const cv::Vec3d point = raw*cv::Vec3d(model[i].x,model[i].y,model[i].z)+t;
    raw_valid = project(point[0],point[1],point[2],raw_pixels[i][0],raw_pixels[i][1]) && raw_valid;
  }
  if (raw_valid) {raw_cost=error(raw_pixels,&raw_sse);}
  const cv::Matx33d raw_odom = odom_to_camera.t()*raw;
  const double raw_pitch = std::atan2(-raw_odom(2,0),std::hypot(raw_odom(0,0),raw_odom(1,0)));
  const double raw_roll = std::atan2(raw_odom(2,1),raw_odom(2,2));
  const bool obvious_valid = std::abs(raw_pitch-pitch)<5*rad && std::abs(raw_roll)<5*rad;
  // An already gravity-consistent low-error pose must not get worse. An IPPE
  // mirror branch may fit noise better; allow a bounded cost for the gravity prior.
  if ((obvious_valid && best_cost > raw_cost+1e-8) ||
    std::sqrt(sse/4) > std::sqrt(raw_sse/4)+1.0) {return false;}
  const double c = std::cos(best_yaw), s = std::sin(best_yaw);
  const cv::Matx33d orientation(c*cp,-s,c*sp, s*cp,c,s*sp, -sp,0,cp);
  cv::Mat optimized;
  cv::Rodrigues(cv::Mat(odom_to_camera*orientation), optimized);
  if (!cv::checkRange(optimized)) {return false;}
  rvec = optimized;
  return true;
}

float PnPSolver::calculateDistanceToCenter(const cv::Point2f & image_point)
{
  float cx = camera_matrix_.at<double>(0, 2);
  float cy = camera_matrix_.at<double>(1, 2);
  return cv::norm(image_point - cv::Point2f(cx, cy));
}

}  // namespace rm_auto_aim
