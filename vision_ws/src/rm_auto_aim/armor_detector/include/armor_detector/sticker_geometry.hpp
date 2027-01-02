// Copyright 2026 RM2027 Sentry contributors
// Licensed under the MIT License.
#ifndef ARMOR_DETECTOR__STICKER_GEOMETRY_HPP_
#define ARMOR_DETECTOR__STICKER_GEOMETRY_HPP_

#include <array>
#include <cmath>

#include "armor_detector/armor.hpp"

namespace rm_auto_aim
{
// Shared by detection and PnP: never infer the scale from a potentially bad quad.
inline bool stickerQuadIsSane(const Armor & armor)
{
  const auto & r = armor.sticker_digit_rect;
  if (r.width <= 0 || r.height < 2) return false;
  const double h = r.height;
  const cv::Point2d center(r.x + (r.width - 1) * .5, r.y + (r.height - 1) * .5);
  const std::array<cv::Point2f, 4> pixels = {{armor.left_light.bottom,
    armor.left_light.top, armor.right_light.top, armor.right_light.bottom}};
  std::array<cv::Point2d, 4> q;
  for (size_t i = 0; i < q.size(); ++i) {
    q[i] = (cv::Point2d(pixels[i]) - center) * (1.0 / h);
    if (!std::isfinite(q[i].x) || !std::isfinite(q[i].y) ||
      std::abs(q[i].x) > 1.25 || std::abs(q[i].y) > 1.05) return false;
  }
  if (!(q[1].x < q[2].x && q[0].x < q[3].x &&
    q[1].y < q[0].y && q[2].y < q[3].y)) return false;
  constexpr double tan30 = .5773502691896258;
  for (size_t i = 0; i < q.size(); ++i) {
    const auto edge = q[(i + 1) % 4] - q[i];
    const double length = cv::norm(edge);
    if (i % 2 == 0) {
      if (length < .75 || length > 1.85 ||
        std::abs(edge.x) > tan30 * std::abs(edge.y)) return false;
    } else {
      if (length < .20 || length > 2.0 ||
        std::abs(edge.y) > tan30 * std::abs(edge.x)) return false;
    }
    // Same strictly positive turn at every vertex excludes concavity, bow ties,
    // duplicate vertices and collinear edges. The digit center stays inside.
    const auto next = q[(i + 2) % 4] - q[(i + 1) % 4];
    if (edge.cross(next) <= 1e-4 || edge.cross(-q[i]) <= 1e-4) return false;
  }
  return true;
}

inline bool stickerLandmarksAreSane(const Armor & armor)
{
  const auto & r = armor.sticker_digit_rect;
  if (r.width <= 0 || r.height < 2) return false;
  const double margin = .1 * r.height;
  for (const auto & p : armor.sticker_points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
      p.x < r.x - margin || p.x > r.x + r.width - 1 + margin ||
      p.y < r.y - margin || p.y > r.y + r.height - 1 + margin) return false;
  }
  const auto stem = armor.sticker_points[1] - armor.sticker_points[0];
  const auto bar = armor.sticker_points[3] - armor.sticker_points[2];
  return stem.y >= .75 * r.height && std::abs(stem.x) <= .5 * stem.y &&
    bar.x >= .05 * r.height && std::abs(bar.y) <= .4 * bar.x;
}
}  // namespace rm_auto_aim
#endif  // ARMOR_DETECTOR__STICKER_GEOMETRY_HPP_
