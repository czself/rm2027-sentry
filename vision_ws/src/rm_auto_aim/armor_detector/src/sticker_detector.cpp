// Copyright 2026 RM2027 Sentry contributors
// Licensed under the MIT License.
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

#include "armor_detector/detector.hpp"
#include "armor_detector/sticker_geometry.hpp"
namespace rm_auto_aim
{
namespace
{
cv::Rect padded(const cv::Rect & r, int n, const cv::Size & size)
{
  return cv::Rect(r.x - n, r.y - n, r.width + 2 * n, r.height + 2 * n) & cv::Rect({}, size);
}
double borderMean(const cv::Mat & blue, const cv::Rect & digit)
{
  auto outer = padded(digit, std::max(2, cvCeil(.15 * digit.height)), blue.size());
  int n = outer.area() - digit.area();
  return n > 0 ? (cv::sum(blue(outer))[0] - cv::sum(blue(digit))[0]) / n : 255.;
}
bool digitShape(const cv::Rect & r, int scale)
{
  double q = double(r.width) / r.height;
  return r.height * scale >= 12 && r.height * scale <= 320 && q >= .12 && q <= 1.25;
}
// The upper right stroke is vertical in the card plane. Rectifying its shear
// keeps a foreshortened #4 inside the original classifier's training domain.
cv::Mat rectifyDigit(const cv::Mat & binary, cv::Vec4f & stroke)
{
  std::vector<cv::Point2f> points;
  int h = binary.rows, w = binary.cols;
  for (int y = cvRound(.08 * h); y < cvRound(.5 * h); ++y) {
    const auto * row = binary.ptr<uchar>(y);
    for (int x = w - 1; x >= 0; --x)
      if (row[x]) {
        points.emplace_back(x, y);
        break;
      }
  }
  double shear = 0;
  if (points.size() >= 5) {
    cv::fitLine(points, stroke, cv::DIST_HUBER, 0, .01, .01);
    if (std::abs(stroke[1]) > .5) shear = -stroke[0] / stroke[1];
  }
  shear = std::max(-.6, std::min(.6, shear));
  int margin = cvCeil(.65 * h) + 4;
  cv::Mat warped;
  cv::warpAffine(
    binary, warped, cv::Mat(cv::Matx23d(1, shear, margin - shear * h * .5, 0, 1, 4)),
    cv::Size(w + 2 * margin, h + 8), cv::INTER_NEAREST);
  std::vector<cv::Point> nonzero;
  cv::findNonZero(warped, nonzero);
  if (nonzero.empty()) return {};
  auto r = cv::boundingRect(nonzero);
  int px = std::max(1, cvRound(.035 * r.width)), py = std::max(1, cvRound(.06 * r.height));
  r =
    cv::Rect(r.x - px, r.y - py, r.width + 2 * px, r.height + 2 * py) & cv::Rect({}, warped.size());
  cv::Mat number;
  cv::resize(warped(r), number, cv::Size(20, 28), 0, 0, cv::INTER_AREA);
  cv::threshold(number, number, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
  return number;
}
bool digitLandmarks(
  const cv::Mat & binary, const cv::Mat & gray, double threshold, const cv::Rect & rect,
  const cv::Vec4f & classifier_stroke, Armor & armor, double height_m)
{
  const int w = binary.cols, h = binary.rows;
  // The short upper edge alone can occupy a single integer column. Use both
  // exposed parts of the same physical stem, with subpixel threshold crossings.
  std::vector<cv::Point2f> stem;
  for (int y = cvRound(.08 * h); y < cvRound(.97 * h); ++y) {
    if (y >= cvRound(.50 * h) && y < cvRound(.87 * h)) continue;
    const auto * row = binary.ptr<uchar>(y);
    for (int x = w - 1; x >= 0; --x) {
      if (!row[x]) continue;
      double offset = .5;
      if (x + 1 < w) {
        const double inside = gray.at<uchar>(y, x), outside = gray.at<uchar>(y, x + 1);
        if (inside > outside) offset = (inside - threshold) / (inside - outside);
      }
      stem.emplace_back(x + std::max(0., std::min(1., offset)), y);
      break;
    }
  }
  if (stem.size() < 8) return false;
  cv::Vec4f stroke = classifier_stroke;
  cv::fitLine(stem, stroke, cv::DIST_L2, 0, .001, .001);
  if (std::abs(stroke[1]) < .5) return false;
  const double slope = stroke[0] / stroke[1];
  if (!std::isfinite(slope) || std::abs(slope) > .5) return false;
  std::vector<cv::Point2f> crossbar;
  // Only inspect the isolated white component, in the lower digit window.
  // Dark poles/card shadows outside rect are never edge-fit observations.
  for (int x = 1; x < cvRound(.48 * w); ++x) {
    for (int y = h - 1; y >= cvFloor(.35 * h); --y)
      if (binary.at<uchar>(y, x)) {
        crossbar.emplace_back(x, y);
        break;
      }
  }
  if (crossbar.size() < 5) return false;
  cv::Vec4f line;
  cv::fitLine(crossbar, line, cv::DIST_HUBER, 0, .01, .01);
  if (std::abs(line[0]) < .5) return false;
  double bar_slope = line[1] / line[0];
  if (!std::isfinite(bar_slope) || std::abs(bar_slope) > .4) return false;
  auto stroke_x = [&](double y) { return stroke[2] + slope * (y - stroke[3]); };
  // Intersect the measured outer stem, crossbar and extrema. These four
  // repeatable ink landmarks survive the card/chassis edge overlap.
  cv::Point2f top(stroke_x(0), 0), bottom(stroke_x(h - 1), h - 1);
  // Remove the vertical shear before finding the crossbar's physical extrema.
  std::vector<cv::Point> pixels;
  cv::findNonZero(binary, pixels);
  double lo = 1e9, hi = -1e9;
  for (const auto & p : pixels) {
    double u = p.x - slope * (p.y - .75 * h);
    lo = std::min(lo, u);
    hi = std::max(hi, u);
  }
  double intercept = line[3] - bar_slope * line[2];
  const double denominator = 1 - bar_slope * slope;
  if (!std::isfinite(denominator) || std::abs(denominator) < .8) return false;
  auto endpoint = [&](double u) {
    double y = (intercept + bar_slope * (u - .75 * h * slope)) / denominator;
    return cv::Point2f(u + slope * (y - .75 * h), y);
  };
  auto l = endpoint(lo + .5), r = endpoint(hi - .5);
  armor.sticker_points = {
    top + cv::Point2f(rect.tl()), bottom + cv::Point2f(rect.tl()), l + cv::Point2f(rect.tl()),
    r + cv::Point2f(rect.tl())};
  if (!stickerLandmarksAreSane(armor)) return false;
  armor.sticker_digit_height_m = height_m;
  armor.sticker_pose = true;
  // Display corners come from the ink homography and the real
  // 135 x 125 mm card. They are never used as four independent pose measurements.
  std::vector<cv::Point2f> model;
  for (const auto & point : stickerModelPoints(height_m)) {
    model.emplace_back(-point[1], -point[2]);
  }
  std::vector<cv::Point2f> image(armor.sticker_points.begin(), armor.sticker_points.end());
  const auto homography = cv::getPerspectiveTransform(model, image);
  std::vector<cv::Point2f> corners = {
    {-.0675f, .0625f}, {-.0675f, -.0625f}, {.0675f, -.0625f}, {.0675f, .0625f}};
  if (!cv::checkRange(homography)) return true;  // Keep the bounded initial quad.
  for (const auto & p : corners) {
    const double denominator = homography.at<double>(2, 0) * p.x +
      homography.at<double>(2, 1) * p.y + homography.at<double>(2, 2);
    const double ratio = denominator / homography.at<double>(2, 2);
    // Do not extrapolate near/across the projective horizon. One corner can
    // otherwise diverge while all four measured ink landmarks remain normal.
    if (!std::isfinite(ratio) || ratio < .2) return true;
  }
  cv::perspectiveTransform(corners, corners, homography);
  armor.left_light.bottom = corners[0];
  armor.left_light.top = corners[1];
  armor.right_light.top = corners[2];
  armor.right_light.bottom = corners[3];
  armor.left_light.center = (corners[0] + corners[1]) * .5f;
  armor.right_light.center = (corners[2] + corners[3]) * .5f;
  armor.left_light.length = cv::norm(corners[0] - corners[1]);
  armor.right_light.length = cv::norm(corners[2] - corners[3]);
  // Keep the detection center on measured ink. Near edge-on, an unconstrained
  // homography can extrapolate its card center far outside the observed digit.
  return true;
}
}  // namespace
std::vector<Armor> Detector::detectSticker(const cv::Mat & rgb_img)
{
  lights_.clear();
  armors_.clear();
  debug_lights.data.clear();
  debug_armors.data.clear();
  if (binary_img.size() != rgb_img.size()) {
    sticker_search_roi_ = {};
    sticker_roi_frames_ = 0;
  }
  binary_img.create(rgb_img.size(), CV_8UC1);
  binary_img.setTo(0);
  if (
    rgb_img.empty() || rgb_img.type() != CV_8UC3 || !classifier ||
    !std::isfinite(sticker_digit_height_m) || sticker_digit_height_m <= 0 ||
    !std::isfinite(sticker_classifier_threshold))
  {
    sticker_search_roi_ = {};
    return armors_;
  }
  cv::Rect digits;
  int max_digit_height = 0;
  auto search = [&](const cv::Rect & region) {
    // Search the whole rotor, including incoming plates, rather than following
    // one outgoing digit. Even origins preserve the full-frame sampling grid.
    auto & blue = sticker_blue_;
    auto & small = sticker_small_;
    auto & mask = sticker_mask_;
    cv::extractChannel(rgb_img(region), blue, 2);
    cv::resize(
      blue, small, cv::Size((blue.cols + 1) / 2, (blue.rows + 1) / 2), 0, 0, cv::INTER_NEAREST);
    cv::threshold(small, mask, 38, 255, cv::THRESH_BINARY);
    auto & labels = sticker_labels_;
    auto & stats = sticker_stats_;
    auto & centroids = sticker_centroids_;
    int n = cv::connectedComponentsWithStats(
      mask, labels, stats, centroids, 8, CV_32S, cv::CCL_GRANA);
    std::vector<cv::Rect> inspected;
    for (int i = 1; i < n; ++i) {
      const int * s = stats.ptr<int>(i);
      cv::Rect coarse(s[0], s[1], s[2], s[3]);
      if (!digitShape(coarse, 2) || s[4] < .12 * coarse.area() || borderMean(small, coarse) >= 85)
        continue;
      auto roi = padded(
        cv::Rect(coarse.x * 2, coarse.y * 2, coarse.width * 2, coarse.height * 2),
        std::max(4, cvCeil(.15 * coarse.height * 2)), blue.size());
      cv::Mat binary;
      const double ink_threshold =
        cv::threshold(blue(roi), binary, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
      cv::Mat dl, ds, dc;
      int count = cv::connectedComponentsWithStats(binary, dl, ds, dc, 8, CV_32S);
      for (int j = 1; j < count; ++j) {
        const int * v = ds.ptr<int>(j);
        cv::Rect local(v[0], v[1], v[2], v[3]);
        if (!digitShape(local, 1)) continue;
        cv::Rect r(local.tl() + roi.tl(), local.size());
        bool duplicate = false;
        for (const auto & prev : inspected) {
          int inter = (r & prev).area();
          if (inter > .7 * (r.area() + prev.area() - inter)) {
            duplicate = true;
            break;
          }
        }
        if (duplicate) continue;
        inspected.push_back(r);
        const cv::Rect global_rect(r.tl() + region.tl(), r.size());
        double background = borderMean(blue, r);
        cv::Mat component = dl(local) == j;
        auto fg = cv::mean(rgb_img(global_rect), component);
        double minc = std::min({fg[0], fg[1], fg[2]}), maxc = std::max({fg[0], fg[1], fg[2]});
        if (background >= 85 || fg[2] - background < 16 || minc < .55 * maxc) continue;
        cv::Vec4f stroke(0, 1, 0, 0);
        cv::Mat number_img = rectifyDigit(component, stroke);
        if (number_img.empty()) continue;
        std::string number;
        float confidence;
        classifier->classifySingle(number_img, number, confidence);
        if (number != sticker_target_number || confidence < sticker_classifier_threshold) continue;
        // An upright #4 has a long upper right stroke and a lower crossbar. The
        // inverted floor image fails this geometry even if the network is uncertain.
        int upper = cv::countNonZero(component.rowRange(0, std::max(1, cvRound(.30 * r.height))));
        int lower =
          cv::countNonZero(component.rowRange(cvRound(.50 * r.height), cvRound(.80 * r.height)));
        if (lower < .9 * upper) continue;
        cv::Point2f center(
          global_rect.x + (r.width - 1) * .5f, global_rect.y + (r.height - 1) * .5f);
        // A symmetric physical-card fallback is installed before any fit.
        const float h = r.height;
        const float width = std::max(.25f * h, std::min(1.8f * h, float(.135 / .076 * r.width)));
        const float height = h * std::max(.80, std::min(1.80, .125 / sticker_digit_height_m));
        Light l(cv::RotatedRect(center - cv::Point2f(width / 2, 0), cv::Size2f(1, height), 0)),
          rr(cv::RotatedRect(center + cv::Point2f(width / 2, 0), cv::Size2f(1, height), 0));
        l.color = rr.color = detect_color;
        Armor a(l, rr);
        a.type = ArmorType::SMALL;
        a.number = number;
        a.confidence = confidence;
        a.number_img = number_img;
        a.classfication_result = number + ": " + std::to_string(confidence);
        a.sticker_digit_height_m = sticker_digit_height_m;
        a.sticker_digit_rect = global_rect;
        digitLandmarks(
          component, blue(r), ink_threshold, global_rect, stroke, a, sticker_digit_height_m);
        if (!stickerQuadIsSane(a)) {
          a.left_light = l;
          a.right_light = rr;
        }
        // Every emission, including failed ink fits and the fallback, passes
        // the identical envelope/ordering/length/angle/convexity check as PnP.
        if (!stickerQuadIsSane(a)) continue;
        component.copyTo(binary_img(global_rect));
        digits = digits.empty() ? global_rect : digits | global_rect;
        max_digit_height = std::max(max_digit_height, r.height);
        armors_.push_back(std::move(a));
      }
    }
  };
  const cv::Rect full({}, rgb_img.size());
  constexpr unsigned full_scan_period = 32;
  const bool reacquire =
    sticker_search_roi_.empty() || sticker_roi_frames_ >= full_scan_period;
  search(reacquire ? full : sticker_search_roi_);
  if (reacquire) sticker_roi_frames_ = 0;
  if (!reacquire && armors_.empty()) {
    search(full);  // Reacquire a displaced/lost target in this very frame.
    sticker_roi_frames_ = 0;
  }
  if (digits.empty()) {
    sticker_search_roi_ = {};
  } else {
    // 4 digit heights on each side cover a 0.26 m rotor plus its incoming
    // plate; vertical margin includes alternating plate heights and motion.
    const int px = 4 * max_digit_height;
    const int py = cvCeil(.75 * max_digit_height);
    cv::Rect next(digits.x - px, digits.y - py, digits.width + 2 * px, digits.height + 2 * py);
    next &= full;
    const int x = next.x & ~1, y = next.y & ~1;
    const int right = std::min(rgb_img.cols, (next.br().x + 1) & ~1);
    const int bottom = std::min(rgb_img.rows, (next.br().y + 1) & ~1);
    sticker_search_roi_ = cv::Rect(x, y, right - x, bottom - y);
  }
  ++sticker_roi_frames_;
  for (const auto & a : armors_) {
    auto_aim_interfaces::msg::DebugArmor d;
    d.type = "small";
    d.center_x = a.center.x;
    d.light_ratio = 1.;
    d.center_distance = .135 / (a.sticker_pose ? .125 : .055);
    d.angle = 0.;
    debug_armors.data.push_back(d);
  }
  return armors_;
}
}  // namespace rm_auto_aim
