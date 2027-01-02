// Copyright 2026 RM2027 Sentry contributors
// Licensed under the MIT License.

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <string>
#include <vector>

#include "armor_detector/detector.hpp"
#include "armor_detector/pnp_solver.hpp"
#include "armor_detector/sticker_geometry.hpp"

namespace
{
using rm_auto_aim::Armor;
using rm_auto_aim::Detector;
using Clock = std::chrono::steady_clock;

std::unique_ptr<Detector> makeDetector()
{
  auto detector = std::make_unique<Detector>(
    150, rm_auto_aim::BLUE, Detector::LightParams{0.06, 0.55, 55.0},
    Detector::ArmorParams{0.35, 0.8, 3.2, 3.5, 5.5, 45.0});
  const auto path = ament_index_cpp::get_package_share_directory("armor_detector");
  detector->classifier = std::make_unique<rm_auto_aim::NumberClassifier>(
    path + "/model/mlp.onnx", path + "/model/label.txt", 0.65,
    std::vector<std::string>{"negative"});
  // Deliberately enable the normal-mode fallback: sticker mode must bypass it.
  detector->classifier->allow_blank_armor = true;
  detector->sticker_only_mode = true;
  return detector;
}

const std::array<double, 9> camera = {
  {1774.223036, 0, 740.431218, 0, 1772.694834, 569.488977, 0, 0, 1}};
const std::vector<double> distortion = {-0.134265, 0.143253, 0.002130, -0.000347, 0};

void expectBoundedSticker(const Armor & armor)
{
  const auto & r = armor.sticker_digit_rect;
  ASSERT_GT(r.height, 0);
  const double h = r.height;
  const cv::Point2f center(r.x + (r.width - 1) * .5f, r.y + (r.height - 1) * .5f);
  const std::vector<cv::Point2f> q = {armor.left_light.bottom, armor.left_light.top,
    armor.right_light.top, armor.right_light.bottom};
  for (const auto & p : q) {
    ASSERT_TRUE(std::isfinite(p.x) && std::isfinite(p.y));
    EXPECT_LE(std::abs(p.x - center.x) / h, 1.25);
    EXPECT_LE(std::abs(p.y - center.y) / h, 1.05);
  }
  EXPECT_LT(q[1].x, q[2].x);
  EXPECT_LT(q[0].x, q[3].x);
  EXPECT_LT(q[1].y, q[0].y);
  EXPECT_LT(q[2].y, q[3].y);
  EXPECT_TRUE(cv::isContourConvex(q));
  for (size_t i = 0; i < q.size(); ++i) {
    const auto edge = q[(i + 1) % 4] - q[i];
    const auto next = q[(i + 2) % 4] - q[(i + 1) % 4];
    EXPECT_GT(edge.cross(next), 0);
    const double length = cv::norm(edge) / h;
    EXPECT_GE(length, i % 2 == 0 ? .75 : .20);
    EXPECT_LE(length, i % 2 == 0 ? 1.85 : 2.0);
    if (i % 2 == 0)
      EXPECT_LE(std::abs(edge.x), .577351 * std::abs(edge.y));
    else
      EXPECT_LE(std::abs(edge.y), .577351 * std::abs(edge.x));
  }
}

Armor projectedSticker()
{
  Armor armor{};
  armor.sticker_pose = true;
  armor.sticker_digit_height_m = .097;
  const auto model = rm_auto_aim::stickerModelPoints(.097);
  std::vector<cv::Point3d> object;
  for (const auto & p : model) object.emplace_back(p[0], p[1], p[2]);
  const double pitch = 15 * CV_PI / 180;
  const cv::Matx33d optical(0, -1, 0, 0, 0, -1, 1, 0, 0);
  const cv::Matx33d orientation(std::cos(pitch), 0, std::sin(pitch),
    0, 1, 0, -std::sin(pitch), 0, std::cos(pitch));
  cv::Mat rvec;
  cv::Rodrigues(cv::Mat(optical * orientation), rvec);
  const cv::Vec3d tvec(0, 0, 3);
  const cv::Mat k = cv::Mat(camera).reshape(1, 3);
  std::vector<cv::Point2d> image;
  cv::projectPoints(object, rvec, tvec, k, distortion, image);
  std::copy(image.begin(), image.end(), armor.sticker_points.begin());
  armor.sticker_digit_rect = cv::boundingRect(std::vector<cv::Point2f>(image.begin(), image.end()));
  const auto & rect = armor.sticker_digit_rect;
  armor.center = cv::Point2f(rect.x + (rect.width - 1) * .5f, rect.y + (rect.height - 1) * .5f);
  object = {{0, .0675, -.0625}, {0, .0675, .0625},
    {0, -.0675, .0625}, {0, -.0675, -.0625}};
  cv::projectPoints(object, rvec, tvec, k, distortion, image);
  armor.left_light.bottom = image[0];
  armor.left_light.top = image[1];
  armor.right_light.top = image[2];
  armor.right_light.bottom = image[3];
  return armor;
}

TEST(StickerDetector, PnpRejectsEveryBadVertexAndInkLandmark)
{
  const auto valid = projectedSticker();
  expectBoundedSticker(valid);
  rm_auto_aim::PnPSolver solver(camera, distortion);
  cv::Mat rvec, tvec;
  ASSERT_TRUE(solver.solvePnP(valid, rvec, tvec));
  const auto saved_r = rvec.clone(), saved_t = tvec.clone();
  const auto reject = [&](const Armor & armor) {
    EXPECT_FALSE(solver.solvePnP(armor, rvec, tvec));
    const cv::Matx33d optical(0, -1, 0, 0, 0, -1, 1, 0, 0);
    EXPECT_FALSE(solver.optimizeYawInOdom(armor, optical, rvec, tvec));
    EXPECT_EQ(cv::norm(saved_r - rvec), 0);
    EXPECT_EQ(cv::norm(saved_t - tvec), 0);
  };
  for (int i = 0; i < 4; ++i) {
    for (const auto & delta : std::vector<cv::Point2f>{{0, -400}, {0, 400}, {-400, 0}, {400, 0}}) {
      auto bad = valid;
      std::array<cv::Point2f *, 4> corners = {{&bad.left_light.bottom, &bad.left_light.top,
        &bad.right_light.top, &bad.right_light.bottom}};
      *corners[i] += delta;
      reject(bad);
    }
    for (float invalid : {std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity()}) {
      auto bad = valid;
      std::array<cv::Point2f *, 4> corners = {{&bad.left_light.bottom, &bad.left_light.top,
        &bad.right_light.top, &bad.right_light.bottom}};
      corners[i]->x = invalid;
      reject(bad);
    }
    auto bad = valid;
    bad.sticker_points[i].y -= 400;
    reject(bad);
    bad = valid;
    bad.sticker_points[i].x = std::numeric_limits<float>::quiet_NaN();
    reject(bad);
  }
  auto bad = valid;
  std::swap(bad.left_light.top, bad.right_light.top);  // Self-intersection.
  reject(bad);
  bad = valid;
  bad.left_light.top = bad.left_light.bottom;  // Collapsed side.
  reject(bad);
  bad = valid;
  bad.left_light.top = bad.center;  // Concave, while still inside the envelope.
  reject(bad);
  bad = valid;
  bad.right_light.top = bad.left_light.top + cv::Point2f(1, 0);
  reject(bad);  // Top edge too short.
  bad = valid;
  bad.right_light.top = bad.center + cv::Point2f(.1f, -.1f) * bad.sticker_digit_rect.height;
  reject(bad);  // Excessive top edge slope, still inside the envelope.
  bad = valid;
  bad.sticker_digit_rect = {};
  reject(bad);
}

TEST(StickerDetector, DarkPolesAndDrawingsCannotSpikeCardCorners)
{
  const char * path = std::getenv("ARMOR_STICKER_REPLAY");
  cv::VideoCapture video(path ? path : "/tmp/spin041_capture/spin041_raw.avi");
  if (!video.isOpened()) GTEST_SKIP() << "Set ARMOR_STICKER_REPLAY to the real spin041 replay";
  // Frame 201 previously sent left_light.top 10.27h sideways and 12.39h down;
  // other frames exercise upward spikes and normal near/frontal views.
  for (int frame : {0, 46, 94, 200, 304}) {
    SCOPED_TRACE(frame + 1);
    video.set(cv::CAP_PROP_POS_FRAMES, frame);
    cv::Mat bgr, rgb;
    ASSERT_TRUE(video.read(bgr));
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    const auto reference = makeDetector()->detect(rgb);
    ASSERT_FALSE(reference.empty());
    for (int pattern = 0; pattern < 3; ++pattern) {
      SCOPED_TRACE(pattern);
      auto noisy = rgb.clone();
      for (const auto & armor : reference) {
        const auto & r = armor.sticker_digit_rect;
        const int h = r.height, cx = cvRound(armor.center.x), above = r.y - 2 * h;
        if (pattern == 1) {
          cv::line(noisy, {r.x - h / 2, r.y - 4 * h}, {r.x - h / 2, r.br().y + h},
            cv::Scalar(4, 4, 4), h / 6);
          cv::line(noisy, {r.br().x + h / 2, r.y - 4 * h}, {r.br().x + h / 2, r.br().y + h},
            cv::Scalar(9, 9, 9), h / 8);
          cv::ellipse(noisy, {cx, above}, {h, h / 2}, 35, 0, 360, cv::Scalar(5, 5, 5), 5);
        } else if (pattern == 2) {
          const cv::Rect region = cv::Rect(cx - 2 * h, r.y - 4 * h, 4 * h, 3 * h) &
            cv::Rect({}, noisy.size());
          cv::RNG rng(12345 + frame);
          rng.fill(noisy(region), cv::RNG::UNIFORM, 0, 38);
          cv::line(noisy, {cx - 2 * h, r.y - h}, {cx + h, r.y - 4 * h},
            cv::Scalar(0, 0, 0), 9);
        }
      }
      // A pole beside one plate can overlap a neighbouring plate. Preserve all
      // observed digits and their local contrast border: this tests background
      // clutter rather than erasing the actual measurement under test.
      for (const auto & armor : reference) {
        const auto & r = armor.sticker_digit_rect;
        const int margin = cvCeil(.2 * r.height);
        const cv::Rect keep = cv::Rect(r.x - margin, r.y - margin,
          r.width + 2 * margin, r.height + 2 * margin) & cv::Rect({}, rgb.size());
        rgb(keep).copyTo(noisy(keep));
      }
      auto detector = makeDetector();
      for (int pass = 0; pass < 2; ++pass) {  // Full-frame and tracked ROI paths.
        const auto armors = detector->detect(noisy);
        ASSERT_FALSE(armors.empty());
        for (const auto & armor : armors) {
          EXPECT_TRUE(std::any_of(reference.begin(), reference.end(), [&](const Armor & original) {
            return cv::norm(armor.center - original.center) < 3;
          }));
          expectBoundedSticker(armor);
        }
      }
    }
  }
}

class StickerSnapshot : public testing::Test
{
protected:
  void SetUp() override
  {
    const char * override_path = std::getenv("ARMOR_STICKER_TEST_IMAGE");
    const std::string path = override_path ? override_path : "/tmp/sticker4_snap2.jpg";
    const auto bgr = cv::imread(path);
    if (bgr.empty()) {
      GTEST_SKIP() << "Set ARMOR_STICKER_TEST_IMAGE to the 1440x1080 RGB-camera snapshot: " << path;
    }
    ASSERT_EQ(bgr.size(), cv::Size(1440, 1080));
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    detector = makeDetector();
  }

  cv::Mat rgb;
  std::unique_ptr<Detector> detector;
};

TEST_F(StickerSnapshot, DetectionPnpAndLatency)
{
  const auto armors = detector->detect(rgb);
  ASSERT_EQ(armors.size(), 1u);
  const auto & armor = armors.front();
  EXPECT_EQ(armor.number, "4");
  EXPECT_EQ(armor.type, rm_auto_aim::ArmorType::SMALL);
  EXPECT_GT(armor.confidence, 0.99f);
  EXPECT_NEAR(armor.center.x, 683.0, 2.0);
  EXPECT_NEAR(armor.center.y, 278.5, 2.0);
  EXPECT_EQ(armor.number_img.size(), cv::Size(20, 28));
  EXPECT_EQ(armor.number_img.type(), CV_8UC1);
  const double width = armor.right_light.center.x - armor.left_light.center.x;
  EXPECT_TRUE(armor.sticker_pose);
  EXPECT_GT(width / armor.left_light.length, 0.65);
  EXPECT_LT(width / armor.left_light.length, 1.5);

  rm_auto_aim::PnPSolver solver(camera, distortion);
  cv::Mat rvec, tvec;
  ASSERT_TRUE(solver.solvePnP(armor, rvec, tvec));
  EXPECT_NEAR(cv::norm(tvec), 5.03, 0.15);
  // The same gravity-constrained refinement used by the node must remain finite.
  const cv::Matx33d optical_from_gimbal(0, -1, 0, 0, 0, -1, 1, 0, 0);
  solver.optimizeYawInOdom(armor, optical_from_gimbal, rvec, tvec);
  EXPECT_TRUE(cv::checkRange(rvec));
  EXPECT_TRUE(cv::checkRange(tvec));
  EXPECT_EQ(detector->debug_armors.data.size(), 1u);
  EXPECT_TRUE(detector->debug_lights.data.empty());
  EXPECT_EQ(detector->binary_img.size(), rgb.size());
  EXPECT_EQ(detector->getAllNumbersImage().size(), cv::Size(20, 28));
  auto annotated = rgb.clone();
  EXPECT_NO_THROW(detector->drawResults(annotated));

  double cold_ms = 0.0, warm_ms = 0.0;
  // Small regression sample, with model loading excluded from frame processing time.
  for (int i = 0; i < 12; ++i) {
    auto cold = makeDetector();
    const auto start = Clock::now();
    const auto detected = cold->detect(rgb);
    cold_ms += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    ASSERT_EQ(detected.size(), 1u);
  }
  cold_ms /= 12;
  for (int i = 0; i < 32; ++i) {
    const auto start = Clock::now();
    const auto detected = detector->detect(rgb);
    warm_ms += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    ASSERT_EQ(detected.size(), 1u);
  }
  warm_ms /= 32;
  std::cout << std::fixed << std::setprecision(4) << "sticker count=" << armors.size()
            << " number=" << armor.number << " confidence=" << armor.confidence
            << " center=" << armor.center << " z_m=" << tvec.at<double>(2)
            << " distance_m=" << cv::norm(tvec) << " cold_ms=" << cold_ms << " warm_ms=" << warm_ms
            << " opencv_threads=" << cv::getNumThreads() << '\n';
  EXPECT_LT(cold_ms, 4.0);
  EXPECT_LT(warm_ms, 1.5);
}

TEST_F(StickerSnapshot, YellowBallsBesideAndOverlappingDigit)
{
  // 17 mm at 5.03 m is a 6 px diameter ball with this camera.
  const std::vector<cv::Point> centers = {{702, 280}, {699, 283}};
  for (const auto & center : centers) {
    auto image = rgb.clone();
    cv::circle(image, center, 3, cv::Scalar(255, 255, 0), cv::FILLED);
    // Both full-frame acquisition and tracked ROI must work for each occlusion.
    auto fresh = makeDetector();
    for (int i = 0; i < 2; ++i) {
      const auto armors = fresh->detect(image);
      ASSERT_EQ(armors.size(), 1u) << "ball at " << center << " frame=" << i;
      EXPECT_EQ(armors[0].number, "4");
      EXPECT_GT(armors[0].confidence, 0.95f);
      EXPECT_NEAR(armors[0].center.x, 683.0, 3.0);
      EXPECT_NEAR(armors[0].center.y, 278.5, 3.0);
      std::cout << "yellow ball=" << center << " confidence=" << armors[0].confidence << '\n';
    }
  }
}

TEST_F(StickerSnapshot, StrictTargetAndIndependentThreshold)
{
  detector->classifier->threshold = 1.1;  // LED threshold must have no effect.
  ASSERT_EQ(detector->detect(rgb).size(), 1u);
  detector->sticker_target_number = "5";
  EXPECT_TRUE(detector->detect(rgb).empty());
  detector->sticker_target_number = "4";
  detector->sticker_classifier_threshold = 1.1;
  EXPECT_TRUE(detector->detect(rgb).empty());
  detector->sticker_classifier_threshold = 0.70;
  EXPECT_EQ(detector->detect(rgb).size(), 1u);
}

TEST_F(StickerSnapshot, RoiFallbackLossAndModeSwitch)
{
  ASSERT_EQ(detector->detect(rgb).size(), 1u);
  cv::Mat shifted;
  cv::warpAffine(rgb, shifted, cv::Mat(cv::Matx23d(1, 0, 350, 0, 1, 220)), rgb.size());
  auto armors = detector->detect(shifted);
  ASSERT_EQ(armors.size(), 1u);
  EXPECT_NEAR(armors[0].center.x, 1033, 2);
  EXPECT_NEAR(armors[0].center.y, 498.5, 2);
  const cv::Mat blank = cv::Mat::zeros(rgb.size(), rgb.type());
  for (int i = 0; i < 16; ++i) {
    EXPECT_TRUE(detector->detect(blank).empty());
  }
  EXPECT_TRUE(detector->debug_armors.data.empty());
  EXPECT_EQ(cv::countNonZero(detector->binary_img), 0);
  ASSERT_EQ(detector->detect(rgb).size(), 1u);
  detector->sticker_only_mode = false;
  detector->classifier->allow_blank_armor = false;
  EXPECT_TRUE(detector->detect(rgb).empty());  // The unlit sticker is not an LED pair.
  detector->sticker_only_mode = true;
  EXPECT_EQ(detector->detect(rgb).size(), 1u);
}

TEST_F(StickerSnapshot, SingleClassifierPreservesNormalApi)
{
  const auto detected = detector->detect(rgb);
  ASSERT_EQ(detected.size(), 1u);
  std::string number;
  float confidence;
  detector->classifier->classifySingle(detected[0].number_img, number, confidence);
  EXPECT_EQ(number, "4");
  EXPECT_GT(confidence, 0.99f);
  auto normal = detected;
  detector->classifier->allow_blank_armor = false;
  detector->classifier->classify(normal);
  ASSERT_EQ(normal.size(), 1u);
  EXPECT_EQ(normal[0].number, number);
  EXPECT_FLOAT_EQ(normal[0].confidence, confidence);
}

TEST(StickerDetector, RejectsBlankAndColoredDigitsEvenWithBlankFallback)
{
  auto detector = makeDetector();
  EXPECT_TRUE(detector->detect(cv::Mat::zeros(240, 320, CV_8UC3)).empty());
  const std::vector<cv::Scalar> colors = {{255, 255, 0}, {0, 0, 255}, {255, 0, 0}};
  for (const auto & color : colors) {
    cv::Mat rgb = cv::Mat::zeros(240, 320, CV_8UC3);
    cv::putText(rgb, "4", {130, 140}, cv::FONT_HERSHEY_SIMPLEX, 1.5, color, 4);
    cv::circle(rgb, {190, 110}, 8, cv::Scalar(255, 255, 0), cv::FILLED);
    EXPECT_TRUE(detector->detect(rgb).empty());
  }
}

TEST(StickerDetector, MultiPlateRoiAndImmediateFullFrameFallback)
{
  const char * path = std::getenv("ARMOR_STICKER_REPLAY");
  cv::VideoCapture video(path ? path : "/tmp/spin041_capture/spin041_raw.avi");
  if (!video.isOpened()) GTEST_SKIP() << "Set ARMOR_STICKER_REPLAY to the real spin041 replay";
  cv::Mat bgr, multiple, single;
  ASSERT_TRUE(video.read(bgr));
  cv::cvtColor(bgr, multiple, cv::COLOR_BGR2RGB);
  video.set(cv::CAP_PROP_POS_FRAMES, 18);
  ASSERT_TRUE(video.read(bgr));
  cv::cvtColor(bgr, single, cv::COLOR_BGR2RGB);
  auto detector = makeDetector();
  EXPECT_EQ(cv::getNumThreads(), 1);
  ASSERT_EQ(detector->detect(single).size(), 1u);

  auto compare = [&](const cv::Mat & image, size_t count) {
    auto full = makeDetector()->detect(image);
    auto roi = detector->detect(image);
    ASSERT_EQ(full.size(), count);
    ASSERT_EQ(roi.size(), full.size());
    auto by_x = [](const Armor & a, const Armor & b) { return a.center.x < b.center.x; };
    std::sort(full.begin(), full.end(), by_x);
    std::sort(roi.begin(), roi.end(), by_x);
    for (size_t i = 0; i < full.size(); ++i) {
      EXPECT_EQ(roi[i].number, full[i].number);
      EXPECT_FLOAT_EQ(roi[i].confidence, full[i].confidence);
      EXPECT_EQ(roi[i].center, full[i].center);
      EXPECT_EQ(roi[i].sticker_pose, full[i].sticker_pose);
      for (size_t j = 0; j < 4; ++j) {
        EXPECT_EQ(roi[i].sticker_points[j], full[i].sticker_points[j]);
      }
    }
  };
  compare(multiple, 2);  // Incoming plate must survive a previous single-plate ROI.
  cv::Mat shifted;
  cv::warpAffine(multiple, shifted, cv::Mat(cv::Matx23d(1, 0, 450, 0, 1, -400)), multiple.size());
  compare(shifted, 2);  // Jump outside the band: recover in the same frame.
  EXPECT_TRUE(detector->detect(cv::Mat::zeros(multiple.size(), multiple.type())).empty());
  EXPECT_EQ(cv::countNonZero(detector->binary_img), 0);
  compare(multiple, 2);
  EXPECT_TRUE(detector->detect(cv::Mat::zeros(240, 320, CV_8UC3)).empty());
  compare(single, 1);  // Resolution changes invalidate the old ROI.
  detector->sticker_only_mode = false;
  detector->classifier->allow_blank_armor = false;
  EXPECT_TRUE(detector->detect(single).empty());
  detector->sticker_only_mode = true;
  compare(single, 1);

  auto armors = detector->detect(single);
  ASSERT_EQ(armors.size(), 1u);
  const auto expected = armors[0];
  detector->classifier->classify(armors);  // Normal LED classifier API is unchanged.
  ASSERT_EQ(armors.size(), 1u);
  EXPECT_EQ(armors[0].number, expected.number);
  EXPECT_FLOAT_EQ(armors[0].confidence, expected.confidence);
}
}  // namespace
