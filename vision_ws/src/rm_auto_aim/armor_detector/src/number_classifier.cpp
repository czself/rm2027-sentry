// Copyright 2022 Chen Jun
// Licensed under the MIT License.

// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/opencv.hpp>

// STL
#include <algorithm>
#include <cstddef>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "armor_detector/armor.hpp"
#include "armor_detector/number_classifier.hpp"

namespace rm_auto_aim
{
NumberClassifier::NumberClassifier(
  const std::string & model_path, const std::string & label_path, const double thre,
  const std::vector<std::string> & ignore_classes)
: threshold(thre), ignore_classes_(ignore_classes)
{
  net_ = cv::dnn::readNetFromONNX(model_path);

  std::ifstream label_file(label_path);
  std::string line;
  while (std::getline(label_file, line)) {
    class_names_.push_back(line);
  }
}

void NumberClassifier::extractNumbers(const cv::Mat & src, std::vector<Armor> & armors)
{
  // Light length in image
  const int light_length = 12;
  // Image size after warp
  const int warp_height = 28;
  const int small_armor_width = 32;
  const int large_armor_width = 54;
  // Number ROI size
  const cv::Size roi_size(20, 28);

  for (auto & armor : armors) {
    // Warp perspective transform
    cv::Point2f lights_vertices[4] = {
      armor.left_light.bottom, armor.left_light.top, armor.right_light.top,
      armor.right_light.bottom};

    const int top_light_y = (warp_height - light_length) / 2 - 1;
    const int bottom_light_y = top_light_y + light_length;
    const int warp_width = armor.type == ArmorType::SMALL ? small_armor_width : large_armor_width;
    cv::Point2f target_vertices[4] = {
      cv::Point(0, bottom_light_y),
      cv::Point(0, top_light_y),
      cv::Point(warp_width - 1, top_light_y),
      cv::Point(warp_width - 1, bottom_light_y),
    };
    cv::Mat number_image;
    auto rotation_matrix = cv::getPerspectiveTransform(lights_vertices, target_vertices);
    cv::warpPerspective(src, number_image, rotation_matrix, cv::Size(warp_width, warp_height));

    // Get ROI
    number_image =
      number_image(cv::Rect(cv::Point((warp_width - roi_size.width) / 2, 0), roi_size));

    // Binarize (first measure dark-panel feature before Otsu stretches noise)
    cv::cvtColor(number_image, number_image, cv::COLOR_RGB2GRAY);
    cv::Scalar mean_val, std_val;
    cv::meanStdDev(number_image, mean_val, std_val);
    armor.roi_gray_mean = mean_val[0];
    armor.roi_gray_std = std_val[0];
    cv::threshold(number_image, number_image, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);

    armor.number_img = number_image;
  }
}

void NumberClassifier::classifySingle(
  const cv::Mat & bin_20x28, std::string & number, float & confidence)
{
  // Keep the same normalization and softmax as the LED classifier.
  cv::Mat image = bin_20x28.clone();
  image = image / 255.0;
  cv::Mat blob;
  cv::dnn::blobFromImage(image, blob);
  net_.setInput(blob);
  const cv::Mat outputs = net_.forward();
  const float max_prob = *std::max_element(outputs.begin<float>(), outputs.end<float>());
  cv::Mat softmax_prob;
  cv::exp(outputs - max_prob, softmax_prob);
  softmax_prob /= static_cast<float>(cv::sum(softmax_prob)[0]);
  double probability;
  cv::Point class_id;
  cv::minMaxLoc(softmax_prob.reshape(1, 1), nullptr, &probability, nullptr, &class_id);
  confidence = static_cast<float>(probability);
  number = class_names_.at(class_id.x);
}

void NumberClassifier::classify(std::vector<Armor> & armors)
{
  for (auto & armor : armors) {
    classifySingle(armor.number_img, armor.number, armor.confidence);

    bool rejected_by_cls = (armor.confidence < threshold);
    if (!rejected_by_cls) {
      for (const auto & ignore_class : ignore_classes_) {
        if (armor.number == ignore_class) {
          rejected_by_cls = true;
          break;
        }
      }
    }
    if (rejected_by_cls && allow_blank_armor) {
      const float tilt_diff =
        std::fabs(armor.left_light.tilt_angle - armor.right_light.tilt_angle);
      const bool angled_numbered_ok =
        (armor.roi_gray_mean <= blank_max_mean) &&
        (armor.roi_gray_std >= 18.0) &&
        (armor.roi_gray_std <= blank_max_std);
      const double avg_len = 0.5 * (armor.left_light.length + armor.right_light.length);
      const double cd = avg_len > 1e-3
        ? cv::norm(armor.left_light.center - armor.right_light.center) / avg_len : 99.0;
      const bool blank_black_panel_ok =
        (armor.type == ArmorType::SMALL) &&
        (armor.left_light.length >= 16.0) &&
        (armor.right_light.length >= 16.0) &&
        (cd >= 0.9 && cd <= 3.1) &&
        (armor.roi_gray_mean <= 26.0) &&
        (armor.roi_gray_std <= 18.0);
      const bool dark_panel_ok =
        (angled_numbered_ok || blank_black_panel_ok) &&
        (tilt_diff <= 25.0f) &&
        (armor.left_light.length >= 12.0) &&
        (armor.right_light.length >= 12.0) &&
        (armor.left_light.length <= 320.0) &&
        (armor.right_light.length <= 320.0);
      if (dark_panel_ok) {
        armor.number = blank_fallback_id;
        armor.confidence = 1.0f;
        std::stringstream blank_ss;
        blank_ss << "B" << armor.number << " m=" << static_cast<int>(armor.roi_gray_mean)
                 << " s=" << static_cast<int>(armor.roi_gray_std);
        armor.classfication_result = blank_ss.str();
        continue;
      }
    }

    std::stringstream result_ss;
    result_ss << armor.number << ": " << std::fixed << std::setprecision(1)
              << armor.confidence * 100.0 << "%";
    armor.classfication_result = result_ss.str();
  }

  armors.erase(
    std::remove_if(
      armors.begin(), armors.end(),
      [this](const Armor & armor) {
        if (armor.confidence < threshold) {
          return true;
        }

        for (const auto & ignore_class : ignore_classes_) {
          if (armor.number == ignore_class) {
            return true;
          }
        }

        bool mismatch_armor_type = false;
        if (armor.type == ArmorType::LARGE) {
          mismatch_armor_type =
            armor.number == "outpost" || armor.number == "2" || armor.number == "guard";
        } else if (armor.type == ArmorType::SMALL) {
          mismatch_armor_type = armor.number == "1" || armor.number == "base";
        }
        return mismatch_armor_type;
      }),
    armors.end());
}

}  // namespace rm_auto_aim
