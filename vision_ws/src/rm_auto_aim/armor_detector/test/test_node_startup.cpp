// Copyright 2022 Chen Jun

#include <gtest/gtest.h>

#include <rclcpp/executors.hpp>
#include <rclcpp/node_options.hpp>
#include <rclcpp/utilities.hpp>

// STD
#include <memory>

#include "armor_detector/detector_node.hpp"

TEST(ArmorDetectorNodeTest, NodeStartupTest)
{
  rclcpp::NodeOptions options;
  auto node = std::make_shared<rm_auto_aim::ArmorDetectorNode>(options);
  EXPECT_FALSE(node->get_parameter("sticker_only_mode").as_bool());
  EXPECT_EQ(node->get_parameter("sticker_target_number").as_string(), "4");
  EXPECT_DOUBLE_EQ(node->get_parameter("sticker_digit_height_m").as_double(), 0.100);
  EXPECT_DOUBLE_EQ(node->get_parameter("sticker_classifier_threshold").as_double(), 0.70);
  node.reset();
}

TEST(ArmorDetectorNodeTest, StickerParametersCanBeOverriddenAndUpdated)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter("sticker_only_mode", true),
    rclcpp::Parameter("sticker_target_number", "4"),
    rclcpp::Parameter("sticker_digit_height_m", 0.100),
    rclcpp::Parameter("sticker_classifier_threshold", 0.80)});
  auto node = std::make_shared<rm_auto_aim::ArmorDetectorNode>(options);
  EXPECT_TRUE(node->get_parameter("sticker_only_mode").as_bool());
  EXPECT_DOUBLE_EQ(node->get_parameter("sticker_classifier_threshold").as_double(), 0.80);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("sticker_only_mode", false)).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("sticker_classifier_threshold", 0.70)).successful);
  EXPECT_FALSE(node->get_parameter("sticker_only_mode").as_bool());
  EXPECT_DOUBLE_EQ(node->get_parameter("sticker_classifier_threshold").as_double(), 0.70);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  auto result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
