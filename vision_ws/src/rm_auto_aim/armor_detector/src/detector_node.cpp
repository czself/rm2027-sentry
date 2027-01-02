// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#include <cv_bridge/cv_bridge.h>
#include <rmw/qos_profiles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/convert.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/qos.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// STD
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "armor_detector/armor.hpp"
#include "armor_detector/detector_node.hpp"

namespace rm_auto_aim
{
ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions & options)
: Node("armor_detector", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting DetectorNode!");

  // Detector
  detector_ = initDetector();

  // Armors Publisher
  armors_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
    "/detector/armors", rclcpp::SensorDataQoS());

  // Visualization Marker Publisher
  // See http://wiki.ros.org/rviz/DisplayTypes/Marker
  armor_marker_.ns = "armors";
  armor_marker_.action = visualization_msgs::msg::Marker::ADD;
  armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  armor_marker_.scale.x = 0.05;
  armor_marker_.scale.z = 0.125;
  armor_marker_.color.a = 1.0;
  armor_marker_.color.g = 0.5;
  armor_marker_.color.b = 1.0;
  armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

  text_marker_.ns = "classification";
  text_marker_.action = visualization_msgs::msg::Marker::ADD;
  text_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text_marker_.scale.z = 0.1;
  text_marker_.color.a = 1.0;
  text_marker_.color.r = 1.0;
  text_marker_.color.g = 1.0;
  text_marker_.color.b = 1.0;
  text_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

  marker_pub_ =
    this->create_publisher<visualization_msgs::msg::MarkerArray>("/detector/marker", 10);

  // Debug Publishers
  debug_ = this->declare_parameter("debug", false);
  debug_image_decimation_ = std::max<int64_t>(
    1, this->declare_parameter<int64_t>("debug_image_decimation", 4));
  if (debug_) {
    createDebugPublishers();
  }

  // Debug param change moniter
  debug_param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
  debug_cb_handle_ =
    debug_param_sub_->add_parameter_callback("debug", [this](const rclcpp::Parameter & p) {
      debug_ = p.as_bool();
      debug_ ? createDebugPublishers() : destroyDebugPublishers();
    });

  use_ba_yaw_opt_ = this->declare_parameter("use_ba_yaw_opt", true);
  odom_frame_id_ = this->declare_parameter<std::string>("odom_frame_id", "gimbal_odom");
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);

  cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera_info", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info) {
      cam_center_ = cv::Point2f(camera_info->k[2], camera_info->k[5]);
      cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(*camera_info);
      pnp_solver_ = std::make_unique<PnPSolver>(camera_info->k, camera_info->d);
      cam_info_sub_.reset();
    });

  img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    "/image_raw", rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));
}

void ArmorDetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg)
{
  auto armors = detectArmors(img_msg);

  if (pnp_solver_ != nullptr) {
    armors_msg_.header = armor_marker_.header = text_marker_.header = img_msg->header;
    armors_msg_.armors.clear();
    marker_array_.markers.clear();
    armor_marker_.id = 0;
    text_marker_.id = 0;

    // One nonblocking capture-time TF lookup per image, shared by all armors.
    // TF maps odom vectors into the optical frame; stickers need this gravity
    // direction for both orientation and metric translation.
    cv::Matx33d odom_to_camera;
    bool have_gravity_tf = false;
    const bool have_stickers = std::any_of(
      armors.begin(), armors.end(), [](const Armor & armor) {return armor.sticker_pose;});
    if (!armors.empty() && (use_ba_yaw_opt_ || have_stickers)) {
      geometry_msgs::msg::TransformStamped transform;
      bool have_transform = false;
      try {
        transform = tf2_buffer_->lookupTransform(
          img_msg->header.frame_id, odom_frame_id_, rclcpp::Time(img_msg->header.stamp));
        have_transform = true;
      } catch (const tf2::ExtrapolationException &) {
        try {
          transform = tf2_buffer_->lookupTransform(
            img_msg->header.frame_id, odom_frame_id_, tf2::TimePointZero);
          const double ahead_s = (rclcpp::Time(img_msg->header.stamp) -
            rclcpp::Time(transform.header.stamp)).seconds();
          have_transform = ahead_s >= 0.0 && ahead_s <= 0.030;
        } catch (const tf2::TransformException &) {
        }
      } catch (const tf2::TransformException &) {
      }
      if (have_transform) {
        const auto & q = transform.transform.rotation;
        tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
        if (std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
          std::isfinite(q.w) && rotation.length2() > 1e-12)
        {
          const tf2::Matrix3x3 matrix(rotation.normalized());
          for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
              odom_to_camera(row, col) = matrix[row][col];
            }
          }
          have_gravity_tf = true;
        }
      }
    }

    auto_aim_interfaces::msg::Armor armor_msg;
    for (const auto & armor : armors) {
      // A missing gravity transform cannot be replaced by a level camera at
      // nonzero gimbal pitch/roll. Let the tracker handle the missing observation.
      if (armor.sticker_pose && !have_gravity_tf) continue;
      cv::Mat rvec, tvec;
      bool success = pnp_solver_->solvePnP(armor, rvec, tvec, have_gravity_tf ? &odom_to_camera : nullptr);
      if (success) {
        if (use_ba_yaw_opt_ && have_gravity_tf && !armor.sticker_pose) {
          pnp_solver_->optimizeYawInOdom(armor, odom_to_camera, rvec, tvec);
        }
        // Fill basic info
        armor_msg.type = ARMOR_TYPE_STR[static_cast<int>(armor.type)];
        armor_msg.number = armor.number;

        // Fill pose
        armor_msg.pose.position.x = tvec.at<double>(0);
        armor_msg.pose.position.y = tvec.at<double>(1);
        armor_msg.pose.position.z = tvec.at<double>(2);
        // rvec to 3x3 rotation matrix
        cv::Mat rotation_matrix;
        cv::Rodrigues(rvec, rotation_matrix);
        // rotation matrix to quaternion
        tf2::Matrix3x3 tf2_rotation_matrix(
          rotation_matrix.at<double>(0, 0), rotation_matrix.at<double>(0, 1),
          rotation_matrix.at<double>(0, 2), rotation_matrix.at<double>(1, 0),
          rotation_matrix.at<double>(1, 1), rotation_matrix.at<double>(1, 2),
          rotation_matrix.at<double>(2, 0), rotation_matrix.at<double>(2, 1),
          rotation_matrix.at<double>(2, 2));
        tf2::Quaternion tf2_q;
        tf2_rotation_matrix.getRotation(tf2_q);
        armor_msg.pose.orientation = tf2::toMsg(tf2_q);

        // Fill the distance to image center
        armor_msg.distance_to_image_center = pnp_solver_->calculateDistanceToCenter(armor.center);

        // Fill the markers
        armor_marker_.id++;
        armor_marker_.scale.y = armor.type == ArmorType::SMALL ? 0.135 : 0.23;
        armor_marker_.pose = armor_msg.pose;
        text_marker_.id++;
        text_marker_.pose.position = armor_msg.pose.position;
        text_marker_.pose.position.y -= 0.1;
        text_marker_.text = armor.classfication_result;
        armors_msg_.armors.emplace_back(armor_msg);
        marker_array_.markers.emplace_back(armor_marker_);
        marker_array_.markers.emplace_back(text_marker_);
      } else {
        RCLCPP_WARN(this->get_logger(), "PnP failed!");
      }
    }

    // Publishing detected armors
    if (!armors_msg_.armors.empty()) {
      const auto best = std::min_element(
        armors_msg_.armors.begin(), armors_msg_.armors.end(),
        [](const auto & a, const auto & b) {
          return a.distance_to_image_center < b.distance_to_image_center;
        });
      const float dist = static_cast<float>(std::hypot(
        best->pose.position.x, best->pose.position.y, best->pose.position.z));
      if (std::isfinite(dist) && dist >= 0.5f && dist <= 10.0f) {
        last_target_dist_m_ = dist;
      }
    }
    armors_pub_->publish(armors_msg_);

    // Publishing marker
    publishMarkers();
  }
}

std::unique_ptr<Detector> ArmorDetectorNode::initDetector()
{
  rcl_interfaces::msg::ParameterDescriptor param_desc;
  param_desc.integer_range.resize(1);
  param_desc.integer_range[0].step = 1;
  param_desc.integer_range[0].from_value = 0;
  param_desc.integer_range[0].to_value = 255;
  int binary_thres = declare_parameter("binary_thres", 160, param_desc);

  param_desc.description = "0-RED, 1-BLUE";
  param_desc.integer_range[0].from_value = 0;
  param_desc.integer_range[0].to_value = 1;
  auto detect_color = declare_parameter("detect_color", RED, param_desc);

  Detector::LightParams l_params = {
    .min_ratio = declare_parameter("light.min_ratio", 0.1),
    .max_ratio = declare_parameter("light.max_ratio", 0.4),
    .max_angle = declare_parameter("light.max_angle", 40.0)};

  Detector::ArmorParams a_params = {
    .min_light_ratio = declare_parameter("armor.min_light_ratio", 0.7),
    .min_small_center_distance = declare_parameter("armor.min_small_center_distance", 0.8),
    .max_small_center_distance = declare_parameter("armor.max_small_center_distance", 3.2),
    .min_large_center_distance = declare_parameter("armor.min_large_center_distance", 3.2),
    .max_large_center_distance = declare_parameter("armor.max_large_center_distance", 5.5),
    .max_angle = declare_parameter("armor.max_angle", 35.0)};

  auto detector = std::make_unique<Detector>(binary_thres, detect_color, l_params, a_params);

  detector->sticker_only_mode = declare_parameter("sticker_only_mode", false);
  detector->sticker_target_number = declare_parameter<std::string>("sticker_target_number", "4");
  detector->sticker_digit_height_m = declare_parameter("sticker_digit_height_m", 0.100);
  detector->sticker_classifier_threshold =
    declare_parameter("sticker_classifier_threshold", 0.70);

  // Init classifier
  auto pkg_path = ament_index_cpp::get_package_share_directory("armor_detector");
  auto model_path = pkg_path + "/model/mlp.onnx";
  auto label_path = pkg_path + "/model/label.txt";
  double threshold = this->declare_parameter("classifier_threshold", 0.7);
  std::vector<std::string> ignore_classes =
    this->declare_parameter("ignore_classes", std::vector<std::string>{"negative"});
  detector->classifier =
    std::make_unique<NumberClassifier>(model_path, label_path, threshold, ignore_classes);
  detector->classifier->allow_blank_armor = declare_parameter("allow_blank_armor", false);
  detector->classifier->blank_max_mean = declare_parameter("blank_max_mean", 55.0);
  detector->classifier->blank_max_std = declare_parameter("blank_max_std", 28.0);

  return detector;
}

std::vector<Armor> ArmorDetectorNode::detectArmors(
  const sensor_msgs::msg::Image::ConstSharedPtr & img_msg)
{
  // Convert ROS img to cv::Mat
  auto img = cv_bridge::toCvShare(img_msg, "rgb8")->image;

  // Update params
  detector_->binary_thres = get_parameter("binary_thres").as_int();
  detector_->detect_color = get_parameter("detect_color").as_int();
  detector_->classifier->threshold = get_parameter("classifier_threshold").as_double();
  detector_->classifier->allow_blank_armor = get_parameter("allow_blank_armor").as_bool();
  detector_->classifier->blank_max_mean = get_parameter("blank_max_mean").as_double();
  detector_->classifier->blank_max_std = get_parameter("blank_max_std").as_double();

  detector_->sticker_only_mode = get_parameter("sticker_only_mode").as_bool();
  detector_->sticker_target_number = get_parameter("sticker_target_number").as_string();
  detector_->sticker_digit_height_m = get_parameter("sticker_digit_height_m").as_double();
  detector_->sticker_classifier_threshold =
    get_parameter("sticker_classifier_threshold").as_double();

  auto armors = detector_->detect(img);

  auto final_time = this->now();
  auto latency = (final_time - img_msg->header.stamp).seconds() * 1000;
  RCLCPP_DEBUG_STREAM(this->get_logger(), "Latency: " << latency << "ms");

  // Publish debug info
  if (debug_) {
    // Sort lights and armors data by x coordinate
    std::sort(
      detector_->debug_lights.data.begin(), detector_->debug_lights.data.end(),
      [](const auto & l1, const auto & l2) { return l1.center_x < l2.center_x; });
    std::sort(
      detector_->debug_armors.data.begin(), detector_->debug_armors.data.end(),
      [](const auto & a1, const auto & a2) { return a1.center_x < a2.center_x; });

    lights_data_pub_->publish(detector_->debug_lights);
    armors_data_pub_->publish(detector_->debug_armors);

    // Keep numeric diagnostics at camera rate; only render/encode preview frames.
    debug_image_decimation_ = std::max<int64_t>(
      1, get_parameter("debug_image_decimation").as_int());
    if ((debug_frame_counter_++ % debug_image_decimation_) == 0) {
      binary_img_pub_.publish(
        cv_bridge::CvImage(img_msg->header, "mono8", detector_->binary_img).toImageMsg());

      if (!armors.empty()) {
        auto all_num_img = detector_->getAllNumbersImage();
        number_img_pub_.publish(
          *cv_bridge::CvImage(img_msg->header, "mono8", all_num_img).toImageMsg());
      }

      detector_->drawResults(img);
      // Draw camera center (red circle)
      cv::circle(img, cam_center_, 5, cv::Scalar(255, 0, 0), 2);
      // Draw gimbal_link +X aim crosshair (yellow +) at target distance
      if (!gimbal_to_cam_tf_ready_ && tf2_buffer_ != nullptr && !img_msg->header.frame_id.empty()) {
        try {
          gimbal_to_cam_tf_ = tf2_buffer_->lookupTransform(
            img_msg->header.frame_id, "gimbal_link", tf2::TimePointZero);
          gimbal_to_cam_tf_ready_ = true;
        } catch (const tf2::TransformException &) {
        }
      }
      if (gimbal_to_cam_tf_ready_ && cam_info_ != nullptr) {
        geometry_msgs::msg::PointStamped p_gimbal, p_cam;
        p_gimbal.point.x = static_cast<double>(last_target_dist_m_);
        p_gimbal.point.y = 0.0;
        p_gimbal.point.z = 0.0;
        tf2::doTransform(p_gimbal, p_cam, gimbal_to_cam_tf_);
        if (p_cam.point.z > 0.1) {
          std::vector<cv::Point3d> obj_pts = {
            cv::Point3d(p_cam.point.x, p_cam.point.y, p_cam.point.z)};
          cv::Mat rvec = cv::Mat::zeros(3, 1, CV_64F);
          cv::Mat tvec = cv::Mat::zeros(3, 1, CV_64F);
          cv::Mat K(3, 3, CV_64F, const_cast<double *>(cam_info_->k.data()));
          cv::Mat D(1, static_cast<int>(cam_info_->d.size()), CV_64F,
                    const_cast<double *>(cam_info_->d.data()));
          std::vector<cv::Point2d> img_pts;
          cv::projectPoints(obj_pts, rvec, tvec, K, D, img_pts);
          if (!img_pts.empty()) {
            const int u = static_cast<int>(std::lround(img_pts[0].x));
            const int v = static_cast<int>(std::lround(img_pts[0].y));
            if (u >= 0 && u < img.cols && v >= 0 && v < img.rows) {
              const cv::Scalar yellow(255, 255, 0);
              cv::line(img, cv::Point(u - 18, v), cv::Point(u - 5, v), yellow, 2);
              cv::line(img, cv::Point(u + 5, v), cv::Point(u + 18, v), yellow, 2);
              cv::line(img, cv::Point(u, v - 18), cv::Point(u, v - 5), yellow, 2);
              cv::line(img, cv::Point(u, v + 5), cv::Point(u, v + 18), yellow, 2);
            }
          }
        }
      }
      // Draw latency
      std::stringstream latency_ss;
      latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
      auto latency_s = latency_ss.str();
      cv::putText(
        img, latency_s, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
      result_img_pub_.publish(cv_bridge::CvImage(img_msg->header, "rgb8", img).toImageMsg());
    }
  }

  return armors;
}

void ArmorDetectorNode::createDebugPublishers()
{
  lights_data_pub_ =
    this->create_publisher<auto_aim_interfaces::msg::DebugLights>("/detector/debug_lights", 10);
  armors_data_pub_ =
    this->create_publisher<auto_aim_interfaces::msg::DebugArmors>("/detector/debug_armors", 10);

  binary_img_pub_ = image_transport::create_publisher(this, "/detector/binary_img");
  number_img_pub_ = image_transport::create_publisher(this, "/detector/number_img");
  result_img_pub_ = image_transport::create_publisher(this, "/detector/result_img");
}

void ArmorDetectorNode::destroyDebugPublishers()
{
  lights_data_pub_.reset();
  armors_data_pub_.reset();

  binary_img_pub_.shutdown();
  number_img_pub_.shutdown();
  result_img_pub_.shutdown();
}

void ArmorDetectorNode::publishMarkers()
{
  using Marker = visualization_msgs::msg::Marker;
  armor_marker_.action = armors_msg_.armors.empty() ? Marker::DELETE : Marker::ADD;
  marker_array_.markers.emplace_back(armor_marker_);
  marker_pub_->publish(marker_array_);
}

}  // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorDetectorNode)
