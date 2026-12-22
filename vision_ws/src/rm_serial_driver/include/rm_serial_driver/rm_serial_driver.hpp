// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#ifndef RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
#define RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_

#include <tf2_ros/transform_broadcaster.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <serial_driver/serial_driver.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>

// C++ system
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "auto_aim_interfaces/msg/target.hpp"
#include "rm_serial_driver/target_transform.hpp"

namespace rm_serial_driver
{
class RMSerialDriver : public rclcpp::Node
{
public:
  explicit RMSerialDriver(const rclcpp::NodeOptions & options);

  ~RMSerialDriver() override;

private:
  void getParams();

  void receiveData();

  void sendData(auto_aim_interfaces::msg::Target::SharedPtr msg);

  // 0xA6 NAV 帧：/cmd_vel -> 下位机，固定频率发送。
  void navTimerCallback();

  void reopenPort();

  void setParam(const rclcpp::Parameter & param);

  void resetTracker();

  // Serial port
  std::unique_ptr<IoContext> owned_ctx_;
  std::string device_name_;
  std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;
  std::mutex reopen_mutex_;

  // Param client to set detect_colr
  using ResultFuturePtr = std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>>;
  bool initial_set_param_ = false;
  uint8_t previous_receive_color_ = 0;
  rclcpp::AsyncParametersClient::SharedPtr detector_param_client_;
  ResultFuturePtr set_param_future_;

  // 发送侧：目标帧序号，每帧 +1，回绕后从 0 继续
  uint16_t send_seq_ = 0;

  // 接收侧诊断：与下位机的 seq 对拍，统计丢帧与校验失败
  uint16_t last_receive_seq_ = 0;
  bool have_received_packet_ = false;
  uint64_t crc_errors_ = 0;
  uint64_t dropped_packets_ = 0;

  // 自瞄使能沿检测，仅用于日志
  bool auto_aim_was_enabled_ = false;

  // Service client to reset tracker
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_tracker_client_;

  // Aimimg point receiving from serial port for visualization
  visualization_msgs::msg::Marker aiming_point_;

  // The same CRC-valid attitude drives both TF and target conversion. A snapshot
  // is copied under the mutex; serial I/O and TF broadcasting never hold it.
  std::mutex imu_mutex_;
  tf2::Quaternion q_odom_to_gimbal_{0, 0, 0, 1};
  double latest_imu_yaw_rad_ = 0;
  bool have_imu_ = false;

  // Navigation owns map -> odom -> base_link; the inertial gimbal TF uses
  // its own parent and never publishes a transform into Nav2's odom frame.
  double timestamp_offset_ = 0;
  bool publish_odom_tf_ = false;
  std::string odom_frame_id_ = "gimbal_odom";
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr target_sub_;

  // NAV: /cmd_vel -> 0xA6，与目标帧共用同一串口。
  std::string nav_cmd_topic_;
  double nav_rate_hz_ = 50.0;
  double nav_cmd_timeout_s_ = 0.25;
  bool nav_enable_ = false;
  uint16_t nav_seq_ = 0;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_cmd_sub_;
  rclcpp::TimerBase::SharedPtr nav_timer_;
  std::mutex nav_mutex_;   // 保护最近一条 /cmd_vel
  std::mutex send_mutex_;  // 串行化 0xA5/0xA6 两种发送
  geometry_msgs::msg::Twist latest_nav_cmd_;
  rclcpp::Time latest_nav_cmd_stamp_;
  bool have_nav_cmd_ = false;

  // 0x5A flags bit5：C 板已接受 NAV 接管。
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr nav_active_pub_;
  bool nav_active_was_ = false;
  bool nav_active_initialized_ = false;

  // For debug usage
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr latency_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;

  std::thread receive_thread_;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__RM_SERIAL_DRIVER_HPP_
