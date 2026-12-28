// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.

#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/utilities.hpp>
#include <serial_driver/serial_driver.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// C++ system
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rm_serial_driver/crc.hpp"
#include "rm_serial_driver/nav_packet.hpp"
#include "rm_serial_driver/packet.hpp"
#include "rm_serial_driver/rm_serial_driver.hpp"

namespace rm_serial_driver
{
RMSerialDriver::RMSerialDriver(const rclcpp::NodeOptions & options)
: Node("rm_serial_driver", options),
  owned_ctx_{new IoContext(2)},
  serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
{
  RCLCPP_INFO(get_logger(), "Start RMSerialDriver!");

  getParams();

  // TF broadcaster
  timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Create Publisher
  latency_pub_ = this->create_publisher<std_msgs::msg::Float64>("/latency", 10);
  marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/aiming_point", 10);
  nav_active_pub_ = this->create_publisher<std_msgs::msg::Bool>("/nav_active", 10);

  // Detect parameter client
  detector_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, "armor_detector");

  // Tracker reset service client
  reset_tracker_client_ = this->create_client<std_srvs::srv::Trigger>("/tracker/reset");

  try {
    serial_driver_->init_port(device_name_, *device_config_);
    if (!serial_driver_->port()->is_open()) {
      serial_driver_->port()->open();
      receive_thread_ = std::thread(&RMSerialDriver::receiveData, this);
      RCLCPP_INFO(get_logger(), "Serial port %s opened successfully!", device_name_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Serial port %s was already open!", device_name_.c_str());
    }
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(
      get_logger(), "Error creating serial port: %s - %s", device_name_.c_str(), ex.what());
    throw ex;
  }

  /*
   * 瞄准点可视化。_marker_pub_ 保留供后续下位机回传瞄准点时使用：
   * RM2026 协议的遥测帧不携带瞄准点（弹道解算在下位机内部完成），
   * 因此当前没有数据源，但可视化链路预留不动。
   */
  aiming_point_.header.frame_id = "odom";
  aiming_point_.ns = "aiming_point";
  aiming_point_.type = visualization_msgs::msg::Marker::SPHERE;
  aiming_point_.action = visualization_msgs::msg::Marker::ADD;
  aiming_point_.scale.x = aiming_point_.scale.y = aiming_point_.scale.z = 0.12;
  aiming_point_.color.r = 1.0;
  aiming_point_.color.g = 1.0;
  aiming_point_.color.b = 1.0;
  aiming_point_.color.a = 1.0;
  aiming_point_.lifetime = rclcpp::Duration::from_seconds(0.1);

  // Create Subscription
  target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS(),
    std::bind(&RMSerialDriver::sendData, this, std::placeholders::_1));

  /*
   * NAV 0xA6：与目标帧共用同一串口。nav_enable 默认 false，首轮台架
   * 只发送 ENABLE=0 的心跳；确认 C 板 0xA6 固件与仲裁后再打开。
   */
  nav_cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    nav_cmd_topic_, rclcpp::QoS(10),
    [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(nav_mutex_);
      latest_nav_cmd_ = *msg;
      latest_nav_cmd_stamp_ = this->now();
      have_nav_cmd_ = true;
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "NAV cmd rx vx=%.3f vy=%.3f wz=%.3f",
        msg->linear.x, msg->linear.y, msg->angular.z);
    });

  const double nav_rate = (nav_rate_hz_ > 1.0) ? nav_rate_hz_ : 1.0;
  nav_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / nav_rate)),
    std::bind(&RMSerialDriver::navTimerCallback, this));
}

RMSerialDriver::~RMSerialDriver()
{
  if (receive_thread_.joinable()) {
    receive_thread_.join();
  }

  // 退出前明确关掉 NAV，避免下位机残留上一帧 ENABLE=1。
  try {
    if (serial_driver_ && serial_driver_->port() && serial_driver_->port()->is_open()) {
      NavPacket packet;
      EncodeNavPacket(packet, nav_seq_++, 0.0F, 0.0F, 0.0F, false);
      std::vector<uint8_t> data(sizeof(packet));
      std::memcpy(data.data(), &packet, sizeof(packet));
      std::lock_guard<std::mutex> lock(send_mutex_);
      serial_driver_->port()->send(data);
    }
  } catch (const std::exception &) {
    // 退出路径串口可能已被拔出，不能让析构抛异常。
  }

  if (serial_driver_->port()->is_open()) {
    serial_driver_->port()->close();
  }

  if (owned_ctx_) {
    owned_ctx_->waitForExit();
  }
}

void RMSerialDriver::receiveData()
{
  // serial_driver 的 receive() 只读取恰好 buff.size() 个字节，没有偏移/长度
  // 重载，因此分三段读：帧头 / 长度字段 / 其余帧体。
  std::vector<uint8_t> header(1);
  std::vector<uint8_t> length_byte(1);
  std::vector<uint8_t> body(RECEIVE_PACKET_SIZE - 2);
  std::vector<uint8_t> data(RECEIVE_PACKET_SIZE);

  while (rclcpp::ok()) {
    try {
      serial_driver_->port()->receive(header);

      // 只认本机遥测帧头。收到 0xA5 说明是自己的发送被回读（接错线/回声），
      // 直接丢弃，绝不当成遥测解析。
      if (header[0] != TELEMETRY_HEADER) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 20, "Invalid header: %02X", header[0]);
        continue;
      }

      /*
       * 先读 length 字段再读剩余字节。
       * 不能用"结构体大小即帧长"：一旦两侧结构体不同步，这里会静默地把
       * 后续字节错位拼接，比直接报错难查得多。
       */
      serial_driver_->port()->receive(length_byte);
      if (length_byte[0] != TELEMETRY_PAYLOAD_LEN) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 20, "Unexpected length field: %02X", length_byte[0]);
        continue;
      }

      serial_driver_->port()->receive(body);
      data[0] = header[0];
      data[1] = length_byte[0];
      std::copy(body.begin(), body.end(), data.begin() + 2);
      ReceivePacket packet = fromVector(data);

      bool crc_ok =
        crc16::Verify_CRC16_Check_Sum(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
      if (crc_ok) {

        tf2::Quaternion q;
        const bool valid_imu = TelemetryToOrientation(packet.roll, packet.pitch, packet.yaw, q);
        if (valid_imu) {
          std::lock_guard<std::mutex> lock(imu_mutex_);
          q_odom_to_gimbal_ = q;
          latest_imu_yaw_rad_ = packet.yaw * kTelemetryDegToRad;
          have_imu_ = true;
        } else {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "Ignoring non-finite IMU telemetry orientation");
        }

        // 与上一帧序号比较，统计丢帧（诊断用）
        if (have_received_packet_) {
          const uint16_t gap =
            static_cast<uint16_t>(packet.seq - last_receive_seq_ - 1U);
          if (gap > 0U && gap < 1000U) {
            dropped_packets_ += gap;
          }
        }
        last_receive_seq_ = packet.seq;
        have_received_packet_ = true;

        /*
         * 敌方颜色由下位机下发，据此切换识别颜色。
         * 注意区分"从未同步过"与"颜色确实变了"：这里用 flags 位域读取。
         */
        const uint8_t enemy_color = packet.enemy_color();
        if (!initial_set_param_ || enemy_color != previous_receive_color_) {
          setParam(rclcpp::Parameter("detect_color", static_cast<int>(enemy_color)));
          previous_receive_color_ = enemy_color;
        }

        if (packet.reset_tracker()) {
          resetTracker();
        }

        /*
         * Inertial tracking uses gimbal_odom -> gimbal_link. The quaternion
         * matches the one used to convert target states back to gimbal_link.
         * Navigation exclusively owns map -> odom -> base_link.
         */
        if (publish_odom_tf_ && valid_imu) {
          geometry_msgs::msg::TransformStamped t;
          timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
          t.header.stamp = this->now() + rclcpp::Duration::from_seconds(timestamp_offset_);
          t.header.frame_id = odom_frame_id_;
          t.child_frame_id = "gimbal_link";
          t.transform.rotation = tf2::toMsg(q);
          tf_broadcaster_->sendTransform(t);
        }

        // 自瞄未开启时下位机不会采纳目标，此处仅供日志诊断。
        if (!packet.auto_aim_enable() && auto_aim_was_enabled_) {
          RCLCPP_INFO(get_logger(), "Auto-aim disabled by lower machine");
        } else if (packet.auto_aim_enable() && !auto_aim_was_enabled_) {
          RCLCPP_INFO(get_logger(), "Auto-aim enabled by lower machine");
        }
        auto_aim_was_enabled_ = packet.auto_aim_enable();

        // 0x5A flags bit5：C 板 NAV 接管状态，供台架工具实时观察。
        const bool nav_active = packet.nav_active();
        std_msgs::msg::Bool nav_active_msg;
        nav_active_msg.data = nav_active;
        nav_active_pub_->publish(nav_active_msg);
        if (!nav_active_initialized_ || nav_active != nav_active_was_) {
          RCLCPP_INFO(
            get_logger(), "NAV_ACTIVE %s", nav_active ? "enabled" : "disabled");
          nav_active_was_ = nav_active;
          nav_active_initialized_ = true;
        }

      } else {
        /*
         * CRC 失败：字节流可能已错位。不在这里丢弃固定长度的数据，
         * 而是回到主循环逐字节扫描下一个 0x5A 作为候选起点——是否丢弃
         * 由帧头与 length 校验决定。相对地，下位机侧有 64 字节累积缓冲，
         * 可以对已收字节做真正的滑动重同步（见 RmVisionRx_Push）。
         */
        ++crc_errors_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 20, "CRC error! (total %lu)",
          static_cast<unsigned long>(crc_errors_));
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 20, "Error while receiving data: %s", ex.what());
      reopenPort();
    }
  }
}

void RMSerialDriver::sendData(const auto_aim_interfaces::msg::Target::SharedPtr msg)
{
  const static std::map<std::string, uint8_t> id_unit8_map{
    {"", 0},  {"outpost", 0}, {"1", 1}, {"2", 2}, {"3", 3},
    {"4", 4}, {"5", 5},       {"guard", 6}, {"base", 7}};

  try {
    tf2::Quaternion q{0, 0, 0, 1};
    bool have_imu;
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      q = q_odom_to_gimbal_;
      have_imu = have_imu_;
    }
    tf2::Vector3 position(msg->position.x, msg->position.y, msg->position.z);
    tf2::Vector3 velocity(msg->velocity.x, msg->velocity.y, msg->velocity.z);
    double yaw = msg->yaw;
    const bool coordinates_valid = TransformTargetCoordinates(
      msg->header.frame_id, odom_frame_id_, have_imu, q, position, velocity, yaw);
    if (!coordinates_valid && msg->tracking) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Suppressing target in frame '%s': valid IMU/inertial coordinates required",
        msg->header.frame_id.c_str());
    }
    SendPacket packet;
    packet.set_tracking(msg->tracking && coordinates_valid);
    packet.set_fire_advice(packet.tracking() && msg->fire_advice);
    packet.set_id(id_unit8_map.at(msg->id));
    packet.set_armors_num(msg->armors_num);
    packet.seq = send_seq_++;
    packet.x = position.x();
    packet.y = position.y();
    packet.z = position.z();
    packet.yaw = yaw;
    packet.vx = velocity.x();
    packet.vy = velocity.y();
    packet.vz = velocity.z();
    packet.v_yaw = msg->v_yaw;
    packet.r1 = msg->radius_1;
    packet.r2 = msg->radius_2;
    packet.dz = msg->dz;
    crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));

    std::vector<uint8_t> data = toVector(packet);

    {
      std::lock_guard<std::mutex> lock(send_mutex_);
      serial_driver_->port()->send(data);
    }

    // 每帧都打会很吵（相机帧率 60~120 Hz），这里降为调试级。
    RCLCPP_DEBUG(
      get_logger(), "[Send] seq=%u tracking=%d id=%u armors=%u", packet.seq,
      static_cast<int>(packet.tracking()), static_cast<unsigned>(packet.id()),
      static_cast<unsigned>(packet.armors_num()));

    std_msgs::msg::Float64 latency;
    latency.data = (this->now() - msg->header.stamp).seconds() * 1000.0;
    RCLCPP_DEBUG_STREAM(get_logger(), "Total latency: " + std::to_string(latency.data) + "ms");
    latency_pub_->publish(latency);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR(get_logger(), "Error while sending data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::navTimerCallback()
{
  if (!serial_driver_ || !serial_driver_->port() || !serial_driver_->port()->is_open()) {
    return;
  }

  geometry_msgs::msg::Twist cmd;
  rclcpp::Time stamp;
  bool have_cmd = false;
  {
    std::lock_guard<std::mutex> lock(nav_mutex_);
    cmd = latest_nav_cmd_;
    stamp = latest_nav_cmd_stamp_;
    have_cmd = have_nav_cmd_;
  }

  const bool fresh = have_cmd && (this->now() - stamp).seconds() <= nav_cmd_timeout_s_;
  float vx = fresh ? static_cast<float>(cmd.linear.x) : 0.0F;
  float vy = fresh ? static_cast<float>(cmd.linear.y) : 0.0F;
  float wz = fresh ? static_cast<float>(cmd.angular.z) : 0.0F;
  if (!std::isfinite(vx)) {
    vx = 0.0F;
  }
  if (!std::isfinite(vy)) {
    vy = 0.0F;
  }
  if (!std::isfinite(wz)) {
    wz = 0.0F;
  }

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 2000,
    "NAV tx fresh=%d vx=%.3f vy=%.3f wz=%.3f enable=%d",
    static_cast<int>(fresh), vx, vy, wz, static_cast<int>(nav_enable_));

  NavPacket packet;
  EncodeNavPacket(packet, nav_seq_++, vx, vy, wz, nav_enable_);

  std::vector<uint8_t> data(sizeof(packet));
  std::memcpy(data.data(), &packet, sizeof(packet));

  try {
    std::lock_guard<std::mutex> lock(send_mutex_);
    serial_driver_->port()->send(data);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000, "Error while sending nav data: %s", ex.what());
    reopenPort();
  }
}

void RMSerialDriver::getParams()
{
  using FlowControl = drivers::serial_driver::FlowControl;
  using Parity = drivers::serial_driver::Parity;
  using StopBits = drivers::serial_driver::StopBits;

  uint32_t baud_rate{};
  auto fc = FlowControl::NONE;
  auto pt = Parity::NONE;
  auto sb = StopBits::ONE;

  try {
    device_name_ = declare_parameter<std::string>("device_name", "");
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The device name provided was invalid");
    throw ex;
  }

  try {
    baud_rate = declare_parameter<int>("baud_rate", 0);
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The baud_rate provided was invalid");
    throw ex;
  }

  try {
    const auto fc_string = declare_parameter<std::string>("flow_control", "");

    if (fc_string == "none") {
      fc = FlowControl::NONE;
    } else if (fc_string == "hardware") {
      fc = FlowControl::HARDWARE;
    } else if (fc_string == "software") {
      fc = FlowControl::SOFTWARE;
    } else {
      throw std::invalid_argument{
        "The flow_control parameter must be one of: none, software, or hardware."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The flow_control provided was invalid");
    throw ex;
  }

  try {
    const auto pt_string = declare_parameter<std::string>("parity", "");

    if (pt_string == "none") {
      pt = Parity::NONE;
    } else if (pt_string == "odd") {
      pt = Parity::ODD;
    } else if (pt_string == "even") {
      pt = Parity::EVEN;
    } else {
      throw std::invalid_argument{"The parity parameter must be one of: none, odd, or even."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The parity provided was invalid");
    throw ex;
  }

  try {
    const auto sb_string = declare_parameter<std::string>("stop_bits", "");

    if (sb_string == "1" || sb_string == "1.0") {
      sb = StopBits::ONE;
    } else if (sb_string == "1.5") {
      sb = StopBits::ONE_POINT_FIVE;
    } else if (sb_string == "2" || sb_string == "2.0") {
      sb = StopBits::TWO;
    } else {
      throw std::invalid_argument{"The stop_bits parameter must be one of: 1, 1.5, or 2."};
    }
  } catch (rclcpp::ParameterTypeException & ex) {
    RCLCPP_ERROR(get_logger(), "The stop_bits provided was invalid");
    throw ex;
  }

  publish_odom_tf_ = declare_parameter<bool>("publish_odom_tf", false);
  odom_frame_id_ = declare_parameter<std::string>("odom_frame_id", "gimbal_odom");
  if (odom_frame_id_ != "gimbal_odom") {
    throw std::invalid_argument("odom_frame_id must be gimbal_odom; Nav2 owns odom");
  }

  nav_cmd_topic_ = declare_parameter<std::string>("nav_cmd_topic", "/cmd_vel");
  nav_rate_hz_ = declare_parameter<double>("nav_rate_hz", 50.0);
  nav_cmd_timeout_s_ = declare_parameter<double>("nav_cmd_timeout", 0.25);
  nav_enable_ = declare_parameter<bool>("nav_enable", false);
  if (!std::isfinite(nav_rate_hz_) || nav_rate_hz_ <= 0.0) {
    nav_rate_hz_ = 50.0;
  }
  if (!std::isfinite(nav_cmd_timeout_s_) || nav_cmd_timeout_s_ < 0.0) {
    nav_cmd_timeout_s_ = 0.25;
  }

  device_config_ =
    std::make_unique<drivers::serial_driver::SerialPortConfig>(baud_rate, fc, pt, sb);
}

void RMSerialDriver::reopenPort()
{
  /*
   * USB 串口重新枚举时 /dev/ttyUSBx 会短暂消失（CH340 尤其常见）。
   * 旧实现用递归重开：每次失败压一层栈，设备长时间不在线时会持续
   * 加深调用栈；这里改成固定循环 + 退避重试，并重置接收解析状态，
   * 保证设备恢复后自动接上，不需要人工重启节点。
   */
  std::lock_guard<std::mutex> lock(reopen_mutex_);
  {
    std::lock_guard<std::mutex> imu_lock(imu_mutex_);
    have_imu_ = false;
  }
  RCLCPP_WARN(get_logger(), "Serial port lost; waiting for it to come back");

  for (uint32_t attempt = 0; rclcpp::ok(); ++attempt) {
    try {
      if (serial_driver_->port()->is_open()) {
        serial_driver_->port()->close();
      }
    } catch (const std::exception & ex) {
      RCLCPP_DEBUG(get_logger(), "close before reopen failed: %s", ex.what());
    }

    try {
      serial_driver_->port()->open();
      /* 新连接从干净状态开始，避免把旧连接的 seq 跳变算成丢包。 */
      last_receive_seq_ = 0;
      have_received_packet_ = false;
      RCLCPP_INFO(
        get_logger(), "Serial port reopened after %u attempt(s)", attempt + 1U);
      return;
    } catch (const std::exception & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Reopen attempt %u failed: %s; retrying in 1 s",
        attempt + 1U, ex.what());
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }
}

void RMSerialDriver::setParam(const rclcpp::Parameter & param)
{
  if (!detector_param_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping parameter set");
    return;
  }

  if (
    !set_param_future_.valid() ||
    set_param_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
    RCLCPP_INFO(get_logger(), "Setting detect_color to %ld...", param.as_int());
    set_param_future_ = detector_param_client_->set_parameters(
      {param}, [this, param](const ResultFuturePtr & results) {
        for (const auto & result : results.get()) {
          if (!result.successful) {
            RCLCPP_ERROR(get_logger(), "Failed to set parameter: %s", result.reason.c_str());
            return;
          }
        }
        RCLCPP_INFO(get_logger(), "Successfully set detect_color to %ld!", param.as_int());
        initial_set_param_ = true;
      });
  }
}

void RMSerialDriver::resetTracker()
{
  if (!reset_tracker_client_->service_is_ready()) {
    RCLCPP_WARN(get_logger(), "Service not ready, skipping tracker reset");
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  reset_tracker_client_->async_send_request(request);
  RCLCPP_INFO(get_logger(), "Reset tracker!");
}

}  // namespace rm_serial_driver

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_serial_driver::RMSerialDriver)
