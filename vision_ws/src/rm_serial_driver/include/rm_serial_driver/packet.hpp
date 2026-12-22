// Copyright (c) 2022 ChenJun
// Licensed under the Apache-2.0 License.
//
// RM2026 协议（见下位机仓库 docs/vision/vision_protocol.md）：
//   遥测 ReceivePacket  MCU -> 上位机  header 0x5A  payload 18B  整帧 22B
//   目标 SendPacket     上位机 -> MCU  header 0xA5  payload 48B  整帧 52B
//   帧格式 header(1) + length(1) + payload(N) + crc16(2, 小端)
//
// 与上游的差异：
//   1. 两个包都带 length 字段，接收侧据此校验，不再假定"固定长度=结构体大小"；
//   2. SendPacket 增加 seq；ReceivePacket 增加 seq / bullet_speed / reserved；
//   3. 报文里没有 aim_x/aim_y/aim_z，弹道解算与瞄准点在下位机内部完成；
//   4. CRC 算法未改，两侧本来就是同一实现（0x8408 反射，初值 0xFFFF）。

#ifndef RM_SERIAL_DRIVER__PACKET_HPP_
#define RM_SERIAL_DRIVER__PACKET_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace rm_serial_driver
{

/// 帧起始字节与整帧长度，供接收侧交叉校验。
constexpr uint8_t TELEMETRY_HEADER = 0x5A;
constexpr uint8_t TARGET_HEADER = 0xA5;
constexpr uint8_t TELEMETRY_PAYLOAD_LEN = 18;
constexpr uint8_t TARGET_PAYLOAD_LEN = 48;
constexpr size_t FRAME_OVERHEAD = 4;  // header + length + crc16
constexpr size_t RECEIVE_PACKET_SIZE = TELEMETRY_PAYLOAD_LEN + FRAME_OVERHEAD;
constexpr size_t SEND_PACKET_SIZE = TARGET_PAYLOAD_LEN + FRAME_OVERHEAD;

/**
 * @brief 下位机 -> 上位机的遥测帧
 */
struct ReceivePacket
{
  uint8_t header = TELEMETRY_HEADER;
  uint8_t length = TELEMETRY_PAYLOAD_LEN;
  uint16_t flags = 0;
  uint16_t seq = 0;
  uint8_t bullet_speed = 0;  // m/s
  uint8_t reserved = 0;      // 下位机保证写 0
  float yaw = 0;             // deg, 云台 IMU 累计角
  float pitch = 0;           // deg, wire elevation: nose-up positive; negate for tf2 RPY
  float roll = 0;            // deg
  uint16_t checksum = 0;

  /// 0 = 红方, 1 = 蓝方
  uint8_t enemy_color() const { return static_cast<uint8_t>(flags & 0x1U); }
  /// 下位机请求清空跟踪器（单帧脉冲）
  bool reset_tracker() const { return (flags & (1U << 1)) != 0; }
  /// 自瞄模式已开启：上位机应更新并下发目标
  bool auto_aim_enable() const { return (flags & (1U << 2)) != 0; }
  /// 预留：操作手摇杆微调
  bool manual_trim_enable() const { return (flags & (1U << 3)) != 0; }
  /// 预留：自动开火判定
  bool fire_mode_auto() const { return (flags & (1U << 4)) != 0; }
  /// C 板已接受 NAV 接管（1 = 0xA6 ENABLE 且仲裁条件满足）
  bool nav_active() const { return (flags & (1U << 5)) != 0; }
} __attribute__((packed));

/**
 * @brief 上位机 -> 下位机的目标帧
 *
 * 位置/速度处于**云台系**（惯性系 tracker 输出由串口驱动转换为 gimbal_link）。
 * 因为 gimbal_link 随云台转动，下位机把 (x, y, z) 当作"相对当前指向的
 * 方位"使用，而不是世界系绝对坐标。
 */
struct SendPacket
{
  uint8_t header = TARGET_HEADER;
  uint8_t length = TARGET_PAYLOAD_LEN;
  uint16_t flags = 0;
  uint16_t seq = 0;
  float x = 0;
  float y = 0;
  float z = 0;
  float yaw = 0;
  float vx = 0;
  float vy = 0;
  float vz = 0;
  float v_yaw = 0;
  float r1 = 0;
  float r2 = 0;
  float dz = 0;
  uint16_t checksum = 0;

  bool tracking() const { return (flags & 0x1U) != 0; }
  uint8_t id() const { return static_cast<uint8_t>((flags >> 1) & 0x7U); }
  uint8_t armors_num() const { return static_cast<uint8_t>((flags >> 4) & 0x7U); }
  bool fire_advice() const { return (flags & (1U << 7)) != 0; }

  void set_tracking(bool v)
  {
    flags = v ? static_cast<uint16_t>(flags | 0x1U)
              : static_cast<uint16_t>(flags & ~0x1U);
  }
  void set_fire_advice(bool v)
  {
    flags = v ? static_cast<uint16_t>(flags | (1U << 7))
              : static_cast<uint16_t>(flags & ~(1U << 7));
  }
  void set_id(uint8_t v)
  {
    flags = static_cast<uint16_t>((flags & ~(0x7U << 1)) | ((v & 0x7U) << 1));
  }
  void set_armors_num(uint8_t v)
  {
    flags = static_cast<uint16_t>((flags & ~(0x7U << 4)) | ((v & 0x7U) << 4));
  }
} __attribute__((packed));

// 布局断言：字段偏移必须与协议文档逐字节一致，否则编译失败。
static_assert(sizeof(ReceivePacket) == RECEIVE_PACKET_SIZE,
              "ReceivePacket must be 22 bytes");
static_assert(sizeof(SendPacket) == SEND_PACKET_SIZE,
              "SendPacket must be 52 bytes");
static_assert(offsetof(ReceivePacket, flags) == 2, "ReceivePacket.flags offset");
static_assert(offsetof(ReceivePacket, seq) == 4, "ReceivePacket.seq offset");
static_assert(offsetof(ReceivePacket, yaw) == 8, "ReceivePacket.yaw offset");
static_assert(offsetof(ReceivePacket, checksum) == 20, "ReceivePacket.checksum offset");
static_assert(offsetof(SendPacket, flags) == 2, "SendPacket.flags offset");
static_assert(offsetof(SendPacket, seq) == 4, "SendPacket.seq offset");
static_assert(offsetof(SendPacket, x) == 6, "SendPacket.x offset");
static_assert(offsetof(SendPacket, checksum) == 50, "SendPacket.checksum offset");

inline ReceivePacket fromVector(const std::vector<uint8_t> & data)
{
  ReceivePacket packet;
  std::copy(data.begin(), data.begin() + sizeof(ReceivePacket),
            reinterpret_cast<uint8_t *>(&packet));
  return packet;
}

inline std::vector<uint8_t> toVector(const SendPacket & data)
{
  std::vector<uint8_t> packet(sizeof(SendPacket));
  std::copy(
    reinterpret_cast<const uint8_t *>(&data),
    reinterpret_cast<const uint8_t *>(&data) + sizeof(SendPacket), packet.begin());
  return packet;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__PACKET_HPP_
