// Copyright (c) 2026 YZ-Control
// Licensed under the Apache-2.0 License.
//
// 0xA6 导航帧编解码。与 C 板 components/devices/vision/vision_protocol.h
// 的 RmVisionNavWire 逐字节一致。
//
// 集成到 ~/ros_ws/src/rm_serial_driver 时，可把本文件放到
// include/rm_serial_driver/nav_packet.hpp，并在 rm_serial_driver.cpp 中
// #include "rm_serial_driver/nav_packet.hpp"。

#ifndef RM_SERIAL_DRIVER__NAV_PACKET_HPP_
#define RM_SERIAL_DRIVER__NAV_PACKET_HPP_

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rm_serial_driver
{

constexpr uint8_t NAV_HEADER = 0xA6U;
constexpr uint8_t NAV_PAYLOAD_LEN = 16U;
constexpr uint16_t NAV_FRAME_LEN = 20U;

constexpr uint16_t NAV_FLAG_ENABLE = 1U << 0;

#pragma pack(push, 1)
struct NavPacket
{
  uint8_t header;
  uint8_t length;
  uint16_t flags;
  uint16_t seq;
  float vx;  // m/s, ROS base_link +X (forward)
  float vy;  // m/s, ROS base_link +Y (left)
  float wz;  // rad/s, +Z (CCW)
  uint16_t crc16;
};
#pragma pack(pop)

static_assert(sizeof(NavPacket) == NAV_FRAME_LEN, "NavPacket wire size");
static_assert(offsetof(NavPacket, header) == 0, "nav header offset");
static_assert(offsetof(NavPacket, length) == 1, "nav length offset");
static_assert(offsetof(NavPacket, flags) == 2, "nav flags offset");
static_assert(offsetof(NavPacket, seq) == 4, "nav seq offset");
static_assert(offsetof(NavPacket, vx) == 6, "nav vx offset");
static_assert(offsetof(NavPacket, vy) == 10, "nav vy offset");
static_assert(offsetof(NavPacket, wz) == 14, "nav wz offset");
static_assert(offsetof(NavPacket, crc16) == 18, "nav crc offset");

// CRC-16/MCRF4XX：反射多项式 0x8408，初值 0xFFFF，不取反。
// 与 rm_serial_driver/src/crc.cpp 和 C 板 vision_protocol.c 一致。
inline uint16_t NavCrc16(const uint8_t * data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;

  for (uint16_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]);
    for (uint8_t bit = 0; bit < 8U; ++bit) {
      crc = (crc & 1U) ? static_cast<uint16_t>((crc >> 1) ^ 0x8408U)
                       : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

inline void EncodeNavPacket(
  NavPacket & packet, uint16_t seq, float vx, float vy, float wz, bool enable)
{
  packet.header = NAV_HEADER;
  packet.length = NAV_PAYLOAD_LEN;
  packet.flags = enable ? NAV_FLAG_ENABLE : 0U;
  packet.seq = seq;
  packet.vx = vx;
  packet.vy = vy;
  packet.wz = wz;

  const uint16_t crc = NavCrc16(
    reinterpret_cast<const uint8_t *>(&packet), NAV_FRAME_LEN - 2U);
  packet.crc16 = crc;
}

inline bool VerifyNavPacket(const NavPacket & packet)
{
  if (packet.header != NAV_HEADER || packet.length != NAV_PAYLOAD_LEN) {
    return false;
  }
  const uint16_t crc = NavCrc16(
    reinterpret_cast<const uint8_t *>(&packet), NAV_FRAME_LEN - 2U);
  return crc == packet.crc16;
}

}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__NAV_PACKET_HPP_