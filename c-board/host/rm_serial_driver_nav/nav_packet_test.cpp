// 0xA6 导航帧上位机编码测试
// 构建：g++ -std=c++17 -Wall -Wextra -Wpedantic -Werror nav_packet_test.cpp -o nav_packet_test

#include "nav_packet.hpp"

#include <cstdio>
#include <cstring>

static int g_failures = 0;

#define CHECK(cond, msg)                                    \
  do {                                                      \
    if (!(cond)) {                                          \
      ++g_failures;                                         \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, msg); \
    }                                                       \
  } while (0)

int main()
{
  using namespace rm_serial_driver;

  // 与 docs/vision/vision_protocol.md §2.4 逐字节一致
  static const uint8_t expected[NAV_FRAME_LEN] = {
    0xA6, 0x10, 0x01, 0x00, 0x34, 0x12, 0x00, 0x00, 0x00, 0x3F,
    0x00, 0x00, 0x80, 0xBE, 0xCD, 0xCC, 0xCC, 0x3D, 0x60, 0xDB};

  NavPacket packet{};
  EncodeNavPacket(packet, 0x1234U, 0.5F, -0.25F, 0.1F, true);

  CHECK(packet.header == NAV_HEADER, "header");
  CHECK(packet.length == NAV_PAYLOAD_LEN, "length");
  CHECK(packet.flags == NAV_FLAG_ENABLE, "flags");
  CHECK(packet.seq == 0x1234U, "seq");
  CHECK(packet.vx == 0.5F, "vx");
  CHECK(packet.vy == -0.25F, "vy");
  CHECK(packet.wz == 0.1F, "wz");
  CHECK(std::memcmp(&packet, expected, sizeof(expected)) == 0,
        "wire bytes must match protocol vector");
  CHECK(VerifyNavPacket(packet), "CRC verifies");

  NavPacket disabled{};
  EncodeNavPacket(disabled, 7U, 0.0F, 0.0F, 0.0F, false);
  CHECK(disabled.flags == 0U, "disabled flags");
  CHECK(VerifyNavPacket(disabled), "disabled CRC verifies");

  NavPacket bad = packet;
  bad.crc16 ^= 0xFFFFU;
  CHECK(!VerifyNavPacket(bad), "bad CRC rejected");

  bad = packet;
  bad.header = 0xA5U;
  CHECK(!VerifyNavPacket(bad), "wrong header rejected");

  std::printf("nav_packet: %s\n", g_failures == 0 ? "PASS" : "FAIL");
  return g_failures == 0 ? 0 : 1;
}