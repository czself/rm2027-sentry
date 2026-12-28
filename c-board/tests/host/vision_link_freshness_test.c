#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp_usart.h"
#include "daemon.h"
#include "vision_link.h"

#define CHECK(v) do { if (!(v)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #v); exit(1); \
} } while (0)

static uint32_t now_ms;
static USARTInstance endpoint;

uint32_t RmTime_NowMs(void) { return now_ms; }

USARTInstance *USARTRegister(const USART_Init_Config_s *config)
{
    endpoint.usart_handle = config->usart_handle;
    endpoint.module_callback = config->module_callback;
    return &endpoint;
}

bool USARTUnregister(USARTInstance *instance) { return instance == &endpoint; }
uint8_t USARTIsReady(const USARTInstance *instance) { return instance == &endpoint; }
uint8_t USARTSend(USARTInstance *instance, uint8_t *data, uint16_t size,
                  USART_TRANSFER_MODE mode)
{
    (void)data; (void)size; (void)mode;
    return instance == &endpoint;
}

static void Receive(const void *data, uint16_t size)
{
    CHECK(size <= sizeof(endpoint.recv_buff));
    memcpy(endpoint.recv_buff, data, size);
    endpoint.recv_len = size;
    endpoint.module_callback();
    DaemonTask();
}

/* Independent bitwise wire CRC, so the real RX decoder is exercised. */
static RmVisionTargetWire TargetPacket(float x, bool tracking)
{
    RmVisionTargetWire wire = {
        .header = RM_VISION_HEADER_TARGET, .length = RM_VISION_TARGET_PAYLOAD_LEN,
        .flags = tracking ? RM_VISION_TARGET_FLAG_TRACKING : 0U,
        .x = x, .r1 = 0.26f, .r2 = 0.26f,
    };
    uint16_t crc = 0xffffU;
    const uint8_t *bytes = (const uint8_t *)&wire;
    for (size_t i = 0; i < sizeof(wire) - sizeof(wire.crc16); ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 1U) != 0U ? (uint16_t)((crc >> 1U) ^ 0x8408U)
                                  : (uint16_t)(crc >> 1U);
        }
    }
    wire.crc16 = crc;
    return wire;
}

static void Heartbeat(void)
{
    const RmVisionNav nav = {.vx = 0.2f};
    uint8_t bytes[RM_VISION_NAV_FRAME_LEN];
    CHECK(RmVision_EncodeNav(&nav, bytes, sizeof(bytes)) == sizeof(bytes));
    Receive(bytes, sizeof(bytes));
    RmVisionNav received;
    CHECK(RmVisionLink_GetNav(&received, now_ms));
}

int main(void)
{
    UART_HandleTypeDef uart = {0};
    const RmVisionLinkConfig config = {.uart = &uart};
    DaemonServiceInit();
    CHECK(RmVisionLink_Init(&config));
    CHECK(RmVisionLink_TargetAgeMs(now_ms) == UINT32_MAX);
    CHECK(!RmVisionLink_TargetIsFresh(now_ms, UINT32_MAX));
    RmVisionLink_SetAutoAim(true);
    Heartbeat();
    CHECK(!RmVisionLink_HasTarget());
    CHECK(!RmVisionLink_TargetIsFresh(now_ms, 200U));

    RmVisionTargetWire target = TargetPacket(3.0f, true);
    Receive(&target, sizeof(target)); /* A first target at tick zero is valid. */
    CHECK(RmVisionLink_HasTarget());
    CHECK(RmVisionLink_TargetAgeMs(now_ms) == 0U);
    for (now_ms = 20U; now_ms <= 240U; now_ms += 20U) {
        Heartbeat();
        CHECK(RmVisionLink_IsOnline());
        CHECK(RmVisionLink_TargetAgeMs(now_ms) == now_ms);
        CHECK(RmVisionLink_TargetIsFresh(now_ms, 200U) == (now_ms <= 200U));
        CHECK(RmVisionLink_HasTarget() == (now_ms <= 250U));
        RmVisionTarget snapshot;
        CHECK(RmVisionLink_GetTarget(&snapshot) == (now_ms <= 250U));
    }
    now_ms = 250U;
    Heartbeat();
    CHECK(RmVisionLink_HasTarget());
    now_ms = 251U;
    Heartbeat();
    CHECK(!RmVisionLink_HasTarget());
    CHECK(!RmVisionLink_TargetIsFresh(now_ms, 200U));
    now_ms = 400U;
    Heartbeat();
    CHECK(RmVisionLink_IsOnline());
    CHECK(!RmVisionLink_HasTarget());
    now_ms = 500U;
    Receive(&target, sizeof(target));
    CHECK(RmVisionLink_HasTarget());
    CHECK(RmVisionLink_TargetIsFresh(now_ms, 200U));
    now_ms = 701U;
    Heartbeat();
    CHECK(!RmVisionLink_TargetIsFresh(now_ms, 200U));
    RmVisionTargetWire corrupt = target;
    corrupt.crc16 ^= 1U;
    Receive(&corrupt, sizeof(corrupt));
    CHECK(RmVisionLink_TargetAgeMs(now_ms) == 201U);

    target = TargetPacket(NAN, true);
    Receive(&target, sizeof(target));
    CHECK(RmVisionLink_TargetIsFresh(now_ms, 200U));
    CHECK(!RmVisionLink_HasTarget()); /* Age alone never authorizes NaN. */
    target = TargetPacket(3.0f, false);
    Receive(&target, sizeof(target));
    CHECK(!RmVisionLink_HasTarget());
    target = TargetPacket(3.0f, true);
    now_ms = UINT32_MAX - 50U;
    Receive(&target, sizeof(target));
    now_ms = 149U;
    Heartbeat();
    CHECK(RmVisionLink_TargetAgeMs(now_ms) == 200U);
    CHECK(RmVisionLink_TargetIsFresh(now_ms, 200U));
    now_ms = 150U;
    CHECK(!RmVisionLink_TargetIsFresh(now_ms, 200U));
    RmVisionLink_SetAutoAim(false);
    CHECK(!RmVisionLink_HasTarget());
    RmVisionLink_SetAutoAim(true);
    CHECK(!RmVisionLink_HasTarget());
    puts("PASS: perception age isolated from NAV, inclusive 200 ms, CRC/NaN/tracking gates, tick wrap");
    return 0;
}
