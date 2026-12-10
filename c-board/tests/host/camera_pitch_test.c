#include <math.h>
#include <stddef.h>
#include <stdio.h>

#include "camera_pitch.h"

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
        return 1; \
    } \
} while (0)

static void Feed(CameraPitchRx *rx, const uint8_t *bytes, size_t length, uint32_t now)
{
    for (size_t i = 0; i < length; ++i) {
        CameraPitchReceive(rx, bytes[i], now);
    }
}

static int TestWire(void)
{
    // Golden frames generated independently with Python struct and binascii.crc_hqx.
    const uint8_t first[] = {0x43, 0x50, 0xff, 0xff, 0xd0, 0x07, 0xd2, 0x5e};
    const uint8_t wrap[] = {0x43, 0x50, 0x00, 0x00, 0x54, 0xf2, 0xf4, 0xb2};
    const uint8_t outside[] = {0x43, 0x50, 0x01, 0x00, 0x08, 0x52, 0x78, 0x3a};
    const uint8_t host_fixture[] = {0x43, 0x50, 0x34, 0x12, 0xc7, 0xcf, 0xa9, 0xd3};
    CameraPitchRx rx = {0};

    Feed(&rx, first, 5U, 10U);
    CHECK(!rx.valid);
    Feed(&rx, first + 5U, 3U, 11U);
    CHECK(rx.valid && rx.seq == UINT16_MAX && rx.received_ms == 11U);
    Feed(&rx, first, sizeof(first), 12U);
    CHECK(rx.received_ms == 11U);

    // Truncated packet followed by a valid header inside the corrupt packet.
    Feed(&rx, first, 6U, 13U);
    Feed(&rx, wrap, sizeof(wrap), 14U);
    CHECK(rx.seq == 0U && rx.received_ms == 14U && fabsf(rx.error_deg + 3.5f) < 0.001f);
    Feed(&rx, first, sizeof(first), 15U);
    Feed(&rx, outside, sizeof(outside), 16U);
    CHECK(rx.seq == 0U && rx.received_ms == 14U);

    Feed(&rx, host_fixture, sizeof(host_fixture), 17U);
    CHECK(rx.seq == 0x1234U && fabsf(rx.error_deg + 12.345f) < 0.001f);
    Feed(&rx, wrap, sizeof(wrap), 17U + CAMERA_PITCH_TIMEOUT_MS);
    CHECK(rx.seq == 0U);
    return 0;
}

static int TestReference(void)
{
    CameraPitchReference state;
    CameraPitchResetReference(&state, 5.0f);
    CHECK(state.reference_deg == 5.0f && state.max_deg == 12.0f && !state.following);
    CameraPitchUpdateReference(&state, 5.0f, true, true, 4.0f, 0.45f);
    CHECK(state.following && fabsf(state.reference_deg - 5.36f) < 0.001f);
    const float first_goal = state.goal_deg;
    for (unsigned tick = 0; tick < 10U; ++tick) {
        CameraPitchUpdateReference(&state, 6.0f, true, false, 4.0f, 0.45f);
    }
    CHECK(state.goal_deg == first_goal && fabsf(state.reference_deg - first_goal) < 0.001f);

    CameraPitchUpdateReference(&state, 11.0f, true, true, 20.0f, 0.45f);
    CHECK(state.goal_deg == state.max_deg);
    CameraPitchUpdateReference(&state, 7.0f, false, false, 0.0f, 0.45f);
    CHECK(!state.following && state.reference_deg == 7.0f);
    CameraPitchUpdateReference(&state, 6.9f, false, false, 0.0f, 0.45f);
    CHECK(state.reference_deg == 7.0f);
    return 0;
}

static int TestTuning(void)
{
    CameraPitchTuning tuning;
    CHECK(CameraPitchParseTuning("CV 0.45", &tuning));
    CHECK(tuning.loop == CAMERA_TUNE_VISUAL && fabsf(tuning.gains[0] - 0.45f) < 0.001f);
    CHECK(CameraPitchParseTuning("PA 15 0 .15", &tuning));
    CHECK(tuning.loop == CAMERA_TUNE_ANGLE && fabsf(tuning.gains[2] - 0.15f) < 0.001f);
    CHECK(CameraPitchParseTuning("PS 10 12 0", &tuning));
    CHECK(tuning.loop == CAMERA_TUNE_SPEED && tuning.gains[1] == 12.0f);
    CHECK(!CameraPitchParseTuning("CV 1.01", &tuning));
    CHECK(!CameraPitchParseTuning("PA 15 0", &tuning));
    CHECK(!CameraPitchParseTuning("PS 10 12 0 9", &tuning));
    CHECK(!CameraPitchParseTuning("CV .", &tuning));
    CHECK(!CameraPitchParseTuning("CV nan", &tuning));
    CHECK(tuning.loop == CAMERA_TUNE_SPEED && tuning.gains[1] == 12.0f);
    return 0;
}

int main(void)
{
    return TestWire() || TestReference() || TestTuning();
}
