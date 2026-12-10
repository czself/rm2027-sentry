#include "camera_pitch.h"

#include <string.h>

static float Clamp(float value, float min, float max)
{
    if (value < min) {
        return min;
    }
    return value > max ? max : value;
}

static uint16_t ReadLe16(const uint8_t *bytes)
{
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

static uint16_t CameraPitchCrc(const uint8_t *bytes)
{
    uint16_t crc = 0xffffU;

    for (unsigned i = 0; i < 6U; ++i) {
        crc ^= (uint16_t)bytes[i] << 8;
        for (unsigned bit = 0; bit < 8U; ++bit) {
            const bool top = (crc & 0x8000U) != 0U;
            crc = (uint16_t)(crc << 1);
            if (top) {
                crc ^= 0x1021U;
            }
        }
    }
    return crc;
}

void CameraPitchReceive(CameraPitchRx *rx, uint8_t byte, uint32_t now_ms)
{
    rx->bytes[rx->length++] = byte;
    while (rx->length > 0U &&
           (rx->bytes[0] != 'C' || (rx->length > 1U && rx->bytes[1] != 'P'))) {
        --rx->length;
        memmove(rx->bytes, rx->bytes + 1, rx->length);
    }
    if (rx->length < sizeof(rx->bytes)) {
        return;
    }

    if (CameraPitchCrc(rx->bytes) != ReadLe16(rx->bytes + 6)) {
        // Preserve a possible header inside a corrupt packet.
        uint8_t start = 1U;
        while (start < sizeof(rx->bytes) &&
               (rx->bytes[start] != 'C' ||
                (start + 1U < sizeof(rx->bytes) && rx->bytes[start + 1U] != 'P'))) {
            ++start;
        }
        rx->length = (uint8_t)(sizeof(rx->bytes) - start);
        memmove(rx->bytes, rx->bytes + start, rx->length);
        return;
    }

    rx->length = 0U;
    const uint16_t seq = ReadLe16(rx->bytes + 2);
    const uint16_t encoded_error = ReadLe16(rx->bytes + 4);
    const int32_t error_mdeg = encoded_error <= INT16_MAX
                                   ? encoded_error : (int32_t)encoded_error - 65536;
    const uint16_t advance = (uint16_t)(seq - rx->seq);
    if (error_mdeg < -20000 || error_mdeg > 20000 ||
        (rx->valid && (advance == 0U ||
         (advance >= 0x8000U && now_ms - rx->received_ms < CAMERA_PITCH_TIMEOUT_MS)))) {
        return;
    }
    rx->seq = seq;
    rx->received_ms = now_ms;
    rx->error_deg = (float)error_mdeg * 0.001f;
    rx->valid = true;
}

void CameraPitchResetReference(CameraPitchReference *state, float pitch_deg)
{
    state->min_deg = Clamp(pitch_deg - 8.0f, CAMERA_PITCH_MIN_DEG, CAMERA_PITCH_MAX_DEG);
    state->max_deg = Clamp(pitch_deg + 8.0f, CAMERA_PITCH_MIN_DEG, CAMERA_PITCH_MAX_DEG);
    state->reference_deg = pitch_deg;
    state->goal_deg = pitch_deg;
    state->following = false;
}

void CameraPitchUpdateReference(CameraPitchReference *state, float pitch_deg,
                                bool fresh, bool new_frame, float error_deg, float gain)
{
    const float max_step_deg = 18.0f * (CAMERA_PITCH_PERIOD_MS * 0.001f);
    if (!fresh) {
        if (state->following) {
            state->goal_deg = Clamp(pitch_deg, state->min_deg, state->max_deg);
            state->reference_deg = state->goal_deg;
            state->following = false;
        }
        return;
    }

    if (new_frame) {
        // Base each correction on the measured pose, with no accumulated image error.
        const float correction = Clamp(gain * error_deg, -3.0f, 3.0f);
        state->goal_deg = Clamp(pitch_deg + correction, state->min_deg, state->max_deg);
        state->following = true;
    }
    if (state->following) {
        state->reference_deg += Clamp(state->goal_deg - state->reference_deg,
                                     -max_step_deg, max_step_deg);
    }
}

static bool ReadGain(const char **cursor, float *gain)
{
    const char *p = *cursor;
    float value = 0.0f;
    unsigned digits = 0U;

    if (*p != ' ' && *p != '\t') {
        return false;
    }
    do { ++p; } while (*p == ' ' || *p == '\t');
    while (*p >= '0' && *p <= '9') {
        if (++digits > 3U) {
            return false;
        }
        value = value * 10.0f + (float)(*p++ - '0');
    }
    if (*p == '.') {
        ++p;
        float scale = 0.1f;
        unsigned fractional = 0U;
        while (*p >= '0' && *p <= '9') {
            if (++fractional > 4U) {
                return false;
            }
            value += (float)(*p++ - '0') * scale;
            scale *= 0.1f;
        }
        digits += fractional;
    }
    *cursor = p;
    *gain = value;
    return digits != 0U;
}

bool CameraPitchParseTuning(const char *line, CameraPitchTuning *tuning)
{
    static const float max_gain[3][3] = {
        [CAMERA_TUNE_VISUAL] = {1.0f},
        [CAMERA_TUNE_ANGLE] = {80.0f, 10.0f, 2.0f},
        [CAMERA_TUNE_SPEED] = {40.0f, 50.0f, 0.5f},
    };
    CameraPitchTuning next = {0};
    if (strncmp(line, "CV", 2U) == 0) {
        next.loop = CAMERA_TUNE_VISUAL;
    } else if (strncmp(line, "PA", 2U) == 0) {
        next.loop = CAMERA_TUNE_ANGLE;
    } else if (strncmp(line, "PS", 2U) == 0) {
        next.loop = CAMERA_TUNE_SPEED;
    } else {
        return false;
    }

    const char *cursor = line + 2;
    const unsigned count = next.loop == CAMERA_TUNE_VISUAL ? 1U : 3U;
    for (unsigned i = 0; i < count; ++i) {
        if (!ReadGain(&cursor, &next.gains[i]) || next.gains[i] > max_gain[next.loop][i]) {
            return false;
        }
    }
    while (*cursor == ' ' || *cursor == '\t') {
        ++cursor;
    }
    if (*cursor != '\0') {
        return false;
    }
    *tuning = next;
    return true;
}
