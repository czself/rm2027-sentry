#ifndef CAMERA_PITCH_H
#define CAMERA_PITCH_H

#include <stdbool.h>
#include <stdint.h>

#define CAMERA_PITCH_TIMEOUT_MS 200U
#define CAMERA_PITCH_PERIOD_MS 20U
#define CAMERA_PITCH_MIN_DEG (-12.0f)
#define CAMERA_PITCH_MAX_DEG 12.0f

typedef struct {
    uint8_t bytes[8];
    uint8_t length;
    uint16_t seq;
    uint32_t received_ms;
    float error_deg;
    bool valid;
} CameraPitchRx;

typedef struct {
    float reference_deg;
    float goal_deg;
    float min_deg;
    float max_deg;
    bool following;
} CameraPitchReference;

typedef enum {
    CAMERA_TUNE_VISUAL,
    CAMERA_TUNE_ANGLE,
    CAMERA_TUNE_SPEED,
} CameraPitchTuneLoop;

typedef struct {
    CameraPitchTuneLoop loop;
    float gains[3];
} CameraPitchTuning;

void CameraPitchReceive(CameraPitchRx *rx, uint8_t byte, uint32_t now_ms);
void CameraPitchResetReference(CameraPitchReference *state, float pitch_deg);
void CameraPitchUpdateReference(CameraPitchReference *state, float pitch_deg,
                                bool fresh, bool new_frame, float error_deg, float gain);
bool CameraPitchParseTuning(const char *line, CameraPitchTuning *tuning);

#endif
