#ifndef ROBOT_TUNING_TELEMETRY_H
#define ROBOT_TUNING_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* At 115200 8N1, one 30 ms poll receives at most 346 B (<512 B).
 * The ring covers ~44.4 ms at full RX rate: ~14.4 ms margin beyond a 30 ms
 * poll, including scheduling/copy/parse delays. It cannot hold two 30 ms
 * intervals; RxDrain discards partial commands and resynchronizes on overrun. */
#define TUNING_RX_DMA_SIZE 512U
#define TUNING_CMD_LINE_MAX 64U
/* AXIS P/Y/L keep one identical JustFloat payload size (plus 4-byte tail). */
#define TUNING_CHANNEL_COUNT 54U

typedef enum {
    TUNING_AXIS_PITCH = 0,
    TUNING_AXIS_YAW = 1,
    TUNING_AXIS_LOADER = 2,
} TuningTelemetryAxis;

typedef struct {
    uint32_t consumed;
    uint16_t length;
    bool discarding;
    char line[TUNING_CMD_LINE_MAX];
} TuningTelemetryRx;

/** Drain a DMA snapshot in order. The two byte counts bracket the copy.
 * Zero-initialize rx. Each line is valid only during its callback. */
void TuningTelemetry_RxDrain(TuningTelemetryRx *rx,
                             const uint8_t ring[TUNING_RX_DMA_SIZE],
                             uint32_t before, uint32_t after,
                             void (*on_line)(const char *));

/** Match exactly one FS line with no arguments or surrounding whitespace. */
bool TuningTelemetry_IsBenchSingleShotCommand(const char *line);

/** Match exactly one FIRE line with no arguments or surrounding whitespace. */
bool TuningTelemetry_ParseFireCommand(const char *line);

/** Parse only AF <0|1>, allowing surrounding argument whitespace. */
bool TuningTelemetry_ParseAutoFireCommand(const char *line, bool *enabled);

/** VF <finite gain>, range [0,2], with no heap/stdio parser dependencies. */
bool TuningTelemetry_ParseVisionSpeedFfCommand(const char *line, float *gain);

/** Exact AXIS P/Y/L commands; invalid input leaves the axis unchanged. */
bool TuningTelemetry_ParseAxisCommand(const char *line, TuningTelemetryAxis *axis);

/** Initialize the dedicated tuning UART without enabling generic logs. */
bool TuningTelemetry_Init(void);

/** Build and start one non-blocking VOFA+ JustFloat DMA frame. */
void TuningTelemetry_Publish(uint32_t now_ms);

/* Fill one self-contained field set and return its actual channel count. */
uint16_t TuningTelemetry_GetYawChannels(float channels[]);
uint16_t TuningTelemetry_GetPitchChannels(float channels[]);
/** Pitch channels + PID gains/trims + RC status and inputs (54 floats). */
uint16_t TuningTelemetry_GetPitchTuningChannels(float channels[]);
/** Loader + both friction motors + deliver state + shared RC/safety (54 floats). */
uint16_t TuningTelemetry_GetDeliverTuningChannels(float channels[]);
uint16_t TuningTelemetry_GetLoaderChannels(float channels[]);
uint16_t TuningTelemetry_GetFrictionLeftChannels(float channels[]);
uint16_t TuningTelemetry_GetFrictionRightChannels(float channels[]);
uint16_t TuningTelemetry_GetShootStateChannels(float channels[]);

uint32_t TuningTelemetry_GetSentCount(void);
uint32_t TuningTelemetry_GetDroppedCount(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_TUNING_TELEMETRY_H */
