#include "tuning_telemetry.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do {                                                      \
    if (!(expr)) {                                                            \
        fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr);            \
        exit(EXIT_FAILURE);                                                   \
    }                                                                         \
} while (0)

static TuningTelemetryRx rx;
static uint8_t ring[TUNING_RX_DMA_SIZE];
static uint32_t produced;
static char lines[8][TUNING_CMD_LINE_MAX];
static size_t count;

_Static_assert(TUNING_CHANNEL_COUNT == 54U,
               "AXIS P/Y/L must keep the 54-float JustFloat payload");

static void Capture(const char *line)
{
    CHECK(count < sizeof(lines) / sizeof(lines[0]));
    CHECK(memchr(line, '\0', TUNING_CMD_LINE_MAX) != NULL);
    strcpy(lines[count++], line);
}

static void Reset(uint32_t start)
{
    rx = (TuningTelemetryRx){.consumed = start};
    produced = start;
    count = 0U;
    memset(ring, 0, sizeof(ring));
}

static void WriteBytes(const char *data, size_t length)
{
    for (size_t i = 0U; i < length; ++i) {
        ring[produced++ % sizeof(ring)] = (uint8_t)data[i];
    }
}

static void Poll(void)
{
    TuningTelemetry_RxDrain(&rx, ring, produced, produced, Capture);
    CHECK(rx.consumed == produced);
}

static void TestLines(void)
{
    Reset(0U);
    WriteBytes("\r\nABC", 5U);
    Poll();
    CHECK(count == 0U);
    const char rest[] = " 1\r\nB\n\nC\rD";
    WriteBytes(rest, sizeof(rest) - 1U);
    Poll();
    Poll();
    CHECK(count == 3U);
    CHECK(strcmp(lines[0], "ABC 1") == 0);
    CHECK(strcmp(lines[1], "B") == 0);
    CHECK(strcmp(lines[2], "C") == 0);
    WriteBytes("E\r", 2U);
    Poll();
    WriteBytes("\n", 1U);
    Poll();
    CHECK(count == 4U && strcmp(lines[3], "DE") == 0);
}

static void TestLineLimits(void)
{
    char longest[TUNING_CMD_LINE_MAX];
    memset(longest, 'x', sizeof(longest) - 1U);
    longest[sizeof(longest) - 1U] = '\0';

    Reset(0U);
    WriteBytes(longest, strlen(longest));
    WriteBytes("\n", 1U);
    WriteBytes(longest, strlen(longest));
    WriteBytes("!", 1U);
    Poll();
    CHECK(count == 1U && strcmp(lines[0], longest) == 0);
    const char rest[] = "suffix\r\nbad\0tail\nOK\n";
    WriteBytes(rest, sizeof(rest) - 1U);
    Poll();
    CHECK(count == 2U && strcmp(lines[1], "OK") == 0);
}

static void TestWrap(void)
{
    Reset(TUNING_RX_DMA_SIZE - 3U);
    WriteBytes("A\nBC\rD\n", 7U);
    Poll();
    CHECK(count == 3U);
    CHECK(strcmp(lines[0], "A") == 0);
    CHECK(strcmp(lines[1], "BC") == 0);
    CHECK(strcmp(lines[2], "D") == 0);

    Reset(UINT32_MAX - 1U);
    WriteBytes("XY", 2U);
    Poll();
    CHECK(count == 0U);
    WriteBytes("Z\n", 2U);
    Poll();
    CHECK(count == 1U && strcmp(lines[0], "XYZ") == 0);

    Reset(0U);
    memset(ring, '\n', sizeof(ring));
    ring[0] = 'A';
    ring[sizeof(ring) - 2U] = 'B';
    produced = sizeof(ring);
    Poll();
    Poll();
    CHECK(count == 2U);
    CHECK(strcmp(lines[0], "A") == 0 && strcmp(lines[1], "B") == 0);
}

static void TestOverrun(void)
{
    Reset(0U);
    WriteBytes("partial", 7U);
    Poll();
    produced += 2U * TUNING_RX_DMA_SIZE;
    memset(ring, '\n', sizeof(ring));
    WriteBytes("tail\nOK\n", 8U);
    /* Oldest intact byte starts in the middle of a lost line. */
    ring[produced % sizeof(ring)] = 'X';
    Poll();
    CHECK(count == 2U);
    CHECK(strcmp(lines[0], "tail") == 0 && strcmp(lines[1], "OK") == 0);

    Reset(0U);
    memset(ring, '\n', sizeof(ring));
    memcpy(ring, "BAD\nOK\n", 7U);
    /* DMA overwrote the first byte during the copy. The new byte is deferred. */
    produced = sizeof(ring);
    TuningTelemetry_RxDrain(&rx, ring, produced, produced + 1U, Capture);
    CHECK(count == 1U && strcmp(lines[0], "OK") == 0);
    WriteBytes("Q\n", 2U);
    Poll();
    CHECK(count == 2U && strcmp(lines[1], "Q") == 0);

    /* A full lap during the copy invalidates the entire snapshot. */
    Reset(0U);
    WriteBytes("old\n", 4U);
    TuningTelemetry_RxDrain(&rx, ring, produced, produced + sizeof(ring), Capture);
    CHECK(count == 0U);
    memset(ring, '\n', sizeof(ring));
    memcpy(ring + produced, "lost\nnew\n", 9U);
    produced += sizeof(ring);
    Poll();
    CHECK(count == 1U && strcmp(lines[0], "new") == 0);
}

static void TestBenchSingleShotCommand(void)
{
    CHECK(TuningTelemetry_IsBenchSingleShotCommand("FS"));
    CHECK(!TuningTelemetry_IsBenchSingleShotCommand("FS 1"));
    CHECK(!TuningTelemetry_IsBenchSingleShotCommand("FS "));
    CHECK(!TuningTelemetry_IsBenchSingleShotCommand("F"));
    CHECK(!TuningTelemetry_IsBenchSingleShotCommand(""));
    CHECK(!TuningTelemetry_IsBenchSingleShotCommand(NULL));
}

static void TestFireCommand(void)
{
    const char *invalid[] = {"", "FIR", "FIRE1", "FIRE 1", "FIRE ", " FIRE",
                             "FIRE\t", "fire", "AF 1"};
    CHECK(!TuningTelemetry_ParseFireCommand(NULL));
    for (size_t i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        CHECK(!TuningTelemetry_ParseFireCommand(invalid[i]));
    }

    Reset(0U);
    WriteBytes("FI", 2U);
    Poll();
    CHECK(count == 0U);
    const char rest[] = "RE\r\nFIRE\0 1\n";
    WriteBytes(rest, sizeof(rest) - 1U);
    Poll();
    CHECK(count == 1U && TuningTelemetry_ParseFireCommand(lines[0]));
}

static void TestAutoFireCommand(void)
{
    bool enabled = false;
    CHECK(TuningTelemetry_ParseAutoFireCommand("AF 1", &enabled) && enabled);
    CHECK(TuningTelemetry_ParseAutoFireCommand("AF 0", &enabled) && !enabled);
    CHECK(TuningTelemetry_ParseAutoFireCommand("AF\t 1 \t", &enabled) && enabled);
    const char *invalid[] = {"", "A", "AF", "AF1", "AF 2", "AF -1", "AF 0.5",
        "AF 1.0", "AF 1e0", "AF 01", "AF NaN", "AF Inf", "AF 1 extra", "AF 0 1", "AS 1"};
    for (size_t i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        enabled = false;
        CHECK(!TuningTelemetry_ParseAutoFireCommand(invalid[i], &enabled));
        CHECK(!enabled);
    }
    CHECK(!TuningTelemetry_ParseAutoFireCommand(NULL, &enabled));
    CHECK(!TuningTelemetry_ParseAutoFireCommand("AF 1", NULL));
    /* The actual DMA line parser delivers complete AF commands across polls. */
    Reset(0U);
    WriteBytes("AF ", 3U); Poll(); CHECK(count == 0U);
    WriteBytes("1\r\nAF 0\n", 8U); Poll();
    CHECK(count == 2U);
    CHECK(TuningTelemetry_ParseAutoFireCommand(lines[0], &enabled) && enabled);
    CHECK(TuningTelemetry_ParseAutoFireCommand(lines[1], &enabled) && !enabled);
}

static void TestVisionSpeedFfCommand(void)
{
    float gain = -1.0f;
    CHECK(TuningTelemetry_ParseVisionSpeedFfCommand("VF 0", &gain) && gain == 0.0f);
    CHECK(TuningTelemetry_ParseVisionSpeedFfCommand("VF 1", &gain) && gain == 1.0f);
    CHECK(TuningTelemetry_ParseVisionSpeedFfCommand("VF 2", &gain) && gain == 2.0f);
    CHECK(TuningTelemetry_ParseVisionSpeedFfCommand("VF 0.75 \t", &gain) && gain == 0.75f);
    const char *invalid[] = {"", "V", "VF", "VF1", "VF -0.1", "VF 2.01", "VF NaN",
        "VF inf", "VF 3e38", "VF 1 extra", "VF 0 1", "AF 1"};
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        gain = 0.5f;
        CHECK(!TuningTelemetry_ParseVisionSpeedFfCommand(invalid[i], &gain));
        CHECK(gain == 0.5f);
    }
    CHECK(!TuningTelemetry_ParseVisionSpeedFfCommand(NULL, &gain));
    CHECK(!TuningTelemetry_ParseVisionSpeedFfCommand("VF 1", NULL));
}

static void TestAxisCommand(void)
{
    TuningTelemetryAxis axis = TUNING_AXIS_PITCH;
    CHECK(TuningTelemetry_ParseAxisCommand("AXIS L", &axis) && axis == TUNING_AXIS_LOADER);
    CHECK(TuningTelemetry_ParseAxisCommand("AXIS Y", &axis) && axis == TUNING_AXIS_YAW);
    CHECK(TuningTelemetry_ParseAxisCommand("AXIS P", &axis) && axis == TUNING_AXIS_PITCH);
    const char *invalid[] = {"", "A", "AXIS", "AXIS ", "AXIS X", "AXIS l", "AXIS L extra",
        "AXIS L ", "AXIS LL", "AXIS\tL", "AXIS Y ", " AXIS P"};
    for (size_t i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        CHECK(!TuningTelemetry_ParseAxisCommand(invalid[i], &axis));
        CHECK(axis == TUNING_AXIS_PITCH);
    }
    CHECK(!TuningTelemetry_ParseAxisCommand(NULL, &axis));
    CHECK(!TuningTelemetry_ParseAxisCommand("AXIS L", NULL));
    /* The real DMA line parser must preserve an AXIS command across polls. */
    Reset(0U);
    WriteBytes("AXIS ", 5U); Poll(); CHECK(count == 0U);
    WriteBytes("L\r\nAXIS P\n", 10U); Poll();
    CHECK(count == 2U);
    CHECK(TuningTelemetry_ParseAxisCommand(lines[0], &axis) && axis == TUNING_AXIS_LOADER);
    CHECK(TuningTelemetry_ParseAxisCommand(lines[1], &axis) && axis == TUNING_AXIS_PITCH);
}

int main(void)
{
    TestAxisCommand();
    TestVisionSpeedFfCommand();
    TestBenchSingleShotCommand();
    TestFireCommand();
    TestAutoFireCommand();
    TestLines();
    TestLineLimits();
    TestWrap();
    TestOverrun();
    return 0;
}
