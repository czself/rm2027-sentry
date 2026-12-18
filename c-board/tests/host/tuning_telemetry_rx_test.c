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

int main(void)
{
    TestLines();
    TestLineLimits();
    TestWrap();
    TestOverrun();
    return 0;
}
