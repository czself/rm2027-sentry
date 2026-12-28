#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp_usart.h"
#include "crc_ref.h"
#include "daemon.h"
#include "referee.h"
#include "rm_referee.h"
#include "robot_config.h"
#include "sentinel_referee.h"

#define CHECK(v) do { if (!(v)) { \
    fprintf(stderr, "%s:%d (REFEREE_ENABLE=%d): %s\n", \
            __FILE__, __LINE__, REFEREE_ENABLE, #v); exit(1); \
} } while (0)

static uint32_t now_ms;
static USARTInstance endpoint;
static unsigned registrations;
UART_HandleTypeDef huart1;

uint32_t RmTime_NowMs(void) { return now_ms; }

USARTInstance *USARTRegister(const USART_Init_Config_s *config)
{
    CHECK(config != NULL && config->module_callback != NULL);
    CHECK(config->usart_handle == &REFEREE_UART);
    CHECK(config->recv_buff_size <= sizeof(endpoint.recv_buff));
    memset(&endpoint, 0, sizeof(endpoint));
    endpoint.usart_handle = config->usart_handle;
    endpoint.module_callback = config->module_callback;
    endpoint.recv_buff_size = config->recv_buff_size;
    ++registrations;
    return &endpoint;
}

uint8_t USARTServiceInit(USARTInstance *instance)
{
    return instance == &endpoint;
}

uint8_t USARTSend(USARTInstance *instance, uint8_t *data, uint16_t size,
                  USART_TRANSFER_MODE mode)
{
    (void)data;
    (void)size;
    (void)mode;
    return instance == &endpoint;
}

static void Reset(uint32_t tick)
{
    now_ms = tick;
    DaemonServiceInit();
    MinimalReferee_Init();
    MinimalReferee_Update();
}

static void CheckOfflineSnapshot(void)
{
    RefereeCombatSnapshot snapshot;
    memset(&snapshot, 0xa5, sizeof(snapshot));
    CHECK(!SentinelReferee_GetCombatSnapshot(&snapshot, now_ms));
    CHECK(!snapshot.online && !snapshot.pellet_speed_valid);
    CHECK(snapshot.timestamp_ms == 0U && snapshot.pellet_speed_timestamp_ms == 0U);
    CHECK(snapshot.robot_id == 0U && snapshot.rival_color == 0U);
    CHECK(snapshot.pellet_speed_mps == 0.0f);
    CHECK(snapshot.heat_limit == 0.0f && snapshot.heat_current == 0.0f);
    CHECK(snapshot.pellet_remaining == 0U && !snapshot.allow_deliver);
    CHECK(!snapshot.sentry_info_valid && snapshot.sentry_info_bits == 0U);
}

static void TestOfflineBench(void)
{
    const unsigned before = registrations;
    Reset(0U);
    CHECK(registrations == before + (REFEREE_ENABLE ? 1U : 0U));
    CHECK(!SentinelReferee_GetCombatSnapshot(NULL, now_ms));
    CHECK(REFEREE_RX_STALE_MS == SENTINEL_REFEREE_STALE_MS);
    CHECK(SENTINEL_REQUIRE_REFEREE == 0U && SENTINEL_AUTO_DELIVER_ENABLED == 0U);
    CHECK(SENTINEL_FALLBACK_PELLET_SPEED_MPS == 19.8f);

    const uint32_t ticks[] = {0U, SENTINEL_REFEREE_STALE_MS,
                             SENTINEL_REFEREE_STALE_MS + 1U, UINT32_MAX, 0U};
    for (size_t i = 0U; i < sizeof(ticks) / sizeof(ticks[0]); ++i) {
        now_ms = ticks[i];
        MinimalReferee_Update();
        const MinimalRefereeData_t *data = MinimalReferee_GetData();
        const MinimalRefereeFreshness *fresh = MinimalReferee_GetFreshness();
        CHECK(data->online == 0U && data->robot_id == 0U);
        CHECK(data->deliver_initial_speed == 0.0f);
        CHECK(fresh->rx_received == 0U && fresh->shoot_received == 0U);
        CHECK(fresh->last_rx_ms == 0U && fresh->last_shoot_ms == 0U);
        CheckOfflineSnapshot();
        /* Offline permits the existing manual bench path. The snapshot has no
         * combat authorization, and automatic delivery remains disabled. */
        CHECK(MinimalReferee_AllowChassis() == 1U);
        CHECK(MinimalReferee_AllowShoot() == 1U);
        CHECK(MinimalReferee_AllowLoader() == 1U);
        CHECK(MinimalReferee_ChassisScale() == 1.0f);
        CHECK(MinimalReferee_FrictionSpeedScale() == 1.0f);
    }
}

#if REFEREE_ENABLE
_Static_assert(sizeof(ext_game_robot_state_t) == LEN_game_robot_state, "status wire size");
_Static_assert(sizeof(ext_power_heat_data_t) == LEN_power_heat_data, "heat wire size");
_Static_assert(sizeof(ext_pellet_allowance_t) == LEN_pellet_allowance, "allowance wire size");
_Static_assert(sizeof(ext_deliver_data_t) == LEN_deliver_data, "shoot wire size");

static uint16_t MakeFrame(uint8_t *frame, uint16_t command,
                          const void *payload, uint16_t size)
{
    const uint16_t length = LEN_HEADER + LEN_CMDID + size + LEN_TAIL;
    CHECK(length <= endpoint.recv_buff_size);
    memset(frame, 0, length);
    frame[0] = REFEREE_SOF;
    frame[1] = (uint8_t)size;
    frame[2] = (uint8_t)(size >> 8U);
    Append_CRC8_Check_Sum(frame, LEN_HEADER);
    frame[CMD_ID_Offset] = (uint8_t)command;
    frame[CMD_ID_Offset + 1U] = (uint8_t)(command >> 8U);
    memcpy(frame + DATA_Offset, payload, size);
    Append_CRC16_Check_Sum(frame, length);
    return length;
}

static void Receive(const uint8_t *frame, uint16_t size)
{
    CHECK(size <= endpoint.recv_buff_size);
    CHECK(endpoint.module_callback != NULL);
    memcpy(endpoint.recv_buff, frame, size);
    endpoint.recv_len = size;
    endpoint.module_callback();
}

static void Send(uint16_t command, const void *payload, uint16_t size)
{
    uint8_t frame[USART_RX_BUFFER_CAPACITY];
    const uint16_t length = MakeFrame(frame, command, payload, size);
    Receive(frame, length);
}

static void Status(uint8_t robot_id, bool allow_output)
{
    const ext_game_robot_state_t state = {
        .robot_id = robot_id, .delivery_tube_heat_limit = 200U,
        .chassis_power_limit = 100U,
        .power_management_chassis_output = allow_output,
        .power_management_delivery_output = allow_output,
    };
    Send(ID_game_robot_state, &state, sizeof(state));
}

static void Shoot(float speed)
{
    const ext_deliver_data_t shoot = {
        .pellet_type = 1U, .delivery_number = 1U,
        .launching_frequency = 10U, .initial_speed = speed,
    };
    Send(ID_deliver_data, &shoot, sizeof(shoot));
}

static RefereeCombatSnapshot Combat(void)
{
    RefereeCombatSnapshot snapshot;
    MinimalReferee_Update();
    CHECK(SentinelReferee_GetCombatSnapshot(&snapshot, now_ms));
    CHECK(snapshot.online && MinimalReferee_GetData()->online == 1U);
    return snapshot;
}

static void TestFreshnessAndUnplug(void)
{
    Reset(0U);
    Status(7U, true);
    RefereeCombatSnapshot snapshot = Combat();
    CHECK(!snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 0.0f);
    Shoot(25.0f); /* Tick zero is a valid receipt, not a "never received" marker. */
    snapshot = Combat();
    CHECK(snapshot.robot_id == 7U && snapshot.rival_color == 1U);
    CHECK(snapshot.timestamp_ms == 0U && snapshot.pellet_speed_timestamp_ms == 0U);
    CHECK(snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 25.0f);
    CHECK(snapshot.allow_deliver && snapshot.heat_limit == 200.0f);
    CHECK(MinimalReferee_GetFreshness()->shoot_received == 1U);

    now_ms = SENTINEL_REFEREE_STALE_MS;
    snapshot = Combat();
    CHECK(snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 25.0f);
    CHECK(snapshot.timestamp_ms == 0U && snapshot.pellet_speed_timestamp_ms == 0U);
    ++now_ms;
    /* The adapter must reject stale data even before the next poll updates
     * MinimalReferee's cached online flag. Polling cannot refresh receipt time. */
    CHECK(MinimalReferee_GetData()->online == 1U);
    CheckOfflineSnapshot();
    MinimalReferee_Update();
    CHECK(MinimalReferee_GetData()->online == 0U);
    CHECK(MinimalReferee_GetFreshness()->last_rx_ms == 0U);
    CHECK(MinimalReferee_GetFreshness()->last_shoot_ms == 0U);
    CHECK(MinimalReferee_AllowLoader() == 1U);
    CheckOfflineSnapshot();

    Status(107U, false); /* Reconnection alone cannot revive the old speed. */
    snapshot = Combat();
    CHECK(snapshot.robot_id == 107U && snapshot.rival_color == 0U);
    CHECK(!snapshot.allow_deliver && !snapshot.pellet_speed_valid);
    CHECK(snapshot.pellet_speed_mps == 0.0f);
    CHECK(MinimalReferee_AllowChassis() == 0U);
    CHECK(MinimalReferee_AllowLoader() == 0U);
    now_ms = 1000U;
    Shoot(27.5f);
    now_ms = 1100U;
    snapshot = Combat();
    CHECK(snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 27.5f);
    CHECK(snapshot.timestamp_ms == 1000U && snapshot.pellet_speed_timestamp_ms == 1000U);

    Reset(now_ms); /* A reinitialization must clear retained data and flags. */
    CheckOfflineSnapshot();
    CHECK(MinimalReferee_GetData()->deliver_initial_speed == 0.0f);
    CHECK(MinimalReferee_GetFreshness()->shoot_received == 0U);
}

static void TestNonShootPackets(void)
{
    const uint32_t origin = 100U;
    Reset(origin);
    Status(7U, true);
    Shoot(26.0f);
    const uint32_t ages[] = {1U, SENTINEL_REFEREE_STALE_MS - 1U,
        SENTINEL_REFEREE_STALE_MS, SENTINEL_REFEREE_STALE_MS + 1U,
        2U * SENTINEL_REFEREE_STALE_MS};
    for (size_t i = 0U; i < sizeof(ages) / sizeof(ages[0]); ++i) {
        now_ms = origin + ages[i];
        Status(7U, true);
        const ext_power_heat_data_t heat = {.delivery_17mm_tube_heat = 50U};
        const ext_pellet_allowance_t allowance = {.pellet_allowance_17mm = 30U};
        Send(ID_power_heat_data, &heat, sizeof(heat));
        Send(ID_pellet_allowance, &allowance, sizeof(allowance));
        const RefereeCombatSnapshot snapshot = Combat();
        const bool speed_fresh = ages[i] <= SENTINEL_REFEREE_STALE_MS;
        CHECK(snapshot.timestamp_ms == now_ms);
        CHECK(snapshot.pellet_speed_timestamp_ms == origin);
        CHECK(snapshot.pellet_speed_valid == speed_fresh);
        CHECK(snapshot.pellet_speed_mps == (speed_fresh ? 26.0f : 0.0f));
        CHECK(snapshot.heat_current == 50.0f && snapshot.pellet_remaining == 30U);
        CHECK(MinimalReferee_GetFreshness()->last_shoot_ms == origin);
        CHECK(MinimalReferee_AllowLoader() == 1U);
    }
}

static void TestInvalidPacketsAndSpeedBounds(void)
{
    Reset(10U);
    Status(7U, true);
    Shoot(20.0f);
    const float invalid[] = {NAN, INFINITY, -INFINITY, -1.0f, 0.0f, 4.99f, 100.01f};
    for (size_t i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        now_ms = 20U + (uint32_t)i;
        Shoot(invalid[i]);
        const RefereeCombatSnapshot snapshot = Combat();
        CHECK(snapshot.timestamp_ms == now_ms); /* Valid wire frame, invalid speed. */
        CHECK(snapshot.pellet_speed_timestamp_ms == 10U);
        CHECK(snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 20.0f);
    }
    now_ms = 10U + SENTINEL_REFEREE_STALE_MS + 1U;
    Shoot(NAN);
    RefereeCombatSnapshot snapshot = Combat();
    CHECK(!snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 0.0f);
    CHECK(snapshot.pellet_speed_timestamp_ms == 10U);

    const uint32_t last_rx = now_ms;
    const ext_deliver_data_t shoot = {.initial_speed = 30.0f};
    uint8_t frame[USART_RX_BUFFER_CAPACITY];
    ++now_ms;
    uint16_t length = MakeFrame(frame, ID_deliver_data, &shoot, sizeof(shoot));
    frame[LEN_HEADER - 1U] ^= 1U;
    Append_CRC16_Check_Sum(frame, length); /* Isolate the header CRC8 rejection. */
    Receive(frame, length);
    length = MakeFrame(frame, ID_deliver_data, &shoot, sizeof(shoot));
    frame[length - 1U] ^= 1U;
    Receive(frame, length); /* Bad frame CRC16. */
    length = MakeFrame(frame, ID_deliver_data, &shoot, sizeof(shoot));
    Receive(frame, 2U);
    Receive(frame, length - 1U); /* Declared frame extends beyond received bytes. */
    length = MakeFrame(frame, ID_deliver_data, &shoot, LEN_deliver_data - 1U);
    Receive(frame, length); /* CRC-correct but wrong payload length. */
    snapshot = Combat();
    CHECK(snapshot.timestamp_ms == last_rx);
    CHECK(snapshot.pellet_speed_timestamp_ms == 10U);
    CHECK(!snapshot.pellet_speed_valid);
    CHECK(MinimalReferee_GetData()->deliver_initial_speed == 20.0f);

    const float bounds[] = {5.0f, 100.0f};
    for (size_t i = 0U; i < sizeof(bounds) / sizeof(bounds[0]); ++i) {
        ++now_ms;
        Shoot(bounds[i]);
        snapshot = Combat();
        CHECK(snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == bounds[i]);
        CHECK(snapshot.pellet_speed_timestamp_ms == now_ms);
    }
}

static void TestTickWrap(void)
{
    const uint32_t origin = UINT32_MAX - 200U;
    Reset(origin);
    Status(7U, true);
    Shoot(24.0f);
    now_ms = origin + SENTINEL_REFEREE_STALE_MS;
    RefereeCombatSnapshot snapshot = Combat();
    CHECK(snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 24.0f);
    CHECK(snapshot.timestamp_ms == origin && snapshot.pellet_speed_timestamp_ms == origin);
    ++now_ms;
    CheckOfflineSnapshot();
    Status(7U, true);
    snapshot = Combat();
    CHECK(!snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 0.0f);
    CHECK(snapshot.pellet_speed_timestamp_ms == origin);
    Shoot(23.0f);
    snapshot = Combat();
    CHECK(snapshot.pellet_speed_valid && snapshot.pellet_speed_mps == 23.0f);
    CHECK(snapshot.pellet_speed_timestamp_ms == now_ms);
}
#endif

int main(void)
{
    TestOfflineBench();
#if REFEREE_ENABLE
    TestFreshnessAndUnplug();
    TestNonShootPackets();
    TestInvalidPacketsAndSpeedBounds();
    TestTickWrap();
    puts("PASS: referee RX/shoot age isolation, 500/501 ms, offline/reconnect, CRC/length/speed bounds, tick wrap");
#else
    puts("PASS: referee-disabled bench fallback, no UART registration or combat authorization");
#endif
    return 0;
}
