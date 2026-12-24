#include <cstdint>
#include <cstdio>
#include <cstring>

#include "remote_control_adapter.hpp"
#include "et08/et08_control_layout.h"

static unsigned failures;

#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,      \
                         #condition);                                          \
            failures++;                                                        \
        }                                                                      \
    } while (false)

class FakeBackend final {
public:
    struct Config {
        bool succeed;
    };

    bool init(const Config &config)
    {
        return config.succeed;
    }

    void read(RemoteControlState &state) const
    {
        state = next;
    }

    static RemoteControlState next;
};

RemoteControlState FakeBackend::next;

static RemoteControlState ValidState(void)
{
    RemoteControlState state{};
    state.type = REMOTE_CONTROL_TYPE_ET08;
    state.link_online = 1U;
    state.data_valid = 1U;
    state.switch_valid_mask = 1UL;
    state.switches[0] = REMOTE_SWITCH_DOWN;
    state.buttons_supported = REMOTE_BUTTON_TRIGGER;
    return state;
}

static void TestEdgesAndReconnectBaseline(void)
{
    rm::remote::RemoteControlAdapter<FakeBackend> adapter;
    RemoteControlState output{};

    CHECK(adapter.init({true}));
    CHECK(adapter.initialized());

    FakeBackend::next = ValidState();
    FakeBackend::next.keys_down = 1UL << 2U;
    CHECK(adapter.read(10U, output));
    CHECK(output.sample_sequence == 1U);
    CHECK(output.sample_time_ms == 10U);
    CHECK(output.keys_pressed == 0U);
    CHECK(output.keys_released == 0U);
    CHECK(output.switch_changed_mask == 0U);

    FakeBackend::next.switches[0] = REMOTE_SWITCH_UP;
    FakeBackend::next.keys_down = 1UL << 5U;
    FakeBackend::next.buttons_down = REMOTE_BUTTON_TRIGGER;
    CHECK(adapter.read(20U, output));
    CHECK(output.sample_sequence == 2U);
    CHECK(output.switch_changed_mask == 1UL);
    CHECK(output.keys_pressed == (1UL << 5U));
    CHECK(output.keys_released == (1UL << 2U));
    CHECK(output.buttons_pressed == REMOTE_BUTTON_TRIGGER);
    CHECK(output.buttons_released == 0U);

    FakeBackend::next.data_valid = 0U;
    FakeBackend::next.link_online = 0U;
    CHECK(!adapter.read(30U, output));
    CHECK(output.sample_sequence == 3U);

    /* 重连首帧只建立基线，不把断线期间的位置变化伪造成按键沿。 */
    FakeBackend::next = ValidState();
    FakeBackend::next.switches[0] = REMOTE_SWITCH_UP;
    FakeBackend::next.buttons_down = REMOTE_BUTTON_TRIGGER;
    CHECK(adapter.read(40U, output));
    CHECK(output.sample_sequence == 4U);
    CHECK(output.switch_changed_mask == 0U);
    CHECK(output.buttons_pressed == 0U);
    CHECK(output.buttons_released == 0U);
}

static void TestFailedInitializationStaysSafe(void)
{
    rm::remote::RemoteControlAdapter<FakeBackend> adapter;
    RemoteControlState output;

    std::memset(&output, 0xA5, sizeof(output));
    CHECK(!adapter.init({false}));
    CHECK(!adapter.initialized());
    CHECK(!adapter.read(100U, output));
    CHECK(output.type == REMOTE_CONTROL_TYPE_NONE);
    CHECK(output.link_online == 0U);
    CHECK(output.data_valid == 0U);
    CHECK(output.sample_sequence == 0U);
}

static void SetEt08SwitchFrame(Et08SdScDebounce &debounce,
                              uint8_t sa_sb, uint8_t sd_sc, uint32_t now_ms)
{
    FakeBackend::next = ValidState();
    FakeBackend::next.switch_valid_mask = 0x03U; // SA/SB valid immediately
    FakeBackend::next.switches[ET08_CONTROL_SWITCH_SA] = ET08_ControlDecodeUpperSwitch(sa_sb);
    FakeBackend::next.switches[ET08_CONTROL_SWITCH_SB] = ET08_ControlDecodeLowerSwitch(sa_sb);
    const uint8_t committed = ET08_ControlDebounceSdSc(&debounce, sd_sc, now_ms);
    FakeBackend::next.switches[ET08_CONTROL_SWITCH_SC] = ET08_ControlDecodeLowerSwitch(committed);
    FakeBackend::next.switches[ET08_CONTROL_SWITCH_SD] = ET08_ControlDecodeUpperSwitch(committed);
    if (committed <= 5U) {
        FakeBackend::next.switch_valid_mask |= 0x0CU;
    }
}

static void TestSdScCommitEdgesAndImmediateSa(void)
{
    rm::remote::RemoteControlAdapter<FakeBackend> adapter;
    Et08SdScDebounce debounce{};
    RemoteControlState output{};
    const uint32_t sa_bit = 1UL << ET08_CONTROL_SWITCH_SA;
    const uint32_t sd_bit = 1UL << ET08_CONTROL_SWITCH_SD;
    CHECK(adapter.init({true}));
    SetEt08SwitchFrame(debounce, 0U, 1U, 0U);
    CHECK(adapter.read(0U, output));
    CHECK(output.switch_changed_mask == 0U);
    const uint8_t raw[] = {2U, 3U, 4U, 4U, 4U};
    const uint32_t times[] = {14U, 28U, 42U, 70U, 86U};
    for (unsigned i = 0U; i < sizeof(raw) / sizeof(raw[0]); ++i) {
        // SA DOWN in the 42ms frame must pass immediately during SD slew.
        SetEt08SwitchFrame(debounce, i < 2U ? 0U : 3U, raw[i], times[i]);
        CHECK(adapter.read(times[i], output));
        CHECK(output.switch_changed_mask == (i == 2U ? sa_bit : 0U));
        CHECK(output.switches[ET08_CONTROL_SWITCH_SA] ==
              (i < 2U ? REMOTE_SWITCH_UP : REMOTE_SWITCH_DOWN));
        CHECK(output.switches[ET08_CONTROL_SWITCH_SC] == REMOTE_SWITCH_MIDDLE);
        CHECK(output.switches[ET08_CONTROL_SWITCH_SD] == REMOTE_SWITCH_UP);
    }
    SetEt08SwitchFrame(debounce, 3U, 4U, 87U);
    CHECK(adapter.read(87U, output));
    CHECK(output.switch_changed_mask == sd_bit);
    CHECK(output.switches[ET08_CONTROL_SWITCH_SC] == REMOTE_SWITCH_MIDDLE);
    CHECK(output.switches[ET08_CONTROL_SWITCH_SD] == REMOTE_SWITCH_DOWN);
    CHECK(adapter.read(88U, output));
    CHECK(output.switch_changed_mask == 0U); // one edge per committed change

    // The same rule applies in reverse: exactly one SD edge, no SC edges.
    SetEt08SwitchFrame(debounce, 3U, 3U, 100U);
    CHECK(adapter.read(100U, output) && output.switch_changed_mask == 0U);
    SetEt08SwitchFrame(debounce, 3U, 2U, 114U);
    CHECK(adapter.read(114U, output) && output.switch_changed_mask == 0U);
    SetEt08SwitchFrame(debounce, 3U, 1U, 128U);
    CHECK(adapter.read(128U, output) && output.switch_changed_mask == 0U);
    SetEt08SwitchFrame(debounce, 3U, 1U, 173U);
    CHECK(adapter.read(173U, output) && output.switch_changed_mask == sd_bit);

    FakeBackend::next = RemoteControlState{};
    CHECK(!adapter.read(180U, output));
    ET08_ControlResetSdScDebounce(&debounce);
    SetEt08SwitchFrame(debounce, 3U, 4U, 181U);
    CHECK(adapter.read(181U, output));
    CHECK(output.switches[ET08_CONTROL_SWITCH_SD] == REMOTE_SWITCH_DOWN);
    CHECK(output.switch_changed_mask == 0U); // reconnect only establishes baseline
}

static void TestSdScDeadZoneAndFaultEdges(void)
{
    rm::remote::RemoteControlAdapter<FakeBackend> adapter;
    Et08SdScDebounce debounce{};
    RemoteControlState output{};
    const uint32_t sd_bit = 1UL << ET08_CONTROL_SWITCH_SD;
    const uint32_t sd_sc_bits = sd_bit | (1UL << ET08_CONTROL_SWITCH_SC);
    CHECK(adapter.init({true}));
    SetEt08SwitchFrame(debounce, 0U, 0xFFU, 0U);
    CHECK(adapter.read(0U, output));
    CHECK((output.switch_valid_mask & sd_sc_bits) == 0U);
    CHECK(output.switches[ET08_CONTROL_SWITCH_SD] == REMOTE_SWITCH_INVALID);
    CHECK(!debounce.initialized);

    SetEt08SwitchFrame(debounce, 0U, 1U, 1U);
    CHECK(adapter.read(1U, output) && output.switch_changed_mask == 0U);
    const uint8_t raw[] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 4U, 4U, 4U};
    const uint32_t times[] = {14U, 28U, 42U, 56U, 73U, 74U, 118U, 119U};
    for (unsigned i = 0U; i < sizeof(raw) / sizeof(raw[0]); ++i) {
        SetEt08SwitchFrame(debounce, 0U, raw[i], times[i]);
        CHECK(adapter.read(times[i], output));
        CHECK((output.switch_valid_mask & sd_sc_bits) == sd_sc_bits);
        CHECK(output.switches[ET08_CONTROL_SWITCH_SC] == REMOTE_SWITCH_MIDDLE);
        CHECK(output.switches[ET08_CONTROL_SWITCH_SD] ==
              (i == 7U ? REMOTE_SWITCH_DOWN : REMOTE_SWITCH_UP));
        CHECK(output.switch_changed_mask == (i == 7U ? sd_bit : 0U));
    }
    CHECK(adapter.read(120U, output) && output.switch_changed_mask == 0U);

    SetEt08SwitchFrame(debounce, 0U, 0xFFU, 130U);
    CHECK(adapter.read(130U, output) && output.switches[ET08_CONTROL_SWITCH_SD] == REMOTE_SWITCH_DOWN);
    SetEt08SwitchFrame(debounce, 0U, 0xFFU, 229U);
    CHECK(adapter.read(229U, output) && output.switches[ET08_CONTROL_SWITCH_SD] == REMOTE_SWITCH_DOWN);
    SetEt08SwitchFrame(debounce, 0U, 0xFFU, 230U);
    CHECK(adapter.read(230U, output));
    CHECK(!debounce.initialized && (output.switch_valid_mask & sd_sc_bits) == 0U);
    CHECK(output.switches[ET08_CONTROL_SWITCH_SC] == REMOTE_SWITCH_INVALID);
    CHECK(output.switches[ET08_CONTROL_SWITCH_SD] == REMOTE_SWITCH_INVALID);
    CHECK(output.switch_changed_mask == 0U);

    FakeBackend::next = RemoteControlState{};
    CHECK(!adapter.read(240U, output));
    ET08_ControlResetSdScDebounce(&debounce);
    SetEt08SwitchFrame(debounce, 0U, 0xFFU, 241U);
    CHECK(adapter.read(241U, output));
    CHECK(!debounce.initialized && (output.switch_valid_mask & sd_sc_bits) == 0U);
    SetEt08SwitchFrame(debounce, 0U, 1U, 242U);
    CHECK(adapter.read(242U, output));
    CHECK(output.switches[ET08_CONTROL_SWITCH_SD] == REMOTE_SWITCH_UP);
    CHECK(output.switch_changed_mask == 0U); // first valid level establishes baseline
}

int main()
{
    TestSdScDeadZoneAndFaultEdges();
    TestSdScCommitEdgesAndImmediateSa();
    TestEdgesAndReconnectBaseline();
    TestFailedInitializationStaysSafe();

    if (failures != 0U) {
        std::fprintf(stderr, "%u remote-adapter checks failed\n", failures);
        return 1;
    }
    std::puts("remote-adapter checks passed");
    return 0;
}
