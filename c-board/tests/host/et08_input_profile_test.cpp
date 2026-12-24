#include <cmath>
#include <cstdint>
#include <cstdio>

#include "et08_control_layout.h"
#include "et08_input_profile.hpp"
#include "safety_manager.h"

static unsigned failures;

#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,      \
                         #condition);                                          \
            failures++;                                                        \
        }                                                                      \
    } while (false)

static const rm::robot::Et08InputProfileConfig kConfig = {
    50,
    660.0F,
};

static uint32_t AxisBit(RemoteControlAxisId axis)
{
    return 1UL << static_cast<uint32_t>(axis);
}

static uint32_t SwitchBit(Et08ControlSwitchId control)
{
    return 1UL << static_cast<uint32_t>(control);
}

static void SetAxis(RemoteControlState &state,
                    RemoteControlAxisId axis,
                    int16_t raw)
{
    const uint32_t index = static_cast<uint32_t>(axis);
    state.axis_raw[index] = raw;
    state.axis_normalized[index] = static_cast<float>(raw) / 660.0F;
    state.axis_valid_mask |= AxisBit(axis);
}

static RemoteControlState SafeRemote(void)
{
    RemoteControlState state{};
    state.type = REMOTE_CONTROL_TYPE_ET08;
    state.link_online = 1U;
    state.data_valid = 1U;
    state.switch_valid_mask =
        SwitchBit(ET08_CONTROL_SWITCH_SA) |
        SwitchBit(ET08_CONTROL_SWITCH_SB) |
        SwitchBit(ET08_CONTROL_SWITCH_SC) |
        SwitchBit(ET08_CONTROL_SWITCH_SD);
    state.switches[ET08_CONTROL_SWITCH_SA] = REMOTE_SWITCH_DOWN;
    state.switches[ET08_CONTROL_SWITCH_SB] = REMOTE_SWITCH_DOWN;
    state.switches[ET08_CONTROL_SWITCH_SC] = REMOTE_SWITCH_DOWN;
    state.switches[ET08_CONTROL_SWITCH_SD] = REMOTE_SWITCH_DOWN;
    SetAxis(state, REMOTE_AXIS_LEFT_X, 0);
    SetAxis(state, REMOTE_AXIS_LEFT_Y, 0);
    SetAxis(state, REMOTE_AXIS_RIGHT_X, 0);
    SetAxis(state, REMOTE_AXIS_RIGHT_Y, 0);
    return state;
}

static bool Near(float lhs, float rhs)
{
    return std::fabs(lhs - rhs) <= 0.0001F;
}

static void TestCombinedSwitchLayout(void)
{
    const RemoteControlSwitchPosition lower_expected[3] = {
        REMOTE_SWITCH_UP,
        REMOTE_SWITCH_MIDDLE,
        REMOTE_SWITCH_DOWN,
    };

    for (uint8_t state = 0U; state < 6U; ++state) {
        CHECK(ET08_ControlDecodeUpperSwitch(state) ==
              (state <= 2U ? REMOTE_SWITCH_UP : REMOTE_SWITCH_DOWN));
        CHECK(ET08_ControlDecodeLowerSwitch(state) ==
              lower_expected[state % 3U]);
    }
    CHECK(ET08_ControlDecodeUpperSwitch(6U) == REMOTE_SWITCH_INVALID);
    CHECK(ET08_ControlDecodeLowerSwitch(0xFFU) == REMOTE_SWITCH_INVALID);
}

static void TestSdScDebounce(void)
{
    Et08SdScDebounce state{};
    for (uint8_t raw = 0U; raw <= 5U; ++raw) {
        ET08_ControlResetSdScDebounce(&state);
        CHECK(ET08_ControlDebounceSdSc(&state, raw, 0U) == raw);
    }

    ET08_ControlResetSdScDebounce(&state);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 0U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, 14U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 3U, 28U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 4U, 42U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 4U, 70U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 4U, 86U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 4U, 87U) == 4U);
    CHECK(ET08_ControlDebounceSdSc(&state, 4U, 101U) == 4U);
    /* Reverse slew must not invent a different SC position either. */
    CHECK(ET08_ControlDebounceSdSc(&state, 3U, 115U) == 4U);
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, 129U) == 4U);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 143U) == 4U);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 187U) == 4U);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 188U) == 1U);

    /* A real SC DOWN still commits, exactly at the 45ms boundary. */
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, 200U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, 244U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, 245U) == 2U);

    /* Returning to the committed state cancels the pending transition. */
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 260U) == 2U);
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, 290U) == 2U);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 300U) == 2U);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 344U) == 2U);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 345U) == 1U);

    /* Offline/reset discards both the old level and any pending candidate. */
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, 360U) == 1U);
    ET08_ControlResetSdScDebounce(&state);
    CHECK(!state.initialized);
    CHECK(ET08_ControlDebounceSdSc(&state, 4U, 361U) == 4U);

    /* The frame clock may wrap while a candidate is pending. */
    ET08_ControlResetSdScDebounce(&state);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 0U) == 1U);
    const uint32_t start = UINT32_MAX - 20U;
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, start) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, start + 44U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 2U, start + 45U) == 2U);
}

/* Match the ET08 backend's decoded switch levels and validity bits. */
static Input_Data_t MapSdScForTest(uint8_t combined)
{
    RemoteControlState remote = SafeRemote();
    remote.switches[ET08_CONTROL_SWITCH_SA] = REMOTE_SWITCH_UP;
    remote.switches[ET08_CONTROL_SWITCH_SC] = ET08_ControlDecodeLowerSwitch(combined);
    remote.switches[ET08_CONTROL_SWITCH_SD] = ET08_ControlDecodeUpperSwitch(combined);
    if (combined > 5U) {
        remote.switch_valid_mask &= ~(SwitchBit(ET08_CONTROL_SWITCH_SC) |
                                      SwitchBit(ET08_CONTROL_SWITCH_SD));
    }
    Input_Data_t output{};
    CHECK(rm::robot::MapEt08Input(remote, kConfig, output) == (combined <= 5U));
    return output;
}

static void TestSdScInvalidHold(void)
{
    Et08SdScDebounce state{};
    const uint8_t invalid[] = {6U, 0xFFU};
    for (uint8_t raw : invalid) {
        ET08_ControlResetSdScDebounce(&state);
        CHECK(ET08_ControlDebounceSdSc(&state, raw, 0U) == raw);
        CHECK(!state.initialized);
        CHECK(MapSdScForTest(raw).emergency_stop == 1U);
    }
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 1U) == 1U);
    /* Real slew: invalid from t=14 until t=74, then state 4 holds for 45ms. */
    const uint8_t raw[] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 4U, 4U, 4U};
    const uint32_t times[] = {14U, 28U, 42U, 56U, 73U, 74U, 118U, 119U};
    for (unsigned i = 0U; i < sizeof(raw) / sizeof(raw[0]); ++i) {
        const uint8_t expected = i == 7U ? 4U : 1U;
        const uint8_t committed = ET08_ControlDebounceSdSc(&state, raw[i], times[i]);
        CHECK(committed == expected);
        CHECK(ET08_ControlDecodeLowerSwitch(committed) == REMOTE_SWITCH_MIDDLE);
        const Input_Data_t output = MapSdScForTest(committed);
        CHECK(output.emergency_stop == 0U && output.online == 1U);
        CHECK(output.deliver_mode == ROBOT_DELIVER_SINGLE);
        CHECK(output.deliver_trigger_down == (expected == 1U ? 1U : 0U));
    }

    CHECK(ET08_ControlDebounceSdSc(&state, 0xFFU, 130U) == 4U);
    CHECK(ET08_ControlDebounceSdSc(&state, 0xFFU, 229U) == 4U); // 99ms
    const uint8_t fault = ET08_ControlDebounceSdSc(&state, 0xFFU, 230U);
    CHECK(fault == 0xFFU && !state.initialized); // 100ms: real fault is exposed
    CHECK(ET08_ControlDecodeLowerSwitch(fault) == REMOTE_SWITCH_INVALID);
    CHECK(MapSdScForTest(fault).emergency_stop == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 0xFFU, 231U) == 0xFFU);
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, 232U) == 1U);

    ET08_ControlResetSdScDebounce(&state); // offline/reconnect has no valid baseline
    CHECK(ET08_ControlDebounceSdSc(&state, 0xFFU, 240U) == 0xFFU);
    CHECK(!state.initialized && MapSdScForTest(0xFFU).emergency_stop == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 4U, 241U) == 4U);

    ET08_ControlResetSdScDebounce(&state);
    const uint32_t start = UINT32_MAX - 30U;
    CHECK(ET08_ControlDebounceSdSc(&state, 1U, start - 1U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 0xFFU, start) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 0xFFU, start + 99U) == 1U);
    CHECK(ET08_ControlDebounceSdSc(&state, 0xFFU, start + 100U) == 0xFFU);
    CHECK(!state.initialized);
}

static void TestInvalidSnapshotFailsSafe(void)
{
    RemoteControlState state = SafeRemote();
    Input_Data_t output{};

    state.data_valid = 0U;
    CHECK(!rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.online == 0U);
    CHECK(output.data_valid == 0U);
    CHECK(output.emergency_stop == 1U);
    CHECK(Near(output.chassis_x_intent, 0.0F));

    state = SafeRemote();
    state.axis_valid_mask &= ~AxisBit(REMOTE_AXIS_RIGHT_Y);
    CHECK(!rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.emergency_stop == 1U);
}

static void TestSafeGateAndArmEdge(void)
{
    RemoteControlState state = SafeRemote();
    Input_Data_t output{};

    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.online == 1U);
    CHECK(output.emergency_stop == 0U);
    CHECK(output.operator_enable_request == 0U);
    CHECK(output.operator_safe_position == 1U);
    CHECK(output.operator_arm_event == 0U);
    CHECK(output.deliver_mode == ROBOT_DELIVER_DISABLED);

    state.switches[ET08_CONTROL_SWITCH_SB] = REMOTE_SWITCH_UP;
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.operator_safe_position == 0U);

    state = SafeRemote();
    state.switches[ET08_CONTROL_SWITCH_SA] = REMOTE_SWITCH_UP;
    state.switch_changed_mask = SwitchBit(ET08_CONTROL_SWITCH_SA);
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.operator_enable_request == 1U);
    CHECK(output.operator_arm_event == 1U);
    CHECK(output.operator_safe_position == 1U);
}

static RmSafetyInputs SafetyInputsFrom(const Input_Data_t &input)
{
    const RmSafetyInputs safety = {
        true,
        input.online != 0U,
        input.emergency_stop != 0U,
        input.operator_enable_request != 0U,
        input.operator_safe_position != 0U,
        input.operator_arm_event != 0U,
        true,
        true,
    };
    return safety;
}

static void TestUnsafeControlsCannotReuseSafeSnapshot(void)
{
    RemoteControlState state = SafeRemote();
    Input_Data_t output{};
    RmSafetyManager manager;

    RmSafety_Init(&manager);
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    RmSafetyInputs safety = SafetyInputsFrom(output);
    CHECK(RmSafety_Update(&manager, &safety));
    CHECK(manager.safe_position_seen);

    /* SA 仍在下位时进入连发并扣住扳机，必须撤销解锁资格。 */
    state.switches[ET08_CONTROL_SWITCH_SC] = REMOTE_SWITCH_UP;
    state.switches[ET08_CONTROL_SWITCH_SD] = REMOTE_SWITCH_UP;
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.operator_safe_position == 0U);
    safety = SafetyInputsFrom(output);
    (void)RmSafety_Update(&manager, &safety);
    CHECK(!manager.safe_position_seen);

    state.switches[ET08_CONTROL_SWITCH_SA] = REMOTE_SWITCH_UP;
    state.switch_changed_mask = SwitchBit(ET08_CONTROL_SWITCH_SA);
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.operator_arm_event == 1U);
    CHECK(output.deliver_mode == ROBOT_DELIVER_CONTINUOUS);
    CHECK(output.deliver_trigger_down == 1U);
    safety = SafetyInputsFrom(output);
    CHECK(RmSafety_Update(&manager, &safety));
    CHECK(manager.state == RM_SAFETY_STATE_DISARMED);
    CHECK(!RmSafety_OutputPermitted(&manager));

    /* 回到完整安全姿态并重新上拨，正常路径仍应成功解锁。 */
    state = SafeRemote();
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    safety = SafetyInputsFrom(output);
    CHECK(RmSafety_Update(&manager, &safety));
    CHECK(manager.safe_position_seen);

    state.switches[ET08_CONTROL_SWITCH_SA] = REMOTE_SWITCH_UP;
    state.switch_changed_mask = SwitchBit(ET08_CONTROL_SWITCH_SA);
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.operator_safe_position == 1U);
    safety = SafetyInputsFrom(output);
    CHECK(RmSafety_Update(&manager, &safety));
    CHECK(manager.state == RM_SAFETY_STATE_ACTIVE);
    CHECK(RmSafety_OutputPermitted(&manager));
}

static void TestModeAndMotionMapping(void)
{
    RemoteControlState state = SafeRemote();
    Input_Data_t output{};

    state.switches[ET08_CONTROL_SWITCH_SA] = REMOTE_SWITCH_UP;
    SetAxis(state, REMOTE_AXIS_LEFT_X, 660);
    SetAxis(state, REMOTE_AXIS_LEFT_Y, -660);
    SetAxis(state, REMOTE_AXIS_RIGHT_X, 355);
    SetAxis(state, REMOTE_AXIS_RIGHT_Y, 355);

    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.control_mode == ROBOT_CONTROL_FOLLOW);
    CHECK(Near(output.chassis_x_intent, -1.0F));
    /* 当前 ET08 实测左摇杆前推时 CH3 为负，统一意图必须为正。 */
    CHECK(Near(output.chassis_y_intent, 1.0F));
    CHECK(Near(output.chassis_rotate_intent, 0.0F));
    CHECK(Near(output.gimbal_yaw_intent, 0.5F));
    CHECK(Near(output.gimbal_pitch_intent, -0.5F));
    CHECK(output.yaw_control_active == 1U);
    CHECK(output.pitch_control_active == 1U);

    state.switches[ET08_CONTROL_SWITCH_SB] = REMOTE_SWITCH_MIDDLE;
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.control_mode == ROBOT_CONTROL_AUTO_ALIGN);

    state.switches[ET08_CONTROL_SWITCH_SB] = REMOTE_SWITCH_UP;
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.control_mode == ROBOT_CONTROL_SPIN);
}

static void TestFireModeAndTriggerEdges(void)
{
    RemoteControlState state = SafeRemote();
    Input_Data_t output{};

    state.switches[ET08_CONTROL_SWITCH_SA] = REMOTE_SWITCH_UP;
    state.switches[ET08_CONTROL_SWITCH_SC] = REMOTE_SWITCH_MIDDLE;
    state.switches[ET08_CONTROL_SWITCH_SD] = REMOTE_SWITCH_UP;
    state.switch_changed_mask = SwitchBit(ET08_CONTROL_SWITCH_SD);
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.deliver_mode == ROBOT_DELIVER_SINGLE);
    CHECK(output.deliver_trigger_down == 1U);
    CHECK(output.deliver_trigger_pressed == 1U);
    CHECK(output.deliver_trigger_released == 0U);

    state.switch_changed_mask = 0U;
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.deliver_trigger_down == 1U);
    CHECK(output.deliver_trigger_pressed == 0U);

    state.switches[ET08_CONTROL_SWITCH_SD] = REMOTE_SWITCH_DOWN;
    state.switch_changed_mask = SwitchBit(ET08_CONTROL_SWITCH_SD);
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.deliver_trigger_down == 0U);
    CHECK(output.deliver_trigger_released == 1U);

    state.switches[ET08_CONTROL_SWITCH_SC] = REMOTE_SWITCH_UP;
    state.switches[ET08_CONTROL_SWITCH_SD] = REMOTE_SWITCH_UP;
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.deliver_mode == ROBOT_DELIVER_CONTINUOUS);

    /* SA 下位拥有最高优先级，即便 SC/SD 仍在投送位置也清空请求。 */
    state.switches[ET08_CONTROL_SWITCH_SA] = REMOTE_SWITCH_DOWN;
    CHECK(rm::robot::MapEt08Input(state, kConfig, output));
    CHECK(output.deliver_mode == ROBOT_DELIVER_DISABLED);
    CHECK(output.deliver_trigger_down == 0U);
    CHECK(output.deliver_trigger_pressed == 0U);
}

int main()
{
    TestSdScInvalidHold();
    TestSdScDebounce();
    TestCombinedSwitchLayout();
    TestInvalidSnapshotFailsSafe();
    TestSafeGateAndArmEdge();
    TestUnsafeControlsCannotReuseSafeSnapshot();
    TestModeAndMotionMapping();
    TestFireModeAndTriggerEdges();

    if (failures != 0U) {
        std::fprintf(stderr, "%u ET08-profile checks failed\n", failures);
        return 1;
    }
    std::puts("ET08-profile checks passed");
    return 0;
}
