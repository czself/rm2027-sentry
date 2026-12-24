#ifndef ET08_CONTROL_LAYOUT_H
#define ET08_CONTROL_LAYOUT_H

#include <stdbool.h>
#include <stdint.h>

#include "remote_control_state.h"

#ifdef __cplusplus
extern "C" {
#endif

/** ET08 物理开关在 RemoteControlState::switches 中的固定槽位。 */
typedef enum {
    ET08_CONTROL_SWITCH_SA = 0U,
    ET08_CONTROL_SWITCH_SB = 1U,
    ET08_CONTROL_SWITCH_SC = 2U,
    ET08_CONTROL_SWITCH_SD = 3U,
} Et08ControlSwitchId;

#define ET08_SD_SC_DEBOUNCE_MS 45U
#define ET08_SD_SC_INVALID_HOLD_MS 100U

typedef struct {
    uint32_t candidate_since_ms;
    uint8_t committed_state;
    uint8_t candidate_state;
    bool initialized;
} Et08SdScDebounce;

static inline void ET08_ControlResetSdScDebounce(Et08SdScDebounce *state)
{
    state->candidate_since_ms = 0U;
    state->committed_state = 0U;
    state->candidate_state = 0U;
    state->initialized = false;
}

/** Filter only the multiplexed SD/SC state, using valid SBUS frame times.
 * No grace without a valid baseline. Once initialized, bridge short analog
 * dead zones; persistent invalid input resets and passes through at 100ms.
 * Returning to the committed state or changing candidate restarts the hold. */
static inline uint8_t ET08_ControlDebounceSdSc(
    Et08SdScDebounce *state, uint8_t raw_state, uint32_t now_ms)
{
    if (!state->initialized) {
        if (raw_state > 5U) {
            return raw_state;
        }
        state->initialized = true;
        state->committed_state = raw_state;
        state->candidate_state = raw_state;
        state->candidate_since_ms = now_ms;
        return state->committed_state;
    }
    if (raw_state > 5U) {
        if (state->candidate_state != 0xFFU) {
            state->candidate_state = 0xFFU;
            state->candidate_since_ms = now_ms;
        }
        if ((uint32_t)(now_ms - state->candidate_since_ms) <
            ET08_SD_SC_INVALID_HOLD_MS) {
            return state->committed_state;
        }
        ET08_ControlResetSdScDebounce(state);
        return raw_state;
    }
    if (raw_state == state->committed_state ||
        raw_state != state->candidate_state) {
        state->candidate_state = raw_state;
        state->candidate_since_ms = now_ms;
    } else if ((uint32_t)(now_ms - state->candidate_since_ms) >=
               ET08_SD_SC_DEBOUNCE_MS) {
        state->committed_state = raw_state;
    }
    return state->committed_state;
}

/** 解码 SA/SD：组合通道的 0~2 为上位，3~5 为下位。 */
static inline RemoteControlSwitchPosition
ET08_ControlDecodeUpperSwitch(uint8_t combined_state)
{
    if (combined_state > 5U) {
        return REMOTE_SWITCH_INVALID;
    }
    return combined_state <= 2U ? REMOTE_SWITCH_UP : REMOTE_SWITCH_DOWN;
}

/** 解码 SB/SC：组合通道在两组中都按上、中、下排列。 */
static inline RemoteControlSwitchPosition
ET08_ControlDecodeLowerSwitch(uint8_t combined_state)
{
    uint8_t position;

    if (combined_state > 5U) {
        return REMOTE_SWITCH_INVALID;
    }
    position = combined_state <= 2U
                   ? combined_state
                   : (uint8_t)(combined_state - 3U);
    switch (position) {
    case 0U:
        return REMOTE_SWITCH_UP;
    case 1U:
        return REMOTE_SWITCH_MIDDLE;
    default:
        return REMOTE_SWITCH_DOWN;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* ET08_CONTROL_LAYOUT_H */
