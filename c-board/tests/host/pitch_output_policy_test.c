#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "pitch_output_policy.h"

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
        return 1; \
    } \
} while (0)

static PitchOutputInput BaseInput(void)
{
    const PitchOutputInput input = {
        .armed = false,
        .sa_up = true,
        .remote_ok = true,
        .attitude_ok = true,
        .motor_online = true,
        .recovery_state = PITCH_RECOVERY_IDLE,
        .recovery_output = PITCH_RECOVERY_OUTPUT_NONE,
        .recovery_speed_dps = 0.0f,
        .hold_deg = 0.0f,
    };
    return input;
}

static PitchOutputInput RecoveryInput(PitchRecoveryState state,
                                      PitchRecoveryOutputMode output)
{
    PitchOutputInput input = BaseInput();
    input.recovery_state = state;
    input.recovery_output = output;
    input.recovery_speed_dps = -2.0f;
    input.hold_deg = 1.5f;
    return input;
}

static int TestStopPriorityBeatsEveryRecoveryOutput(void)
{
    const PitchRecoveryState states[] = {
        PITCH_RECOVERY_RUNNING,
        PITCH_RECOVERY_HOLD,
        PITCH_RECOVERY_HANDOFF,
    };
    const PitchRecoveryOutputMode outputs[] = {
        PITCH_RECOVERY_OUTPUT_SPEED,
        PITCH_RECOVERY_OUTPUT_HOLD,
    };
    for (unsigned s = 0U; s < sizeof(states) / sizeof(states[0]); ++s) {
        for (unsigned o = 0U; o < sizeof(outputs) / sizeof(outputs[0]); ++o) {
            PitchOutputInput input = RecoveryInput(states[s], outputs[o]);
            PitchOutputDecision decision;
            input.sa_up = false;
            PitchOutputDecide(&input, &decision);
            CHECK(decision.mode == PITCH_OUTPUT_STOP);
            CHECK(!decision.armed && !decision.enabled);
            CHECK(!decision.release_recovery);

            input = RecoveryInput(states[s], outputs[o]);
            input.remote_ok = false;
            PitchOutputDecide(&input, &decision);
            CHECK(decision.mode == PITCH_OUTPUT_STOP && !decision.enabled);

            input = RecoveryInput(states[s], outputs[o]);
            input.attitude_ok = false;
            PitchOutputDecide(&input, &decision);
            CHECK(decision.mode == PITCH_OUTPUT_STOP && !decision.enabled);

            input = RecoveryInput(states[s], outputs[o]);
            input.motor_online = false;
            PitchOutputDecide(&input, &decision);
            CHECK(decision.mode == PITCH_OUTPUT_STOP && !decision.enabled);
        }
    }
    return 0;
}

static int TestRecoverySpeedOutput(void)
{
    PitchOutputInput input =
        RecoveryInput(PITCH_RECOVERY_RUNNING, PITCH_RECOVERY_OUTPUT_SPEED);
    PitchOutputDecision decision;
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_RECOVERY_SPEED);
    CHECK(decision.enabled && !decision.armed && !decision.release_recovery);
    CHECK(fabsf(decision.reference + 2.0f) < 0.001f);
    return 0;
}

static int TestRecoveryHoldOutput(void)
{
    PitchOutputInput input =
        RecoveryInput(PITCH_RECOVERY_HOLD, PITCH_RECOVERY_OUTPUT_HOLD);
    PitchOutputDecision decision;
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_RECOVERY_HOLD);
    CHECK(decision.enabled && !decision.armed && !decision.release_recovery);
    CHECK(fabsf(decision.reference - 1.5f) < 0.001f);
    return 0;
}

static int TestHandoffTakesOverWithSaUp(void)
{
    PitchOutputInput input =
        RecoveryInput(PITCH_RECOVERY_HANDOFF, PITCH_RECOVERY_OUTPUT_HOLD);
    PitchOutputDecision decision;
    PitchOutputDecide(&input, &decision);
    /* SA 保持上位，释放 SB 后直接交给普通角度环 */
    CHECK(decision.mode == PITCH_OUTPUT_NORMAL);
    CHECK(decision.armed && decision.enabled && decision.release_recovery);
    CHECK(fabsf(decision.reference - 1.5f) < 0.001f);
    return 0;
}

static int TestHandoffCannotBypassStop(void)
{
    PitchOutputInput input =
        RecoveryInput(PITCH_RECOVERY_HANDOFF, PITCH_RECOVERY_OUTPUT_HOLD);
    PitchOutputDecision decision;
    input.sa_up = false;
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_STOP);
    CHECK(!decision.armed && !decision.enabled && !decision.release_recovery);

    input = RecoveryInput(PITCH_RECOVERY_HANDOFF, PITCH_RECOVERY_OUTPUT_HOLD);
    input.remote_ok = false;
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_STOP && !decision.release_recovery);
    return 0;
}

static int TestNormalArmedAndIdle(void)
{
    PitchOutputInput input = BaseInput();
    PitchOutputDecision decision;

    input.armed = true;
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_NORMAL);
    CHECK(decision.armed && decision.enabled && !decision.release_recovery);

    input = BaseInput();
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_STOP);
    CHECK(!decision.armed && !decision.enabled);

    input = BaseInput();
    input.armed = true;
    input.sa_up = false;
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_STOP && !decision.armed);
    return 0;
}

static int TestOutputGateRequiresCommittedCommand(void)
{
    CHECK(PitchOutputEnable(true, true));
    CHECK(!PitchOutputEnable(true, false));   /* 取读或发布失败必须关门 */
    CHECK(!PitchOutputEnable(false, true));
    CHECK(!PitchOutputEnable(false, false));
    return 0;
}

int main(void)
{
    return TestStopPriorityBeatsEveryRecoveryOutput() ||
           TestRecoverySpeedOutput() ||
           TestRecoveryHoldOutput() ||
           TestHandoffTakesOverWithSaUp() ||
           TestHandoffCannotBypassStop() ||
           TestNormalArmedAndIdle() ||
           TestOutputGateRequiresCommittedCommand();
}