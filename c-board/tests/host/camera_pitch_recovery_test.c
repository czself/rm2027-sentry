#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

#include "pitch_output_policy.h"
#include "pitch_recovery.h"

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
        return 1; \
    } \
} while (0)

typedef struct {
    PitchRecovery recovery;
    PitchRecoveryOutput output;
    uint32_t now_ms;
    float pitch;
    float encoder;
    float rate;
    uint32_t imu_ms;
    uint32_t imu_seq;
    uint32_t motor_ms;
    uint32_t motor_seq;
    bool imu_valid;
    bool motor_valid;
    bool remote_ok;
    bool trigger;
    bool sa_down;
} Sim;

static void Step(Sim *sim)
{
    const PitchRecoveryInput input = {
        .now_ms = sim->now_ms,
        .trigger = sim->trigger,
        .remote_ok = sim->remote_ok,
        .sa_down = sim->sa_down,
        .imu_valid = sim->imu_valid,
        .pitch_deg = sim->pitch,
        .rate_dps = sim->rate,
        .imu_ms = sim->imu_ms,
        .imu_seq = sim->imu_seq,
        .motor_valid = sim->motor_valid,
        .encoder_deg = sim->encoder,
        .motor_ms = sim->motor_ms,
        .motor_seq = sim->motor_seq,
    };
    PitchRecoveryStep(&sim->recovery, &input, &sim->output);
}

static void ZeroSim(Sim *sim)
{
    PitchRecoveryInit(&sim->recovery);
    sim->output.mode = PITCH_RECOVERY_OUTPUT_NONE;
    sim->now_ms = 1000U;
    sim->pitch = 26.6f;
    sim->encoder = 49.0f;
    sim->rate = 0.0f;
    sim->imu_ms = sim->now_ms;
    sim->imu_seq = 0U;
    sim->motor_ms = sim->now_ms;
    sim->motor_seq = 0U;
    sim->imu_valid = true;
    sim->motor_valid = true;
    sim->remote_ok = true;
    sim->trigger = false;
    sim->sa_down = false;
}

static void InitSim(Sim *sim)
{
    ZeroSim(sim);
    Step(sim);
}

static void Tick(Sim *sim)
{
    sim->now_ms += 5U;
    sim->imu_ms = sim->now_ms;
    sim->motor_ms = sim->now_ms;
    ++sim->imu_seq;
    ++sim->motor_seq;
    Step(sim);
}

static void SetTrigger(Sim *sim, bool value)
{
    sim->trigger = value;
    Tick(sim);
}

/* 正常上电后操作员先把 SA 放安全位（下位）再抬起。 */
static void ObserveSafePosition(Sim *sim)
{
    sim->sa_down = true;
    Tick(sim);
    sim->sa_down = false;
    Tick(sim);
}

static void Run(Sim *sim, uint32_t ms, float pitch_rate, float encoder_rate)
{
    for (uint32_t elapsed = 0U; elapsed < ms; elapsed += 5U) {
        sim->now_ms += 5U;
        sim->pitch += pitch_rate * 0.005f;
        sim->encoder += encoder_rate * 0.005f;
        sim->rate = pitch_rate;
        sim->imu_ms = sim->now_ms;
        sim->motor_ms = sim->now_ms;
        ++sim->imu_seq;
        ++sim->motor_seq;
        Step(sim);
    }
}

static void StartRecovery(Sim *sim)
{
    ObserveSafePosition(sim);
    SetTrigger(sim, true);
}

static int TestPowerOnStopped(void)
{
    Sim sim;
    InitSim(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    CHECK(!PitchRecoveryOwnsMotor(&sim.recovery));
    return 0;
}

static int TestHeldTriggerAtPowerOnRejected(void)
{
    Sim sim;
    ZeroSim(&sim);
    sim.trigger = true;
    Step(&sim); /* 上电第一帧触发已按住：没有上升沿 */
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);

    /* 释放后再按，但从未观察 SA 安全位 */
    SetTrigger(&sim, false);
    SetTrigger(&sim, true);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);

    /* 观察安全位 + 释放 + 再按才允许启动 */
    SetTrigger(&sim, false);
    ObserveSafePosition(&sim);
    SetTrigger(&sim, true);
    CHECK(sim.recovery.state == PITCH_RECOVERY_RUNNING);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_SPEED);
    return 0;
}

static int TestRejectWrongAngle(void)
{
    Sim sim;
    InitSim(&sim);
    ObserveSafePosition(&sim);

    sim.pitch = 10.0f;
    SetTrigger(&sim, true);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    SetTrigger(&sim, false);

    sim.pitch = 33.0f;
    SetTrigger(&sim, true);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    SetTrigger(&sim, false);

    sim.pitch = 26.6f;
    sim.rate = 6.0f;
    SetTrigger(&sim, true);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    return 0;
}

static int TestDuplicateStartSampleRejected(void)
{
    Sim sim;
    InitSim(&sim);
    ObserveSafePosition(&sim);

    /* 触发上升沿落在重复样本（now_ms 未推进）上：不启动、不消费上升沿 */
    sim.trigger = true;
    Step(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);

    Tick(&sim); /* 新样本上同一触发仍然有效 */
    CHECK(sim.recovery.state == PITCH_RECOVERY_RUNNING);
    return 0;
}

static int TestValidTrigger(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_RUNNING);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_SPEED);
    CHECK(fabsf(sim.output.speed_dps - PITCH_RECOVERY_SPEED_DPS) < 0.001f);
    CHECK(sim.output.speed_dps < 0.0f);
    CHECK(sim.output.output_limit == PITCH_RECOVERY_OUTPUT_LIMIT);
    CHECK(PitchRecoveryOwnsMotor(&sim.recovery));
    CHECK(PitchRecoveryBlocksControl(&sim.recovery));
    return 0;
}

static int TestDirectionErrorIncreasingPitch(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    Run(&sim, 300U, 2.0f, -1.92f);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_DIRECTION);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestDirectionErrorEncoderMismatch(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    Run(&sim, 300U, -2.0f, -1.92f);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_DIRECTION);
    return 0;
}

static int TestOverspeedAborts(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    Run(&sim, 20U, -8.0f, 7.68f);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_SPEED);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestNonFiniteFeedback(void)
{
    Sim sim;
    InitSim(&sim);
    ObserveSafePosition(&sim);
    sim.pitch = NAN;
    SetTrigger(&sim, true);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);

    InitSim(&sim);
    StartRecovery(&sim);
    sim.rate = NAN;
    for (unsigned i = 0U; i < 12U; ++i) {
        Tick(&sim);
    }
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_FEEDBACK);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestFeedbackLoss(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    sim.imu_valid = false;
    for (unsigned i = 0U; i < 12U; ++i) {
        Tick(&sim);
    }
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_FEEDBACK);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestSaDownAborts(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_RUNNING);
    sim.sa_down = true;
    Tick(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_SA_DOWN);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);

    /* SA 抬起、释放触发后可以重新触发 */
    sim.sa_down = false;
    Tick(&sim);
    SetTrigger(&sim, false);
    SetTrigger(&sim, true);
    CHECK(sim.recovery.state == PITCH_RECOVERY_RUNNING);
    return 0;
}

static int TestNoProgressAborts(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    Run(&sim, 1600U, 0.0f, 0.0f);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_NO_PROGRESS);
    return 0;
}

static int TestTimeoutAborts(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    Run(&sim, 20100U, -0.7f, 0.672f);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_TIMEOUT);
    return 0;
}

static int TestBrakingThenStableHold(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);

    while (sim.pitch > PITCH_RECOVERY_HOLD_BAND_DEG) {
        Run(&sim, 5U, -2.0f, 1.92f);
    }
    /* 一进 ±2° 就明确减速到 0，而不是继续给固定抬头速度 */
    CHECK(sim.recovery.state == PITCH_RECOVERY_RUNNING);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_SPEED);
    CHECK(sim.output.speed_dps == 0.0f);

    /* 残余速度衰减期间不能提前交接 */
    for (unsigned i = 0U; i < 20U; ++i) {
        const float rate = 2.0f * (1.0f - (float)i / 20.0f);
        Run(&sim, 5U, -rate, 0.96f * rate);
        CHECK(sim.recovery.state == PITCH_RECOVERY_RUNNING);
    }
    CHECK(sim.pitch > -PITCH_RECOVERY_HOLD_BAND_DEG);

    Run(&sim, 250U, 0.0f, 0.0f);
    CHECK(sim.recovery.state == PITCH_RECOVERY_HOLD);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_HOLD);
    CHECK(fabsf(sim.output.hold_deg - sim.pitch) < 0.05f);
    CHECK(fabsf(sim.output.hold_deg) <= PITCH_RECOVERY_HOLD_BAND_DEG);
    return 0;
}

static int TestOvershootPastBandAborts(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    const float limit = PITCH_RECOVERY_HOLD_BAND_DEG +
                        PITCH_RECOVERY_HOLD_EXIT_MARGIN_DEG;

    while (sim.pitch > PITCH_RECOVERY_HOLD_BAND_DEG) {
        Run(&sim, 5U, -2.0f, 1.92f);
    }
    /* 减速后仍以高于确认阈值的速度滑出窗口并超过余量：中止，不反向追回 */
    while (sim.pitch > -limit) {
        Run(&sim, 5U, -3.0f, 2.88f);
    }
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_LIMIT);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestRetriggerAfterFault(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    Run(&sim, 300U, 2.0f, -1.92f);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);

    /* 按住触发不会自动重试 */
    Tick(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);

    SetTrigger(&sim, false);
    SetTrigger(&sim, true);
    CHECK(sim.recovery.state == PITCH_RECOVERY_RUNNING);
    return 0;
}

static int TestStaleFeedbackAgesRejected(void)
{
    Sim sim;
    InitSim(&sim);
    ObserveSafePosition(&sim);

    /* 样本序号在推进，但样本时间已过期：不能作为有效触发/反馈 */
    sim.trigger = true;
    sim.now_ms += 5U;
    ++sim.imu_seq;
    ++sim.motor_seq;
    sim.imu_ms = sim.now_ms - 100U;
    sim.motor_ms = sim.now_ms - 100U;
    Step(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);

    InitSim(&sim);
    StartRecovery(&sim);
    for (unsigned i = 0U; i < 12U; ++i) {
        sim.now_ms += 5U;
        ++sim.imu_seq;
        ++sim.motor_seq;
        sim.imu_ms = sim.now_ms - 100U;
        sim.motor_ms = sim.now_ms - 100U;
        Step(&sim);
    }
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_FEEDBACK);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestRemoteLossAborts(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);
    sim.remote_ok = false;
    Tick(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_FEEDBACK);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int ReachHold(Sim *sim)
{
    InitSim(sim);
    StartRecovery(sim);
    while (sim->pitch > PITCH_RECOVERY_HOLD_BAND_DEG) {
        Run(sim, 5U, -2.0f, 1.92f);
    }
    for (unsigned i = 0U; i < 20U; ++i) {
        const float rate = 2.0f * (1.0f - (float)i / 20.0f);
        Run(sim, 5U, -rate, 0.96f * rate);
    }
    Run(sim, 250U, 0.0f, 0.0f);
    CHECK(sim->recovery.state == PITCH_RECOVERY_HOLD);
    CHECK(sim->output.mode == PITCH_RECOVERY_OUTPUT_HOLD);
    return 0;
}

static int TestHoldSaDownStopsImmediately(void)
{
    Sim sim;
    if (ReachHold(&sim) != 0) {
        return 1;
    }
    /* HOLD 中 SA 下位：立即零输出，恢复 SA 的停机语义 */
    sim.sa_down = true;
    Tick(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_SA_DOWN);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    CHECK(!PitchRecoveryOwnsMotor(&sim.recovery));
    return 0;
}

static int TestHandoffOnSbRelease(void)
{
    Sim sim;
    if (ReachHold(&sim) != 0) {
        return 1;
    }
    /* 到位后释放 SB（SA 保持上位）：明确交接给角度环保持 */
    SetTrigger(&sim, false);
    CHECK(sim.recovery.state == PITCH_RECOVERY_HANDOFF);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_HOLD);
    CHECK(PitchRecoveryOwnsMotor(&sim.recovery));
    CHECK(fabsf(sim.output.hold_deg - sim.recovery.hold_deg) < 0.001f);

    /* 交接周期内 SA 下位同样立即零输出 */
    sim.sa_down = true;
    Tick(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_SA_DOWN);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestArmReleasesHandoff(void)
{
    Sim sim;
    if (ReachHold(&sim) != 0) {
        return 1;
    }
    SetTrigger(&sim, false);
    CHECK(sim.recovery.state == PITCH_RECOVERY_HANDOFF);

    /* 正常使能接管时主动释放：同一周期切回普通角度环 */
    PitchRecoveryRelease(&sim.recovery);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    CHECK(!PitchRecoveryOwnsMotor(&sim.recovery));
    Tick(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_IDLE);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestHoldRemoteLossAborts(void)
{
    Sim sim;
    if (ReachHold(&sim) != 0) {
        return 1;
    }
    sim.remote_ok = false;
    Tick(&sim);
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_FEEDBACK);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static int TestSampleTrackerOnlyAdvancesOnNewSequence(void)
{
    PitchSampleTracker tracker = {0};
    PitchSampleTrack(&tracker, 7U, 1000U);
    CHECK(tracker.seen && tracker.seq == 7U && tracker.ms == 1000U);
    /* 采集无效/重复：序号不变，不能把旧样本标成新鲜 */
    PitchSampleTrack(&tracker, 7U, 1005U);
    CHECK(tracker.seq == 7U && tracker.ms == 1000U);
    PitchSampleTrack(&tracker, 8U, 1010U);
    CHECK(tracker.seq == 8U && tracker.ms == 1010U);
    return 0;
}

static int TestNoNewImuSamplesFault(void)
{
    Sim sim;
    InitSim(&sim);
    StartRecovery(&sim);

    /* INS_Task 继续被调用，但 BMI088 没有产生有效陀螺仪新样本 */
    const uint32_t imu_ms = sim.imu_ms;
    const uint32_t imu_seq = sim.imu_seq;
    for (unsigned i = 0U; i < 12U; ++i) {
        sim.now_ms += 5U;
        sim.motor_ms = sim.now_ms;
        ++sim.motor_seq;
        sim.imu_ms = imu_ms;
        sim.imu_seq = imu_seq;
        Step(&sim);
    }
    CHECK(sim.recovery.state == PITCH_RECOVERY_FAULT);
    CHECK(sim.recovery.fault == PITCH_RECOVERY_FAULT_FEEDBACK);
    CHECK(sim.output.mode == PITCH_RECOVERY_OUTPUT_NONE);
    return 0;
}

static PitchOutputInput PolicyInput(const Sim *sim, bool armed)
{
    const PitchOutputInput input = {
        .armed = armed,
        .sa_up = !sim->sa_down,
        .remote_ok = sim->remote_ok,
        .attitude_ok = sim->imu_valid,
        .motor_online = sim->motor_valid,
        .recovery_state = sim->recovery.state,
        .recovery_output = sim->output.mode,
        .recovery_speed_dps = sim->output.speed_dps,
        .hold_deg = sim->output.hold_deg,
    };
    return input;
}

static int TestIntegrationStateAndOutput(void)
{
    Sim sim;
    PitchOutputInput input;
    PitchOutputDecision decision;

    InitSim(&sim);
    StartRecovery(&sim);
    input = PolicyInput(&sim, false);
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_RECOVERY_SPEED);
    CHECK(decision.enabled && !decision.armed && !decision.release_recovery);

    /* RUNNING 中 SA 下位：状态机停机，策略也不得放行 */
    sim.sa_down = true;
    Tick(&sim);
    input = PolicyInput(&sim, false);
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_STOP);
    CHECK(!decision.enabled && !decision.release_recovery);

    /* 到位 HOLD：策略仍由恢复保持，不提前 armed */
    if (ReachHold(&sim) != 0) {
        return 1;
    }
    input = PolicyInput(&sim, false);
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_RECOVERY_HOLD);
    CHECK(decision.enabled && !decision.armed && !decision.release_recovery);

    /* 释放 SB（SA 上位）：策略直接建立普通使能并释放恢复，无需再拨 SA */
    SetTrigger(&sim, false);
    CHECK(sim.recovery.state == PITCH_RECOVERY_HANDOFF);
    input = PolicyInput(&sim, false);
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_NORMAL);
    CHECK(decision.armed && decision.enabled && decision.release_recovery);
    CHECK(fabsf(decision.reference - sim.recovery.hold_deg) < 0.001f);

    /* 主循环执行交接后：恢复 IDLE、armed=1，继续 NORMAL 输出 */
    PitchRecoveryRelease(&sim.recovery);
    sim.output.mode = PITCH_RECOVERY_OUTPUT_NONE;
    input = PolicyInput(&sim, true);
    PitchOutputDecide(&input, &decision);
    CHECK(decision.mode == PITCH_OUTPUT_NORMAL);
    CHECK(decision.armed && decision.enabled && !decision.release_recovery);
    return 0;
}

int main(void)
{
    return TestPowerOnStopped() ||
           TestHeldTriggerAtPowerOnRejected() ||
           TestRejectWrongAngle() ||
           TestDuplicateStartSampleRejected() ||
           TestValidTrigger() ||
           TestDirectionErrorIncreasingPitch() ||
           TestDirectionErrorEncoderMismatch() ||
           TestOverspeedAborts() ||
           TestNonFiniteFeedback() ||
           TestFeedbackLoss() ||
           TestSaDownAborts() ||
           TestNoProgressAborts() ||
           TestTimeoutAborts() ||
           TestBrakingThenStableHold() ||
           TestOvershootPastBandAborts() ||
           TestRetriggerAfterFault() ||
           TestStaleFeedbackAgesRejected() ||
           TestRemoteLossAborts() ||
           TestHoldSaDownStopsImmediately() ||
           TestHandoffOnSbRelease() ||
           TestArmReleasesHandoff() ||
           TestHoldRemoteLossAborts() ||
           TestSampleTrackerOnlyAdvancesOnNewSequence() ||
           TestNoNewImuSamplesFault() ||
           TestIntegrationStateAndOutput();
}