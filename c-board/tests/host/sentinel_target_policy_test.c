/**
 * @file sentinel_target_policy_test.c
 * @brief 哨兵目标策略主机测试
 *
 * 重点覆盖两处曾经出错的逻辑：
 * 1. 切换锁定必须按“新帧（seq 变化）”计数，同一缓存帧被重复调用不得累加；
 * 2. 目标丢失后的 HOLD 必须在 hold_timeout 后退出并清除锁定。
 */

#include <stdio.h>
#include <string.h>

#include "sentinel_target_policy.h"

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond, ...)                                \
    do {                                                \
        g_checks++;                                     \
        if (!(cond)) {                                  \
            g_failures++;                               \
            printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__);                        \
            printf("\n");                               \
        }                                               \
    } while (0)

static const SentinelTargetPolicyConfig k_config = {
    .enemy_only = true,
    .min_armors_num = 2,
    .max_armors_num = 4,
    .min_distance_m = 0.5f,
    .max_distance_m = 10.0f,
    .switch_lock_frames = 3,
    .hold_timeout_ms = 250,
};

static RmVisionTarget make_target(uint16_t seq, RmVisionTargetId id,
                                  uint8_t armors, float dist, bool tracking)
{
    RmVisionTarget t;

    memset(&t, 0, sizeof(t));
    t.seq = seq;
    t.x = dist;
    t.y = 0.0f;
    t.z = 0.0f;
    if (tracking) {
        t.flags |= RM_VISION_TARGET_FLAG_TRACKING;
    }
    RmVisionTarget_SetTarget(&t.flags, (uint8_t)id, armors);
    return t;
}

/* 同一 seq 重复调用不能凑够 switch_lock_frames，必须 N 个不同新帧才接管。 */
static void test_same_frame_not_counted(void)
{
    SentinelTargetPolicyState state;
    RmVisionTarget t = make_target(100U, RM_VISION_TARGET_HERO, 4U, 5.0f, true);
    SentinelTargetDecision d;
    int first_accept_at = -1;
    int i;

    SentinelTargetPolicy_Init(&state);

    for (i = 0; i < 20; i++) {
        d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t,
                                          1000U + (uint32_t)i);
        if (d == SENTINEL_TARGET_ACCEPT) {
            first_accept_at = i;
            break;
        }
    }
    CHECK(first_accept_at < 0,
          "same seq must never accept (accepted at call %d)", first_accept_at);
    CHECK(state.stable_count == 1U,
          "same frame keeps stable_count=1, got %u",
          (unsigned)state.stable_count);

    t.seq = 101U;
    d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 1100U);
    CHECK(d != SENTINEL_TARGET_ACCEPT, "2nd new frame must not accept yet");

    t.seq = 102U;
    d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 1200U);
    CHECK(d == SENTINEL_TARGET_ACCEPT,
          "3rd distinct new frame should accept, got %d", (int)d);
}

/* 目标丢失：hold_timeout 内 HOLD，超时后 REJECT 并解锁。 */
static void test_hold_timeout_exits(void)
{
    SentinelTargetPolicyState state;
    RmVisionTarget t = make_target(200U, RM_VISION_TARGET_HERO, 4U, 5.0f, true);
    SentinelTargetDecision d;

    SentinelTargetPolicy_Init(&state);
    t.seq = 200U; (void)SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 900U);
    t.seq = 201U; (void)SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 950U);
    t.seq = 202U; d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 1000U);
    CHECK(d == SENTINEL_TARGET_ACCEPT, "setup should accept on 3rd frame");
    CHECK(state.locked, "state locked after accept");

    d = SentinelTargetPolicy_Evaluate(&state, &k_config, NULL, 1100U);
    CHECK(d == SENTINEL_TARGET_HOLD,
          "within timeout should HOLD, got %d", (int)d);
    CHECK(state.locked, "still locked during HOLD");

    d = SentinelTargetPolicy_Evaluate(&state, &k_config, NULL, 1300U);
    CHECK(d == SENTINEL_TARGET_REJECT,
          "after timeout should REJECT, got %d", (int)d);
    CHECK(!state.locked, "lock must be cleared after timeout");
}

/* 友方目标不得接管。 */
static void test_friendly_rejected(void)
{
    SentinelTargetPolicyState state;
    RmVisionTarget t =
        make_target(300U, RM_VISION_TARGET_ENGINEER, 4U, 5.0f, true);
    SentinelTargetDecision d;

    SentinelTargetPolicy_Init(&state);
    d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 100U);
    CHECK(d != SENTINEL_TARGET_ACCEPT, "friendly engineer must not be accepted");
    CHECK((state.last_reject_reason & SENTINEL_REJECT_FRIENDLY_ID) != 0U,
          "reject reason should include FRIENDLY_ID, got 0x%x",
          (unsigned)state.last_reject_reason);
}

/* 切换到另一个敌方 ID 后必须重新凑满 N 个新帧。 */
static void test_id_change_resets_count(void)
{
    SentinelTargetPolicyState state;
    RmVisionTarget t = make_target(400U, RM_VISION_TARGET_HERO, 4U, 5.0f, true);
    SentinelTargetDecision d;

    SentinelTargetPolicy_Init(&state);
    t.seq = 400U; (void)SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 100U);
    t.seq = 401U; (void)SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 200U);
    t.seq = 402U; d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 300U);
    CHECK(d == SENTINEL_TARGET_ACCEPT, "hero accepted after 3 frames");

    t = make_target(403U, RM_VISION_TARGET_INFANTRY_3, 4U, 5.0f, true);
    d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 400U);
    CHECK(d != SENTINEL_TARGET_ACCEPT,
          "new id must not accept immediately");

    t.seq = 404U;
    d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 500U);
    CHECK(d != SENTINEL_TARGET_ACCEPT,
          "new id still locked after 2 frames");

    t.seq = 405U;
    d = SentinelTargetPolicy_Evaluate(&state, &k_config, &t, 600U);
    CHECK(d == SENTINEL_TARGET_ACCEPT,
          "new id accepted after 3 frames, got %d", (int)d);
}

int main(void)
{
    test_same_frame_not_counted();
    test_hold_timeout_exits();
    test_friendly_rejected();
    test_id_change_resets_count();

    printf("sentinel_target_policy: %d checks, %d failures\n",
           g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}