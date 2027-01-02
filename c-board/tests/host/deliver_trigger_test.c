#include <stdbool.h>
#include <stdio.h>

#include "deliver_trigger.h"

static unsigned failures;

#define CHECK(condition)                                                       \
    do {                                                                       \
        if (!(condition)) {                                                    \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,          \
                    #condition);                                               \
            failures++;                                                        \
        }                                                                      \
    } while (false)

static void TestOneActivationPerAssertedLevel(void)
{
    SingleDeliveryTrigger trigger;

    SingleDeliveryTrigger_Init(&trigger);
    CHECK(!SingleDeliveryTrigger_Update(&trigger, true, false));
    CHECK(SingleDeliveryTrigger_Update(&trigger, true, true));
    CHECK(trigger.consumed == 1U);
    CHECK(trigger.activation_count == 1U);
    CHECK(!SingleDeliveryTrigger_Update(&trigger, true, true));
    CHECK(trigger.activation_count == 1U);

    CHECK(!SingleDeliveryTrigger_Update(&trigger, true, false));
    CHECK(trigger.consumed == 0U);
    CHECK(SingleDeliveryTrigger_Update(&trigger, true, true));
    CHECK(trigger.activation_count == 2U);
}

static void TestEnteringSingleModeWithTriggerHeld(void)
{
    SingleDeliveryTrigger trigger;

    SingleDeliveryTrigger_Init(&trigger);
    CHECK(!SingleDeliveryTrigger_Update(&trigger, false, true));
    CHECK(trigger.consumed == 0U);
    CHECK(SingleDeliveryTrigger_Update(&trigger, true, true));
    CHECK(!SingleDeliveryTrigger_Update(&trigger, true, true));

    CHECK(!SingleDeliveryTrigger_Update(&trigger, false, true));
    CHECK(SingleDeliveryTrigger_Update(&trigger, true, true));
    CHECK(trigger.activation_count == 2U);
}

static void TestNoDeferredPress(void)
{
    SingleDeliveryTrigger trigger;
    SingleDeliveryTrigger_Init(&trigger);

    /* Restored high level, then a real press while busy, then idle. */
    CHECK(!SingleDeliveryTrigger_TryImmediate(&trigger, true, true, false, true));
    CHECK(!SingleDeliveryTrigger_TryImmediate(&trigger, true, false, false, true));
    CHECK(!SingleDeliveryTrigger_TryImmediate(&trigger, true, true, true, false));
    CHECK(!SingleDeliveryTrigger_TryImmediate(&trigger, true, true, false, true));
    CHECK(!SingleDeliveryTrigger_TryImmediate(&trigger, true, false, false, true));
    CHECK(trigger.activation_count == 2U);

    CHECK(SingleDeliveryTrigger_TryImmediate(&trigger, true, true, true, true));
    CHECK(!SingleDeliveryTrigger_TryImmediate(&trigger, true, true, true, true));
    CHECK(trigger.activation_count == 3U);
}

static void TestNullStateFailsClosed(void)
{
    SingleDeliveryTrigger_Init(NULL);
    CHECK(!SingleDeliveryTrigger_Update(NULL, true, true));
}

int main(void)
{
    for (unsigned bits = 0U; bits < 32U; ++bits) {
        const bool continuous = (bits & 1U) != 0U;
        const bool held = (bits & 2U) != 0U;
        const bool auto_aim = (bits & 4U) != 0U;
        const bool af = (bits & 8U) != 0U;
        const bool authorized = (bits & 16U) != 0U;
        const bool waiting = continuous && held && auto_aim && af && !authorized;
        CHECK(Deliver_ContinuousWaiting(continuous, held, auto_aim, af, authorized) == waiting);
        CHECK(Deliver_ContinuousRequested(continuous, held, auto_aim, af, authorized) ==
              (continuous && held && !waiting));
    }
    TestOneActivationPerAssertedLevel();
    TestEnteringSingleModeWithTriggerHeld();
    TestNoDeferredPress();
    TestNullStateFailsClosed();

    if (failures != 0U) {
        fprintf(stderr, "%u single-trigger checks failed\n", failures);
        return 1;
    }
    puts("deliver_trigger_test: PASS");
    return 0;
}
