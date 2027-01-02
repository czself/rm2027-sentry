#include "deliver_trigger.h"

#include <stddef.h>

bool Deliver_ContinuousRequested(bool continuous_mode, bool trigger_down,
                                  bool auto_aim, bool auto_enabled, bool authorized)
{
    return continuous_mode && trigger_down &&
           (!auto_aim || !auto_enabled || authorized);
}

bool Deliver_ContinuousWaiting(bool continuous_mode, bool trigger_down,
                                bool auto_aim, bool auto_enabled, bool authorized)
{
    return continuous_mode && trigger_down && auto_aim && auto_enabled && !authorized;
}

void SingleDeliveryTrigger_Init(SingleDeliveryTrigger *trigger)
{
    if (trigger == NULL) {
        return;
    }
    trigger->consumed = 0U;
    trigger->activation_count = 0U;
}

bool SingleDeliveryTrigger_Update(SingleDeliveryTrigger *trigger,
                                     bool single_mode,
                                     bool trigger_down)
{
    if (trigger == NULL) {
        return false;
    }

    if (!single_mode || !trigger_down) {
        trigger->consumed = 0U;
        return false;
    }
    if (trigger->consumed != 0U) {
        return false;
    }

    trigger->consumed = 1U;
    if (trigger->activation_count < UINT32_MAX) {
        trigger->activation_count++;
    }
    return true;
}

bool SingleDeliveryTrigger_TryImmediate(SingleDeliveryTrigger *trigger,
                                        bool single_mode, bool trigger_down,
                                        bool fresh_press, bool ready_and_idle)
{
    /* Consume even a rejected level so it cannot fire when readiness returns. */
    const bool activated = SingleDeliveryTrigger_Update(trigger, single_mode,
                                                       trigger_down);
    return activated && fresh_press && ready_and_idle;
}
