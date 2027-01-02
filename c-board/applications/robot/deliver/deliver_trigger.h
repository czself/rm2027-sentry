#ifndef ROBOT_DELIVER_TRIGGER_H
#define ROBOT_DELIVER_TRIGGER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t consumed;
    uint32_t activation_count;
} SingleDeliveryTrigger;

/** Manual continuous delivery is unchanged; AF gates only auto-aim modes. */
bool Deliver_ContinuousRequested(bool continuous_mode, bool trigger_down,
                                  bool auto_aim, bool auto_enabled, bool authorized);

/** Held operator trigger, AF enabled in auto aim, waiting for authorization. */
bool Deliver_ContinuousWaiting(bool continuous_mode, bool trigger_down,
                                bool auto_aim, bool auto_enabled, bool authorized);

void SingleDeliveryTrigger_Init(SingleDeliveryTrigger *trigger);

/**
 * Consume one asserted trigger level while single-deliver mode is active.
 * Releasing the trigger or leaving single-deliver mode rearms the next delivery.
 */
bool SingleDeliveryTrigger_Update(SingleDeliveryTrigger *trigger,
                                     bool single_mode,
                                     bool trigger_down);

/** Count the input once, but never defer a held or currently blocked press. */
bool SingleDeliveryTrigger_TryImmediate(SingleDeliveryTrigger *trigger,
                                        bool single_mode, bool trigger_down,
                                        bool fresh_press, bool ready_and_idle);

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_DELIVER_TRIGGER_H */
