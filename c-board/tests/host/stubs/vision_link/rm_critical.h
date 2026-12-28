#ifndef RM_VISION_LINK_HOST_CRITICAL_H
#define RM_VISION_LINK_HOST_CRITICAL_H

#include <stdint.h>

typedef uint32_t RmCriticalState;
static inline RmCriticalState RmCritical_Enter(void) { return 0U; }
static inline void RmCritical_Exit(RmCriticalState state) { (void)state; }

#endif
