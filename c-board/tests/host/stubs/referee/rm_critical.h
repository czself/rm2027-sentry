#ifndef REFEREE_HOST_CRITICAL_H
#define REFEREE_HOST_CRITICAL_H
#include <stdint.h>
typedef uint32_t RmCriticalState;
static inline RmCriticalState RmCritical_Enter(void) { return 0U; }
static inline void RmCritical_Exit(RmCriticalState state) { (void)state; }
#endif
