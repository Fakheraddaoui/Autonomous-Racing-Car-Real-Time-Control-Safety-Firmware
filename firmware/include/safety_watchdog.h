#ifndef SAFETY_WATCHDOG_H
#define SAFETY_WATCHDOG_H

#include <stdint.h>
#include <stdbool.h>

typedef enum { WD_OK = 0, WD_TRIPPED = 1 } wd_state_t;

typedef struct {
    uint32_t   timeout_ms;
    uint32_t   last_kick_ms;
    wd_state_t state;
    uint32_t   trip_count;
} watchdog_t;

void       wd_init(watchdog_t *wd, uint32_t timeout_ms);
void       wd_kick(watchdog_t *wd, uint32_t now_ms);       /* call on ROS 2 heartbeat */
wd_state_t wd_check(watchdog_t *wd, uint32_t now_ms);       /* call from 50ms timer */
bool       wd_motors_enabled(const watchdog_t *wd);

#endif
