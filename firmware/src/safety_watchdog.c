#include "safety_watchdog.h"

void wd_init(watchdog_t *wd, uint32_t timeout_ms)
{
    wd->timeout_ms = timeout_ms;
    wd->last_kick_ms = 0;
    wd->state = WD_OK;
    wd->trip_count = 0;
}

void wd_kick(watchdog_t *wd, uint32_t now_ms)
{
    wd->last_kick_ms = now_ms;
    if (wd->state == WD_TRIPPED) {
        wd->state = WD_OK; /* recover once heartbeat returns */
    }
}

wd_state_t wd_check(watchdog_t *wd, uint32_t now_ms)
{
    if (wd->state == WD_OK && (now_ms - wd->last_kick_ms) > wd->timeout_ms) {
        wd->state = WD_TRIPPED;
        wd->trip_count++;
    }
    return wd->state;
}

bool wd_motors_enabled(const watchdog_t *wd)
{
    return wd->state == WD_OK;
}
