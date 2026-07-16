#include "encoder.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void encoder_init(encoder_t *e, uint32_t cpr, float wheel_radius_m, float lpf_alpha)
{
    e->last_count = 0;
    e->counts_per_rev = cpr;
    e->wheel_radius_m = wheel_radius_m;
    e->velocity_mps = 0.0f;
    e->lpf_alpha = lpf_alpha;
}

float encoder_update(encoder_t *e, int32_t raw_count, float dt)
{
    if (dt <= 0.0f) return e->velocity_mps;

    /* int32 subtraction naturally handles wrap-around */
    const int32_t delta = raw_count - e->last_count;
    e->last_count = raw_count;

    const float revs = (float)delta / (float)e->counts_per_rev;
    const float raw_v = (revs * 2.0f * (float)M_PI * e->wheel_radius_m) / dt;

    e->velocity_mps = e->lpf_alpha * raw_v + (1.0f - e->lpf_alpha) * e->velocity_mps;
    return e->velocity_mps;
}
