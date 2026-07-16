#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

typedef struct {
    int32_t  last_count;
    uint32_t counts_per_rev;
    float    wheel_radius_m;
    float    velocity_mps;   /* filtered */
    float    lpf_alpha;      /* 0..1, EMA filter */
} encoder_t;

void  encoder_init(encoder_t *e, uint32_t cpr, float wheel_radius_m, float lpf_alpha);
/* Handles 32-bit counter wrap-around. dt in seconds. Returns velocity m/s. */
float encoder_update(encoder_t *e, int32_t raw_count, float dt);

#endif
