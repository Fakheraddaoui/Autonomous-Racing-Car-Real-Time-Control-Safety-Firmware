#include "unity.h"
#include "encoder.h"
#include <limits.h>

static encoder_t enc;

void setUp(void)    { encoder_init(&enc, 4096, 0.032f, 1.0f); } /* alpha=1: no filtering */
void tearDown(void) {}

void test_encoder_one_rev_per_second(void)
{
    encoder_update(&enc, 0, 1.0f);
    float v = encoder_update(&enc, 4096, 1.0f);
    /* 1 rev/s * 2*pi*0.032m = 0.20106 m/s */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.20106f, v);
}

void test_encoder_negative_direction(void)
{
    encoder_update(&enc, 0, 1.0f);
    float v = encoder_update(&enc, -4096, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.20106f, v);
}

void test_encoder_counter_wraparound(void)
{
    encoder_update(&enc, INT_MAX - 100, 1.0f);
    float v = encoder_update(&enc, INT_MIN + 99, 1.0f); /* +200 counts across wrap */
    float expected = (200.0f / 4096.0f) * 2.0f * 3.1415926f * 0.032f;
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, expected, v);
}

void test_encoder_lpf_smooths_step(void)
{
    encoder_init(&enc, 4096, 0.032f, 0.5f);
    encoder_update(&enc, 0, 1.0f);
    float v = encoder_update(&enc, 4096, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f * 0.20106f, v);
}

void test_encoder_zero_dt_keeps_last_velocity(void)
{
    encoder_update(&enc, 0, 1.0f);
    float v1 = encoder_update(&enc, 4096, 1.0f);
    float v2 = encoder_update(&enc, 9999, 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(v1, v2);
}
