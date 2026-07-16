#include "unity.h"
#include "pid.h"

static pid_t pid;

void setUp(void)    { pid_init(&pid, 1.0f, 0.0f, 0.0f, -1.0f, 1.0f, 0.5f); }
void tearDown(void) {}

void test_pid_proportional_only(void)
{
    float out = pid_update(&pid, 0.5f, 0.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, out);
}

void test_pid_output_clamped_high(void)
{
    pid_init(&pid, 10.0f, 0.0f, 0.0f, -1.0f, 1.0f, 0.5f);
    float out = pid_update(&pid, 1.0f, 0.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, out);
}

void test_pid_integral_antiwindup(void)
{
    pid_init(&pid, 0.0f, 1.0f, 0.0f, -1.0f, 1.0f, 0.1f);
    for (int i = 0; i < 100000; i++)
        pid_update(&pid, 1.0f, 0.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.1f, pid.integral);
}

void test_pid_derivative_skipped_on_first_run(void)
{
    pid_init(&pid, 0.0f, 0.0f, 1.0f, -10.0f, 10.0f, 1.0f);
    float out = pid_update(&pid, 1.0f, 0.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, out); /* no derivative kick */
}

void test_pid_invalid_dt_returns_zero(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_update(&pid, 1.0f, 0.0f, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_update(&pid, 1.0f, 0.0f, -0.5f));
}

void test_pid_reset_clears_state(void)
{
    pid_update(&pid, 1.0f, 0.0f, 0.001f);
    pid_reset(&pid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.integral);
    TEST_ASSERT_TRUE(pid.first_run);
}
