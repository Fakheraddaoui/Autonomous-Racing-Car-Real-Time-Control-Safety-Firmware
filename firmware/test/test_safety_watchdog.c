#include "unity.h"
#include "safety_watchdog.h"

static watchdog_t wd;

void setUp(void)    { wd_init(&wd, 200); }
void tearDown(void) {}

void test_watchdog_ok_within_timeout(void)
{
    wd_kick(&wd, 0);
    TEST_ASSERT_EQUAL(WD_OK, wd_check(&wd, 150));
    TEST_ASSERT_TRUE(wd_motors_enabled(&wd));
}

void test_watchdog_trips_after_timeout(void)
{
    wd_kick(&wd, 0);
    TEST_ASSERT_EQUAL(WD_TRIPPED, wd_check(&wd, 201));
    TEST_ASSERT_FALSE(wd_motors_enabled(&wd));
    TEST_ASSERT_EQUAL_UINT32(1, wd.trip_count);
}

void test_watchdog_recovers_on_kick(void)
{
    wd_kick(&wd, 0);
    wd_check(&wd, 500);
    wd_kick(&wd, 600);
    TEST_ASSERT_EQUAL(WD_OK, wd_check(&wd, 650));
}

void test_watchdog_handles_millis_rollover(void)
{
    wd_kick(&wd, 0xFFFFFFF0u);
    /* 32 ms elapsed across rollover */
    TEST_ASSERT_EQUAL(WD_OK, wd_check(&wd, 16));
}
