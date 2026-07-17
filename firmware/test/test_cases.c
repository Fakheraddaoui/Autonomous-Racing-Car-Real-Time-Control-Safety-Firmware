/* Seven documented end-to-end test cases with concrete inputs and expected
 * results. Mirrors docs/TEST_CASES.md — keep the two in sync. */
#include "unity.h"
#include <string.h>
#include "pid.h"
#include "encoder.h"
#include "ethercat_parser.h"
#include "safety_watchdog.h"

void setUp(void) {}
void tearDown(void) {}

static void wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr32(uint8_t *p, uint32_t v) { wr16(p, (uint16_t)v); wr16(p + 2, (uint16_t)(v >> 16)); }

/* TC-1  pid_update(): kp=0.5 ki=0.2, setpoint 100 rpm, meas 0, dt 1 ms
 *       -> P=50.0 + I=0.02 = 50.02 */
void test_tc1_pid_proportional_plus_integral(void)
{
    pid_t pid;
    pid_init(&pid, 0.5f, 0.2f, 0.0f, -1000.0f, 1000.0f, 100.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 50.02f, pid_update(&pid, 100.0f, 0.0f, 0.001f));
}

/* TC-2  pid_update(): kp=10, error 1000 -> raw 10000, clamps to out_max 1000 */
void test_tc2_pid_output_saturation(void)
{
    pid_t pid;
    pid_init(&pid, 10.0f, 0.0f, 0.0f, -1000.0f, 1000.0f, 100.0f);
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, pid_update(&pid, 1000.0f, 0.0f, 0.001f));
}

/* TC-3  encoder_update(): 2048 CPR, r=0.05 m, one full rev in 0.1 s
 *       -> v = 2*pi*0.05/0.1 = 3.14159 m/s */
void test_tc3_encoder_velocity_from_counts(void)
{
    encoder_t e;
    encoder_init(&e, 2048, 0.05f, 1.0f);
    encoder_update(&e, 0, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.14159f, encoder_update(&e, 2048, 0.1f));
}

/* TC-4  encoder_update(): counter wraps past INT32_MAX; same +2048 delta
 *       must still yield 3.14159 m/s (no glitch) */
void test_tc4_encoder_counter_wraparound(void)
{
    encoder_t e;
    encoder_init(&e, 2048, 0.05f, 1.0f);
    encoder_update(&e, 2147483600, 0.1f);
    const int32_t wrapped = (int32_t)((uint32_t)2147483600u + 2048u);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.14159f, encoder_update(&e, wrapped, 0.1f));
}

/* TC-5  ec_crc16(): CRC-16/CCITT-FALSE of DE AD BE EF = 0x4097 */
void test_tc5_crc16_known_vector(void)
{
    const uint8_t d[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    TEST_ASSERT_EQUAL_HEX16(0x4097, ec_crc16(d, 4));
}

/* TC-6  ec_parse_pdo_in(): 36-byte frame, wheel0=1234, wheel1=-567,
 *       steering 12.50 deg, status OP -> parses, operational==true */
void test_tc6_pdo_in_frame_parses_operational(void)
{
    uint8_t buf[EC_PDO_IN_WIRE_SIZE];
    memset(buf, 0, sizeof(buf));
    wr32(&buf[0], 1234u);
    wr32(&buf[4], (uint32_t)-567);
    wr16(&buf[16], (uint16_t)(int16_t)1250);
    wr16(&buf[32], 0x0008);
    wr16(&buf[34], ec_crc16(buf, 34));

    ec_pdo_in_t in;
    TEST_ASSERT_TRUE(ec_parse_pdo_in(buf, sizeof(buf), &in));
    TEST_ASSERT_EQUAL_INT32(1234, in.wheel_count[0]);
    TEST_ASSERT_EQUAL_INT32(-567, in.wheel_count[1]);
    TEST_ASSERT_EQUAL_INT16(1250, in.steering_angle_centideg);
    TEST_ASSERT_TRUE(ec_slave_operational(&in));
}

/* TC-7  watchdog: 200 ms timeout. OK at t=199 ms, trips at t=201 ms with
 *       motors disabled, recovers on next heartbeat */
void test_tc7_watchdog_trip_and_recover(void)
{
    watchdog_t wd;
    wd_init(&wd, 200);
    wd_kick(&wd, 0);
    TEST_ASSERT_EQUAL(WD_OK, wd_check(&wd, 199));
    TEST_ASSERT_TRUE(wd_motors_enabled(&wd));
    TEST_ASSERT_EQUAL(WD_TRIPPED, wd_check(&wd, 201));
    TEST_ASSERT_FALSE(wd_motors_enabled(&wd));
    TEST_ASSERT_EQUAL_UINT32(1, wd.trip_count);
    wd_kick(&wd, 300);
    TEST_ASSERT_EQUAL(WD_OK, wd_check(&wd, 301));
    TEST_ASSERT_TRUE(wd_motors_enabled(&wd));
}
