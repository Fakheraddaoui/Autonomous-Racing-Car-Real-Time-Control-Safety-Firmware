#include "unity.h"
#include "ethercat_parser.h"
#include <string.h>

void setUp(void) {}
void tearDown(void) {}

static void build_valid_frame(uint8_t *buf)
{
    memset(buf, 0, EC_PDO_IN_WIRE_SIZE);
    /* wheel_count[0] = 1000 */
    buf[0] = 0xE8; buf[1] = 0x03;
    /* status_word = OP (offset 32) */
    buf[32] = 0x08; buf[33] = 0x00;
    uint16_t crc = ec_crc16(buf, EC_PDO_IN_WIRE_SIZE - 2);
    buf[34] = (uint8_t)(crc & 0xFF);
    buf[35] = (uint8_t)(crc >> 8);
}

void test_parse_valid_frame(void)
{
    uint8_t buf[EC_PDO_IN_WIRE_SIZE];
    ec_pdo_in_t pdo;
    build_valid_frame(buf);
    TEST_ASSERT_TRUE(ec_parse_pdo_in(buf, sizeof(buf), &pdo));
    TEST_ASSERT_EQUAL_INT32(1000, pdo.wheel_count[0]);
    TEST_ASSERT_TRUE(ec_slave_operational(&pdo));
}

void test_parse_rejects_bad_crc(void)
{
    uint8_t buf[EC_PDO_IN_WIRE_SIZE];
    ec_pdo_in_t pdo;
    build_valid_frame(buf);
    buf[0] ^= 0xFF; /* corrupt */
    TEST_ASSERT_FALSE(ec_parse_pdo_in(buf, sizeof(buf), &pdo));
}

void test_parse_rejects_short_frame(void)
{
    uint8_t buf[10] = {0};
    ec_pdo_in_t pdo;
    TEST_ASSERT_FALSE(ec_parse_pdo_in(buf, sizeof(buf), &pdo));
}

void test_serialize_roundtrip_crc(void)
{
    ec_pdo_out_t out = { .motor_pwm = {500, -500}, .steering_cmd_centideg = 1500, .control_word = 0x0F };
    uint8_t buf[16];
    size_t n = ec_serialize_pdo_out(&out, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_size_t(10, n);
    uint16_t crc = ec_crc16(buf, n - 2);
    TEST_ASSERT_EQUAL_HEX16(crc, (uint16_t)(buf[n-2] | (buf[n-1] << 8)));
}

void test_serialize_buffer_too_small(void)
{
    ec_pdo_out_t out = {0};
    uint8_t buf[4];
    TEST_ASSERT_EQUAL_size_t(0, ec_serialize_pdo_out(&out, buf, sizeof(buf)));
}
