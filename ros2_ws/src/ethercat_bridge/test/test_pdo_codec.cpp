#include <gtest/gtest.h>
#include <cstring>
#include "ethercat_bridge/pdo_codec.hpp"

static void make_frame(uint8_t* buf)
{
    std::memset(buf, 0, 36);
    buf[0] = 0xE8; buf[1] = 0x03;         // wheel 0 = 1000
    buf[16] = 0xDC; buf[17] = 0x05;       // steering = 15.00 deg
    buf[32] = 0x08;                        // OP
    const uint16_t crc = ecb::crc16(buf, 34);
    buf[34] = crc & 0xFF; buf[35] = crc >> 8;
}

TEST(PdoCodec, DecodesValidFrame)
{
    uint8_t buf[36]; make_frame(buf);
    auto fb = ecb::decode_pdo(buf, sizeof(buf));
    ASSERT_TRUE(fb.has_value());
    EXPECT_EQ(fb->counts[0], 1000);
    EXPECT_NEAR(fb->steering_deg, 15.0, 1e-9);
    EXPECT_TRUE(fb->operational);
}

TEST(PdoCodec, RejectsCorruptedCrc)
{
    uint8_t buf[36]; make_frame(buf);
    buf[3] ^= 0x55;
    EXPECT_FALSE(ecb::decode_pdo(buf, sizeof(buf)).has_value());
}

TEST(PdoCodec, RejectsShortBuffer)
{
    uint8_t buf[36]; make_frame(buf);
    EXPECT_FALSE(ecb::decode_pdo(buf, 20).has_value());
}

TEST(EncodeCmd, ProducesValidCrcFrame)
{
    uint8_t buf[10];
    ASSERT_EQ(ecb::encode_cmd(2.5, 0.1, buf, sizeof(buf)), 10u);
    EXPECT_EQ(ecb::crc16(buf, 8),
              static_cast<uint16_t>(buf[8] | (buf[9] << 8)));
    // speed field: 2500 mm/s little-endian
    EXPECT_EQ(buf[0], 0xC4);
    EXPECT_EQ(buf[1], 0x09);
}

TEST(EncodeCmd, RejectsShortBuffer)
{
    uint8_t buf[4];
    EXPECT_EQ(ecb::encode_cmd(1.0, 0.0, buf, sizeof(buf)), 0u);
}
