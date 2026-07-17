#include "ethercat_bridge/pdo_codec.hpp"

namespace ecb {

uint16_t crc16(const uint8_t* d, std::size_t n)
{
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < n; i++) {
        crc ^= static_cast<uint16_t>(d[i]) << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

static int32_t rd32(const uint8_t* p)
{
    return static_cast<int32_t>(uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
                                (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24));
}
static uint16_t rd16(const uint8_t* p) { return uint16_t(p[0] | (p[1] << 8)); }

std::optional<WheelFeedback> decode_pdo(const uint8_t* buf, std::size_t len)
{
    constexpr std::size_t kSize = 36;
    if (len < kSize) return std::nullopt;
    if (crc16(buf, kSize - 2) != rd16(&buf[kSize - 2])) return std::nullopt;

    WheelFeedback fb;
    for (int i = 0; i < 4; i++) fb.counts[i] = rd32(&buf[i * 4]);
    fb.steering_deg = static_cast<int16_t>(rd16(&buf[16])) / 100.0;
    fb.operational = (rd16(&buf[32]) & 0x000F) == 0x0008;
    return fb;
}

static void wr16(uint8_t* p, uint16_t v) { p[0] = uint8_t(v); p[1] = uint8_t(v >> 8); }
static void wr32(uint8_t* p, uint32_t v) { wr16(p, uint16_t(v)); wr16(p + 2, uint16_t(v >> 16)); }

std::size_t encode_cmd(double speed_mps, double steer_rad,
                       uint8_t* buf, std::size_t len)
{
    constexpr std::size_t kSize = 10;
    if (len < kSize) return 0;
    wr32(&buf[0], static_cast<uint32_t>(static_cast<int32_t>(speed_mps * 1000.0)));
    wr16(&buf[4], static_cast<uint16_t>(static_cast<int16_t>(steer_rad * 5729.578))); // rad -> centideg
    wr16(&buf[6], 0x0001); // enable
    wr16(&buf[8], crc16(buf, 8));
    return kSize;
}

} // namespace ecb
