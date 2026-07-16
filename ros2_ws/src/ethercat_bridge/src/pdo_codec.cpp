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

} // namespace ecb
