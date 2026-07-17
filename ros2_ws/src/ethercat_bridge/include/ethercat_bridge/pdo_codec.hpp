#pragma once
#include <cstdint>
#include <array>
#include <optional>

namespace ecb {

struct WheelFeedback {
    std::array<int32_t, 4> counts{};
    double steering_deg{0.0};
    bool operational{false};
};

// Mirrors the MCU-side wire format (36 bytes, CRC-16/CCITT-FALSE trailer).
std::optional<WheelFeedback> decode_pdo(const uint8_t* buf, std::size_t len);

// PDO_OUT command frame (10 bytes): speed mm/s (i32), steer centideg (i16),
// flags (u16), CRC-16 (u16). Returns bytes written, 0 if buf too small.
std::size_t encode_cmd(double speed_mps, double steer_rad,
                       uint8_t* buf, std::size_t len);

uint16_t crc16(const uint8_t* d, std::size_t n);

} // namespace ecb
