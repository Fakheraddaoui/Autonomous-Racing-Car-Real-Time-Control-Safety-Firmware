#include "ethercat_parser.h"
#include <string.h>

/* CRC-16/CCITT-FALSE */
uint16_t ec_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int16_t  rd16s(const uint8_t *p){ return (int16_t)rd16(p); }
static int32_t  rd32s(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

bool ec_parse_pdo_in(const uint8_t *buf, size_t len, ec_pdo_in_t *out)
{
    if (len < EC_PDO_IN_WIRE_SIZE) return false;

    const uint16_t rx_crc = rd16(&buf[EC_PDO_IN_WIRE_SIZE - 2]);
    if (ec_crc16(buf, EC_PDO_IN_WIRE_SIZE - 2) != rx_crc) return false;

    size_t o = 0;
    for (int i = 0; i < 4; i++) { out->wheel_count[i] = rd32s(&buf[o]); o += 4; }
    out->steering_angle_centideg = rd16s(&buf[o]); o += 2;
    for (int i = 0; i < 3; i++) { out->imu_accel[i] = rd16s(&buf[o]); o += 2; }
    for (int i = 0; i < 3; i++) { out->imu_gyro[i]  = rd16s(&buf[o]); o += 2; }
    o += 2; /* reserved/padding bytes 30-31 (frame layout: status at offset 32) */
    out->status_word = rd16(&buf[o]); o += 2;
    out->crc = rx_crc;
    return true;
}

size_t ec_serialize_pdo_out(const ec_pdo_out_t *in, uint8_t *buf, size_t buflen)
{
    const size_t need = 2*2 + 2 + 2 + 2; /* pwm[2], steer, ctrl, crc */
    if (buflen < need) return 0;
    size_t o = 0;
    for (int i = 0; i < 2; i++) {
        buf[o++] = (uint8_t)(in->motor_pwm[i] & 0xFF);
        buf[o++] = (uint8_t)((in->motor_pwm[i] >> 8) & 0xFF);
    }
    buf[o++] = (uint8_t)(in->steering_cmd_centideg & 0xFF);
    buf[o++] = (uint8_t)((in->steering_cmd_centideg >> 8) & 0xFF);
    buf[o++] = (uint8_t)(in->control_word & 0xFF);
    buf[o++] = (uint8_t)((in->control_word >> 8) & 0xFF);
    const uint16_t crc = ec_crc16(buf, o);
    buf[o++] = (uint8_t)(crc & 0xFF);
    buf[o++] = (uint8_t)((crc >> 8) & 0xFF);
    return o;
}

bool ec_slave_operational(const ec_pdo_in_t *pdo)
{
    return (pdo->status_word & EC_STATUS_OP_MASK) == EC_STATUS_OP;
}
