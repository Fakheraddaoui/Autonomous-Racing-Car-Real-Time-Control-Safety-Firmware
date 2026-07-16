#ifndef ETHERCAT_PARSER_H
#define ETHERCAT_PARSER_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* Process-data image exchanged each 1ms EtherCAT cycle */
typedef struct {
    int32_t  wheel_count[4];
    int16_t  steering_angle_centideg;
    int16_t  imu_accel[3];   /* mg */
    int16_t  imu_gyro[3];    /* 0.1 dps */
    uint16_t status_word;
    uint16_t crc;
} ec_pdo_in_t;

typedef struct {
    int16_t  motor_pwm[2];      /* -1000..1000 */
    int16_t  steering_cmd_centideg;
    uint16_t control_word;
} ec_pdo_out_t;

#define EC_STATUS_OP_MASK   0x000Fu
#define EC_STATUS_OP        0x0008u
#define EC_PDO_IN_WIRE_SIZE 36u

uint16_t ec_crc16(const uint8_t *data, size_t len);
/* Returns true if frame parsed and CRC valid */
bool ec_parse_pdo_in(const uint8_t *buf, size_t len, ec_pdo_in_t *out);
size_t ec_serialize_pdo_out(const ec_pdo_out_t *in, uint8_t *buf, size_t buflen);
bool ec_slave_operational(const ec_pdo_in_t *pdo);

#endif
