/*
 * hub_report.h - Host-facing USB HID report layout (64 bytes, little-endian).
 *
 * Byte layout (offset: field):
 *    0: uint32  seq              sample counter (wraps at 2^32)
 *    4: uint32  timestamp_us     INT1 capture time, low 32 bits (wraps every ~71.6 min)
 *    8: float   quat[4]          [w, x, y, z], body->world
 *   24: int16   gyro_raw[3]      raw gyro LSB
 *   30: int16   accel_raw[3]     raw accel LSB
 *   36: float   gyro_bias[3]     ESKF gyro bias estimate (rad/s)
 *   48: uint16  flags            bit0 accel update applied, bit1 boot calibration done
 *   50: uint8   reserved[14]     zero
 *
 * Total 64 bytes. Compiled as packed; the static assert below guards the size.
 */
#ifndef HUB_REPORT_H
#define HUB_REPORT_H

#include <stdint.h>

#define HUB_REPORT_SIZE          64
#define HUB_FLAG_ACCEL_UPDATE    (1u << 0)
#define HUB_FLAG_BOOT_CAL_DONE   (1u << 1)

typedef struct __attribute__((packed)) {
    uint32_t seq;
    uint32_t timestamp_us;
    float    quat[4];
    int16_t  gyro_raw[3];
    int16_t  accel_raw[3];
    float    gyro_bias[3];
    uint16_t flags;
    uint8_t  reserved[14];
} hub_report_t;

_Static_assert(sizeof(hub_report_t) == HUB_REPORT_SIZE, "hub_report_t must be 64 bytes");

#endif /* HUB_REPORT_H */
