/*
 * icm45686.h - TDK ICM-45686 6-axis IMU driver (SPI, INT1 data-ready).
 *
 * Status: SPI plumbing and the INT1 timestamp ISR are implemented.
 * Register-level configuration is NOT implemented: every such call returns
 * ESP_ERR_NOT_SUPPORTED until the register map is filled in from the datasheet
 * (TDK DS-000577). See firmware/sensor_hub/README.md, section TODO.
 */
#ifndef ICM45686_H
#define ICM45686_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Unit conversion. NAN until the full-scale range is chosen from the datasheet,
 * so that unconfigured use shows up as NaN instead of silently wrong numbers. */
#define ICM_GYRO_RAD_S_PER_LSB   (__builtin_nanf(""))   /* TODO(DS-000577): gyro FSR */
#define ICM_ACCEL_G_PER_LSB      (__builtin_nanf(""))   /* TODO(DS-000577): accel FSR */

typedef struct {
    int16_t  gyro[3];         /* raw LSB */
    int16_t  accel[3];        /* raw LSB */
    uint64_t isr_timestamp_us;/* esp_timer time captured in the INT1 ISR */
} icm_raw_sample_t;

/* Bus and GPIO setup. Device configuration returns ESP_ERR_NOT_SUPPORTED. */
esp_err_t icm_init(void);

/* Full-duplex SPI transfer of len bytes (plumbing; framing is device-specific). */
esp_err_t icm_spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len);

/* Register access. Frame header encoding is a TODO (see icm45686.c). */
esp_err_t icm_read_regs(uint8_t reg, uint8_t *buf, size_t len);
esp_err_t icm_write_reg(uint8_t reg, uint8_t value);

/* Reads one sample (gyro + accel) burst. */
esp_err_t icm_read_sample(icm_raw_sample_t *out);

/* Enables the INT1 ISR; each data-ready edge gives a notification to notify_task. */
esp_err_t icm_int1_start(TaskHandle_t notify_task);

/* Pops one captured INT1 timestamp (task context). Returns false if none. */
bool icm_ts_pop(uint64_t *ts_us);

/* Number of INT1 captures dropped because the ring was full (since boot). */
uint32_t icm_ts_dropped(void);

/* Converts raw samples to SI units (rad/s and g). Returns NaN values until the
 * LSB constants above are defined. */
void icm_raw_to_units(const icm_raw_sample_t *raw, float gyro_rad_s[3], float accel_g[3]);

#endif /* ICM45686_H */
