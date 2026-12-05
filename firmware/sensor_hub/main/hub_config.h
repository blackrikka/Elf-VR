/*
 * hub_config.h - Pin map and timing constants for the sensor hub.
 */
#ifndef HUB_CONFIG_H
#define HUB_CONFIG_H

/* ICM-45686 SPI wiring (SPI2 / FSPI IO_MUX default pins). */
#define HUB_PIN_IMU_CS      10
#define HUB_PIN_IMU_MOSI    11
#define HUB_PIN_IMU_SCLK    12
#define HUB_PIN_IMU_MISO    13
#define HUB_PIN_IMU_INT1    4

#define HUB_IMU_SPI_HOST    SPI2_HOST          /* FSPI on ESP32-S3 */
/* TODO(datasheet DS-000577): confirm the maximum SPI clock for the chosen mode. */
#define HUB_IMU_SPI_CLOCK_HZ (4 * 1000 * 1000)

/* Sample rates. */
#define HUB_GYRO_ODR_HZ          1000   /* gyro samples per second (1 kHz)     */
#define HUB_ACCEL_DECIMATION     5      /* accel update every 5th gyro (200 Hz) */
#define HUB_BOOT_CAL_SAMPLES     2000   /* stationary gyro average at boot (2 s) */

/* Sensor task placement. Core 1 keeps the Wi-Fi/BT-free core 0 for USB. */
#define HUB_SENSOR_TASK_CORE     1
#define HUB_SENSOR_TASK_PRIO     22
#define HUB_SENSOR_TASK_STACK    4096

/* Interrupt timestamp ring (power of two). */
#define HUB_TS_RING_SIZE         64

#endif /* HUB_CONFIG_H */
