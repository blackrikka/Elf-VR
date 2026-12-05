/*
 * icm45686.c - ICM-45686 SPI plumbing and INT1 data-ready timestamp capture.
 *
 * UNTESTED: the ESP-IDF build could not be run in this environment.
 */
#include "icm45686.h"

#include <stdatomic.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_intr_alloc.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "hub_config.h"

static const char *TAG = "icm45686";

static spi_device_handle_t s_dev;
static bool s_bus_ready;

/* ---- INT1 timestamp ring: single producer (ISR), single consumer (task). ----
 * head is written only by the ISR, tail only by the task. Release/acquire
 * ordering publishes each timestamp before the head index that exposes it. */
#define RING_MASK (HUB_TS_RING_SIZE - 1)
_Static_assert((HUB_TS_RING_SIZE & RING_MASK) == 0, "HUB_TS_RING_SIZE must be a power of two");

static uint64_t s_ts_ring[HUB_TS_RING_SIZE];
static atomic_uint_fast32_t s_ring_head;
static atomic_uint_fast32_t s_ring_tail;
static volatile uint32_t s_ts_dropped;
static TaskHandle_t s_notify_task;

static void IRAM_ATTR int1_isr(void *arg)
{
    BaseType_t woken = pdFALSE;
    uint32_t head = atomic_load_explicit(&s_ring_head, memory_order_relaxed);
    uint32_t tail = atomic_load_explicit(&s_ring_tail, memory_order_acquire);

    if (head - tail >= HUB_TS_RING_SIZE) {
        s_ts_dropped++;
    } else {
        s_ts_ring[head & RING_MASK] = (uint64_t)esp_timer_get_time();
        atomic_store_explicit(&s_ring_head, head + 1, memory_order_release);
    }

    if (s_notify_task != NULL) {
        vTaskNotifyGiveFromISR(s_notify_task, &woken);
    }
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
    (void)arg;
}

bool icm_ts_pop(uint64_t *ts_us)
{
    uint32_t tail = atomic_load_explicit(&s_ring_tail, memory_order_relaxed);
    uint32_t head = atomic_load_explicit(&s_ring_head, memory_order_acquire);
    if (tail == head) {
        return false;
    }
    *ts_us = s_ts_ring[tail & RING_MASK];
    atomic_store_explicit(&s_ring_tail, tail + 1, memory_order_release);
    return true;
}

uint32_t icm_ts_dropped(void)
{
    return s_ts_dropped;
}

esp_err_t icm_init(void)
{
    spi_bus_config_t buscfg;
    spi_device_interface_config_t devcfg;
    esp_err_t err;

    memset(&buscfg, 0, sizeof(buscfg));
    buscfg.mosi_io_num = HUB_PIN_IMU_MOSI;
    buscfg.miso_io_num = HUB_PIN_IMU_MISO;
    buscfg.sclk_io_num = HUB_PIN_IMU_SCLK;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = 64;

    err = spi_bus_initialize(HUB_IMU_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(err));
        return err;
    }
    s_bus_ready = true;

    memset(&devcfg, 0, sizeof(devcfg));
    devcfg.clock_speed_hz = HUB_IMU_SPI_CLOCK_HZ;
    /* TODO(DS-000577): SPI mode (CPOL/CPHA) and maximum clock. */
    devcfg.mode = 0;
    devcfg.spics_io_num = HUB_PIN_IMU_CS;
    devcfg.queue_size = 4;

    err = spi_bus_add_device(HUB_IMU_SPI_HOST, &devcfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device: %s", esp_err_to_name(err));
        return err;
    }

    /* TODO(DS-000577): software reset, WHO_AM_I check, power mode,
     * gyro/accel FSR and ODR, FIFO or data-ready configuration.
     * Not implemented: register addresses and values must come from the datasheet. */
    ESP_LOGW(TAG, "device configuration not implemented (register map TODO)");
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t icm_spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t t;

    if (!s_bus_ready || s_dev == NULL || len == 0 || len > 64) {
        return ESP_ERR_INVALID_STATE;
    }
    memset(&t, 0, sizeof(t));
    t.length = 8 * len;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    return spi_device_polling_transmit(s_dev, &t);
}

esp_err_t icm_read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    /* TODO(DS-000577): read-command header byte (address encoding and read flag).
     * The header is built here, then icm_spi_xfer(tx, rx, 1 + len) returns the data
     * after the header bytes. */
    (void)reg;
    (void)buf;
    (void)len;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t icm_write_reg(uint8_t reg, uint8_t value)
{
    /* TODO(DS-000577): write-command header byte and register address. */
    (void)reg;
    (void)value;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t icm_read_sample(icm_raw_sample_t *out)
{
    /* TODO(DS-000577): burst-read the gyro and accel data registers (12 bytes
     * after the header) and unpack them into out->gyro / out->accel.
     * The timestamp field is filled from the ISR capture, which the caller pops
     * with icm_ts_pop() before this call. */
    (void)out;
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t icm_int1_start(TaskHandle_t notify_task)
{
    gpio_config_t io;
    esp_err_t err;

    s_notify_task = notify_task;

    memset(&io, 0, sizeof(io));
    io.pin_bit_mask = 1ULL << HUB_PIN_IMU_INT1;
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    /* TODO(DS-000577): INT1 polarity and push-pull/open-drain setting. */
    io.intr_type = GPIO_INTR_POSEDGE;
    err = gpio_config(&io);
    if (err != ESP_OK) {
        return err;
    }

    err = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;  /* ESP_ERR_INVALID_STATE: already installed */
    }
    return gpio_isr_handler_add(HUB_PIN_IMU_INT1, int1_isr, NULL);
}

void icm_raw_to_units(const icm_raw_sample_t *raw, float gyro_rad_s[3], float accel_g[3])
{
    int i;
    for (i = 0; i < 3; i++) {
        gyro_rad_s[i] = (float)raw->gyro[i] * ICM_GYRO_RAD_S_PER_LSB;
        accel_g[i] = (float)raw->accel[i] * ICM_ACCEL_G_PER_LSB;
    }
}
