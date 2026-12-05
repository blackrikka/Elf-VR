/*
 * main.c - ELF VR sensor hub: IMU -> ESKF -> USB HID at 1 kHz.
 *
 * Sensor task (core 1, high priority) is woken by the INT1 data-ready ISR.
 * Per gyro sample: ESKF predict; every 5th sample (200 Hz): accel update;
 * then one 64-byte report is queued to the host.
 *
 * Startup: the first HUB_BOOT_CAL_SAMPLES samples are averaged (head still)
 * to calibrate the gyro bias before the filter is used for output. The ESKF
 * with a large bias prior diverges in float32 (see README), so calibration is
 * required.
 *
 * UNTESTED: the ESP-IDF build was not run; the device register map is TODO.
 */
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "eskf.h"
#include "hub_config.h"
#include "hub_report.h"
#include "icm45686.h"
#include "usb_hid.h"

static const char *TAG = "hub";

typedef enum {
    PHASE_BOOT_CAL = 0,
    PHASE_RUN,
} hub_phase_t;

static TaskHandle_t s_sensor_task;

static void sensor_task(void *arg)
{
    eskf_t est;
    eskf_cfg_t cfg = eskf_cfg_icm45686_default();
    hub_phase_t phase = PHASE_BOOT_CAL;
    eskf_boot_cal_t cal;
    uint32_t n_gyro = 0;
    uint32_t seq = 0;
    const float dt = 1.0f / (float)HUB_GYRO_ODR_HZ;

    (void)arg;
    eskf_init(&est, &cfg);
    eskf_boot_cal_reset(&cal);

    for (;;) {
        uint64_t ts_us;

        /* Sleep until the INT1 ISR gives a notification. */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        while (icm_ts_pop(&ts_us)) {
            icm_raw_sample_t raw;
            float gyro[3];
            float accel[3];
            hub_report_t rep;
            uint16_t flags = 0;
            int i;

            if (icm_read_sample(&raw) != ESP_OK) {
                continue;  /* register-level read not implemented yet */
            }
            raw.isr_timestamp_us = ts_us;
            icm_raw_to_units(&raw, gyro, accel);
            n_gyro++;

            if (phase == PHASE_BOOT_CAL) {
                eskf_boot_cal_add(&cal, gyro, accel);
                if (cal.n >= HUB_BOOT_CAL_SAMPLES) {
                    /* Fails if the device was not still (|mean accel| not ~1 g). */
                    if (eskf_boot_calibrate(&est, &cal) == 0) {
                        phase = PHASE_RUN;
                        ESP_LOGI(TAG, "boot calibration done");
                    } else {
                        ESP_LOGW(TAG, "boot calibration rejected; restarting");
                        eskf_boot_cal_reset(&cal);
                    }
                }
                continue;
            }

            eskf_predict(&est, gyro, dt);
            if (n_gyro % HUB_ACCEL_DECIMATION == 0) {
                if (eskf_update_accel(&est, accel)) {
                    flags |= HUB_FLAG_ACCEL_UPDATE;
                }
            }
            flags |= HUB_FLAG_BOOT_CAL_DONE;

            /* Divergence guard tripped inside the filter: recalibrate. */
            if (!eskf_is_valid(&est)) {
                ESP_LOGW(TAG, "ESKF invalid; re-running boot calibration");
                eskf_boot_cal_reset(&cal);
                phase = PHASE_BOOT_CAL;
                continue;
            }

            memset(&rep, 0, sizeof(rep));
            rep.seq = seq++;
            rep.timestamp_us = (uint32_t)ts_us;
            {
                float q[4];
                float b[3];
                eskf_get_quat(&est, q);
                eskf_get_bias(&est, b);
                memcpy(rep.quat, q, sizeof(q));        /* packed struct: no direct &member */
                memcpy(rep.gyro_bias, b, sizeof(b));
            }
            for (i = 0; i < 3; i++) {
                rep.gyro_raw[i] = raw.gyro[i];
                rep.accel_raw[i] = raw.accel[i];
            }
            rep.flags = flags;
            (void)usb_hid_submit(&rep);
        }
    }
}

void app_main(void)
{
    esp_err_t err = usb_hid_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB init failed: %s", esp_err_to_name(err));
    }

    err = icm_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "IMU init failed (%s); sensor task not started", esp_err_to_name(err));
        return;
    }

    if (xTaskCreatePinnedToCore(sensor_task, "sensor", HUB_SENSOR_TASK_STACK, NULL,
                                HUB_SENSOR_TASK_PRIO, &s_sensor_task,
                                HUB_SENSOR_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "failed to create sensor task");
        return;
    }

    err = icm_int1_start(s_sensor_task);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "INT1 setup failed: %s", esp_err_to_name(err));
    }
}
