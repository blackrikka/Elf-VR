/*
 * usb_hid.c - Vendor-defined HID report at 1 kHz over native USB.
 *
 * UNTESTED: built against the esp_tinyusb API as documented for ESP-IDF 5.x.
 * Device and configuration descriptors (VID/PID, strings, endpoint setup) are
 * TODO and must be added before the host can enumerate the device.
 */
#include "usb_hid.h"

#include <string.h>

#include "esp_log.h"
#include "esp_tinyusb.h"
#include "tusb.h"

static const char *TAG = "usb_hid";

/* Vendor-defined usage page 0xFF00, one 64-byte input report, report ID 0. */
static const uint8_t s_report_desc[] = {
    0x06, 0x00, 0xFF,       /* Usage Page (Vendor Defined 0xFF00)  */
    0x09, 0x01,             /* Usage (0x01)                        */
    0xA1, 0x01,             /* Collection (Application)            */
    0x09, 0x02,             /*   Usage (0x02)                      */
    0x15, 0x00,             /*   Logical Minimum (0)               */
    0x26, 0xFF, 0x00,       /*   Logical Maximum (255)             */
    0x75, 0x08,             /*   Report Size (8)                   */
    0x95, HUB_REPORT_SIZE,  /*   Report Count (64)                 */
    0x81, 0x02,             /*   Input (Data, Var, Abs)            */
    0xC0                    /* End Collection                      */
};

/* TinyUSB callback: HID report descriptor for interface `instance`. */
uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return s_report_desc;
}

esp_err_t usb_hid_init(void)
{
    /* TODO: fill tinyusb_config_t for the esp_tinyusb version in use
     * (device descriptor, configuration descriptor with one HID interface,
     * IN endpoint 0x81 with max packet 64 and bInterval 1 for 1 kHz polling). */
    tinyusb_config_t tusb_cfg;
    memset(&tusb_cfg, 0, sizeof(tusb_cfg));
    esp_err_t err = tinyusb_driver_install(&tusb_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tinyusb_driver_install: %s", esp_err_to_name(err));
    }
    return err;
}

bool usb_hid_submit(const hub_report_t *report)
{
    if (!tud_hid_ready()) {
        return false;
    }
    return tud_hid_report(0, report, sizeof(*report));
}
