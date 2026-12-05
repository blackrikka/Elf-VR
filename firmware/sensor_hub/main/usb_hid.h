/*
 * usb_hid.h - Vendor-defined USB HID transport (native USB, 64-byte reports, 1 kHz).
 */
#ifndef USB_HID_H
#define USB_HID_H

#include <stdbool.h>

#include "esp_err.h"
#include "hub_report.h"

/* Installs TinyUSB with the HID interface. UNTESTED: descriptors (VID/PID TBD). */
esp_err_t usb_hid_init(void);

/* Queues one 64-byte report. Non-blocking; returns false when the host is not
 * ready or the endpoint is busy (the sample is then dropped and the host sees
 * the gap through seq). */
bool usb_hid_submit(const hub_report_t *report);

#endif /* USB_HID_H */
