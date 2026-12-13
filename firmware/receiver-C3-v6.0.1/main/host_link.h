#pragma once

#include "vk_hid.h"

#include <stdbool.h>
#include <stdint.h>

/* "Host link" = everything that used to be vk_usb.c on the ESP32-S3 build:
 *
 *   S3 (USB OTG / TinyUSB)          C3 (this file)
 *   ------------------------------  -------------------------------------
 *   HID keyboard  -> tud_hid_*      BLE HID keyboard (ble_hid.c)
 *   CDC console   -> tud_cdc_*      USB-Serial/JTAG CDC (driver + line task)
 *   UAC microphone                  (no sink: dropped, see README)
 *   NVS keymap / time / backlight   unchanged (same "vk" namespace, same keys)
 */

void host_init(void);

/** True when a key report can be pushed right now. */
bool host_hid_ready(void);

/** One attempt. False means the host has not taken the report yet — the caller
 *  must retry (a dropped all-zero report leaves modifiers stuck). */
bool host_try_report(uint8_t modifiers, uint8_t keycode);

void host_send_report(const vk_hid_report_t *r);

/** Console line output on the USB-Serial/JTAG CDC port (the keymap web page
 *  reads those lines; ESP_LOG output goes to UART0 instead). */
void host_console_printf(const char *fmt, ...);

uint32_t host_unix_time(void);
void host_set_unix_time(uint32_t unix_time);

/** Re-send last backlight duty to the paired handheld (no-op if unpaired). */
void host_push_backlight(void);
/** Re-send idle-blank flag to the paired handheld (no-op if unpaired). */
void host_push_idle(void);
/** Re-send RF eco flag to the paired handheld (no-op if unpaired). */
void host_push_eco(void);
/** Cache handheld telemetry from ESP-NOW heartbeat/status. */
void host_hh_update(uint8_t battery, uint8_t flags);
void host_hh_tick(uint32_t now_ms);
/** True while a handheld has spoken recently and a peer is bound. */
bool host_hh_linked(void);
/** Immediately push wall clock to paired handheld via heartbeat. */
void host_push_time(void);
/** True while a BLE HID host (PC / phone) is connected. */
bool host_ble_connected(void);
