#pragma once

#include <stdbool.h>
#include <stdint.h>

/* BLE HID keyboard — the C3 replacement for the S3 firmware's USB HID
 * interface (the C3 has no USB OTG peripheral, only USB-Serial/JTAG). */

#define BLE_HID_NAME "Zhiyan Receiver"

/** Bring up Bluedroid + the HID-over-GATT keyboard and start advertising.
 *  Returns false when the BLE stack could not start; the ESP-NOW side keeps
 *  working regardless (keys are then only mirrored to the CDC console). */
bool ble_hid_init(void);

/** True while a host is connected (and therefore reports can be pushed). */
bool ble_hid_host_connected(void);

/** One attempt to push a boot-keyboard report (modifiers + one keycode).
 *  False means "not accepted yet" — the caller latches and retries. */
bool ble_hid_try_report(uint8_t modifiers, uint8_t keycode);

/** Release every key/modifier (all-zero report). Safe to call when idle. */
void ble_hid_release_all(void);

/** Number of bonded peers known to the BLE stack (0 when unknown). */
int ble_hid_bond_count(void);

/** Restart advertising (called on boot and after a disconnect). */
void ble_hid_start_adv(void);
