#pragma once

#include <stdbool.h>
#include <stdint.h>

void status_led_init(void);

/** Update the single blue LED. Safe to call every loop (~20 ms).
 *
 *  handheld     : an ESP-NOW peer is bound and its heartbeat is alive
 *  voice_held   : Voice (PTT) is down, i.e. a key report is being held
 *  host         : a BLE HID host (PC / phone) is connected
 */
void status_led_tick(uint32_t now_ms, bool handheld, bool voice_held, bool host);
