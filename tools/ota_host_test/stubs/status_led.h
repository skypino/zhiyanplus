#pragma once
/* status_led 的宿主桩（真实实现在 receiver/main/status_led.c，依赖 RMT/WS2812） */
#include <stdbool.h>
void status_led_init(void);
void status_led_tick(uint32_t now_ms, bool linked, bool voice_held);
void status_led_set_ota_mode(bool on);
bool status_led_ota_mode(void);
