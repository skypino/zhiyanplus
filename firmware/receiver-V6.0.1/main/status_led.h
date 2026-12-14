#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * OTA 期 RGB 低功耗档（契约 docs/OTA_STABILITY_CONTRACT.md §4.3(a)）：
 *
 *   0  (默认)  OTA 期间 WS2812 全灭：led_strip_clear() 写全 0 并走一次 RMT 事务。
 *              编译期确定的路径，不引入任何定时器、任务或额外刷新。
 *   3 ~ 5      预留档：改为单色（绿）低频（1000 ms）低亮闪，
 *              亮度 = 255 × 百分比 / 100（3% → 7，5% → 12），最低 1。
 *              本轮不启用，只保留代码路径。
 */
#ifndef STATUS_LED_OTA_DIM_PERCENT
#define STATUS_LED_OTA_DIM_PERCENT 0
#endif

void status_led_init(void);

/** Update link/voice indication. Safe to call every loop (~20 ms). */
void status_led_tick(uint32_t now_ms, bool linked, bool voice_held);

/* OTA 期间强制全灭（含停止闪烁/动画）。幂等，可从任务上下文调用。 */
void status_led_set_ota_mode(bool on);
bool status_led_ota_mode(void);
