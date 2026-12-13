#pragma once

#include "driver/gpio.h"

/* 板型：Waveshare ESP32-S3-Zero（原硬件是 ESP32-S3 SuperMini）
 *
 * Zero 板上那颗 WS2812 RGB 灯接在 GPIO21（SuperMini 是 GPIO48，已不再使用）。
 * 覆盖方式：编译时加 -DPIN_STATUS_LED=GPIO_NUM_48 即可换回或换到别的脚，
 * 不用改源码（见 WINDOWS_BUILD.md §5）。
 *
 * 接线注意：GPIO21 在 S3-Zero 上是排针引出的普通 IO，与 USB（GPIO19/20）、
 * UART0 控制台（GPIO43/44）都不冲突；ESP-NOW 用的是射频，不占 GPIO。 */
#ifndef PIN_STATUS_LED
#define PIN_STATUS_LED GPIO_NUM_21
#endif
