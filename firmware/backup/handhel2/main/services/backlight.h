#pragma once

#include <stdbool.h>
#include <stdint.h>

/** NVS / 上电默认亮度 (8 bit, 64/255 ≈ 25%)。 */
#define BACKLIGHT_DUTY_DEFAULT 64

/**
 * 背光服务 (LEDC) —— 全工程唯一操作 PIN_LCD_BLK 的地方。
 *
 * 为什么要单独一层:
 *   旧代码里 `lcd_set_backlight()` 既被 UI 绘制路径调用, 又被息屏逻辑调用,
 *   还被 WiFi 回调里的主机指令调用, 三者没有互斥; 更糟的是"息屏关灯"和
 *   "唤醒恢复亮度"共用同一个 duty 变量, 主机下发 duty=0 之后唤醒就等于
 *   恢复成 0 —— 表现为"莫名其妙黑屏, 按键也不亮"。
 *   现在 duty(用户设定) 与 blank(息屏) 分开保存, 有效亮度 = blank ? 0 : duty。
 *   任何上下文都可以调用, 内部用互斥量串行化。
 */
/** 初始化 LEDC 并记录用户亮度。注意: 以"熄"启动, 由 UI 首帧完成后点亮。 */
void backlight_init(uint8_t duty);

/** 设定用户亮度 (0..255)。息屏期间只记录, 不点灯。 */
void backlight_set(uint8_t duty);

/** 当前用户亮度 (不是有效亮度)。 */
uint8_t backlight_get(void);

/** 息屏开关: true 立即灭灯, false 恢复用户亮度。 */
void backlight_blank(bool blank);

bool backlight_is_blank(void);
