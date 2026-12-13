#pragma once

#include "vk_ui.h"

#include <stdint.h>

/*
 * ST7735S 160x80 面板驱动 + LVGL 显示注册。
 *
 * 分层:
 *   lcd_init()      纯硬件: 电源/复位/SPI 总线/面板初始化序列 (背光在 backlight.c);
 *   lcd_lvgl_init() 在 UI 任务里创建 lv_display, 挂双缓冲局部刷新回调。
 *
 * 刷新策略 (旧实现的闪烁根因):
 *   旧代码每次模型变化都同步刷完整屏 (80 次 SPI 事务), 面板边扫描边被改写,
 *   且刷屏阻塞控制循环。现在改成 LVGL 的 PARTIAL + 双缓冲:
 *   只发送脏矩形, 每块最大 160x20 (6.4KB), 单次 DMA 事务完成。
 */
void lcd_init(void);

/** 创建 LVGL display (必须在 lv_init() 之后、UI 任务里调用)。 */
void lcd_lvgl_init(void);
