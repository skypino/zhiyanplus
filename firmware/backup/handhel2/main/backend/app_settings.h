#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * NVS 配置读写 (namespace "vk") —— 后台唯一的持久化入口。
 *
 * 键位沿用旧固件, 升级不丢设置:
 *   unix  u32  最后一次可信时间
 *   bl    u8   背光亮度
 *   idle  u8   自动息屏开关
 *   idlet u32  自动息屏超时 (ms)   ← 新增: 旧固件只存在 RAM 里, 重启回 20s
 *   eco   u8   RF 省电模式
 */

uint8_t settings_load_backlight(void);
void settings_save_backlight(uint8_t duty);

bool settings_load_idle_enabled(void);
void settings_save_idle_enabled(bool enabled);

uint32_t settings_load_idle_timeout_ms(void);
void settings_save_idle_timeout_ms(uint32_t timeout_ms);

bool settings_load_eco(void);
void settings_save_eco(bool enabled);

void settings_save_unix(uint32_t unix_time);
