#pragma once

#include "power_state.h"

#include <stdbool.h>
#include <stdint.h>

#include "esp_sleep.h"

/*
 * 深度睡眠管理器。
 *
 * 功耗阶梯 (这是本模块存在的理由):
 *   ① 正常工作      ~80-120mA  (WiFi/ESP-NOW 常开 + 屏幕 + 背光)
 *   ② 息屏           ~40-60mA  (背光关, 屏幕不刷, RF 仍在)
 *   ③ eco 省电       ~20-30mA  (RF 占空比唤醒)
 *   ④ 深度睡眠        ~20-40uA (主核断电, 只剩 ULP + RTC, 按键可唤醒)
 * 只有进入 ④ 才是数量级的省电, ①②③ 都是同一量级的微调。
 *
 * 进入条件: 屏幕已息屏 且 持续无动作 >= SLEEP_AFTER_BLANK_MS。
 * 唤醒条件: 三个按键任一按下 (低电平) / ULP 低电量。
 *
 * ⚠️ 唤醒源只有 Yes(GPIO10) / No(GPIO9) 两个键。
 *   Voice(GPIO0) 是 ESP32-S3 的 strapping 脚, 按住它唤醒会让 ROM 进入
 *   下载模式 (代码还没跑起来, 无法补救), 所以 SLEEP_WAKE_ON_VOICE_KEY=0。
 *   按 Voice 不会叫醒设备, 但运行状态下它的对讲功能不受影响。
 */
#ifndef SLEEP_AFTER_BLANK_MS
#define SLEEP_AFTER_BLANK_MS 15000u /* 息屏后再等 15s 才睡, 避免频繁重启 */
#endif

/*
 * 是否把 GPIO0 (Voice) 列入唤醒源 —— **默认关闭**。
 *
 * 原因: GPIO0 是 ESP32-S3 的 strapping 脚。深度睡眠唤醒时它若仍为低,
 * ROM 会在我们的代码跑起来之前采样并进入下载模式, 表现为"按 Voice 唤醒
 * 后设备不启动"。这个采样发生在 ROM 里, 应用层无法补救。
 *
 * 所以深睡唤醒只认 Yes(GPIO10) / No(GPIO9) 两个键。
 * Voice 键在**运行状态**下功能完全不受影响 (语音对讲 / BLE 媒体都照旧),
 * 只是不能把设备从深睡叫醒。
 *
 * 确实需要三键唤醒时, 在这里或 CMakeLists 里定义成 1 —— 但要先确认
 * 板上有 GPIO0 外部上拉, 并且用户是"点按"而非"按住"。
 */
#ifndef SLEEP_WAKE_ON_VOICE_KEY
#define SLEEP_WAKE_ON_VOICE_KEY 0
#endif

#ifndef ULP_SAMPLE_PERIOD_US
#define ULP_SAMPLE_PERIOD_US (60u * 1000u * 1000u) /* ULP 每 60s 采一次电池 */
#endif

/** 启动电源服务 (独立任务, 监视息屏时长并触发深睡)。 */
void power_service_start(void);

/** 本次启动是否由深度睡眠唤醒 (而非上电/复位/烧录)。 */
bool power_woke_from_sleep(void);

/**
 * 唤醒原因位图 (IDF 6: esp_sleep_get_wakeup_causes)。
 * 0 = 非睡眠唤醒 (上电/复位/烧录)。用 BIT(ESP_SLEEP_WAKEUP_xxx) 判断具体来源。
 */
uint32_t power_wake_causes(void);

/** 是否由 ULP 低电量触发唤醒。 */
bool power_woke_on_low_battery(void);

/**
 * 用"睡前 wall clock + RTC 计数器差值"恢复唤醒后的系统时间。
 *
 * 深睡期间主核断电, `time(NULL)` 会回到 1970 —— 但 RTC 慢速时钟没停,
 * `esp_rtc_get_time_us()` 跨深睡单调递增 (IDF 用 retained memory 维护),
 * 所以 `now_rtc - sleep_rtc` 就是真实睡了多久。
 *
 * 返回 true 时 `*unix_out` 是估算的当前时间, 调用方应 settimeofday ;
 * 返回 false 表示没有可用基线 (睡前就没同步过时间 / 计数器被重置 / 差值不合理),
 * 调用方应显示"--:--"并等待网络时间。
 *
 * ⚠️ 这是**估算值**, 精度取决于 RTC_SLOW_CLK:
 *   内部 RC (~150kHz, CONFIG_RTC_CLK_SRC_INT_RC) 约 ±5%, 睡 1 小时可差数分钟;
 *   外部 32.768kHz 晶振 (CONFIG_RTC_CLK_SRC_EXT_CRYS) 可到 ±20ppm (秒级/天)。
 *   所以拿到网络时间后必须覆盖它。
 */
bool power_time_restore(uint32_t *unix_out);

/**
 * 尝试进入深度睡眠。
 * 保存模式到 RTC、配置按键+ULP 唤醒源、启动 ULP, 然后 esp_deep_sleep_start()。
 *
 * 返回 false 表示**中途放弃** (标题已恢复): 复检发现用户已按键唤醒屏幕,
 * 或还有按键被按住 (电平触发会立刻把设备叫醒, 形成睡-醒死循环)。
 * 返回 true 理论上不会发生 —— 成功时函数不返回。
 */
bool power_enter_deep_sleep(void);
