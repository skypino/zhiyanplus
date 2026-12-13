#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * 掉电不丢的状态契约 —— deep sleep 期间唯一可靠的存储。
 *
 * 为什么用 RTC_DATA_ATTR 而不是 NVS:
 *   · NVS 写一次要擦整页 (数十毫秒 + 闪存磨损), 而进出睡眠可能每小时几十次;
 *   · RTC_DATA_ATTR 变量落在 RTC_SLOW_MEM, 深度睡眠期间供电保持, 读写是普通
 *     RAM 访问, 零成本;
 *   · 代价: 断电 (换电池) 会丢 —— 所以带 magic 校验, 校验不过就按冷启动处理。
 *
 * 注意: 只有 RTC_SLOW_MEM 里的东西能活过 deep sleep。普通 static 变量、
 * 堆上的对象、LVGL 控件树全部会消失, 唤醒后必须重新构建。
 */

#define POWER_RTC_MAGIC 0x564B5053u /* 'VKPS' */

typedef enum {
    POWER_MODE_ESPNOW = 0, /* 主通道: ESP-NOW 遥控 + 语音 */
    POWER_MODE_BLE = 1,    /* 备用通道: BLE HID 媒体遥控 */
} power_mode_t;

typedef struct {
    uint32_t magic;      /* == POWER_RTC_MAGIC 才认为内容有效 */
    uint8_t mode;        /* power_mode_t, 唤醒后恢复同一通道 */
    uint8_t low_warned;  /* 本次电量周期内已提示过低电量 */
    uint16_t battery_pct; /* 睡眠前最后一次可信电量 */
    uint32_t sleep_count; /* 累计睡眠次数 (调试用) */
    uint32_t wake_count;  /* 累计唤醒次数 (调试用) */
    uint8_t ulp_started;  /* ULP 是否至少成功启动过一次 —— 没启动过就不能读它的
                           * 共享变量 (RTC_SLOW_MEM 里是随机值, 读是 UB) */
    uint8_t low_wake_count; /* 本次电量周期内 ULP 低电量唤醒次数 (防风暴上限) */

    /* ---- 跨深睡的时间基线 ----
     * 深度睡眠时主核断电, esp_timer 与 settimeofday 设的系统时间全部丢失,
     * 唤醒后 time(NULL) 回到 1970。所以睡前沿这两个值:
     *   unix_at_sleep    进入深睡那一刻的 wall clock (秒)
     *   rtc_us_at_sleep  同一刻的 esp_rtc_get_time_us() 读数
     * 唤醒后两者相减 = 真实睡眠时长 (esp_rtc_get_time_us 由 IDF 用 retained
     * memory 维护, 跨 deep sleep 单调递增, 见 components/esp_hw_support/esp_clk.c)。
     * 于是可以恢复出"睡前时间 + 睡眠时长"的估算 wall clock, 不必等网络时间。
     */
    uint32_t unix_at_sleep;
    uint64_t rtc_us_at_sleep;
    uint8_t time_valid_at_sleep; /* 上面两个字段是否可信 */
} power_rtc_state_t;

/** 取 RTC 状态指针; 首次调用 (或断电后) 会初始化成 magic 有效、mode=ESP-NOW。 */
power_rtc_state_t *power_state(void);

/** 状态是否有效 (magic 匹配)。冷启动时为 false。 */
bool power_state_valid(void);

void power_state_set_mode(power_mode_t mode);
power_mode_t power_state_get_mode(void);
