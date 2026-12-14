/*
 * power_state.c —— 跨深度睡眠的状态保存
 *
 * 只有 RTC_SLOW_MEM 里的变量能活过 deep sleep。这里集中管理, 避免各处
 * 散落 RTC_DATA_ATTR 造成"到底谁在改这个字段"的混乱。
 */
#include "power_state.h"

#include "esp_attr.h"
#include "esp_log.h"

static const char *TAG = "power_state";

/* 落 RTC_SLOW_MEM: 深度睡眠保持供电, 换电池/长按复位才会丢。 */
static RTC_DATA_ATTR power_rtc_state_t s_rtc;

bool power_state_valid(void)
{
    return s_rtc.magic == POWER_RTC_MAGIC;
}

power_rtc_state_t *power_state(void)
{
    if (s_rtc.magic != POWER_RTC_MAGIC) {
        /* 冷启动 / 换过电池: 建立一份干净状态。
         * 注意不能用 memset 全清零再写 magic —— 保留白盒调试信息没意义,
         * 明确逐字段赋值更不容易漏。 */
        s_rtc.magic = POWER_RTC_MAGIC;
        s_rtc.mode = POWER_MODE_ESPNOW;
        s_rtc.low_warned = 0;
        s_rtc.battery_pct = 0;
        s_rtc.sleep_count = 0;
        s_rtc.wake_count = 0;
        /* 必须显式清零: RTC_SLOW_MEM 上电是随机值, 不清的话会被误判成
         * "ULP 已经跑过", 于是去读同样是随机值的 ulp_battery_mv。 */
        s_rtc.ulp_started = 0;
        s_rtc.low_wake_count = 0;
        s_rtc.unix_at_sleep = 0;
        s_rtc.rtc_us_at_sleep = 0;
        s_rtc.time_valid_at_sleep = 0;
        ESP_LOGI(TAG, "cold state init");
    }
    return &s_rtc;
}

void power_state_set_mode(power_mode_t mode)
{
    power_state()->mode = (uint8_t)mode;
}

power_mode_t power_state_get_mode(void)
{
    return (power_mode_t)power_state()->mode;
}
