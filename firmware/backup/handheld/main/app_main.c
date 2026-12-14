/*
 * app_main.c —— 只做装配, 不含业务逻辑
 *
 * 启动顺序 (每一行都有依赖理由):
 *    NVS → 唤醒分派 → 按键 → 电量(ADC) → LCD → 背光 → 前台(UI) → 息屏监控
 *    → [BLE 媒体模式] → 后台 → 电源服务
 *
 *  · 电量必须在 LCD 之前: PIN_BAT_SENSE = GPIO3 是 S3 的 strapping 脚,
 *    残留上拉会把分压读偏 (见 battery_hw.c);
 *  · 背光必须在 LCD 之后: 面板初始化序列有 ~400ms 延时, 提前点灯会照亮
 *    尚未初始化的面板 (开机白屏); 且 backlight_init() 本身以"熄"启动,
 *    真正的点亮由 UI 任务在首帧渲染完成后做 (见 ui_task.c);
 *  · UI 任务必须在 LCD 硬件初始化之后 (它在自己的任务里 lv_init + 建 display);
 *  · 息屏监控要在 UI 任务之后, 因为它会调用 ui_task_set_blanked();
 *  · 后台负责 radio/mic 和 UI 模型的持续投递;
 *  · 电源服务最后启动, 它只在"息屏持续 15s"之后才动作。
 *
 * 【深度睡眠唤醒处理】
 *   从 deep sleep 唤醒 ≈ 一次重新启动: 所有 static / 堆 / LVGL 控件树都没了,
 *   只有 RTC_SLOW_MEM 里的 power_rtc_state_t 还在。
 *   所以唤醒路径 = 冷启动路径 + 三件额外的事:
 *     ① ADC 还在 ULP 手里 → battery_hw_ulp_reclaim() 收回;
 *     ② 恢复上次的通道 (ESP-NOW / BLE) → 直接进 BLE 模式或正常 ESP-NOW;
 *     ③ 低电量唤醒 → 屏幕上先弹一条告警。
 */
#include "app_core.h"
#include "app_settings.h"
#include "backlight.h"
#include "battery_hw.h"
#include "ble_media.h"
#include "buttons.h"
#include "idle_monitor.h"
#include "lcd.h"
#include "power/power_state.h"
#include "power/sleep_manager.h"
#include "ui_task.h"
#include "vk_battery.h"
#include "vk_protocol.h"
#include "vk_ui.h"

#include "esp_log.h"
#include "nvs_flash.h"

#include <sys/time.h>
#include <time.h>

static const char *TAG = "main";

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(err);
    }

    /*
     * 唤醒分派必须尽早: 唤醒原因只在睡眠控制器里保存, 越晚读越有可能被
     * 后续的 sleep API 调用干扰。
     */
    const bool woke = power_woke_from_sleep();
    const uint32_t causes = power_wake_causes();
    power_rtc_state_t *rtc = power_state();

    /*
     * 深睡唤醒后第一件事之一: 把 wall clock 拉回来。
     * 深睡期间主核断电, 系统时间丢失; 用"睡前时间 + RTC 计数器差值"还原,
     * 再等接收端 push 精确时间覆盖 (BLE 模式下没有推送渠道, 这就是唯一来源)。
     * 必须早于 UI 首帧 —— 否则第一帧会画出 1970 或 --:--。
     */
    if (woke) {
        uint32_t restored = 0;
        if (power_time_restore(&restored)) {
            struct timeval tv = {
                .tv_sec = (time_t)restored,
                .tv_usec = 0,
            };
            settimeofday(&tv, NULL);
        }
    }

    bool ulp_low = false;
    uint32_t ulp_mv = 0;
    if (woke) {
        rtc->wake_count++;
        /* ADC 仍被 ULP 占用: 不收回的话 battery_hw_read() 全是 0。 */
        battery_hw_ulp_reclaim();
        /* 只有 ULP 真跑过, 它的共享变量才有意义 (否则读随机值)。 */
        if (rtc->ulp_started) {
            bool low_flag = false;
            if (battery_hw_ulp_last(&ulp_mv, NULL, NULL, &low_flag)) {
                /* 用 ULP 自己的 low 位做判据, 不要拿 mV 重新比阈值:
                 * ULP 的线性换算和主核的校准曲线不是同一口径, 两边判据
                 * 不一致会出现"ULP 说低电量、主核说没低"的长期不一致。 */
                ulp_low = low_flag;
            }
        }
        ESP_LOGI(TAG, "wake #%u causes=0x%lx from_sleep=%d ulp_mv=%lu low=%d",
                 (unsigned)rtc->wake_count, (unsigned long)causes, (int)woke,
                 (unsigned long)ulp_mv, (int)ulp_low);
    }

    buttons_init();
    battery_hw_init();
    lcd_init();
    /* 以"熄"启动: 等 UI 首帧画完再点亮, 避免开机白屏/雪花一闪。 */
    backlight_init(settings_load_backlight());

    ui_task_start();
    idle_monitor_start(settings_load_idle_enabled(), settings_load_idle_timeout_ms());

    /*
     * 低电量唤醒: 用 OSD 模式把告警推给 UI 任务, 让用户睁眼就看到原因。
     *
     * 【故意不清 ulp_low_batt】ULP 只在 low_batt 由 0→1 时唤醒主核,
     * 所以"不清"天然就是冷却机制: 报过一次之后 ULP 不会再叫醒,
     * 直到电压回到阈值以上由主核清除 (见 app_core.c 的电量采样)。
     * 反过来, 如果这里清了, ULP 每 60s 就会再唤醒一次 → 唤醒风暴。
     *
     * 另设次数上限兜底: 万一 BLE/退出条件异常导致反复进入这条路径,
     * 超过 LOW_WAKE_LIMIT 之后就不再提示, 直接正常启动。
     */
    if (woke && ulp_low && rtc->low_wake_count < 8) {
        rtc->low_wake_count++;
        vk_ui_model_t warn = {0};
        warn.mode = VK_UI_OSD;
        warn.battery = vk_battery_percent((int)ulp_mv);
        warn.osd_color = vk_rgb888_to_565(0xE8, 0x6C, 0x5C); /* clay 红 */
        warn.time_valid = 0;
        snprintf(warn.osd_text, sizeof(warn.osd_text), "LOW BAT");
        ui_task_post_model(&warn);
        ESP_LOGW(TAG, "low battery wake #%u: %lumV (re-arms when voltage recovers)",
                 (unsigned)rtc->low_wake_count, (unsigned long)ulp_mv);
    }

    /*
     * 先决定走哪条通道, 再启动电源服务 —— 顺序不能反:
     *   ble_media_run() 不返回, 若把 power_service_start() 放在它后面,
     *   BLE 通道就永远不会进入深度睡眠。
     *
     * 开机手势 (上电时就按住键): Yes ≥1.5s → BLE HID 媒体遥控。
     * 从深度睡眠唤醒时不判手势: 唤醒本来就是按键触发, 再要求长按 1.5s
     * 会让每次唤醒都变慢; 通道直接从 RTC 状态恢复。
     */
    bool want_ble = false;
    if (!woke && ble_media_boot_hold_yes(1500)) {
        ESP_LOGI(TAG, "boot: BLE media mode (Yes held at power-on)");
        want_ble = true;
    } else if (woke && power_state_get_mode() == POWER_MODE_BLE) {
        ESP_LOGI(TAG, "restore BLE media mode after wake");
        want_ble = true;
    }
    if (want_ble) {
        power_state_set_mode(POWER_MODE_BLE);
    }

    /* 两条通道都要自动进入深度睡眠。 */
    power_service_start();

    if (want_ble) {
        ble_media_run(); /* never returns */
    }

    app_core_start();
}
