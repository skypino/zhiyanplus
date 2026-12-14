/*
 * app_main.c —— 只做装配, 不含业务逻辑
 *
 * 启动顺序 (每一行都有依赖理由):
 *    NVS → 按键 → 电量 → LCD → 背光 → 前台(UI) → 息屏监控 → [BLE 媒体模式] → 后台
 *
 *  · 电量必须在 LCD 之前: PIN_BAT_SENSE = GPIO3 是 S3 的 strapping 脚,
 *    残留上拉会把分压读偏 (见 battery_hw.c);
 *  · 背光必须在 LCD 之后: 面板初始化序列有 ~400ms 延时, 提前点灯会照亮
 *    尚未初始化的面板 (开机白屏); 且 backlight_init() 本身以"熄"启动,
 *    真正的点亮由 UI 任务在首帧渲染完成后做 (见 ui_task.c)。
 *  · UI 任务必须在 LCD 硬件初始化之后 (它在自己的任务里 lv_init + 建 display);
 *  · 息屏监控要在 UI 任务之后, 因为它会调用 ui_task_set_blanked();
 *  · 后台最后启动, 它负责 radio/mic 和 UI 模型的持续投递。
 */
#include "app_core.h"
#include "app_settings.h"
#include "backlight.h"
#include "battery_hw.h"
#include "ble_media.h"
#include "buttons.h"
#include "idle_monitor.h"
#include "lcd.h"
#include "ui_task.h"

#include "esp_log.h"
#include "nvs_flash.h"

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

    buttons_init();
    battery_hw_init();
    lcd_init();
    /* 以"熄"启动: 等 UI 首帧画完再点亮, 避免开机白屏/雪花一闪。 */
    backlight_init(settings_load_backlight());

    ui_task_start();
    idle_monitor_start(settings_load_idle_enabled(), settings_load_idle_timeout_ms());

    /*
     * 开机手势 (上电时就按住键):
     *   Yes ≥1.5s → BLE HID 媒体遥控 (不返回)
     * eco 只由主机/NVS 决定, 没有按键手势。
     */
    if (ble_media_boot_hold_yes(1500)) {
        ESP_LOGI(TAG, "boot: BLE media mode (Yes held at power-on)");
        ble_media_run(); /* never returns */
    }

    app_core_start();
}
