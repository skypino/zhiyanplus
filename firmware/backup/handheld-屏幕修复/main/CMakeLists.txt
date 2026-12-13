idf_component_register(
    SRCS
        "app_main.c"
        "buttons.c"
        "lcd.c"
        "mic.c"
        "battery_hw.c"
        "radio.c"
        "ble_media.c"
        "esp_hid_gap.c"
        # 后台 (Core 0)
        "backend/app_core.c"
        "backend/app_settings.c"
        # 前台 (Core 1, LVGL)
        "frontend/ui_task.c"
        "frontend/ui_view.c"
        # 服务
        "services/backlight.c"
        "services/idle_monitor.c"
    INCLUDE_DIRS
        "."
        "backend"
        "frontend"
        "services"
    # ESP-IDF v5.4+/v6 moved the legacy "driver" umbrella into per-peripheral
    # components; the old single `driver` requirement no longer pulls in
    # driver/ledc.h, driver/i2s_std.h, driver/spi_master.h or driver/gpio.h.
    # Name them explicitly (see components/esp_driver_*/include/driver/).
    REQUIRES
        common
        lvgl
        esp_wifi
        nvs_flash
        esp_adc
        esp_timer
        esp_lcd
        bt
        esp_hid
        esp_event
    PRIV_REQUIRES
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_i2s
        esp_driver_spi
)
