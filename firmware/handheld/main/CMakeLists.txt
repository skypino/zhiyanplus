idf_component_register(
    SRCS
        "app_main.c"
        "buttons.c"
        "lcd.c"
        "mic.c"
        "mic_ns.c"
        "battery_hw.c"
        "radio.c"
        "ble_media.c"
        "esp_hid_gap.c"
        # 后台 (Core 0)
        "backend/app_core.c"
        "backend/app_settings.c"
        "backend/ota_client.c"
        # 前台 (Core 1, LVGL)
        "frontend/ui_task.c"
        "frontend/ui_view.c"
        # 服务
        "services/backlight.c"
        "services/idle_monitor.c"
        # 电源 / 深度睡眠
        "power/power_state.c"
        "power/sleep_manager.c"
    INCLUDE_DIRS
        "."
        "backend"
        "frontend"
        "services"
        "power"
    # ESP-IDF v5.4+/v6 moved the legacy "driver" umbrella into per-peripheral
    # components; the old single `driver` requirement no longer pulls in
    # driver/ledc.h, driver/i2s_std.h, driver/spi_master.h or driver/gpio.h.
    # Name them explicitly (see components/esp_driver_*/include/driver/).
    REQUIRES
        common
        lvgl
        ulp
        esp_hw_support
        esp_wifi
        nvs_flash
        esp_adc
        esp_timer
        esp_lcd
        bt
        esp_hid
        app_update
        esp_event
    PRIV_REQUIRES
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_i2s
        esp_driver_spi
)

# ---------------------------------------------------------------------------
# ULP-RISC-V 电池监测协处理器 (ESP32-S3)
#
# ulp_embed_binary() 会:
#   ① 用 RISC-V 工具链单独编一次 main/ulp/main.c (target: ulp_main);
#   ② 用 esp32ulp_mapgen.py 生成 ulp_main.h, 把 ULP 里的全局变量导出成
#      C 声明 (自动加 `ulp_` 前缀, 见 esp32ulp_mapgen.py:90);
#   ③ 把生成的二进制以二进制数据形式链接进本组件, 并提供 ulp_main.ld。
# 生成的 ulp_main.h 所在目录会被加进本组件的 include 路径, 因此
# battery_hw.c / sleep_manager.c 可以直接 #include "ulp_main.h"。
#
# 第三个参数 pu 是“依赖生成头”的源文件: 只影响构建顺序 (OBJECT_DEPENDS),
# 不列也不会编译失败, 但可能偶发“找不到 ulp_main.h”。
# ---------------------------------------------------------------------------
if(CONFIG_ULP_COPROC_ENABLED)
    set(ulp_app_name ulp_main)
    set(ulp_sources "ulp/main.c")
    set(ulp_exp_dep_srcs "battery_hw.c" "power/sleep_manager.c")
    ulp_embed_binary(${ulp_app_name} "${ulp_sources}" "${ulp_exp_dep_srcs}")
endif()
