/*
 * app_settings.c —— NVS 配置读写
 *
 * 只做"取一个键 / 存一个键", 不带任何业务判断 (默认值在 app_core 里决定),
 * 这样主机侧和后台任务读到的是同一套语义。
 */
#include "app_settings.h"

#include "backlight.h"
#include "idle_monitor.h"

#include "nvs.h"

#define NS "vk"

static bool open_ns(nvs_open_mode_t mode, nvs_handle_t *h)
{
    return nvs_open(NS, mode, h) == ESP_OK;
}

uint8_t settings_load_backlight(void)
{
    nvs_handle_t h;
    uint8_t v = BACKLIGHT_DUTY_DEFAULT;
    if (!open_ns(NVS_READONLY, &h)) {
        return v;
    }
    nvs_get_u8(h, "bl", &v);
    nvs_close(h);
    return v;
}

void settings_save_backlight(uint8_t duty)
{
    nvs_handle_t h;
    if (!open_ns(NVS_READWRITE, &h)) {
        return;
    }
    nvs_set_u8(h, "bl", duty);
    nvs_commit(h);
    nvs_close(h);
}

bool settings_load_idle_enabled(void)
{
    nvs_handle_t h;
    uint8_t v = 1; /* 默认开启: 省电优先 */
    if (!open_ns(NVS_READONLY, &h)) {
        return true;
    }
    if (nvs_get_u8(h, "idle", &v) != ESP_OK) {
        nvs_close(h);
        return true;
    }
    nvs_close(h);
    return v != 0;
}

void settings_save_idle_enabled(bool enabled)
{
    nvs_handle_t h;
    if (!open_ns(NVS_READWRITE, &h)) {
        return;
    }
    nvs_set_u8(h, "idle", enabled ? 1u : 0u);
    nvs_commit(h);
    nvs_close(h);
}

uint32_t settings_load_idle_timeout_ms(void)
{
    nvs_handle_t h;
    uint32_t v = IDLE_TIMEOUT_MS_DEFAULT;
    if (!open_ns(NVS_READONLY, &h)) {
        return v;
    }
    if (nvs_get_u32(h, "idlet", &v) != ESP_OK) {
        nvs_close(h);
        return IDLE_TIMEOUT_MS_DEFAULT;
    }
    nvs_close(h);
    return v;
}

void settings_save_idle_timeout_ms(uint32_t timeout_ms)
{
    nvs_handle_t h;
    if (!open_ns(NVS_READWRITE, &h)) {
        return;
    }
    nvs_set_u32(h, "idlet", timeout_ms);
    nvs_commit(h);
    nvs_close(h);
}

bool settings_load_eco(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (!open_ns(NVS_READONLY, &h)) {
        return false;
    }
    if (nvs_get_u8(h, "eco", &v) != ESP_OK) {
        nvs_close(h);
        return false;
    }
    nvs_close(h);
    return v != 0;
}

void settings_save_eco(bool enabled)
{
    nvs_handle_t h;
    if (!open_ns(NVS_READWRITE, &h)) {
        return;
    }
    nvs_set_u8(h, "eco", enabled ? 1u : 0u);
    nvs_commit(h);
    nvs_close(h);
}

void settings_save_unix(uint32_t unix_time)
{
    nvs_handle_t h;
    if (!open_ns(NVS_READWRITE, &h)) {
        return;
    }
    nvs_set_u32(h, "unix", unix_time);
    nvs_commit(h);
    nvs_close(h);
}
