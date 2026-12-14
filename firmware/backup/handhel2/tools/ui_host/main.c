/*
 * main.c —— 主机侧 UI 渲染台 (不需要 ESP32 硬件)
 *
 * 目的: ui_view.c 是纯 LVGL 代码, 不含任何 ESP-IDF 依赖, 因此可以把同一份
 * LVGL 源码和同一份 lv_conf.h 在 PC 上编出来, 按每个 UI 模式渲染一张 160x80
 * 的 PPM, 用来验证:
 *   · 控件树能建起来、各模式不崩;
 *   · 版式不越界、文字不被裁掉、隐藏/显示切换正确;
 *   · 宠物每一帧都能正常解码进 canvas。
 *
 * 注意: 这验证的是"逻辑与排版", 不验证 ST7735 的实际颜色/偏移, 也不验证
 * SPI 时序与背光 —— 那两项必须上机。
 */
#include "lvgl.h"
#include "ui_view.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

#define W 160
#define H 80

static uint16_t s_fb[W * H];

/* 与固件一样必须给 LVGL 接 tick 源, 否则定时器永不到期。 */
static uint32_t host_tick(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u);
}

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    const uint16_t *src = (const uint16_t *)px_map;
    for (int32_t y = area->y1; y <= area->y2; y++) {
        for (int32_t x = area->x1; x <= area->x2; x++) {
            if (x >= 0 && x < W && y >= 0 && y < H) {
                s_fb[y * W + x] = *src++;
            } else {
                src++;
            }
        }
    }
    lv_display_flush_ready(disp);
}

static void save_ppm(const char *name)
{
    char path[256];
    snprintf(path, sizeof(path), "out/%s.ppm", name);
    FILE *fp = fopen(path, "wb");
    if (!fp) {
        perror(path);
        return;
    }
    fprintf(fp, "P6\n%d %d\n255\n", W, H);
    for (int i = 0; i < W * H; i++) {
        uint16_t c = s_fb[i];
        uint8_t rgb[3] = {
            (uint8_t)(((c >> 11) & 0x1F) * 255 / 31),
            (uint8_t)(((c >> 5) & 0x3F) * 255 / 63),
            (uint8_t)((c & 0x1F) * 255 / 31),
        };
        fwrite(rgb, 1, 3, fp);
    }
    fclose(fp);
    printf("  out/%s.ppm\n", name);
}

static void shot(const char *name, const vk_ui_model_t *m)
{
    memset(s_fb, 0, sizeof(s_fb));
    ui_view_apply(m);
    lv_refr_now(NULL);
    save_ppm(name);
}

int main(void)
{
    lv_init();
    lv_tick_set_cb(host_tick);

    lv_display_t *disp = lv_display_create(W, H);
    static uint16_t buf[W * H];
    lv_display_set_buffers(disp, buf, NULL, sizeof(buf), LV_DISPLAY_RENDER_MODE_FULL);
    lv_display_set_flush_cb(disp, flush_cb);

    ui_view_init();

    vk_ui_model_t m = {0};

    /* 开机配对: 无时间、宠物第 0 帧 */
    m.mode = VK_UI_PAIR;
    m.battery = 77;
    m.anim = 0;
    shot("01_pair", &m);

    /* 待机 + 时钟 */
    m.mode = VK_UI_IDLE;
    m.battery = 88;
    m.linked = 1;
    m.time_valid = 1;
    m.hour = 12;
    m.minute = 34;
    shot("02_idle_clock", &m);

    /* 待机 + 宠物 */
    m.time_valid = 0;
    m.anim = 3;
    shot("03_idle_pet", &m);

    /* 对讲 */
    m.mode = VK_UI_TALK;
    m.battery = 55;
    m.charging = 1;
    m.blink = 1;
    shot("04_talk_charging", &m);

    /* Yes / No */
    m.mode = VK_UI_YES;
    m.charging = 0;
    m.blink = 0;
    shot("05_yes", &m);
    m.mode = VK_UI_NO;
    shot("06_no", &m);

    /* AWAY: 有时钟 / 没时钟 */
    m.mode = VK_UI_AWAY;
    m.linked = 0;
    m.time_valid = 1;
    m.hour = 9;
    m.minute = 5;
    shot("07_away_clock", &m);
    m.time_valid = 0;
    m.anim = 7;
    shot("08_away_pet", &m);

    /* BLE 媒体: 已连 / 未连 */
    m.mode = VK_UI_MEDIA;
    m.linked = 1;
    m.battery = 42;
    shot("09_media_conn", &m);
    m.linked = 0;
    shot("10_media_disc", &m);

    /* OSD: 短词 / 长词 */
    m.mode = VK_UI_OSD;
    m.osd_color = 0xF800; /* red */
    snprintf(m.osd_text, sizeof(m.osd_text), "REC");
    shot("11_osd_short", &m);
    m.osd_color = 0x07E0; /* green */
    snprintf(m.osd_text, sizeof(m.osd_text), "LIMIT 8C");
    shot("12_osd_long", &m);

    /* 满电 / 低电 */
    m.mode = VK_UI_IDLE;
    m.time_valid = 1;
    m.hour = 23;
    m.minute = 59;
    m.linked = 1;
    m.battery = 100;
    m.chg_full = 1;
    shot("13_full", &m);
    m.chg_full = 0;
    m.battery = 12;
    shot("14_low", &m);

    printf("done\n");
    return 0;
}
