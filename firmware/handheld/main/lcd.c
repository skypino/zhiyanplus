/*
 * lcd.c —— ST7735S (160x80, SPI2) 面板驱动 + LVGL flush 适配
 *
 * 与旧版的差异:
 *   1. 不再持有帧缓冲与 vk_ui 渲染逻辑 (UI 交给 LVGL 控件树);
 *   2. 不再管背光 (backlight.c);
 *   3. 刷屏从"整屏 80 次逐行事务"改为"脏矩形一次事务", 由 LVGL 双缓冲驱动。
 *
 * SPI 仍然是 26 MHz mode 0, 面板初始化序列逐字保留 (不同批次的屏对
 * MADCTL/反色/GRAM 偏移很敏感, 见 board.h 的 LCD_PANEL_VARIANT)。
 */
#include "lcd.h"

#include "board.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"

#include <stdlib.h>
#include <string.h>

static const char *TAG = "lcd";

#define LCD_HOST        SPI2_HOST
#define LCD_SPI_HZ      (26 * 1000 * 1000)
#define LCD_STRIP_LINES 20 /* 双缓冲每块 160x20 RGB565 = 6400 B */

static spi_device_handle_t s_spi;
static lv_display_t *s_disp;

static uint8_t s_buf1[VK_LCD_W * LCD_STRIP_LINES * 2] __attribute__((aligned(4)));
static uint8_t s_buf2[VK_LCD_W * LCD_STRIP_LINES * 2] __attribute__((aligned(4)));

static void lcd_cmd(uint8_t cmd)
{
    spi_transaction_t t = {
        .length = 8,
        .tx_buffer = &cmd,
    };
    gpio_set_level(PIN_LCD_DC, 0);
    spi_device_polling_transmit(s_spi, &t);
}

static void lcd_data(const void *data, size_t len)
{
    if (len == 0) {
        return;
    }
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = data,
    };
    gpio_set_level(PIN_LCD_DC, 1);
    spi_device_polling_transmit(s_spi, &t);
}

static void lcd_data8(uint8_t v)
{
    lcd_data(&v, 1);
}

static void lcd_data16(uint16_t v)
{
    uint8_t b[2] = {(uint8_t)(v >> 8), (uint8_t)v};
    lcd_data(b, 2);
}

static void lcd_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    x0 = (uint16_t)(x0 + LCD_X_GAP);
    x1 = (uint16_t)(x1 + LCD_X_GAP);
    y0 = (uint16_t)(y0 + LCD_Y_GAP);
    y1 = (uint16_t)(y1 + LCD_Y_GAP);
    lcd_cmd(0x2A);
    lcd_data16(x0);
    lcd_data16(x1);
    lcd_cmd(0x2B);
    lcd_data16(y0);
    lcd_data16(y1);
    lcd_cmd(0x2C);
}

/*
 * LVGL 刷新回调。
 *   · LVGL 的 RGB565 是小端序 (uint16 原生), ST7735 要 MSB first → 逐像素交换;
 *   · 只在 UI 任务里执行, 因此不需要总线锁;
 *   · 同步发送 (单块 ≤ 6.4KB, 26MHz 约 2ms; SPI 驱动内部对 DMA 能力缓冲走 DMA), 发完立即 flush_ready。
 *     用 PARTIAL + 双缓冲已经消除了整屏撕裂, 再上异步 DMA 的收益不足以
 *     抵消在没有硬件的情况下无法验证 ISR 回调的风险。
 */
static void lcd_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    int32_t w = lv_area_get_width(area);
    int32_t h = lv_area_get_height(area);

    uint16_t *p = (uint16_t *)px_map;
    for (int32_t i = 0; i < w * h; i++) {
        p[i] = (uint16_t)((p[i] >> 8) | (p[i] << 8));
    }

    lcd_window((uint16_t)area->x1, (uint16_t)area->y1, (uint16_t)area->x2, (uint16_t)area->y2);

    spi_transaction_t t = {
        .length = (size_t)w * (size_t)h * 16,
        .tx_buffer = px_map,
    };
    gpio_set_level(PIN_LCD_DC, 1);
    spi_device_polling_transmit(s_spi, &t);

    lv_display_flush_ready(disp);
}

void lcd_init(void)
{
    gpio_config_t pwr = {
        .pin_bit_mask = (1ULL << PIN_DISP_PWR_EN) | (1ULL << PIN_LCD_DC) | (1ULL << PIN_LCD_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&pwr);
    gpio_set_level(PIN_DISP_PWR_EN, 0); /* active low enable */
    gpio_set_level(PIN_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(PIN_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_LCD_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = PIN_LCD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = VK_LCD_W * VK_LCD_H * 2 + 8,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t dev = {
        .clock_speed_hz = LCD_SPI_HZ,
        .mode = 0,
        .spics_io_num = PIN_LCD_CS,
        .queue_size = 1,
        .flags = SPI_DEVICE_NO_DUMMY,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(LCD_HOST, &dev, &s_spi));

    /* ST7735S mini 80x160 init (Adafruit-style). */
    lcd_cmd(0x01);
    vTaskDelay(pdMS_TO_TICKS(150));
    lcd_cmd(0x11);
    vTaskDelay(pdMS_TO_TICKS(255));
    lcd_cmd(0xB1);
    lcd_data8(0x01);
    lcd_data8(0x2C);
    lcd_data8(0x2D);
    lcd_cmd(0xB2);
    lcd_data8(0x01);
    lcd_data8(0x2C);
    lcd_data8(0x2D);
    lcd_cmd(0xB3);
    lcd_data8(0x01);
    lcd_data8(0x2C);
    lcd_data8(0x2D);
    lcd_data8(0x01);
    lcd_data8(0x2C);
    lcd_data8(0x2D);
    lcd_cmd(0xB4);
    lcd_data8(0x07);
    lcd_cmd(0xC0);
    lcd_data8(0xA2);
    lcd_data8(0x02);
    lcd_data8(0x84);
    lcd_cmd(0xC1);
    lcd_data8(0xC5);
    lcd_cmd(0xC2);
    lcd_data8(0x0A);
    lcd_data8(0x00);
    lcd_cmd(0xC3);
    lcd_data8(0x8A);
    lcd_data8(0x2A);
    lcd_cmd(0xC4);
    lcd_data8(0x8A);
    lcd_data8(0xEE);
    lcd_cmd(0xC5);
    lcd_data8(0x0E);
    lcd_cmd(0x36);
    lcd_data8(LCD_MADCTL);
    lcd_cmd(0x3A);
    lcd_data8(0x05);
#if LCD_INVERT
    lcd_cmd(0x21); /* INVON */
#else
    lcd_cmd(0x20); /* INVOFF */
#endif
    lcd_cmd(0x13);
    lcd_cmd(0x29);
    vTaskDelay(pdMS_TO_TICKS(20));

    ESP_LOGI(TAG, "panel ready %dx%d", VK_LCD_W, VK_LCD_H);
}

void lcd_lvgl_init(void)
{
    s_disp = lv_display_create(VK_LCD_W, VK_LCD_H);
    if (s_disp == NULL) {
        /* 没有 display 对象 = 永远黑屏, 明确失败比静默崩溃好定位。 */
        ESP_LOGE(TAG, "lv_display_create failed");
        abort();
    }
    lv_display_set_color_format(s_disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(s_disp, s_buf1, s_buf2, sizeof(s_buf1),
                           LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(s_disp, lcd_flush_cb);
    ESP_LOGI(TAG, "lvgl display %dx%d, %d-line double buffer",
             VK_LCD_W, VK_LCD_H, LCD_STRIP_LINES);
}
