/*
 * backlight.c —— 背光 PWM 服务 (LEDC LOW_SPEED TIMER0 / CH0 → PIN_LCD_BLK)
 *
 * 设计要点见 backlight.h。这里只强调一个取舍:
 *   duty 与 blank 分开存, 有效值在 apply_locked() 里合成。这样
 *   "息屏 → 主机下发新亮度 → 唤醒" 的任意交错都不会把屏幕留在黑屏,
 *   而旧实现是单一 duty 变量, 息屏写 0 之后就丢了用户亮度。
 */
#include "backlight.h"

#include "board.h"

#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "backlight";

#define BL_MODE  LEDC_LOW_SPEED_MODE
#define BL_TIMER LEDC_TIMER_0
#define BL_CHAN  LEDC_CHANNEL_0
#define BL_RES   LEDC_TIMER_8_BIT
#define BL_FREQ  5000

static SemaphoreHandle_t s_lock;
static uint8_t s_duty = BACKLIGHT_DUTY_DEFAULT;
static bool s_blank;

static void apply_locked(void)
{
    uint32_t duty = s_blank ? 0u : (uint32_t)s_duty;
    esp_err_t err = ledc_set_duty(BL_MODE, BL_CHAN, duty);
    if (err == ESP_OK) {
        err = ledc_update_duty(BL_MODE, BL_CHAN);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc apply %u failed: %s", (unsigned)duty, esp_err_to_name(err));
    }
}

void backlight_init(uint8_t duty)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }

    ledc_timer_config_t tmr = {
        .speed_mode = BL_MODE,
        .duty_resolution = BL_RES,
        .timer_num = BL_TIMER,
        .freq_hz = BL_FREQ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&tmr);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc timer: %s", esp_err_to_name(err));
    }

    ledc_channel_config_t ch = {
        .gpio_num = PIN_LCD_BLK,
        .speed_mode = BL_MODE,
        .channel = BL_CHAN,
        .timer_sel = BL_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    err = ledc_channel_config(&ch);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc channel: %s", esp_err_to_name(err));
    }

    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
    s_duty = duty;
    /* 以"熄"启动: 此刻面板刚初始化完但还没有任何一帧内容,
     * 直接点亮会看到一屏未初始化的 GRAM (白屏/雪花)。
     * UI 任务在首帧渲染完成后调 backlight_blank(false) 点亮。 */
    s_blank = true;
    apply_locked();
    if (s_lock) {
        xSemaphoreGive(s_lock);
    }
}

void backlight_set(uint8_t duty)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_duty = duty;
    apply_locked();
    xSemaphoreGive(s_lock);
}

uint8_t backlight_get(void)
{
    if (s_lock == NULL) {
        return s_duty;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint8_t d = s_duty;
    xSemaphoreGive(s_lock);
    return d;
}

void backlight_blank(bool blank)
{
    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_blank = blank;
    apply_locked();
    xSemaphoreGive(s_lock);
}

bool backlight_is_blank(void)
{
    if (s_lock == NULL) {
        return s_blank;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool b = s_blank;
    xSemaphoreGive(s_lock);
    return b;
}
