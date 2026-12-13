#include "status_led.h"

#include "board.h"

#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "status_led";

/*
 * The Super Mini has one single-colour LED, so the S3 firmware's colour code
 * (blue blink / green / amber) becomes a blink code:
 *
 *   slow blink (450 ms)   handheld not paired / not heard
 *   double blink          handheld OK, but no BLE host (PC) listening
 *   solid on              handheld linked + host connected: ready to type
 *   fast blink (100 ms)   Voice held (a modifier key is down)
 *
 * Keep it dim-ish and infrequent: the stick sits on a desk next to a screen.
 */
enum {
    BLINK_UNLINKED_MS = 450,
    BLINK_NO_HOST_MS  = 120,
    NO_HOST_GAP_MS    = 900,
    BLINK_VOICE_MS    = 100,
};

typedef enum {
    LED_MODE_UNLINKED = 0,
    LED_MODE_NO_HOST,
    LED_MODE_READY,
    LED_MODE_VOICE,
} led_mode_t;

static bool s_inited;
static led_mode_t s_mode = LED_MODE_UNLINKED;
static bool s_on;
static uint32_t s_last_ms;
static uint8_t s_phase; /* double-blink phase 0..3 */

static void led_write(bool on)
{
    if (!s_inited) {
        return;
    }
#if BOARD_LED_ACTIVE_LOW
    gpio_set_level(PIN_STATUS_LED, on ? 0 : 1);
#else
    gpio_set_level(PIN_STATUS_LED, on ? 1 : 0);
#endif
}

void status_led_init(void)
{
    gpio_config_t cfg = {
        /* Enable the pull-up: GPIO8 is a strapping pin and must stay HIGH at
         * reset. Driving it only happens after boot, and "off" is HIGH. */
        .pin_bit_mask = 1ULL << PIN_STATUS_LED,
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "GPIO%d init failed: %s (no status LED)", (int)PIN_STATUS_LED,
                 esp_err_to_name(err));
        return;
    }
    s_inited = true;
    s_on = false;
    led_write(false);
    ESP_LOGI(TAG, "blue LED on GPIO%d (active %s)", (int)PIN_STATUS_LED,
             BOARD_LED_ACTIVE_LOW ? "low" : "high");
}

static void set_mode(led_mode_t mode, uint32_t now_ms)
{
    s_mode = mode;
    s_last_ms = now_ms;
    s_on = false;
    s_phase = 0;
}

void status_led_tick(uint32_t now_ms, bool handheld, bool voice_held, bool host)
{
    if (!s_inited) {
        return;
    }

    led_mode_t want = LED_MODE_UNLINKED;
    if (voice_held) {
        want = LED_MODE_VOICE;
    } else if (handheld) {
        want = host ? LED_MODE_READY : LED_MODE_NO_HOST;
    }
    if (want != s_mode) {
        set_mode(want, now_ms);
    }

    uint32_t elapsed = now_ms - s_last_ms;

    switch (s_mode) {
    case LED_MODE_VOICE:
        if (elapsed >= BLINK_VOICE_MS) {
            s_last_ms = now_ms;
            s_on = !s_on;
            led_write(s_on);
        }
        break;

    case LED_MODE_READY:
        if (!s_on) {
            s_on = true;
            led_write(true);
        }
        break;

    case LED_MODE_NO_HOST:
        /* on 120 / off 120 / on 120 / off 900, then repeat */
        if (s_phase == 3 ? elapsed >= NO_HOST_GAP_MS : elapsed >= BLINK_NO_HOST_MS) {
            s_last_ms = now_ms;
            s_phase = (uint8_t)((s_phase + 1) & 0x3u);
            s_on = (s_phase == 0 || s_phase == 2);
            led_write(s_on);
        }
        break;

    case LED_MODE_UNLINKED:
    default:
        if (elapsed >= BLINK_UNLINKED_MS) {
            s_last_ms = now_ms;
            s_on = !s_on;
            led_write(s_on);
        }
        break;
    }
}
