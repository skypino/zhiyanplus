#include "status_led.h"

#include "board.h"

#include "esp_err.h"
#include "esp_log.h"
#include "led_strip.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "status_led";

/* Keep brightness low — stick sits next to the screen/desk. */
enum {
    BR_UNLINK_ON = 12,
    BR_LINK = 18,
    BR_VOICE = 28,
    BLINK_MS = 450,
};

typedef enum {
    LED_MODE_UNLINKED = 0,
    LED_MODE_LINKED,
    LED_MODE_VOICE,
} led_mode_t;

/*
 * 并发模型（为什么是「一把互斥量 + 一个临界区标志」，而不是只用一个）：
 *
 *   tick 跑在 app 任务（每 ~20 ms 一拍，还兼管按键/HID/心跳），
 *   set_ota_mode 跑在 ota 任务（会话进入/退出各一次）。
 *   led_strip 的 RMT 后端内部只有 atomic trans_state，没有互斥：两个任务同时
 *   改 pixel_buf / 发 RMT 事务会互相踩（第二次 refresh 直接 ESP_ERR_INVALID_STATE，
 *   更糟的情况是缓冲被写一半就发出去）。所以并发保护必须在本模块这一层做。
 *
 *   1) s_mu  —— 互斥量，保护「OTA 标志检查 + 全套驱动写」（set_pixel/refresh/clear
 *                以及 s_have_color / s_mode 等去重状态）。
 *                · tick 侧 xSemaphoreTake(s_mu, 0)：拿不到就跳过本拍，绝不阻塞 app 任务；
 *                · set 侧最多等 20 ms（单像素一帧 RMT 事务的量级），拿不到也不忙等。
 *   2) s_flag_mux —— 临界区，只护 s_ota_mode / s_ota_clear_pending / s_force_refresh 三个
 *                布尔量（纳秒级，不碰驱动）。set_ota_mode **先**在临界区里把标志置上、**再**
 *                去拿 s_mu，这个顺序是「拿不到锁也不会 OTA 期再被点亮」的全部理由：
 *                  · tick 在锁外快检、锁内复检两次读这个标志；
 *                  · 只要标志已经是 true，tick 无论走到哪一步都会立刻返回、不写 RMT；
 *                  · 于是「标志已生效」与「是否拿到锁」解耦：锁只是用来把 clear 与
 *                    tick 的那一帧 RMT 事务串行化，保证 clear 写的是全 0 且不被覆盖。
 *                反序（先 clear 后置标志）会留一个窗口：clear 完成后 tick 照旧按正常
 *                状态写一次颜色，灯就亮着进 OTA 了。
 *
 *   退出方向（on=false）由 tick 负责重画，不在 set 里忙等：set 置标志 + 让去重缓存失效
 *   （s_have_color=false），下一拍 tick 自然把正常状态画回来。若那时拿不到 s_mu（tick 正
 *   卡在 RMT 完成等待里），就留 s_force_refresh 位，由 tick 在锁内消费 —— 保证「恢复后
 *   第一拍必重画」，不会因为去重缓存还记着旧颜色而一直黑着。
 */

/* 只有 init 写：s_strip 非空 ⇒ s_mu 非空（init 里建不出信号量就放弃建灯）。 */
static led_strip_handle_t s_strip;
static SemaphoreHandle_t s_mu;

/* ---- 跨任务标志：只由 s_flag_mux 临界区读写，里面不碰驱动 ---- */
static portMUX_TYPE s_flag_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_ota_mode;          /* 权威状态：true = OTA 模式，tick 不得写 RMT */
static volatile bool s_ota_clear_pending; /* 上次进入 OTA 时 20 ms 内没拿到锁做 clear，待补做 */
static volatile bool s_force_refresh;     /* 退出 OTA 时没拿到锁 → 留位让 tick 在锁内强制重画 */

/* ---- 驱动侧状态：全部由 s_mu 保护 ---- */
static led_mode_t s_mode = LED_MODE_UNLINKED;
static bool s_blink_on;
static uint32_t s_last_blink_ms;
static uint8_t s_last_r, s_last_g, s_last_b;
static bool s_have_color;

static bool ota_flag_get(void)
{
    taskENTER_CRITICAL(&s_flag_mux);
    bool v = s_ota_mode;
    taskEXIT_CRITICAL(&s_flag_mux);
    return v;
}

/* 调用方必须持有 s_mu。正常模式的行为语义与改动前一致：亮度常量、同色去重都在这里。 */
static void apply_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_strip) {
        return;
    }
    if (s_have_color && s_last_r == r && s_last_g == g && s_last_b == b) {
        return;
    }
    esp_err_t err = led_strip_set_pixel(s_strip, 0, r, g, b);
    if (err != ESP_OK) {
        return;
    }
    err = led_strip_refresh(s_strip);
    if (err != ESP_OK) {
        return;
    }
    s_last_r = r;
    s_last_g = g;
    s_last_b = b;
    s_have_color = true;
}

#if STATUS_LED_OTA_DIM_PERCENT > 0
/* ---------- 预留档：OTA 期单色低频低亮闪（默认不编译） ---------- */
#define OTA_DIM_MS 1000u
#define OTA_DIM_RAW ((255 * STATUS_LED_OTA_DIM_PERCENT) / 100)
#define OTA_DIM_LEVEL ((uint8_t)(OTA_DIM_RAW > 0 ? OTA_DIM_RAW : 1))

static bool s_ota_dim_on;
static uint32_t s_ota_dim_last_ms;

static void ota_dim_tick(uint32_t now_ms)
{
    if (xSemaphoreTake(s_mu, 0) != pdTRUE) {
        return;
    }
    if (!ota_flag_get()) {
        xSemaphoreGive(s_mu);
        return;
    }
    if ((now_ms - s_ota_dim_last_ms) >= OTA_DIM_MS) {
        s_ota_dim_last_ms = now_ms;
        s_ota_dim_on = !s_ota_dim_on;
        s_have_color = false;
    }
    if (s_ota_dim_on) {
        apply_rgb(0, OTA_DIM_LEVEL, 0); /* 单色（绿）低亮 */
    } else {
        apply_rgb(0, 0, 0);
    }
    xSemaphoreGive(s_mu);
}
#endif /* STATUS_LED_OTA_DIM_PERCENT > 0 */

void status_led_init(void)
{
    if (s_strip) {
        return; /* 已经装好，避免重复占 RMT 通道 */
    }

    /*
     * 互斥量先于灯创建：后面的并发协议依赖「s_strip 非空 ⇒ s_mu 非空」这个不变式。
     * 建不出信号量就当没有状态灯（宁可不亮，也不要一把裸奔的驱动）。
     */
    if (s_mu == NULL) {
        s_mu = xSemaphoreCreateMutex();
        if (s_mu == NULL) {
            ESP_LOGW(TAG, "status led mutex alloc failed (no status LED)");
            return;
        }
    }

    /* led_strip v3 (ESP-IDF v6): the old `led_pixel_format` /
     * LED_PIXEL_FORMAT_GRB pair became `color_component_format` +
     * LED_STRIP_COLOR_COMPONENT_FMT_GRB. Field order in the struct is
     * gpio / max_leds / model / colour format / timings / flags. */
    led_strip_config_t strip_cfg = {
        .strip_gpio_num = PIN_STATUS_LED,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        .flags = { .invert_out = false },
    };
    led_strip_rmt_config_t rmt_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .mem_block_symbols = 64,
        .flags = { .with_dma = false },
    };
    esp_err_t err = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WS2812 init failed: %s (no status LED)", esp_err_to_name(err));
        s_strip = NULL;
        return;
    }
    led_strip_clear(s_strip);
    s_have_color = false; /* 灯已被清成 0，去重缓存作废 */
    ESP_LOGI(TAG, "WS2812 on GPIO%d", (int)PIN_STATUS_LED);
}

void status_led_tick(uint32_t now_ms, bool linked, bool voice_held)
{
    if (!s_strip) {
        return; /* init 失败：没有灯，零操作（新接口同样安全 no-op） */
    }

    /*
     * 契约 §4.3(a)：OTA 模式下提前返回，不碰驱动、不写 RMT。
     * 读标志用临界区，保证与 set_ota_mode 的「先置标志」有序。
     */
    if (ota_flag_get()) {
#if STATUS_LED_OTA_DIM_PERCENT > 0
        ota_dim_tick(now_ms); /* 只有显式开了预留档才会走到这里 */
#endif
        return;
    }

    /*
     * 0 超时：拿不到锁就跳过本拍。tick 所在的是 app 任务（按键/HID/心跳都在这条循环里），
     * 绝不为了一颗灯阻塞；同时也保证 OTA 任务的 clear 最多只等一帧单像素 RMT 事务
     * （1 颗 WS2812 = 24 bit @10 MHz 分辨率，量级数十 µs，驱动在 refresh/clear 内部
     * 同步 rmt_tx_wait_all_done）。
     */
    if (xSemaphoreTake(s_mu, 0) != pdTRUE) {
        return;
    }

    /*
     * 锁内复检：set_ota_mode 是「先写标志、再拿锁」，所以只要它在上面那次锁外快检之后
     * 置了位，这里一定能看到，且此时我们还没写驱动 —— 直接放锁走人，clear 交给 OTA 任务。
     */
    if (ota_flag_get()) {
        xSemaphoreGive(s_mu);
        return;
    }

    /* 退出 OTA 时 set 侧若没拿到锁留下的重刷位，在锁内消费，保证恢复后第一拍必重画。 */
    taskENTER_CRITICAL(&s_flag_mux);
    bool force = s_force_refresh;
    s_force_refresh = false;
    taskEXIT_CRITICAL(&s_flag_mux);
    if (force) {
        s_have_color = false;
    }

    led_mode_t mode = LED_MODE_UNLINKED;
    if (voice_held && linked) {
        mode = LED_MODE_VOICE;
    } else if (linked) {
        mode = LED_MODE_LINKED;
    }

    if (mode != s_mode) {
        s_mode = mode;
        s_blink_on = true;
        s_last_blink_ms = now_ms;
        s_have_color = false; /* force refresh */
    }

    switch (s_mode) {
    case LED_MODE_VOICE:
        /* Warm amber while PTT is down. */
        apply_rgb(BR_VOICE, BR_VOICE / 3, 0);
        break;
    case LED_MODE_LINKED:
        apply_rgb(0, BR_LINK, 0);
        break;
    case LED_MODE_UNLINKED:
    default:
        if ((now_ms - s_last_blink_ms) >= BLINK_MS) {
            s_last_blink_ms = now_ms;
            s_blink_on = !s_blink_on;
            s_have_color = false;
        }
        if (s_blink_on) {
            apply_rgb(0, 0, BR_UNLINK_ON);
        } else {
            apply_rgb(0, 0, 0);
        }
        break;
    }

    xSemaphoreGive(s_mu);
}

bool status_led_ota_mode(void)
{
    return ota_flag_get();
}

/* 调用方必须持有 s_mu。 */
static esp_err_t strip_clear_locked(void)
{
    /*
     * 真正的灭：led_strip_clear() 内部 memset(pixel_buf, 0) 后走一次完整 RMT 事务并等完成。
     * WS2812 会锁存最后一帧，所以「停止刷新」等于让灯一直亮着，必须显式清零。
     */
    return led_strip_clear(s_strip);
}

void status_led_set_ota_mode(bool on)
{
    /*
     * ① 标志先落（临界区，只写 bool）：
     *    无论下面 ② 拿不拿得到 s_mu，「OTA 模式已生效」这件事已经成立 —— tick 的
     *    锁外快检 + 锁内复检都会看到 true 并立即返回，灯不会再被正常状态点亮。
     */
    taskENTER_CRITICAL(&s_flag_mux);
    bool was = s_ota_mode;
    s_ota_mode = on;
    bool pending = s_ota_clear_pending;
    if (!on) {
        s_ota_clear_pending = false;
    }
    taskEXIT_CRITICAL(&s_flag_mux);

    bool switched = (was != on);
    if (!switched) {
        /* 幂等：重复 true / 重复 false 不重复 clear、不重复刷新、不重复打日志。
         * 唯一例外是上一次进入 OTA 时 clear 被推迟（pending），这次补做一次。 */
        if (!(on && pending)) {
            return;
        }
    }

    if (!s_strip) {
        /* init 失败（没有灯）：只记账 + 一条切换日志，不碰驱动 → 新接口安全 no-op。 */
        if (switched) {
            /* ESP_LOGx 的 format 必须是**字符串字面量**：
             * 宏内部做 LOG_FORMAT(...) 的字符串拼接（"..." format "\n"），
             * 三元表达式在这里编译不过（IDF 6.0.1 esp_log.h）。
             * 所以拆成两条，不要图省事写 ? :。 */
            if (on) {
                ESP_LOGI(TAG, "[POWER] rgb_mode=OFF");
            } else {
                ESP_LOGI(TAG, "[POWER] rgb_mode=NORMAL");
            }
        }
        return;
    }

    esp_err_t clear_err = ESP_OK;
    bool deferred = false;

    if (xSemaphoreTake(s_mu, pdMS_TO_TICKS(20)) == pdTRUE) {
        if (on) {
            clear_err = strip_clear_locked();
            s_have_color = false; /* 灯已被清成 0，缓存颜色作废 */
#if STATUS_LED_OTA_DIM_PERCENT > 0
            s_ota_dim_on = false;
#endif
        } else {
            /* 强制下一拍把正常状态画回来；这里不忙等 tick，也不碰 RMT。 */
            s_have_color = false;
        }
        xSemaphoreGive(s_mu);

        if (on) {
            taskENTER_CRITICAL(&s_flag_mux);
            s_ota_clear_pending = false;
            taskEXIT_CRITICAL(&s_flag_mux);
        }
    } else {
        /*
         * 20 ms 拿不到锁：不忙等、不死等。唯一可能是 app 任务的 tick 正卡在 RMT 完成等待里
         * （led_strip 的 RMT 后端 rmt_tx_wait_all_done(chan, -1) 没有超时上限）。
         *   · 进入方向：标志已生效（见 ①），tick 之后每拍都直接返回、不再写 RMT；
         *     这次没做成的 clear 记成 pending，留给下一次 set_ota_mode(true)（幂等同步点）
         *     或 set_ota_mode(false) 补做。
         *   · 退出方向：留 s_force_refresh 位，由 tick 在锁内消费强制重画，
         *     不会因为去重缓存记着旧颜色而停在黑灯。
         */
        deferred = true;
        taskENTER_CRITICAL(&s_flag_mux);
        if (on) {
            s_ota_clear_pending = true;
        } else {
            s_force_refresh = true;
        }
        taskEXIT_CRITICAL(&s_flag_mux);
    }

    /* 一条切换日志，只在模式真的切换时打（异常信息并进同一行，不额外打第二条）。 */
    if (switched) {
        if (!on) {
            ESP_LOGI(TAG, "[POWER] rgb_mode=NORMAL");
        } else if (deferred) {
            ESP_LOGW(TAG, "[POWER] rgb_mode=OFF clear=deferred(lock busy)");
        } else if (clear_err != ESP_OK) {
            ESP_LOGW(TAG, "[POWER] rgb_mode=OFF clear_failed=%s", esp_err_to_name(clear_err));
        } else {
            ESP_LOGI(TAG, "[POWER] rgb_mode=OFF");
        }
    }
}
