/*
 * ui_task.c —— 前台任务: 独占 LVGL 与 LCD 刷新的唯一执行者
 *
 * 为什么要独立任务 (而不是在控制循环里画屏):
 *   旧实现把 vk_ui_render + 80 次 SPI 事务 (~9-15ms) 塞进 20ms 的控制循环,
 *   按键去抖、心跳、音频发送全被它拖住; 且画屏与息屏逻辑共享 same 任务,
 *   互斥关系靠"顺序"隐式保证。
 *   现在:
 *     · Core 1 只跑 UI: LVGL 定时器 + 局部刷新 + SPI;
 *     · Core 0 跑后台: 按键/协议/音频/NVS, 用 ui_task_post_model() 单向投递;
 *     · LVGL 不是线程安全的, 所以只有本任务调用 LVGL API (无锁设计)。
 *
 * 息屏时序 (消除"黑一下再闪一帧"):
 *   息屏: 先灭背光 → 再停渲染;
 *   唤醒: 先整屏重绘 → 再开背光。
 */
#include "ui_task.h"

#include "ui_view.h"

#include "backlight.h"
#include "lcd.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"

#include <stdlib.h>

#define UI_TASK_STACK 8192
#define UI_TASK_PRIO  3
#define UI_TASK_CORE  1

/* LVGL 的 tick 以毫秒计; FreeRTOS tick 必须 1kHz 才能直接复用。 */
#if configTICK_RATE_HZ != 1000
#error "LVGL tick source assumes CONFIG_FREERTOS_HZ=1000"
#endif

#define UI_MAX_WAIT_MS  50  /* 邮箱最大延迟: 50ms 内一定处理新模型 */
#define UI_MIN_WAIT_MS  10
#define UI_BLANK_WAIT_MS 200

static TaskHandle_t s_task;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static vk_ui_model_t s_model;
static bool s_has_model;
static bool s_dirty;
static bool s_blanked;
static bool s_blank_changed;
static bool s_lit; /* 首帧是否已点亮背光 */

void ui_task_post_model(const vk_ui_model_t *m)
{
    if (m == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_mux);
    s_model = *m;
    s_has_model = true;
    s_dirty = true;
    portEXIT_CRITICAL(&s_mux);
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

void ui_task_set_blanked(bool blanked)
{
    portENTER_CRITICAL(&s_mux);
    if (s_blanked != blanked) {
        s_blanked = blanked;
        s_blank_changed = true;
    }
    portEXIT_CRITICAL(&s_mux);
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

bool ui_task_is_blanked(void)
{
    portENTER_CRITICAL(&s_mux);
    bool b = s_blanked;
    portEXIT_CRITICAL(&s_mux);
    return b;
}

/*
 * LVGL 9 没有内置时钟: 不接 tick 源的话 lv_tick_get() 永远返回 0,
 * 定时器/刷新永远不到期 —— 表现就是"第一帧之后黑屏"。
 * FreeRTOS 1kHz tick 正好是毫秒, 直接复用。
 */
static uint32_t ui_tick_get(void)
{
    return (uint32_t)xTaskGetTickCount();
}

static void ui_delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static void ui_task(void *arg)
{
    (void)arg;

    lv_init();
    lv_tick_set_cb(ui_tick_get);
    lv_delay_set_cb(ui_delay_ms);
    lcd_lvgl_init();
    ui_view_init();

    for (;;) {
        bool blank_changed;
        bool blanked;
        bool dirty;
        bool has_model;
        vk_ui_model_t model;

        portENTER_CRITICAL(&s_mux);
        blank_changed = s_blank_changed;
        s_blank_changed = false;
        blanked = s_blanked;
        dirty = s_dirty;
        s_dirty = false;
        has_model = s_has_model;
        model = s_model;
        portEXIT_CRITICAL(&s_mux);

        if (blank_changed && blanked) {
            /* 先灭灯, 再停渲染: 用户看不到最后一帧的残影。 */
            backlight_blank(true);
        }

        /* 开机首帧: backlight_init() 以"熄"启动, 这里画完第一屏再点亮,
         * 否则会看到一屏未初始化的 GRAM。 */
        /* 必须等模型到达: 否则会先把一屏默认控件值点亮几百毫秒
         * (app_main 先起 UI, app_core_start 之后才投递开机模型)。 */
        bool need_first_light = !s_lit && !blanked && has_model;

        uint32_t wait = UI_BLANK_WAIT_MS;
        if (!blanked) {
            if (has_model && (dirty || blank_changed)) {
                ui_view_apply(&model);
            }
            if (blank_changed || need_first_light) {
                /* 唤醒/首帧: 先把整个屏幕重绘完, 再开背光。 */
                lv_obj_invalidate(lv_screen_active());
                lv_refr_now(NULL);
                backlight_blank(false);
                s_lit = true;
            }
            uint32_t next = lv_timer_handler();
            wait = next < UI_MIN_WAIT_MS ? UI_MIN_WAIT_MS : next;
            if (wait > UI_MAX_WAIT_MS) {
                wait = UI_MAX_WAIT_MS;
            }
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait));
    }
}

void ui_task_start(void)
{
    if (xTaskCreatePinnedToCore(ui_task, "ui", UI_TASK_STACK, NULL, UI_TASK_PRIO,
                               &s_task, UI_TASK_CORE) != pdPASS) {
        /* 没有 UI 任务 = 永远黑屏, 不如明确报错。 */
        abort();
    }
}
