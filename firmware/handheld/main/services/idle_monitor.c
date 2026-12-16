/*
 * idle_monitor.c —— 无动作自动息屏 (独立任务)
 *
 * 旧实现的三个问题 (也是"黑屏/乱闪"的一部分):
 *   ① 息屏判定挤在 20ms 的控制循环里, 且 s_idle 被 app 任务与 WiFi 回调
 *      同时改写, 没有同步;
 *   ② 超时值被 apply_eco_radio() 和主机 IDLE_BLANK 包直接改
 *      s_idle.timeout_ms (绕过 API, 不持久化), 重启后回到 20s;
 *   ③ 息屏时只关背光, 但渲染循环可能还在写屏; 唤醒时先开背光再整屏重绘,
 *      肉眼就是"黑一下, 然后闪一帧"。
 *
 * 本模块只做判定: 状态翻转 → ui_task_set_blanked()。背光与渲染的时序由
 * UI 任务统一处理 (ui_task.c), 所以这里没有任何 LCD/LVGL 依赖。
 */
#include "idle_monitor.h"

#include "ota_client.h"

#include "ui_task.h"
#include "vk_idle.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define IDLE_TASK_STACK 3072
#define IDLE_TASK_PRIO  2
#define IDLE_TASK_CORE  1
#define IDLE_TICK_MS    50

static const char *TAG = "idle";

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static vk_idle_t s_idle;          /* 受 s_mux 保护 */
static bool s_user_enabled = true;
static uint32_t s_user_timeout_ms = IDLE_TIMEOUT_MS_DEFAULT;
static bool s_eco;
static bool s_wake_pending;       /* 活动发生时曾处于息屏态 */
static TaskHandle_t s_task;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

/* 调用方必须持有 s_mux。把用户设定 + eco 覆盖合成到 s_idle 的有效配置里。 */
static void sync_effective_locked(uint32_t now)
{
    bool enable = s_user_enabled || s_eco;
    /* eco 只会让息屏更早: 用户设了更短的值就尊重用户。 */
    uint32_t timeout = s_user_timeout_ms;
    if (s_eco && timeout > IDLE_TIMEOUT_MS_ECO) {
        timeout = IDLE_TIMEOUT_MS_ECO;
    }
    if (timeout < IDLE_TIMEOUT_MS_MIN) {
        timeout = IDLE_TIMEOUT_MS_MIN;
    } else if (timeout > IDLE_TIMEOUT_MS_MAX) {
        timeout = IDLE_TIMEOUT_MS_MAX;
    }
    s_idle.timeout_ms = timeout;
    if (enable != s_idle.enabled) {
        /* vk_idle_set_enabled 会重置活动时间; 只在开关真的变化时调用。 */
        vk_idle_set_enabled(&s_idle, enable, now);
        if (!enable) {
            s_wake_pending = false;
        }
    }
}

static void notify_task(void)
{
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

void idle_note_activity(void)
{
    portENTER_CRITICAL(&s_mux);
    bool was = s_idle.blanked;
    vk_idle_activity(&s_idle, now_ms());
    if (was) {
        s_wake_pending = true;
    }
    portEXIT_CRITICAL(&s_mux);
    notify_task();
}

void idle_set_enabled(bool enabled)
{
    portENTER_CRITICAL(&s_mux);
    s_user_enabled = enabled;
    bool was = s_idle.blanked;
    sync_effective_locked(now_ms());
    if (!s_idle.enabled) {
        s_idle.blanked = false;
    }
    if (was && !s_idle.blanked) {
        s_wake_pending = true;
    }
    portEXIT_CRITICAL(&s_mux);
    notify_task();
}

bool idle_get_enabled(void)
{
    portENTER_CRITICAL(&s_mux);
    bool en = s_user_enabled;
    portEXIT_CRITICAL(&s_mux);
    return en;
}

void idle_set_timeout_ms(uint32_t timeout_ms)
{
    if (timeout_ms < IDLE_TIMEOUT_MS_MIN) {
        timeout_ms = IDLE_TIMEOUT_MS_MIN;
    } else if (timeout_ms > IDLE_TIMEOUT_MS_MAX) {
        timeout_ms = IDLE_TIMEOUT_MS_MAX;
    }
    portENTER_CRITICAL(&s_mux);
    s_user_timeout_ms = timeout_ms;
    sync_effective_locked(now_ms());
    portEXIT_CRITICAL(&s_mux);
    notify_task();
}

uint32_t idle_get_timeout_ms(void)
{
    portENTER_CRITICAL(&s_mux);
    uint32_t ms = s_user_timeout_ms;
    portEXIT_CRITICAL(&s_mux);
    return ms;
}

void idle_set_eco(bool eco)
{
    portENTER_CRITICAL(&s_mux);
    s_eco = eco;
    sync_effective_locked(now_ms());
    portEXIT_CRITICAL(&s_mux);
    notify_task();
}

bool idle_get_eco(void)
{
    portENTER_CRITICAL(&s_mux);
    bool eco = s_eco;
    portEXIT_CRITICAL(&s_mux);
    return eco;
}

bool idle_is_blanked(void)
{
    portENTER_CRITICAL(&s_mux);
    bool b = s_idle.blanked;
    portEXIT_CRITICAL(&s_mux);
    return b;
}

static void idle_task(void *arg)
{
    (void)arg;
    bool was_ota = false;
    ESP_LOGI(TAG, "[SLEEP] ota_active=0");

    for (;;) {
        const bool ota_active = ota_client_blocks_sleep();
        bool wake = false;
        bool blank = false;
        bool changed = false;
        bool log_ota_enter = false;
        bool log_ota_exit = false;

        uint32_t eff_timeout_ms = 0;

        portENTER_CRITICAL(&s_mux);
        uint32_t now = now_ms();

        /*
         * OTA 状态转换检测:
         *   · 普通 → OTA: 保持亮屏(若曾息屏或待唤醒则唤醒一次), 暂停后续息屏计时;
         *   · OTA 持续期: 不再每 50ms 调 idle_note_activity(), 仅保持不息屏;
         *   · OTA → 普通: 仅在退出瞬间重置一次空闲计时起点, 避免旧的 last_activity_ms
         *                 在同一轮循环中立即触发息屏, 让用户获得完整的正常等待时间。
         */
        if (ota_active && !was_ota) {
            log_ota_enter = true;
            vk_idle_activity(&s_idle, now);
        } else if (!ota_active && was_ota) {
            log_ota_exit = true;
            vk_idle_activity(&s_idle, now);
        }

        if (ota_active) {
            if (s_idle.blanked || s_wake_pending) {
                s_idle.blanked = false;
                s_wake_pending = false;
                wake = true;
            }
        } else {
            if (s_wake_pending) {
                s_wake_pending = false;
                wake = true;
            }
            if (vk_idle_tick(&s_idle, now)) {
                changed = true;
            }
        }
        blank = s_idle.blanked;
        eff_timeout_ms = s_idle.timeout_ms;
        portEXIT_CRITICAL(&s_mux);

        was_ota = ota_active;

        if (log_ota_enter) {
            ESP_LOGI(TAG, "[SLEEP] ota_active=1");
            ESP_LOGI(TAG, "[SLEEP] blocked reason=OTA_ACTIVE");
        }
        if (log_ota_exit) {
            ESP_LOGI(TAG, "[SLEEP] ota_active=0, resume normal idle");
        }

        /* 两个事件可能同时发生, 用独立 if 而不是 else-if, 否则会丢状态。
         * 顺序: 先唤醒再按最新状态判定, 最终状态由最后一次调用决定。 */
        if (wake) {
            ESP_LOGI(TAG, "wake");
            ui_task_set_blanked(false);
        }
        if (changed) {
            ESP_LOGI(TAG, "blank=%d (timeout %u ms)", (int)blank,
                     (unsigned)eff_timeout_ms);
            ui_task_set_blanked(blank);
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(IDLE_TICK_MS));
    }
}

void idle_monitor_start(bool enabled, uint32_t timeout_ms)
{
    portENTER_CRITICAL(&s_mux);
    s_user_enabled = enabled;
    s_user_timeout_ms = timeout_ms;
    s_eco = false;
    s_wake_pending = false;
    vk_idle_init(&s_idle, enabled, now_ms());
    sync_effective_locked(now_ms());
    portEXIT_CRITICAL(&s_mux);

    if (xTaskCreatePinnedToCore(idle_task, "idle", IDLE_TASK_STACK, NULL,
                               IDLE_TASK_PRIO, &s_task, IDLE_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "idle task create failed: auto blank disabled");
    }
}
