/*
 * sleep_manager.c —— 屏幕休眠 → 深度睡眠 → 按键/ULP 唤醒
 *
 * 功耗阶梯与本模块的定位见 sleep_manager.h 顶部注释。
 *
 * 【进入睡眠的完整顺序 (每一步都有理由)】
 *   1. 保存模式到 RTC       —— 唤醒后要知道回 BLE 还是 ESP-NOW
 *   2. 背光灭               —— 避免睡眠瞬间屏幕残影
 *   3. 等 UI 任务停止刷新   —— 否则 SPI 事务可能正在传输时断电
 *   4. 配置按键唤醒 (ext1)  —— 三个键低电平, 见 GPIO0 strapping 说明
 *   5. ADC 交给 ULP         —— ulp_adc_init(ADC_ULP_MODE_RISCV)
 *   6. 使能 ULP 唤醒 + 周期 —— esp_sleep_enable_ulp_wakeup + ulp_set_wakeup_period
 *   7. ulp_riscv_run()      —— 载入 RTC_SLOW_MEM 并启动协处理器
 *   8. esp_deep_sleep_start() —— 不返回
 *
 * 【唤醒后】
 *   esp_sleep_get_wakeup_cause() 区分: EXT1 (按键) / ULP (低电量) / 上电。
 *   ADC 仍被 ULP 占用 → 必须先 ulp_adc_deinit() 才能重建 oneshot 驱动
 *   (见 battery_hw_ulp_reclaim)。
 */
#include "sleep_manager.h"

#include "board.h"
#include "battery_hw.h"
#include "backlight.h"
#include "idle_monitor.h"
#include "ota_client.h"
#include "buttons.h"
#include "mic.h"
#include "vk_battery.h"

#include "esp_wifi.h"

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rtc_time.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <time.h>

#if CONFIG_ULP_COPROC_ENABLED
#include "ulp_main.h" /* 生成文件: ulp_battery_mv / ulp_sample_count ... */
#include "ulp_riscv.h"

/*
 * ULP 程序二进制 —— ulp_embed_binary() 通过 target_add_binary_data() 把它
 * 嵌进 libmain.a, 符号名是标准的 _binary_<文件名>_start/_end。
 * **必须自己 load**: ulp_riscv_run() 只是 ulp_riscv_config_and_run() 的包装,
 * 它不会加载二进制 (见 components/ulp/ulp_riscv/ulp_riscv.c:176)。
 * 少这一步的结果是 ULP 跑一段空内存, 永远不出结果。
 */
extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const uint8_t ulp_main_bin_end[] asm("_binary_ulp_main_bin_end");
#endif /* CONFIG_ULP_COPROC_ENABLED */

static const char *TAG = "power";

#define POWER_TASK_STACK 3072
#define POWER_TASK_PRIO  2
#define POWER_TASK_CORE  1
#define POWER_POLL_MS    500

static TaskHandle_t s_power_task;
static uint32_t s_causes;
static bool s_cause_captured;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

/* ------------------------------------------------------------------ 时间 */

/* 能认为是"真实 wall clock"的下限: 2023-11-14。低于它的都是 1970 (未同步)。 */
#define POWER_UNIX_SANE_MIN 1700000000u
/* 睡眠时长合理性上限: 超过 30 天说明基线异常 (计数器被重置/OTA 换了结构体)。 */
#define POWER_SLEEP_SANE_MAX_US (30ull * 24ull * 3600ull * 1000000ull)

bool power_time_restore(uint32_t *unix_out)
{
    power_rtc_state_t *st = power_state();
    if (!st->time_valid_at_sleep) {
        return false;
    }

    const uint64_t now_us = esp_rtc_get_time_us();
    if (now_us <= st->rtc_us_at_sleep) {
        /* 计数器倒退 = retained memory 被复位 (OTA 结构体变动 / 掉电),
         * 基线作废; 宁可让调用方等网络时间, 也不要给出一个错的时间。 */
        ESP_LOGW(TAG, "rtc counter reset, time baseline dropped");
        return false;
    }

    const uint64_t slept_us = now_us - st->rtc_us_at_sleep;
    if (slept_us > POWER_SLEEP_SANE_MAX_US) {
        ESP_LOGW(TAG, "implausible sleep %llus, baseline dropped",
                 (unsigned long long)(slept_us / 1000000ull));
        return false;
    }

    uint32_t u = st->unix_at_sleep + (uint32_t)(slept_us / 1000000ull);
    if (unix_out) {
        *unix_out = u;
    }
    ESP_LOGI(TAG, "time restored: slept %llus, %lu -> %lu",
             (unsigned long long)(slept_us / 1000000ull),
             (unsigned long)st->unix_at_sleep, (unsigned long)u);
    return true;
}

/* 唤醒原因必须在最早的时刻取: 之后若有别的组件调用 sleep API 可能被重置。 */
static void capture_cause_once(void)
{
    if (!s_cause_captured) {
        /* IDF 6: 位图版本, 多个唤醒源同时触发时不会互相覆盖。 */
        s_causes = esp_sleep_get_wakeup_causes();
        s_cause_captured = true;
        ESP_LOGI(TAG, "wake causes=0x%lx", (unsigned long)s_causes);
    }
}

uint32_t power_wake_causes(void)
{
    capture_cause_once();
    return s_causes;
}

bool power_woke_from_sleep(void)
{
    /* 冷启动时 esp_sleep_get_wakeup_causes() 返回的是
     * BIT(ESP_SLEEP_WAKEUP_UNDEFINED) (= 1), 不是 0。
     * 直接判 != 0 会让每次上电都走"唤醒"分支: 读未初始化的 ULP 数据,
     * 甚至弹一条假的 LOW BAT。必须把这一个 bit 排除掉。 */
    const uint32_t causes = power_wake_causes();
    return (causes & ~(1u << ESP_SLEEP_WAKEUP_UNDEFINED)) != 0;
}

bool power_woke_on_low_battery(void)
{
    return (power_wake_causes() & (1u << ESP_SLEEP_WAKEUP_ULP)) != 0;
}

/* ------------------------------------------------------------------ 进入睡眠 */

#if SLEEP_WAKE_ON_VOICE_KEY
/* 见 sleep_manager.h: GPIO0 是 strapping, 按住唤醒会进下载模式。 */
#define SLEEP_WAKE_PIN_MASK ((1ULL << PIN_BTN_VOICE) | (1ULL << PIN_BTN_YES) | (1ULL << PIN_BTN_NO))
#else
#define SLEEP_WAKE_PIN_MASK ((1ULL << PIN_BTN_YES) | (1ULL << PIN_BTN_NO))
#endif

bool power_enter_deep_sleep(void)
{
    power_rtc_state_t *st = power_state();
    st->sleep_count++;

    /* 睡眠前把最后一次可信电量记下来, 唤醒后可以立刻显示, 不必等 ADC 稳定。
     * 用 common 里的同一套换算, 避免这里另立一套曲线。
     *
     * 两个前提: ① ULP 至少成功启动过一次 (否则 RTC_SLOW_MEM 是随机值, 读是 UB);
     *          ② 用 volatile 读, 这些变量由另一个处理器写。 */
#if CONFIG_ULP_COPROC_ENABLED
    if (st->ulp_started) {
        const volatile uint32_t *p_mv = &ulp_battery_mv;
        const volatile uint32_t *p_cnt = &ulp_sample_count;
        uint32_t mv = *p_mv;
        if (*p_cnt > 0 && mv >= 2500u) {
            st->battery_pct = (uint16_t)vk_battery_percent((int)mv);
        }
    }
#endif

    ESP_LOGI(TAG, "deep sleep #%u (blank timeout %ums, wake mask 0x%llx)",
             (unsigned)st->sleep_count, (unsigned)SLEEP_AFTER_BLANK_MS,
             (unsigned long long)SLEEP_WAKE_PIN_MASK);

    /* 0. 记录时间基线, 供唤醒后恢复 wall clock。
     *    必须在真正断电前的最后时刻采: esp_rtc_get_time_us() 与 time(NULL)
     *    之间隔得越久, 恢复出来的时间就把这段延迟算进睡眠时长里。 */
    {
        const time_t wall = time(NULL);
        if (wall > (time_t)POWER_UNIX_SANE_MIN) {
            st->unix_at_sleep = (uint32_t)wall;
            st->rtc_us_at_sleep = esp_rtc_get_time_us();
            st->time_valid_at_sleep = 1;
        } else {
            /* 还没同步过时间: 不记录, 唤醒后显示 "--:--" 等网络时间。 */
            st->time_valid_at_sleep = 0;
        }
    }

    /* 0b. 二次确认: 从 power_task 检查到这里之间可能刚好开始 OTA
     *     (升级包在 WiFi 回调里处理, 与这个任务并不同步)。 */
    if (ota_client_blocks_sleep()) {
        ESP_LOGI(TAG, "abort sleep: OTA just started");
        return false;
    }

    /* 1. 先灭背光: 睡眠瞬间屏幕不能有残影。 */
    backlight_blank(true);

    /* 2. 给 UI 任务一点时间收尾 (它可能正在一次 SPI 事务里)。 */
    vTaskDelay(pdMS_TO_TICKS(50));

    /* 2b. 复检: 这 50ms 里用户可能按了键 (idle_monitor 会立刻解息屏),
     *     此时必须放弃入睡并恢复背光, 否则会出现"刚点亮就被断电"的假死感。 */
    if (ota_client_blocks_sleep()) {
        ESP_LOGI(TAG, "abort sleep: OTA started during settle");
        backlight_blank(false);
        return false;
    }
    if (!idle_is_blanked()) {
        ESP_LOGI(TAG, "abort sleep: re-blanked during settle");
        backlight_blank(false);
        return false;
    }

    /* 2c. 按键必须全部松开再睡。ext1 是电平触发, 若某个键正被按住,
     *     入睡瞬间就会立刻满足唤醒条件 → 反复"睡-醒"循环, 伴随每次
     *     完整冷启动 (WiFi/蓝牙/LCD), 比不睡还费电。 */
    if (buttons_raw_mask() != 0) {
        ESP_LOGI(TAG, "abort sleep: key still held");
        backlight_blank(false);
        return false;
    }

    /* 3. 按键唤醒 —— ext1, 任一键低电平即唤醒。
     *
     *    ⚠️ 上拉必须重新按 RTC 域配置: 一旦 RTC_PERIPH 保持供电 (见第 4 步),
     *    ext1 会把唤醒脚切到 RTC 功能, 而 buttons.c 里的 GPIO_PULLUP_ENABLE
     *    配的是数字域上拉 —— 切换后失去来源, 引脚浮空。
     *    现象: 屏幕黑着不睡 / 自己醒来 / 按键唤不醒。
     *    rtc_gpio_pullup_en() 配的是 RTC 域, 切换后依然有效。 */
    rtc_gpio_pulldown_dis(PIN_BTN_YES);
    rtc_gpio_pullup_en(PIN_BTN_YES);
    rtc_gpio_pulldown_dis(PIN_BTN_NO);
    rtc_gpio_pullup_en(PIN_BTN_NO);
#if SLEEP_WAKE_ON_VOICE_KEY
    rtc_gpio_pulldown_dis(PIN_BTN_VOICE);
    rtc_gpio_pullup_en(PIN_BTN_VOICE);
#endif

    /* 3b. 关掉会持续写外设的东西。
     *     深睡是直接断电, 不等驱动收尾: WiFi/BT 状态机、I2S DMA 若在传输中
     *     被切电, 轻则下次上电要重新初始化, 重则把 NVS/闪存写到一半。
     *     这三步都是 best-effort, 失败也不阻止睡眠。 */
    esp_err_t werr = esp_wifi_stop();
    if (werr != ESP_OK && werr != ESP_ERR_WIFI_NOT_INIT) {
        ESP_LOGW(TAG, "wifi stop: %s", esp_err_to_name(werr));
    }
    mic_set_streaming(false);
    vTaskDelay(pdMS_TO_TICKS(20)); /* 让 I2S 收尾 */

    /* 4. 按键唤醒 —— ext1, 任一键低电平即唤醒。
     *    用 ext1 而不是 gpio_wakeup: 后者只对 light sleep 有效。
     *
     *    ⚠️ IDF 明确提示: RTC 外设断电后**内部上拉不再生效**,
     *    "when you use low level to wake up the chip, we strongly recommend
     *    to add external resistors (pull-up)"。
     *    本板按键只靠 ESP32-S3 内部上拉 (buttons.c: GPIO_PULLUP_ENABLE),
     *    深睡期间引脚可能浮空 → 表现为"自己醒来"或"按键唤不醒"。
     *    若上机发现这类现象, 硬件上给三个按键各加 100k 外部上拉到 3V3。 */
    esp_err_t err = esp_sleep_enable_ext1_wakeup_io(SLEEP_WAKE_PIN_MASK,
                                                   ESP_EXT1_WAKEUP_ANY_LOW);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ext1 wakeup failed: %s", esp_err_to_name(err));
    }

    /* 4. 保留 RTC 外设电源域。
     *    SAR ADC 的配置寄存器属于 RTC_PERIPH, 睡眠期间掉电的话 ULP 读到的
     *    是全 0 —— 官方 ULP ADC 例程里这句是必须的
     *    (examples/system/ulp/ulp_riscv/adc/main/ulp_riscv_adc_example_main.c)。
     *    代价是深睡电流略高, 但没有它电池监测就是假的。 */
    err = esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "RTC_PERIPH keep-on failed: %s", esp_err_to_name(err));
    }

    /* 5. 把 ADC 交给 ULP, 并启动协处理器周期采样。 */
#if CONFIG_ULP_COPROC_ENABLED
    if (battery_hw_ulp_prepare() == ESP_OK) {
        err = esp_sleep_enable_ulp_wakeup();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ulp wakeup enable failed: %s", esp_err_to_name(err));
        }

        /* 必须先 load 再 run: run 不会自动加载二进制。 */
        size_t bin_len = (size_t)(ulp_main_bin_end - ulp_main_bin_start);
        err = ulp_riscv_load_binary(ulp_main_bin_start, bin_len);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ulp load_binary(%u): %s", (unsigned)bin_len, esp_err_to_name(err));
        } else {
            /* RTC 周期计数器只有 24 bit: 150kHz 下上限约 111.8s。
             * 超了 ulp_set_wakeup_period 会返回 INVALID_ARG, 这里显式校验。 */
            esp_err_t perr = ulp_set_wakeup_period(0, ULP_SAMPLE_PERIOD_US);
            if (perr != ESP_OK) {
                ESP_LOGE(TAG, "ulp_set_wakeup_period(%u): %s",
                         (unsigned)ULP_SAMPLE_PERIOD_US, esp_err_to_name(perr));
            }
            err = ulp_riscv_run();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "ulp run failed: %s", esp_err_to_name(err));
            } else {
                st->ulp_started = 1;
                ESP_LOGI(TAG, "ULP started (%u bytes, period %u us)",
                         (unsigned)bin_len, (unsigned)ULP_SAMPLE_PERIOD_US);
            }
        }
    } else {
        ESP_LOGW(TAG, "ULP ADC unavailable — sleep without battery monitoring");
    }
#else
    ESP_LOGW(TAG, "ULP disabled at build time — sleep without battery monitoring");
#endif

    esp_deep_sleep_start();
    /* 不会到这里。 */
    return true;
}

/* ------------------------------------------------------------------ 服务任务 */

static void power_task(void *arg)
{
    (void)arg;
    uint32_t blank_since = 0;

    for (;;) {
        bool blanked = idle_is_blanked();
        uint32_t t = now_ms();

        if (!blanked) {
            blank_since = 0;
        } else if (blank_since == 0) {
            blank_since = t;
        } else if ((uint32_t)(t - blank_since) >= SLEEP_AFTER_BLANK_MS) {
            /*
             * OTA 期间禁止深睡。
             * 深睡 = 主核断电, 正在写入的 OTA 分区会停在半成品状态 ——
             * 虽然不会把旧固件弄坏 (写入的是另一个分区), 但这次升级就白做了,
             * 而且用户会看到"升级到一半设备黑屏"。
             */
            if (ota_client_blocks_sleep()) {
                blank_since = t; /* 重新计时, 等他升完 */
                vTaskDelay(pdMS_TO_TICKS(POWER_POLL_MS));
                continue;
            }
            ESP_LOGI(TAG, "blanked for %ums, entering deep sleep",
                     (unsigned)(t - blank_since));
            if (!power_enter_deep_sleep()) {
                /* 入睡被取消: 重置计时, 重新走一遍完整超时, 避免每 500ms 重试。 */
                blank_since = t;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(POWER_POLL_MS));
    }
}

void power_service_start(void)
{
    capture_cause_once();
    if (xTaskCreatePinnedToCore(power_task, "power", POWER_TASK_STACK, NULL,
                                POWER_TASK_PRIO, &s_power_task, POWER_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "power task create failed: auto sleep disabled");
    }
}
