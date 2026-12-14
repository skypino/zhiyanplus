/*
 * chip_temp_monitor.c —— ESP32-S3 片内温度监测（诊断用，不做任何保护动作）
 *
 * 接口见 chip_temp_monitor.h（A0 冻结，签名不改）。
 *
 * ── 为什么是这个写法（对着 IDF 6.0.1 源码核过） ─────────────────────────────
 *
 * 1) 只 install/enable 一次
 *    components/esp_driver_tsens/src/temperature_sensor.c
 *      temperature_sensor_install():  ESP_RETURN_ON_FALSE(s_tsens_attribute_copy == NULL,
 *                                      ESP_ERR_INVALID_STATE, TAG, "Already installed");
 *    第二次 install 必失败（全局属性表已存在）。所以句柄常驻，绝不逐次重装。
 *    temperature_sensor_enable(): fsm 已经是 ENABLE 时同样返回 ESP_ERR_INVALID_STATE，
 *    因此 enable 也只做一次。
 *
 * 2) 量程必须是 5 段预定义区间之一
 *    components/esp_hal_ana_conv/esp32s3/temperature_sensor_periph.c
 *      {-2, 5, 50, 125, 3}, {-1, 7, 20, 100, 2}, {0, 15, -10, 80, 1},
 *      {1, 11, -30, 50, 2}, {2, 10, -40, 20, 3}
 *    temperature_sensor_choose_best_range() 要求 [range_min, range_max] 完整落在某一段内，
 *    否则 ESP_ERR_INVALID_ARG "Out of testing range"。本项目取 [20, 100]（±2 °C），
 *    正好等于第 2 段（reg_val = 7）。
 *
 * 3) 读数失败的语义
 *    temperature_sensor_get_celsius() 返回 ESP_ERR_INVALID_ARG / ESP_ERR_INVALID_STATE /
 *    ESP_FAIL（parse 失败，原文 "Exceeding temperature measure range."，判据是 LL 的
 *    [-40, 125]，见 temperature_sensor_ll.h: TEMPERATURE_SENSOR_LL_MEASURE_MIN/MAX）。
 *    失败一律记 last_error/fail_count，valid = false，**不**写 0 °C、**不**动 max/min。
 *
 * 4) 线程模型
 *    唯一采样上下文 = 调用 chip_temp_monitor_tick() 的那个任务（app_task）。
 *    环形缓冲与节奏变量只由它读写，无需加锁；对外可见的 chip_temp_snapshot_t 用
 *    portMUX 临界区保护（临界区内只有几十字节 memcpy，进入/退出都在 1 µs 量级），
 *    chip_temp_monitor_get_snapshot() 可被任意任务调用且不阻塞。
 *    绝不在 Wi-Fi / ESP-NOW 回调 / ISR 里采样。
 *
 * 5) 只诊断，不动作
 *    不重启、不降频、不中断 flash 写、不碰 NVS。
 */

#include "chip_temp_monitor.h"

/*
 * 契约 §1 的无线统计（rx_tx_stats_t / rx_radio_tx_stats / rx_radio_tx_state）由 A1 写进
 * radio.h。本文件**只读调用**，不改 radio.h。若某一轮 radio.h 尚未落地这些声明，
 * 可以给 main 组件加 -DCHIP_TEMP_NO_RADIO_STATS 让诊断行降级（只丢无线字段，
 * 温度/堆/栈照打），这样温度模块不会把整包构建绑死在 A1 的进度上。
 */
#ifndef CHIP_TEMP_NO_RADIO_STATS
#include "radio.h"
#endif

#include "driver/temperature_sensor.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h> /* snprintf（只用于 OTA 诊断行的 -- 口径） */

static const char *TAG = "therm";

/* 60 s 上升判据的取样窗口，以及保存窗口内采样的环形缓冲。
 * OTA 期 1 s 一个点 = 60 点，空闲 4 s 一个点 = 15 点，64 个位置都够用。
 * 每个元素 8 B（int16 百分度 + uint32 时刻），不用浮点数组。 */
#define CHIP_TEMP_RISE_WINDOW_MS 60000u
#define CHIP_TEMP_RING_N         64u

typedef struct {
    int16_t  c_x10; /* 温度 ×10（-40.0 ~ 125.0 °C → -400 ~ 1250，int16 足够） */
    uint32_t t_ms;  /* 采样时刻（与 tick 的 now_ms 同一时基） */
} temp_sample_t;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/* ---- 只由 tick 所在任务访问 ---- */
static temp_sample_t s_ring[CHIP_TEMP_RING_N];
static uint32_t      s_ring_head;   /* 下一个写入位置 */
static uint32_t      s_ring_count;  /* 已填充数量（<= CHIP_TEMP_RING_N） */
static bool          s_have_sample; /* max/min 是否已由首个有效采样初始化 */
static uint32_t      s_next_sample_ms;
static uint32_t      s_last_log_ms;
static float         s_last_log_die_c;
static bool          s_logged_once;
static bool          s_rise_warned;
static bool          s_prev_valid;
static bool          s_ota_mode; /* 上一次 tick 的 ota_active（用于节拍切换） */

/* ---- 初始化状态 ---- */
static temperature_sensor_handle_t s_handle;
static bool     s_attempted; /* install 已经试过（成功或失败），不再重试安装 */
static bool     s_inited;
static esp_err_t s_init_err = ESP_OK;

/* ---- 对外快照（受 s_mux 保护）---- */
static chip_temp_snapshot_t s_snap;

static void therm_emit(const chip_temp_snapshot_t *s, const char *prefix, esp_log_level_t level);

static const char *temp_status_str(const chip_temp_snapshot_t *s)
{
    if (!s->valid) {
        /* 还没采过任何一个点 vs 采过但最近一次失败，区分开，别让 "fail=0" 看起来像故障 */
        return (s->sample_count == 0 && s->fail_count == 0) ? "NOSAMPLE" : "INVALID";
    }
    if (s->rise_60s_c >= CHIP_TEMP_RISE_WARN_C) {
        return "RISE";
    }
    return "NORMAL";
}

/*
 * 环形缓冲写入 + 60 s 上升量计算。
 * 参考点 = "窗口内最老的那个采样"：
 *   · 历史不足 60 s → 那就是首采样（头文件定义的行为）；
 *   · 历史超过 60 s → 取仍然落在 60 s 窗口内的最老点。
 * 只在 tick 上下文调用（单写者）。
 */
static float ring_push_and_rise(float die_c, uint32_t now_ms)
{
    /* 自己四舍五入，不引 libm（lroundf 会把 libm 依赖带进链接，这里完全不需要） */
    float   scaled = die_c * 10.0f;
    int32_t x10 = (int32_t)(scaled >= 0.0f ? (scaled + 0.5f) : (scaled - 0.5f));
    if (x10 > 32767) {
        x10 = 32767;
    } else if (x10 < -32768) {
        x10 = -32768;
    }
    s_ring[s_ring_head].c_x10 = (int16_t)x10;
    s_ring[s_ring_head].t_ms = now_ms;
    s_ring_head = (s_ring_head + 1u) % CHIP_TEMP_RING_N;
    if (s_ring_count < CHIP_TEMP_RING_N) {
        s_ring_count++;
    }

    float   ref_c = die_c;
    bool    have_ref = false;
    for (uint32_t i = 0; i < s_ring_count; i++) {
        /* 从最新往回走：head 刚自增，所以 i = 0 是刚写进去的那个点 */
        uint32_t idx = (s_ring_head + CHIP_TEMP_RING_N - 1u - i) % CHIP_TEMP_RING_N;
        uint32_t age = now_ms - s_ring[idx].t_ms;
        if (age > CHIP_TEMP_RISE_WINDOW_MS) {
            break; /* 更老的点必然更早越界 */
        }
        ref_c = (float)s_ring[idx].c_x10 / 10.0f;
        have_ref = true;
    }
    return have_ref ? (die_c - ref_c) : 0.0f;
}

esp_err_t chip_temp_monitor_init(void)
{
    /* 幂等：装过就直接成功返回，绝不二次 install（驱动侧会 ESP_ERR_INVALID_STATE）。 */
    if (s_inited) {
        return ESP_OK;
    }
    if (s_attempted) {
        /* 首装已失败过：不重复 install（重复装只会换个错误码），把首因如实返回。
         * 正常调用路径（app_main 只调一次）不会走到这里。 */
        return s_init_err;
    }
    s_attempted = true;

    temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(CHIP_TEMP_RANGE_MIN,
                                                                       CHIP_TEMP_RANGE_MAX);
    /* allow_pd = 0：不为了省电去备份/恢复温度传感器寄存器，少一份 RAM 和一条睡眠路径。 */

    esp_err_t err = temperature_sensor_install(&cfg, &s_handle);
    if (err != ESP_OK) {
        s_init_err = err;
        ESP_LOGE(TAG, "[THERM] sensor install failed (%s) — 温度诊断关闭", esp_err_to_name(err));
        return err;
    }

    err = temperature_sensor_enable(s_handle);
    if (err != ESP_OK) {
        /* 句柄留下不 uninstall：uninstall 需要 fsm == INIT 且会释放全局属性表，
         * 频繁装/卸反而更容易踩到驱动状态机。这里只报错，不采样。 */
        s_init_err = err;
        ESP_LOGE(TAG, "[THERM] sensor enable failed (%s) — 温度诊断关闭", esp_err_to_name(err));
        return err;
    }

    /* 快照清零：0 + valid=false，且 sample_count == 0 表示"从未有过有效读数"，
     * 日志里会打成 die=-- ，不会被误读成 0 °C。 */
    s_snap = (chip_temp_snapshot_t){0};
    s_snap.last_error = ESP_OK;
    s_snap.die_c = 0.0f;
    s_snap.max_die_c = 0.0f;
    s_snap.min_die_c = 0.0f;

    s_next_sample_ms = 0; /* 首次 tick 立刻采样 */
    s_logged_once = false;
    s_prev_valid = false;
    s_rise_warned = false;
    s_have_sample = false;
    s_last_log_ms = 0;
    s_last_log_die_c = 0.0f;
    s_ring_head = 0;
    s_ring_count = 0;

    s_inited = true;
    s_init_err = ESP_OK;
    ESP_LOGI(TAG, "[THERM] sensor init ok range=[%d,%d] ±2C (4s idle / 1s ota, log<=5s)",
             CHIP_TEMP_RANGE_MIN, CHIP_TEMP_RANGE_MAX);
    return ESP_OK;
}

bool chip_temp_monitor_get_snapshot(chip_temp_snapshot_t *out)
{
    if (!out) {
        return false;
    }
    bool valid;
    taskENTER_CRITICAL(&s_mux);
    *out = s_snap;
    valid = s_snap.valid;
    taskEXIT_CRITICAL(&s_mux);
    return valid;
}

void chip_temp_monitor_tick(uint32_t now_ms, bool ota_active)
{
    if (!s_inited) {
        return;
    }

    /*
     * 空闲 → OTA 的节拍切换：不必等满 4 s 的空闲节拍，进入 OTA 的第一秒就补一个点，
     * 这样 OTA 的 1 s 采样从头就生效（否则最坏要等 4 s 才切到 1 s）。
     * 反方向（OTA → 空闲）不做特判，按上一次排好的 1 s 点自然过渡。
     */
    if (ota_active && !s_ota_mode) {
        s_ota_mode = true;
        s_next_sample_ms = now_ms;
    } else if (!ota_active) {
        s_ota_mode = false;
    }

    /* 用有符号差处理 uint32 回绕：now_ms 落后于 next 表示还不到点 */
    if ((int32_t)(now_ms - s_next_sample_ms) < 0) {
        return;
    }

    float     die_c = 0.0f;
    esp_err_t err = temperature_sensor_get_celsius(s_handle, &die_c);
    if (err == ESP_OK && !isfinite(die_c)) {
        err = ESP_FAIL; /* NaN/Inf 不进统计 */
    }

    if (err != ESP_OK) {
        uint32_t fails;
        taskENTER_CRITICAL(&s_mux);
        s_snap.valid = false;   /* 不写 die_c / max / min，保留上次有效值 */
        s_snap.fail_count++;
        s_snap.last_error = err;
        fails = s_snap.fail_count;
        taskEXIT_CRITICAL(&s_mux);

        s_next_sample_ms = now_ms + CHIP_TEMP_RETRY_GAP_MS; /* 退避，别把总线堵在错误上 */

        /* 状态跳变（刚坏掉 / 第一次坏）立刻报，其余按 5 s 限流，避免 2 s 退避刷屏 */
        bool edge = s_prev_valid || (fails == 1u);
        bool due = (uint32_t)(now_ms - s_last_log_ms) >= CHIP_TEMP_LOG_PERIOD_MS;
        s_prev_valid = false;
        if (edge || due) {
            chip_temp_snapshot_t snap;
            (void)chip_temp_monitor_get_snapshot(&snap);
            therm_emit(&snap, NULL, ESP_LOG_WARN);
            s_last_log_ms = now_ms;
            s_logged_once = true;
        }
        return;
    }

    float rise_c = ring_push_and_rise(die_c, now_ms);

    taskENTER_CRITICAL(&s_mux);
    s_snap.valid = true;
    s_snap.die_c = die_c;
    s_snap.sample_time_ms = now_ms;
    s_snap.sample_count++;
    s_snap.rise_60s_c = rise_c;
    if (!s_have_sample) {
        s_snap.max_die_c = die_c;
        s_snap.min_die_c = die_c;
    } else {
        if (die_c > s_snap.max_die_c) {
            s_snap.max_die_c = die_c;
        }
        if (die_c < s_snap.min_die_c) {
            s_snap.min_die_c = die_c;
        }
    }
    taskEXIT_CRITICAL(&s_mux);
    s_have_sample = true;

    s_next_sample_ms = now_ms + (ota_active ? CHIP_TEMP_PERIOD_OTA_MS : CHIP_TEMP_PERIOD_IDLE_MS);

    bool rise_now = (rise_c >= CHIP_TEMP_RISE_WARN_C);
    bool first = !s_logged_once;
    bool recovered = !s_prev_valid;                     /* 坏过之后恢复，值得立刻记一笔 */
    bool jump = s_logged_once && ((die_c - s_last_log_die_c) >= CHIP_TEMP_RISE_WARN_C);
    bool rise_edge = rise_now && !s_rise_warned;        /* 刚跨过 60 s 上升阈值 */
    bool due = !s_logged_once || ((uint32_t)(now_ms - s_last_log_ms) >= CHIP_TEMP_LOG_PERIOD_MS);
    s_rise_warned = rise_now;
    s_prev_valid = true;

    if (first || recovered || jump || rise_edge || due) {
        chip_temp_snapshot_t snap;
        (void)chip_temp_monitor_get_snapshot(&snap);
        /* 正常节拍走 INFO；跳变/预警走 WARN（只警告，不做任何动作） */
        bool warn = jump || rise_edge || rise_now;
        therm_emit(&snap, NULL, warn ? ESP_LOG_WARN : ESP_LOG_INFO);
        s_last_log_ms = now_ms;
        s_last_log_die_c = die_c;
        s_logged_once = true;
    }
}

void chip_temp_monitor_log(const char *tag_extra)
{
    chip_temp_snapshot_t snap;
    (void)chip_temp_monitor_get_snapshot(&snap);
    /* 只打印快照，不做传感器读：本函数可能被任意任务调用，采样必须留在唯一上下文。 */
    therm_emit(&snap, tag_extra, snap.valid ? ESP_LOG_INFO : ESP_LOG_WARN);
    /* 主动打印也算"刚打过"，顺手推一下 tick 的 5 s 节流点（单标量、尽力而为，
     * 只影响日志密度，不影响采样与统计）。 */
    uint32_t now = (uint32_t)((uint64_t)esp_timer_get_time() / 1000ULL);
    taskENTER_CRITICAL(&s_mux);
    s_last_log_ms = now;
    taskEXIT_CRITICAL(&s_mux);
}

static void therm_emit(const chip_temp_snapshot_t *s, const char *prefix, esp_log_level_t level)
{
    const char *st = temp_status_str(s);
    const char *pre = (prefix && prefix[0] != '\0') ? prefix : NULL;
    const char *err_name = esp_err_to_name(s->last_error);

    if (s->sample_count == 0) {
        /* 一次有效读数都没有：显式打 --，绝不显示成 0 °C */
        if (pre) {
            ESP_LOG_LEVEL_LOCAL(level, TAG,
                                "[OTA-THERM] %s die=-- max=-- min=-- status=%s fail=%lu err=%s",
                                pre, st, (unsigned long)s->fail_count, err_name);
        } else {
            ESP_LOG_LEVEL_LOCAL(level, TAG,
                                "[THERM] die=-- max=-- min=-- status=%s fail=%lu err=%s",
                                st, (unsigned long)s->fail_count, err_name);
        }
    } else if (!s->valid) {
        /* 有历史但最近一次失败：打上次的有效值并标注 stale */
        if (pre) {
            ESP_LOG_LEVEL_LOCAL(level, TAG,
                                "[OTA-THERM] %s die=%.1fC(stale) max=%.1fC min=%.1fC "
                                "status=%s fail=%lu err=%s",
                                pre, s->die_c, s->max_die_c, s->min_die_c, st,
                                (unsigned long)s->fail_count, err_name);
        } else {
            ESP_LOG_LEVEL_LOCAL(level, TAG,
                                "[THERM] die=%.1fC(stale) max=%.1fC min=%.1fC status=%s "
                                "fail=%lu err=%s",
                                s->die_c, s->max_die_c, s->min_die_c, st,
                                (unsigned long)s->fail_count, err_name);
        }
    } else {
        if (pre) {
            ESP_LOG_LEVEL_LOCAL(level, TAG,
                                "[OTA-THERM] %s die=%.1fC max=%.1fC min=%.1fC status=%s "
                                "rise60=%.1fC n=%lu",
                                pre, s->die_c, s->max_die_c, s->min_die_c, st, s->rise_60s_c,
                                (unsigned long)s->sample_count);
        } else {
            ESP_LOG_LEVEL_LOCAL(level, TAG,
                                "[THERM] die=%.1fC max=%.1fC min=%.1fC status=%s rise60=%.1fC "
                                "n=%lu fail=%lu",
                                s->die_c, s->max_die_c, s->min_die_c, st, s->rise_60s_c,
                                (unsigned long)s->sample_count, (unsigned long)s->fail_count);
        }
    }
}

/*
 * OTA 期的一行式诊断：温度 + 无线发送统计 + 内部堆 + 调用者任务剩余栈。
 * 由 ota_relay 的 5 s 水位日志调用（ota_task 上下文）。这里只读：
 *   · 温度取快照（不重复读传感器，采样永远只在 app_task 的 tick 里发生），带 age 说明时效；
 *   · 无线统计走契约 §1 的只读接口；
 *   · heap_caps_get_* 与 uxTaskGetStackHighWaterMark 都是只读查询。
 */
void chip_temp_log_ota_diag(const char *prefix)
{
    chip_temp_snapshot_t snap;
    (void)chip_temp_monitor_get_snapshot(&snap);

    const char *pre = (prefix && prefix[0] != '\0') ? prefix : "(no-context)";
    uint32_t    now = (uint32_t)((uint64_t)esp_timer_get_time() / 1000ULL);
    uint32_t    age = (snap.sample_count && snap.valid) ? (now - snap.sample_time_ms) : 0u;

    /* 从未有过有效读数时打 "--"，不把缺失数据伪装成 0 °C（和 [THERM] 行保持同一口径） */
    char die_str[16];
    char max_str[16];
    if (snap.sample_count == 0) {
        snprintf(die_str, sizeof(die_str), "--");
        snprintf(max_str, sizeof(max_str), "--");
    } else {
        snprintf(die_str, sizeof(die_str), "%.1fC", snap.die_c);
        snprintf(max_str, sizeof(max_str), "%.1fC", snap.max_die_c);
    }

    unsigned heap_free = (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    unsigned heap_max = (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    /* ESP-IDF 里 portSTACK_TYPE 是 uint8_t（FreeRTOS-Kernel/portable/xtensa/.../portmacro.h:78），
     * 所以 uxTaskGetStackHighWaterMark() 返回的就是"字节"。NULL = 当前任务（ota_task）。 */
    unsigned stack_left = (unsigned)uxTaskGetStackHighWaterMark(NULL);

#ifndef CHIP_TEMP_NO_RADIO_STATS
    rx_tx_stats_t st = {0};
    rx_radio_tx_stats(&st);
    const bool tx_ok = (rx_radio_tx_state() == RX_TX_STATE_OK);

    ESP_LOGW(TAG,
             "[OTA-THERM] %s die=%s max=%s age=%lums tx_inflight=%lu/%lu tx_state=%s "
             "sub=%lu ok=%lu fail=%lu nomem=%lu slot_to=%lu cb_lost=%lu drop_low=%lu last_err=%ld "
             "max_wait=%luus heap_internal=%uB heap_largest=%uB stack_left=%uB",
             pre, die_str, max_str, (unsigned long)age,
             (unsigned long)st.inflight, (unsigned long)st.mode_inflight,
             tx_ok ? "OK" : "FAULT",
             (unsigned long)st.submitted, (unsigned long)st.cb_ok, (unsigned long)st.cb_fail,
             (unsigned long)st.nomem, (unsigned long)st.slot_timeout, (unsigned long)st.cb_lost,
             (unsigned long)st.dropped_lowprio, (long)st.last_err,
             (unsigned long)st.max_wait_us, heap_free, heap_max, stack_left);
#else
    ESP_LOGW(TAG,
             "[OTA-THERM] %s die=%s max=%s age=%lums heap_internal=%uB heap_largest=%uB "
             "stack_left=%uB (radio stats disabled)",
             pre, die_str, max_str, (unsigned long)age, heap_free, heap_max, stack_left);
#endif
}
