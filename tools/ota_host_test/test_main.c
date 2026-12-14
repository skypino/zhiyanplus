/*
 * ota_relay 宿主仿真测试（x86-64, 无硬件）
 * =====================================================================
 * 目的：把**真实的** firmware/receiver-V6.0.1/main/ota_relay.c 编进宿主程序，
 *       用桩把 FreeRTOS / ESP-IDF / USB / ESP-NOW 换掉，
 *       再写一个"手持端模拟器"（行为对齐 firmware/handheld/main/backend/ota_client.c）
 *       和一个"web 侧编解码器"，从而在没有板子的情况下跑完整 OTA 会话。
 *
 * 它验证的是**状态机与协议**（会话代数、跨会话 ACK 隔离、幂等、重传、资源复位），
 * 不是真实空口/Flash 时序。真机项见 README 的"未覆盖"一节。
 *
 * 关键用例：
 *   T9  连续两代会话（本次故障的形态）都必须成功
 *   T10 上一代的迟到 ACK 不得确认这一代的块（会话代数）
 *   T11 ABORT 幂等（只发一次 OTA_ABORT）
 *   T12 会话仍活着时来 START：先给手持端 OTA_ABORT，再开新一代
 *   T13 DONE 之后重复 FINISH：回 OK（幂等），不是 FAIL
 *   T14 NO_MEM 注入：本块报 FAIL、会话不断、退避后再发可成功
 */
#include "ota_relay.h"
#include "vk_protocol.h"

#include "chip_temp_monitor.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "radio.h"
#include "status_led.h"
#include "vk_usb.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

int g_log_quiet = 1;

/* ============================== OS 桩 ============================== */

int64_t esp_timer_get_time(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
}
static int64_t ms_now(void) { return esp_timer_get_time() / 1000; }

static pthread_mutex_t s_port_mu;
static void port_mu_init(void) __attribute__((constructor));
static void port_mu_init(void)
{
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE);
    pthread_mutex_init(&s_port_mu, &a);
    pthread_mutexattr_destroy(&a);
}
void host_port_lock(void) { pthread_mutex_lock(&s_port_mu); }
void host_port_unlock(void) { pthread_mutex_unlock(&s_port_mu); }

/* 队列 */
typedef struct {
    unsigned len, isz, cnt, head, tail;
    uint8_t *buf;
    pthread_mutex_t m;
    pthread_cond_t c;
} q_t;

QueueHandle_t xQueueCreate(unsigned len, unsigned isz)
{
    q_t *q = calloc(1, sizeof(*q));
    q->len = len;
    q->isz = isz;
    q->buf = calloc(len, isz);
    pthread_mutex_init(&q->m, NULL);
    pthread_cond_init(&q->c, NULL);
    return q;
}
BaseType_t xQueueSend(QueueHandle_t h, const void *item, TickType_t ticks)
{
    q_t *q = h;
    const int64_t deadline = ms_now() + ticks;
    pthread_mutex_lock(&q->m);
    for (;;) {
        if (q->cnt < q->len) {
            memcpy(q->buf + q->tail * q->isz, item, q->isz);
            q->tail = (q->tail + 1) % q->len;
            q->cnt++;
            pthread_cond_broadcast(&q->c);
            pthread_mutex_unlock(&q->m);
            return pdTRUE;
        }
        if (ticks == 0) { pthread_mutex_unlock(&q->m); return pdFALSE; }
        const int64_t left = deadline - ms_now();
        if (left <= 0) { pthread_mutex_unlock(&q->m); return pdFALSE; }
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += left / 1000;
        ts.tv_nsec += (left % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&q->c, &q->m, &ts);
    }
}
BaseType_t xQueueReceive(QueueHandle_t h, void *item, TickType_t ticks)
{
    q_t *q = h;
    const int64_t deadline = ms_now() + ticks;
    pthread_mutex_lock(&q->m);
    for (;;) {
        if (q->cnt > 0) {
            memcpy(item, q->buf + q->head * q->isz, q->isz);
            q->head = (q->head + 1) % q->len;
            q->cnt--;
            pthread_cond_broadcast(&q->c);
            pthread_mutex_unlock(&q->m);
            return pdTRUE;
        }
        if (ticks == 0) { pthread_mutex_unlock(&q->m); return pdFALSE; }
        const int64_t left = deadline - ms_now();
        if (left <= 0) { pthread_mutex_unlock(&q->m); return pdFALSE; }
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += left / 1000;
        ts.tv_nsec += (left % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&q->c, &q->m, &ts);
    }
}

/* 信号量（计数） */
typedef struct {
    unsigned count;
    pthread_mutex_t m;
    pthread_cond_t c;
} sem_t_;
SemaphoreHandle_t xSemaphoreCreateBinary(void)
{
    sem_t_ *s = calloc(1, sizeof(*s));
    pthread_mutex_init(&s->m, NULL);
    pthread_cond_init(&s->c, NULL);
    return s;
}
SemaphoreHandle_t xSemaphoreCreateCounting(unsigned max, unsigned initial)
{
    sem_t_ *s = xSemaphoreCreateBinary();
    s->count = initial;
    (void)max;
    return s;
}
BaseType_t xSemaphoreTake(SemaphoreHandle_t h, TickType_t ticks)
{
    sem_t_ *s = h;
    const int64_t deadline = ms_now() + ticks;
    pthread_mutex_lock(&s->m);
    for (;;) {
        if (s->count > 0) { s->count--; pthread_mutex_unlock(&s->m); return pdTRUE; }
        if (ticks == 0) { pthread_mutex_unlock(&s->m); return pdFALSE; }
        const int64_t left = deadline - ms_now();
        if (left <= 0) { pthread_mutex_unlock(&s->m); return pdFALSE; }
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += left / 1000;
        ts.tv_nsec += (left % 1000) * 1000000L;
        if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }
        pthread_cond_timedwait(&s->c, &s->m, &ts);
    }
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t h)
{
    sem_t_ *s = h;
    pthread_mutex_lock(&s->m);
    s->count = 1; /* 与 FreeRTOS 二值信号量一致：满了就丢 */
    pthread_cond_broadcast(&s->c);
    pthread_mutex_unlock(&s->m);
    return pdTRUE;
}

void vTaskDelay(TickType_t ticks) { usleep((useconds_t)ticks * 1000u); }

typedef struct { TaskFn fn; void *arg; } host_task_start_t;
static void *host_task_tramp(void *p)
{
    host_task_start_t *ts = p;
    ts->fn(ts->arg);
    free(ts);
    return NULL;
}

BaseType_t xTaskCreate(TaskFn fn, const char *name, unsigned stack, void *arg, unsigned prio,
                       TaskHandle_t *out)
{
    (void)name;
    (void)stack;
    (void)prio;
    pthread_t th;
    struct task_start { TaskFn fn; void *arg; } *ts = calloc(1, sizeof(*ts));
    ts->fn = fn;
    ts->arg = arg;
    void *(*tramp)(void *) = host_task_tramp;
    if (pthread_create(&th, NULL, tramp, ts) != 0) { free(ts); return pdFALSE; }
    pthread_detach(th);
    if (out) *out = (TaskHandle_t)1;
    return pdPASS;
}
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t t)
{
    (void)t;
    return 1200; /* words: 模拟"栈还剩 4.8 KB"——用于验证取证字段没被写坏 */
}

/* ESP-IDF 杂项 */
esp_reset_reason_t esp_reset_reason(void) { return ESP_RST_PANIC; }
uint32_t esp_get_free_heap_size(void) { return 96000; }
uint32_t esp_get_minimum_free_heap_size(void) { return 42000; }
size_t heap_caps_get_free_size(uint32_t caps) { (void)caps; return 88000; }
size_t heap_caps_get_largest_free_block(uint32_t caps) { (void)caps; return 32768; }
void esp_restart(void) { exit(0); }

/* ========================= CDC（rx→web） ========================= */
#define MAXCDC (1 << 20)
static uint8_t s_cdc[MAXCDC];
static size_t s_cdc_n;
static pthread_mutex_t s_cdc_m = PTHREAD_MUTEX_INITIALIZER;

void vk_usb_cdc_write(const void *d, size_t n)
{
    pthread_mutex_lock(&s_cdc_m);
    if (s_cdc_n + n <= MAXCDC) {
        memcpy(s_cdc + s_cdc_n, d, n);
        s_cdc_n += n;
    } else {
        printf("!! CDC overflow\n");
    }
    pthread_mutex_unlock(&s_cdc_m);
}

/* ==================== radio（rx→hh, 可注入故障） ==================== */
typedef struct { uint8_t type; uint8_t len; uint8_t d[250]; } txpkt_t;
#define MAXTX 400000
static txpkt_t s_tx[MAXTX];
static volatile int s_tx_n;
static pthread_mutex_t s_tx_m = PTHREAD_MUTEX_INITIALIZER;

static volatile int s_nomem_all;       /* 1 = 之后所有发送都失败（模拟 TX buffer 池耗尽） */
static volatile uint32_t s_tx_nomem_cnt;
static volatile uint32_t s_tx_submit_cnt;
static volatile int s_ota_active_flag;
static volatile int s_ota_slow_us;      /* 每次 OTA 提交消耗的时间（模拟空口/回调慢） */
static volatile int s_ota_fault_ms;     /* >0 时 OTA 提交直接失败并置 FAULT（模拟 radio FAULT） */
static volatile int64_t s_ota_fault_until_us;
static volatile rx_tx_state_t s_tx_state;

bool rx_radio_has_peer(void) { return true; }
void rx_radio_set_nvs_paused(bool paused) { (void)paused; }
bool rx_radio_flush_peer(void) { return false; }
bool rx_radio_tx_congested(void) { return false; }
void rx_radio_set_ota_active_fn(bool (*fn)(void)) { (void)fn; }
void rx_radio_set_ota_active(bool active) { s_ota_active_flag = active ? 1 : 0; }
void rx_radio_tx_log_summary(const char *why) { (void)why; }
rx_tx_state_t rx_radio_tx_state(void) { return s_tx_state; }
uint32_t rx_radio_tx_ok(void) { return 0; }
uint32_t rx_radio_tx_nomem(void) { return s_tx_nomem_cnt; }
uint32_t rx_radio_tx_fail(void) { return 0; }
uint32_t rx_radio_tx_timeout(void) { return 0; }
uint32_t rx_radio_tx_cb_lost(void) { return 0; }
uint32_t rx_radio_tx_dropped_lowprio(void) { return 0; }
uint32_t rx_radio_tx_inflight(void) { return 0; }
int rx_radio_last_error(void) { return s_nomem_all ? -1 : 0; }

void rx_radio_tx_stats(rx_tx_stats_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->submitted = s_tx_submit_cnt;
    out->cb_ok = s_tx_submit_cnt;
    out->nomem = s_tx_nomem_cnt;
    out->inflight = 0;
    out->peak_inflight = 1;
    out->mode_inflight = 1; /* 单包在途基线 */
    out->last_err = s_nomem_all ? -1 : 0;
}

static bool tx_enqueue(vk_pkt_type_t t, const void *p, uint8_t len)
{
    if (s_nomem_all) {
        s_tx_nomem_cnt++;
        return false;
    }
    pthread_mutex_lock(&s_tx_m);
    if (s_tx_n >= MAXTX) {
        pthread_mutex_unlock(&s_tx_m);
        return false;
    }
    txpkt_t *x = &s_tx[s_tx_n++];
    x->type = (uint8_t)t;
    x->len = len;
    if (len && p) memcpy(x->d, p, len);
    pthread_mutex_unlock(&s_tx_m);
    s_tx_submit_cnt++;
    return true;
}

/* 单包在途同步提交的桩：宿主里没有真实回调，直接算"已回来且成功"，
 * 但必须尊重 deadline（预算耗尽就返回 false，否则 ota_relay 的 deadline 逻辑测不到）。 */
bool rx_radio_send_ota_sync(const void *payload, uint8_t len, int64_t deadline_us)
{
    /* FAULT 注入：窗口内一律失败（radio 真实行为：静默未满就 return false） */
    if (s_ota_fault_ms > 0) {
        if (s_ota_fault_until_us == 0) {
            s_ota_fault_until_us = esp_timer_get_time() + (int64_t)s_ota_fault_ms * 1000;
        }
        if (esp_timer_get_time() < s_ota_fault_until_us) {
            s_tx_state = RX_TX_STATE_FAULT;
            return false;
        }
        s_ota_fault_until_us = 0;
        s_ota_fault_ms = 0;
        s_tx_state = RX_TX_STATE_OK;
    }
    /* 慢提交：模拟"提交 + 等回调"的真实耗时，但必须尊重 deadline */
    if (s_ota_slow_us > 0) {
        const int64_t t0 = esp_timer_get_time();
        int64_t left = s_ota_slow_us;
        if (deadline_us > 0) {
            const int64_t budget = deadline_us - t0;
            if (budget < left) {
                left = budget;
            }
        }
        if (left > 0) {
            usleep((useconds_t)left);
        }
    }
    if (deadline_us > 0 && esp_timer_get_time() >= deadline_us) {
        return false; /* 预算已耗尽（radio 语义：false 且不判回调丢失） */
    }
    return tx_enqueue(VK_PKT_OTA_DATA, payload, len);
}

bool rx_radio_send_prio(vk_pkt_type_t t, const void *p, uint8_t len, rx_tx_prio_t prio,
                        uint32_t timeout_ms)
{
    (void)prio;
    (void)timeout_ms;
    return tx_enqueue(t, p, len);
}
bool rx_radio_send(vk_pkt_type_t t, const void *p, uint8_t len)
{
    return rx_radio_send_prio(t, p, len, RX_TX_PRIO_BEAT, 0);
}

/* ---- CDC 出站（契约 §3 的桩）---- */
static vk_cdc_tx_stats_t s_cdc_stats;
bool vk_usb_cdc_send_frame(const void *data, size_t len, uint32_t timeout_ms)
{
    (void)timeout_ms;
    if (!data || len == 0) return false;
    vk_usb_cdc_write(data, len);
    s_cdc_stats.queued++;
    s_cdc_stats.sent++;
    return true;
}
void vk_usb_cdc_tx_stats(vk_cdc_tx_stats_t *out)
{
    if (out) *out = s_cdc_stats;
}

/* ---- 低功耗三件套的桩：只记调用次数，用来断言"进入/退出配对" ---- */
static volatile int s_led_ota_state;
static volatile int s_led_on_calls;
static volatile int s_led_off_calls;
static volatile int s_pwr_enter_calls;
static volatile int s_pwr_exit_calls;
static volatile int s_pwr_state;   /* 1 = 处于 OTA 功率档 */
static volatile int s_pwr_fail;    /* 1 = 注入 enter 失败 */

void status_led_set_ota_mode(bool on)
{
    if (on && !s_led_ota_state) {
        s_led_ota_state = 1;
        s_led_on_calls++;
    } else if (!on && s_led_ota_state) {
        s_led_ota_state = 0;
        s_led_off_calls++;
    }
}
bool status_led_ota_mode(void) { return s_led_ota_state != 0; }

esp_err_t rx_radio_ota_power_enter(void)
{
    if (s_pwr_state) return 0;              /* 幂等 */
    if (s_pwr_fail) return 0x103;           /* 注入失败：不得置位 */
    s_pwr_state = 1;
    s_pwr_enter_calls++;
    return 0;
}
esp_err_t rx_radio_ota_power_exit(void)
{
    if (!s_pwr_state) return 0;
    s_pwr_state = 0;
    s_pwr_exit_calls++;
    return 0;
}
int rx_radio_tx_power_get(void) { return s_pwr_state ? RECEIVER_OTA_TX_POWER_QDBM : 0; }
void rx_radio_log_ota_stats(const char *why) { (void)why; }

/* ---- 温度模块的桩（真实实现在 chip_temp_monitor.c，需要 tsens 驱动）---- */
static float s_fake_die = 48.5f;
bool chip_temp_monitor_get_snapshot(chip_temp_snapshot_t *out)
{
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    out->valid = true;
    out->die_c = s_fake_die;
    out->max_die_c = s_fake_die + 1.5f;
    out->min_die_c = s_fake_die - 2.0f;
    out->sample_time_ms = (uint32_t)(esp_timer_get_time() / 1000);
    out->sample_count = 7;
    out->last_error = 0;
    out->rise_60s_c = 0.5f;
    return true;
}
void chip_temp_monitor_tick(uint32_t now_ms, bool ota_active) { (void)now_ms; (void)ota_active; }
void chip_temp_log_ota_diag(const char *prefix) { (void)prefix; }
esp_err_t chip_temp_monitor_init(void) { return 0; }

/* ============================ 测试夹具 ============================ */

#define BLK 4096u
#define MAXBLK 1024u
static uint8_t s_ref[BLK * MAXBLK];
static uint32_t s_ref_len;

static int s_drop_ack_block = -1; /* 吞掉一次该块的 ACK */
static int s_drop_ack_left;
static int s_abort_seen;
static int s_sim_bad_data;
static volatile int s_sim_paused; /* 暂停手持端（用来注入"旧 ACK"） */
static volatile uint16_t s_sim_gen;
/* 手持端"流控/失败"注入：行为对齐 firmware 的 ota_client.c */
static volatile int s_busy_left;   /* 该块还要回几次 BUSY（每次整块重发消耗 1） */
static volatile int s_retry_left;  /* 该块还要回几次 RETRY（CRC16 不匹配的等价物） */
static volatile int s_fail_once;   /* 下一次写块直接回 FAIL（模拟 esp_ota_write 失败） */
static volatile int s_begin_busy_left; /* BEGIN 回几次 BUSY（模拟分区还在擦） */
static volatile uint32_t s_data_pkts_blk0; /* block 0 收到过多少个 OTA_DATA */
static volatile uint32_t s_writes_blk0;    /* block 0 被"写"过几次（OK 才算写） */

static void hh_ack_gen(uint16_t block, uint8_t status, uint16_t gen)
{
    vk_ota_ack_t_pkt a = {.block = block, .status = status, .progress = 0, .gen = gen};
    ota_relay_on_radio(VK_PKT_OTA_ACK, (const uint8_t *)&a, sizeof(a));
}

/* 手持端模拟器：行为对齐 firmware/handheld/main/backend/ota_client.c */
static void hh_sim(void *arg)
{
    (void)arg;
    static uint8_t buf[8192];
    uint32_t filled = 0;
    uint16_t cur_block = 0, next_index = 0;
    uint16_t gen = 0;
    int cursor = 0;

    for (;;) {
        int n;
        pthread_mutex_lock(&s_tx_m);
        n = s_tx_n;
        pthread_mutex_unlock(&s_tx_m);
        while (cursor < n) {
            txpkt_t p;
            pthread_mutex_lock(&s_tx_m);
            if (cursor < s_tx_n) p = s_tx[cursor];
            else { pthread_mutex_unlock(&s_tx_m); break; }
            cursor++;
            pthread_mutex_unlock(&s_tx_m);

            if (s_sim_paused) {
                /* 暂停：把游标退回去，等恢复后重新处理这一条 */
                cursor--;
                vTaskDelay(2);
                break;
            }

            if (p.type == VK_PKT_OTA_BEGIN) {
                vk_ota_begin_t b;
                memcpy(&b, p.d, sizeof(b));
                if (b.gen != gen) {
                    gen = b.gen;
                    cur_block = 0;
                    next_index = 0;
                    filled = 0;
                }
                s_sim_gen = gen;
                if (s_begin_busy_left > 0) {
                    s_begin_busy_left--;
                    hh_ack_gen(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_BUSY, gen);
                } else {
                    hh_ack_gen(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_OK, gen);
                }
            } else if (p.type == VK_PKT_OTA_DATA) {
                vk_ota_data_t d;
                memcpy(&d, p.d, sizeof(d));
                if (d.block != cur_block) continue;
                if (d.block == 0) {
                    s_data_pkts_blk0++;
                }
                if (d.index == 0) { filled = 0; next_index = 0; }
                if (d.index != next_index) continue;
                if (filled + d.len > sizeof(buf)) continue;
                memcpy(buf + filled, d.data, d.len);
                filled += d.len;
                next_index++;
                if (d.last) {
                    const uint32_t off = (uint32_t)cur_block * BLK;
                    uint32_t want = s_ref_len - off;
                    if (want > BLK) want = BLK;
                    if (filled != want || memcmp(buf, s_ref + off, want) != 0) {
                        s_sim_bad_data++;
                        printf("   [hh] block %u DATA MISMATCH\n", cur_block);
                    }
                    /* --- 注入的三种流控/失败，行为对齐 ota_client.c --- */
                    if (s_fail_once) {
                        s_fail_once = 0;
                        printf("   [hh] block %u write FAIL (injected)\n", cur_block);
                        hh_ack_gen(cur_block, VK_OTA_ACK_FAIL, gen);
                        filled = 0;      /* 对端已 abort, 本块作废 */
                        next_index = 0;
                        continue;
                    }
                    if (s_busy_left > 0) {
                        s_busy_left--;
                        printf("   [hh] block %u BUSY (still writing previous)\n", cur_block);
                        hh_ack_gen(cur_block, VK_OTA_ACK_BUSY, gen);
                        filled = 0;      /* 固件在 BUSY 路径上也是清空当前块 */
                        next_index = 0;
                        continue;
                    }
                    if (s_retry_left > 0) {
                        s_retry_left--;
                        printf("   [hh] block %u RETRY (crc16 mismatch)\n", cur_block);
                        hh_ack_gen(cur_block, VK_OTA_ACK_RETRY, gen);
                        filled = 0;
                        next_index = 0;
                        continue;
                    }
                    if (cur_block == 0) {
                        s_writes_blk0++;
                    }
                    if (cur_block == (uint16_t)s_drop_ack_block && s_drop_ack_left > 0) {
                        s_drop_ack_left--;
                        printf("   [hh] block %u written, ACK LOST on purpose\n", cur_block);
                    } else {
                        hh_ack_gen(cur_block, VK_OTA_ACK_OK, gen);
                    }
                    cur_block++;
                    next_index = 0;
                    filled = 0;
                }
            } else if (p.type == VK_PKT_OTA_END) {
                hh_ack_gen(VK_OTA_SEQ_END, VK_OTA_ACK_OK, gen);
            } else if (p.type == VK_PKT_OTA_INFO) {
                vk_ota_info_t info = {0};
                info.state = 3;
                info.progress = 100;
                info.gen = gen;
                ota_relay_on_radio(VK_PKT_OTA_INFO, (const uint8_t *)&info, sizeof(info));
            } else if (p.type == VK_PKT_OTA_ABORT) {
                s_abort_seen++;
                cur_block = 0;
                next_index = 0;
                filled = 0;
            }
        }
        vTaskDelay(1);
    }
}

/* web 侧独立实现：编码帧、解码 rx 帧 */
typedef struct { uint16_t seq; uint8_t st; } rack_t;
static rack_t s_racks[8192];
static volatile int s_rack_n;
static pthread_mutex_t s_rack_m = PTHREAD_MUTEX_INITIALIZER;
static int s_stat_seen, s_bad_rx_crc, s_text_bytes;
/* 最后一帧 STAT 的原始载荷（T22 用它核对生产端/消费端偏移表） */
static uint8_t s_last_stat[160];
static int s_last_stat_n;

static void web_decode_poll(void)
{
    static int st = 0, hdrn = 0, payn = 0, crcn = 0;
    static uint8_t hdr[3], pay[4200], crc[2];
    static uint16_t need;
    size_t n;
    uint8_t tmp[8192];

    pthread_mutex_lock(&s_cdc_m);
    n = s_cdc_n > sizeof(tmp) ? sizeof(tmp) : s_cdc_n;
    memcpy(tmp, s_cdc, n);
    memmove(s_cdc, s_cdc + n, s_cdc_n - n);
    s_cdc_n -= n;
    pthread_mutex_unlock(&s_cdc_m);

    for (size_t i = 0; i < n; i++) {
        const uint8_t b = tmp[i];
        switch (st) {
        case 0:
            if (b == 0xA5) st = 1;
            else s_text_bytes++;
            break;
        case 1:
            st = (b == 0x5A) ? 2 : (b == 0xA5 ? 1 : 0);
            hdrn = 0;
            break;
        case 2:
            hdr[hdrn++] = b;
            if (hdrn == 3) {
                need = (uint16_t)(hdr[1] | (hdr[2] << 8));
                payn = 0;
                crcn = 0;
                st = need ? 3 : 4;
            }
            break;
        case 3:
            pay[payn++] = b;
            if (payn >= need) { crcn = 0; st = 4; }
            break;
        case 4:
            crc[crcn++] = b;
            if (crcn == 2) {
                uint8_t chk[4200];
                const uint16_t want = (uint16_t)(crc[0] | (crc[1] << 8));
                memcpy(chk, hdr, 3);
                memcpy(chk + 3, pay, need);
                const uint16_t got = vk_crc16(chk, (size_t)3 + need);
                if (got != want) {
                    s_bad_rx_crc++;
                    printf("!! rx frame crc 0x%04x want 0x%04x\n", got, want);
                } else if (hdr[0] == 0x81) {
                    const uint16_t seq = (uint16_t)(pay[0] | (pay[1] << 8));
                    pthread_mutex_lock(&s_rack_m);
                    s_racks[s_rack_n].seq = seq;
                    s_racks[s_rack_n].st = pay[2];
                    s_rack_n++;
                    pthread_mutex_unlock(&s_rack_m);
                } else if (hdr[0] == 0x82) {
                    s_stat_seen++;
                    s_last_stat_n = (need <= sizeof(s_last_stat)) ? (int)need : -1;
                    if (s_last_stat_n > 0) memcpy(s_last_stat, pay, (size_t)need);
                }
                st = 0;
            }
            break;
        }
    }
}

static int wait_ack(uint16_t seq, uint8_t *status, int timeout_ms)
{
    const int64_t deadline = ms_now() + timeout_ms;
    while (ms_now() < deadline) {
        web_decode_poll();
        pthread_mutex_lock(&s_rack_m);
        for (int i = 0; i < s_rack_n; i++) {
            if (s_racks[i].seq == seq) {
                if (status) *status = s_racks[i].st;
                memmove(&s_racks[i], &s_racks[i + 1], (size_t)(s_rack_n - i - 1) * sizeof(rack_t));
                s_rack_n--;
                pthread_mutex_unlock(&s_rack_m);
                return 1;
            }
        }
        pthread_mutex_unlock(&s_rack_m);
        usleep(1000);
    }
    return 0;
}

static void emit(uint8_t type, const uint8_t *pay, uint16_t len, unsigned frag_max)
{
    uint8_t f[4300];
    f[0] = 0xA5;
    f[1] = 0x5A;
    f[2] = type;
    f[3] = (uint8_t)(len & 0xFF);
    f[4] = (uint8_t)(len >> 8);
    if (len) memcpy(&f[5], pay, len);
    const uint16_t crc = vk_crc16(&f[2], (size_t)3 + len);
    f[5 + len] = (uint8_t)(crc & 0xFF);
    f[6 + len] = (uint8_t)(crc >> 8);
    const size_t total = (size_t)7 + len;
    size_t off = 0;
    while (off < total) {
        unsigned chunk = 1 + (unsigned)(rand() % (int)frag_max);
        if (chunk > total - off) chunk = (unsigned)(total - off);
        for (unsigned i = 0; i < chunk; i++) {
            const ota_relay_byte_t r = ota_relay_cdc_feed(f[off + i]);
            if (r == OTA_RELAY_BYTE_TEXT) printf("!! binary byte classified TEXT\n");
        }
        off += chunk;
        usleep(100);
    }
}

static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

static int run_ota(uint32_t total, unsigned frag_max)
{
    uint8_t pay[BLK + 8];
    const uint16_t blocks = (uint16_t)((total + BLK - 1) / BLK);
    uint8_t st = 0xFF;

    put32(pay, total);
    put32(pay + 4, vk_crc32(s_ref, total));
    put32(pay + 8, 1);
    put16(pay + 12, BLK);
    emit(0x01, pay, 14, frag_max);
    if (!wait_ack(0, &st, 12000)) { printf("!! no ACK for START\n"); return 1; }
    if (st != 0) { printf("!! START refused status=%u\n", st); return 1; }

    for (uint16_t b = 0; b < blocks; b++) {
        const uint32_t off = (uint32_t)b * BLK;
        const uint16_t n = (uint16_t)(total - off > BLK ? BLK : total - off);
        put16(pay, b);
        memcpy(pay + 2, s_ref + off, n);
        emit(0x02, pay, (uint16_t)(n + 2), frag_max);
        if (!wait_ack(b, &st, 20000)) { printf("!! no ACK for block %u\n", b); return 1; }
        if (st != 0) { printf("!! block %u FAIL\n", b); return 2; }
    }
    emit(0x03, NULL, 0, frag_max);
    if (!wait_ack(blocks, &st, 20000)) { printf("!! no ACK for FINISH\n"); return 1; }
    return st == 0 ? 0 : 2;
}

static int tx_count(void)
{
    pthread_mutex_lock(&s_tx_m);
    const int n = s_tx_n;
    pthread_mutex_unlock(&s_tx_m);
    return n;
}

static int tx_count_type_from(int from, uint8_t type)
{
    int c = 0;
    pthread_mutex_lock(&s_tx_m);
    for (int i = from; i < s_tx_n; i++) {
        if (s_tx[i].type == type) c++;
    }
    pthread_mutex_unlock(&s_tx_m);
    return c;
}

static uint16_t tx_gen_of_begin_from(int from)
{
    vk_ota_begin_t b;
    memset(&b, 0, sizeof(b));
    pthread_mutex_lock(&s_tx_m);
    for (int i = from; i < s_tx_n; i++) {
        if (s_tx[i].type == VK_PKT_OTA_BEGIN) {
            memcpy(&b, s_tx[i].d, sizeof(b));
            break;
        }
    }
    pthread_mutex_unlock(&s_tx_m);
    return b.gen;
}

int main(void)
{
    if (getenv("OTA_TEST_VERBOSE")) g_log_quiet = 0;
    srand(1234);
    ota_relay_init();
    pthread_t hh;
    {
        host_task_start_t *ts = calloc(1, sizeof(*ts));
        ts->fn = hh_sim;
        ts->arg = NULL;
        pthread_create(&hh, NULL, host_task_tramp, ts);
        pthread_detach(hh);
    }

    int fails = 0;
#define CHECK(cond, name)                        \
    do {                                         \
        printf("%-58s %s\n", name, (cond) ? "PASS" : "FAIL"); \
        if (!(cond)) fails++;                    \
    } while (0)

    s_ref_len = BLK * 2 + 1234;
    for (uint32_t i = 0; i < s_ref_len; i++) s_ref[i] = (uint8_t)(i * 31 + 7);

    /* ---------- T1 字节分类 ---------- */
    {
        const char *txt = "B=128\r\nO #FF0000 HI\r\n";
        int ok = 1;
        for (const char *p = txt; *p; p++) {
            if (ota_relay_cdc_feed((uint8_t)*p) != OTA_RELAY_BYTE_TEXT) ok = 0;
        }
        const ota_relay_byte_t r1 = ota_relay_cdc_feed(0xA5);
        const ota_relay_byte_t r2 = ota_relay_cdc_feed('X');
        ota_relay_cdc_feed('\n');
        CHECK(ok && r1 == OTA_RELAY_BYTE_BINARY && r2 == OTA_RELAY_BYTE_RESYNC,
              "T1 文本/二进制分类 + 假帧头 RESYNC");
    }

    /* ---------- T2 首次完整升级 ---------- */
    int rc = run_ota(s_ref_len, 7);
    CHECK(rc == 0 && s_sim_bad_data == 0, "T2 首次 OTA 全流程（随机分片 1..7B）");

    /* ---------- T9 连续第二代（本次故障形态） ---------- */
    for (int round = 2; round <= 4; round++) {
        const int from = tx_count();
        rc = run_ota(s_ref_len, 5);
        const uint16_t gen = tx_gen_of_begin_from(from);
        char name[96];
        snprintf(name, sizeof(name), "T9 第 %d 代会话成功（gen=%u 递增）", round, (unsigned)gen);
        CHECK(rc == 0 && s_sim_bad_data == 0 && gen >= (uint16_t)(round - 1), name);
    }

    /* ---------- T10 上一代迟到 ACK 不得确认这一代 ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        const int from = tx_count();
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 6);
        const int start_ok = wait_ack(0, &st, 12000) && st == 0;
        const uint16_t gen = tx_gen_of_begin_from(from);

        /* 让手持端闭嘴，这样唯一能让 web 收到 ACK 的来源就是那条"旧 ACK" */
        s_sim_paused = 1;
        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        usleep(200000); /* 让接收端把 18 包发出去并进入等 ACK */
        hh_ack_gen(0, VK_OTA_ACK_OK, (uint16_t)(gen - 1)); /* 上一代的 ACK */
        const int leaked = wait_ack(0, &st, 600);
        s_sim_paused = 0;
        const int real = wait_ack(0, &st, 15000) && st == 0;
        emit(0x04, NULL, 0, 4); /* ABORT 收尾，别把会话留给下一个用例 */
        usleep(200000);
        CHECK(start_ok && !leaked && real, "T10 旧代 ACK 被丢弃（gen 校验）+ 本代 ACK 生效");
    }

    /* ---------- T12 会话活着时来 START：先 ABORT 再开新一代 ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        int from = tx_count();
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 5);
        const int ok1 = wait_ack(0, &st, 12000) && st == 0;
        const uint16_t gen1 = tx_gen_of_begin_from(from);
        usleep(100000);

        from = tx_count();
        emit(0x01, pay, 14, 5); /* 会话还在 RECEIVING 时又来一个 START */
        const int ok2 = wait_ack(0, &st, 12000) && st == 0;
        /* 新一代 BEGIN 之前必须先有一个 OTA_ABORT */
        int abort_first = 0;
        pthread_mutex_lock(&s_tx_m);
        for (int i = from; i < s_tx_n; i++) {
            if (s_tx[i].type == VK_PKT_OTA_ABORT) { abort_first = 1; break; }
            if (s_tx[i].type == VK_PKT_OTA_BEGIN) break;
        }
        pthread_mutex_unlock(&s_tx_m);
        const uint16_t gen2 = tx_gen_of_begin_from(from);
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        CHECK(ok1 && ok2 && abort_first && gen2 > gen1,
              "T12 会话中再次 START：先 OTA_ABORT 再开新代（gen 递增）");
    }

    /* ---------- T11 ABORT 幂等 ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 5);
        const int ok = wait_ack(0, &st, 12000) && st == 0;
        const int before = s_abort_seen;
        emit(0x04, NULL, 0, 3);
        emit(0x04, NULL, 0, 3);
        usleep(200000);
        CHECK(ok && (s_abort_seen - before) == 1, "T11 ABORT 幂等：两帧只发一次 OTA_ABORT");
    }

    /* ---------- T13 DONE 之后重复 FINISH ---------- */
    {
        const int from = tx_count();
        const int rc2 = run_ota(s_ref_len, 6);
        /* 这时候接收端是 DONE；再发一次 FINISH 必须回 OK（幂等），不是 FAIL */
        uint8_t st = 0xFF;
        emit(0x03, NULL, 0, 4);
        const int got = wait_ack((uint16_t)((s_ref_len + BLK - 1) / BLK), &st, 5000);
        const int extra_end = tx_count_type_from(from, VK_PKT_OTA_END);
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        CHECK(rc2 == 0 && got && st == 0 && extra_end == 1,
              "T13 FINISH 幂等：DONE 后重复 FINISH 回 OK 且不重发 OTA_END");
    }

    /* ---------- T14 NO_MEM 注入：报 FAIL 但不掐会话，重发可恢复 ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 6);
        const int ok_start = wait_ack(0, &st, 12000) && st == 0;

        /* 模拟"驱动 TX buffer 池耗尽"持续一段时间：期间所有发送都失败。
         * 用开关而不是次数，测试对实现的内部重试次数不敏感。 */
        s_nomem_all = 1;
        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        const int fail_ack = wait_ack(0, &st, 20000) && st == 1;
        if (getenv("OTA_TEST_VERBOSE")) printf("   [t14] first ack status=%u\n", st);

        /* "队列恢复"：接收端必须还能继续发，而不是永久卡死 */
        s_nomem_all = 0;
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        const int retry_ok = wait_ack(0, &st, 20000) && st == 0;
        if (getenv("OTA_TEST_VERBOSE")) printf("   [t14] retry ack status=%u\n", st);
        emit(0x04, NULL, 0, 4);
        s_nomem_all = 0;
        usleep(200000);
        CHECK(ok_start && fail_ack && retry_ok, "T14 NO_MEM 注入：块报 FAIL，会话保留，重发成功");
    }

    /* ---------- T4 坏 CRC → FAIL（不能让 web 干等） ---------- */
    {
        uint8_t pay[64];
        uint8_t f[80];
        put16(pay, 0);
        memset(pay + 2, 0xAA, 8);
        const uint16_t len = 10;
        f[0] = 0xA5; f[1] = 0x5A; f[2] = 0x02; f[3] = (uint8_t)len; f[4] = 0;
        memcpy(&f[5], pay, len);
        const uint16_t crc = vk_crc16(&f[2], (size_t)3 + len);
        f[5 + len] = (uint8_t)crc;
        f[6 + len] = (uint8_t)(crc ^ 0xFF); /* 故意写坏 */
        for (size_t i = 0; i < (size_t)7 + len; i++) ota_relay_cdc_feed(f[i]);
        uint8_t st = 0xFF;
        const int got = wait_ack(0, &st, 3000);
        CHECK(got && st == 1, "T4 帧 CRC16 坏 → 回 FAIL（web 不会干等）");
    }

    /* ---------- T6 block_size 越界必须在 START 拒 ---------- */
    {
        uint8_t pay[64];
        uint8_t st = 0xFF;
        put32(pay, 65536);
        put32(pay + 4, 0);
        put32(pay + 8, 1);
        put16(pay + 12, 8192);
        emit(0x01, pay, 14, 6);
        const int got = wait_ack(0, &st, 4000);
        CHECK(got && st == 1, "T6 block_size > 4096 在 START 被拒");
    }

    /* ---------- T7 同一块重发只打一轮 ESP-NOW（已确认块去重） ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        const int rc2 = run_ota(s_ref_len, 6);
        const int before = tx_count_type_from(0, VK_PKT_OTA_DATA);
        (void)before;
        /* 会话已 DONE：此时同一 seq 再来必须"状态不对 → FAIL"，不能被当成新的块发出去 */
        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        const int got = wait_ack(0, &st, 6000);
        if (getenv("OTA_TEST_VERBOSE")) printf("   [t7] rc2=%d got=%d status=%u\n", rc2, got, st);
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        CHECK(rc2 == 0 && got && st == 1, "T7 非接收态的 CHUNK 被拒（不会误写 flash）");
    }

    /* ---------- T16 空闲态 START 不得先发 OTA_ABORT ---------- */
    {
        uint8_t pay[64];
        uint8_t st = 0xFF;
        emit(0x04, NULL, 0, 3); /* 先确保彻底 IDLE */
        usleep(150000);
        const int before = s_abort_seen;
        const int from = tx_count();
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 5);
        const int ok = wait_ack(0, &st, 12000) && st == 0;
        const int aborts = tx_count_type_from(from, VK_PKT_OTA_ABORT);
        usleep(120000);
        const int delta = s_abort_seen - before; /* 必须在收尾 ABORT 之前取值 */
        emit(0x04, NULL, 0, 3);
        usleep(150000);
        if (getenv("OTA_TEST_VERBOSE"))
            printf("   [t16] ok=%d aborts=%d abort_seen delta=%d\n", ok, aborts, delta);
        CHECK(ok && aborts == 0 && delta == 0,
              "T16 空闲态 START 不白发 OTA_ABORT（不浪费 5 s 重试）");
    }

    /* ---------- T17 BUSY 不消耗重传次数（块级） ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        s_begin_busy_left = 2; /* BEGIN 先回两次 BUSY（擦除还没完） */
        emit(0x01, pay, 14, 6);
        const int start_ok = wait_ack(0, &st, 20000) && st == 0;

        s_busy_left = 3; /* 块 0 连回 3 次 BUSY，超过 OTA_MAX_ATTEMPT 也应继续等 */
        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        const int blk_ok = wait_ack(0, &st, 20000) && st == 0;
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        s_busy_left = 0;
        s_begin_busy_left = 0;
        CHECK(start_ok && blk_ok, "T17 BEGIN/BUSY 连续多次不回退预算（BUSY 不吃重传次数）");
    }

    /* ---------- T18 RETRY → 整块重发后成功 ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 6);
        const int start_ok = wait_ack(0, &st, 12000) && st == 0;

        const uint32_t before = s_data_pkts_blk0;
        s_retry_left = 1; /* 第一次收块判 CRC16 不匹配 → RETRY */
        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        const int blk_ok = wait_ack(0, &st, 20000) && st == 0;
        const uint32_t pkts = s_data_pkts_blk0 - before;
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        /* 重发一轮 = 至少 2×18 包（首轮 + 重传），且最终必须成功 */
        CHECK(start_ok && blk_ok && pkts >= 2u * 18u, "T18 RETRY 触发整块重发（≥2 轮 18 包）后成功");
    }

    /* ---------- T19 手持端 FAIL → 接收端立刻收摊，且下一轮还能升 ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 6);
        const int start_ok = wait_ack(0, &st, 12000) && st == 0;
        const int abort_before = s_abort_seen;
        s_fail_once = 1;
        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        const int got_fail = wait_ack(0, &st, 20000) && st == 1;
        usleep(200000);
        const int aborted = (s_abort_seen - abort_before) == 1;
        /* 会话必须已经收摊：紧接着整轮升级要能跑通 */
        const int rc_next = run_ota(s_ref_len, 6);
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        CHECK(start_ok && got_fail && aborted && rc_next == 0,
              "T19 手持端 FAIL → 回 FAIL + OTA_ABORT，且可以立即重新升级");
    }

    /* ---------- T20 同一块重复 CHUNK：只回 OK，不再打一轮 ESP-NOW ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 6);
        const int start_ok = wait_ack(0, &st, 12000) && st == 0;

        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        const int first_ok = wait_ack(0, &st, 20000) && st == 0;
        const uint32_t pkts_after_first = s_data_pkts_blk0;

        /* web 因超时重发同一个 seq: 必须秒回 OK 且不再发 ESP-NOW */
        emit(0x02, pay, (uint16_t)(BLK + 2), 6);
        const int dup_ok = wait_ack(0, &st, 3000) && st == 0;
        const uint32_t extra = s_data_pkts_blk0 - pkts_after_first;
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        CHECK(start_ok && first_ok && dup_ok && extra == 0,
              "T20 已确认块被 web 重发：秒回 OK，且不重复占用空口");
    }

    /* ---------- T21 多块长跑（64 块 = 256 KB，覆盖 STAT/水位/去重账本） ---------- */
    {
        static uint8_t big[BLK * 64];
        for (uint32_t i = 0; i < sizeof(big); i++) big[i] = (uint8_t)(i * 7 + 1);
        memcpy(s_ref, big, sizeof(big));
        const uint32_t save_len = s_ref_len;
        s_ref_len = sizeof(big);
        const int rc_big = run_ota(s_ref_len, 4);
        s_ref_len = save_len;
        CHECK(rc_big == 0 && s_sim_bad_data == 0, "T21 64 块 / 256 KB 长跑（STAT 与水位路径全覆盖）");
    }

    /* ---------- T23 块 deadline 贯穿：慢空口下必须按预算收场 ---------- */
    {
        /* 18 包 × 400 ms = 7.2 s > 6 s 块预算。若 deadline 没贯穿到分包循环，
         * 接收端会一直发到 7.2 s，web 的 8 s 就会先响；正确行为是 ≈6 s 时
         * 主动回 FAIL（status=1）并保留会话。 */
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 8);
        const int start_ok = wait_ack(0, &st, 12000) && st == 0;

        s_ota_slow_us = 400000; /* 400 ms/包 */
        const int64_t t_send = ms_now();
        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 8);
        const int got = wait_ack(0, &st, 12000);
        const int64_t cost_ms = ms_now() - t_send;
        s_ota_slow_us = 0;
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        printf("   [t23] start=%d ack=%d status=%u cost=%lld ms (预算 6000)\n", start_ok, got, st,
               (long long)cost_ms);
        /* 预算 6000 + 收尾余量；绝不能跑到 18×400=7200 ms 之后 */
        CHECK(start_ok && got && st == 1 && cost_ms <= 6500,
              "T23 慢空口(400ms/包)：不拖到 7.2 s，按预算收场并回 FAIL（上界断言）");
    }

    /* ---------- T22 STAT 布局契约（80 B，Web otaParseStat 的偏移表） ---------- */
    {
        /* 让接收端在会话进行中吐一帧 STAT：发满 OTA_STAT_EVERY 块太慢，
         * 这里直接发一次 CHUNK 触发，会话态下 uart_stat 会在 START 后调用一次。 */
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 6);
        const int ok = wait_ack(0, &st, 12000) && st == 0;
        usleep(300000);
        /* web_decode_poll() 已经把所有 rx 帧解过了，这里直接用捕获到的最后一帧 STAT */
        web_decode_poll();
        const int stat_len = s_last_stat_n;
        const int state_at8 = (stat_len > 8) ? s_last_stat[8] : -1;
        const int mode_inflight_at76 =
            (stat_len >= 80) ? (int)(s_last_stat[76] | (s_last_stat[77] << 8) |
                                     (s_last_stat[78] << 16) |
                                     ((uint32_t)s_last_stat[79] << 24))
                             : -1;
        emit(0x04, NULL, 0, 6);
        usleep(200000);
        printf("   [t22] stat_len=%d state=%d mode_inflight=@76:%d\n", stat_len, state_at8,
               mode_inflight_at76);
        CHECK(ok && stat_len == 80 && (state_at8 == 1 || state_at8 == 2) && mode_inflight_at76 == 1,
              "T22 STAT 布局 80 B：state@8 / mode_inflight@76（与 Web 解析表一致）");
    }

    /* ---------- T24 无线 FAULT：等恢复后重试，不烧重传次数 ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);
        emit(0x01, pay, 14, 8);
        const int start_ok = wait_ack(0, &st, 12000) && st == 0;

        /* 只 FAULT 1.2 s：若接收端把它当"重传失败"立刻烧完 3 次，就会回 FAIL；
         * 正确行为是等 ~500 ms 再看一眼，恢复后这一块仍然成功。 */
        s_ota_fault_ms = 1200;
        put16(pay, 0);
        memcpy(pay + 2, s_ref, BLK);
        emit(0x02, pay, (uint16_t)(BLK + 2), 8);
        const int got = wait_ack(0, &st, 15000);
        s_ota_fault_ms = 0;
        s_ota_fault_until_us = 0;
        s_tx_state = RX_TX_STATE_OK;
        emit(0x04, NULL, 0, 4);
        usleep(200000);
        printf("   [t24] start=%d ack=%d status=%u (0=OK 说明等到了恢复)\n", start_ok, got, st);
        CHECK(start_ok && got && st == 0,
              "T24 无线 FAULT 1.2 s：等恢复后本块成功（TXFAIL 不吃重传次数）");
    }

    /* ---------- T25 低功耗三件套的进入/退出配对（LED + 发射功率） ---------- */
    {
        uint8_t pay[BLK + 8];
        uint8_t st = 0xFF;
        put32(pay, s_ref_len);
        put32(pay + 4, vk_crc32(s_ref, s_ref_len));
        put32(pay + 8, 1);
        put16(pay + 12, BLK);

        /* ① 一次完整会话：进入一次、退出一次 */
        const int led_on0 = s_led_on_calls, led_off0 = s_led_off_calls;
        const int pwr_in0 = s_pwr_enter_calls, pwr_out0 = s_pwr_exit_calls;
        const int rc_ok = run_ota(s_ref_len, 6);
        const bool paired_ok = (s_led_on_calls - led_on0) == 1 && (s_led_off_calls - led_off0) == 1 &&
                               (s_pwr_enter_calls - pwr_in0) == 1 &&
                               (s_pwr_exit_calls - pwr_out0) == 1 && !s_led_ota_state && !s_pwr_state;

        /* ② ABORT 中途取消：也必须退出一次，且不重复 */
        emit(0x01, pay, 14, 6);
        const int start2 = wait_ack(0, &st, 12000) && st == 0;
        const bool in_ota = s_led_ota_state == 1 && s_pwr_state == 1;
        emit(0x04, NULL, 0, 4);
        emit(0x04, NULL, 0, 4); /* 幂等：第二个 ABORT 不应再退出一次 */
        usleep(250000);
        const bool paired_abort = start2 && in_ota && !s_led_ota_state && !s_pwr_state;

        /* ③ 功率设置失败注入：会话语义不受影响（LED 仍全灭、退出仍配对） */
        s_pwr_fail = 1;
        const int led_on1 = s_led_on_calls;
        emit(0x01, pay, 14, 6);
        const int start3 = wait_ack(0, &st, 12000) && st == 0;
        const bool led_off_despite_pwr_fail = s_led_ota_state == 1 && (s_led_on_calls - led_on1) == 1;
        emit(0x04, NULL, 0, 4);
        usleep(250000);
        s_pwr_fail = 0;
        const bool cleaned = !s_led_ota_state && !s_pwr_state;

        printf("   [t25] led_on+%d led_off+%d pwr_in+%d pwr_out+%d | state led=%d pwr=%d\n",
               s_led_on_calls - led_on0, s_led_off_calls - led_off0,
               s_pwr_enter_calls - pwr_in0, s_pwr_exit_calls - pwr_out0, s_led_ota_state,
               s_pwr_state);
        printf("   [t25] pair_ok=%d abort_pair=%d pwr_fail_led_off=%d cleaned=%d\n", paired_ok,
               paired_abort, led_off_despite_pwr_fail, cleaned);
        CHECK(rc_ok == 0 && paired_ok && paired_abort && led_off_despite_pwr_fail && cleaned,
              "T25 OTA 期间 LED 全灭+功率进入/退出严格配对（含取消与设置失败）");
    }

    /* ---------- T15 崩溃取证结构没被写坏 ---------- */
    {
        /* 只做"能安全调用"的冒烟，不当断言计数（原来写成 CHECK(1,...) 是恒真，
         * 会让"全部通过"多一条水分——工部复核已经点名，这里改掉）。 */
        ota_relay_report_last_crash();
        printf("%-58s %s\n", "T15 report_last_crash() 冒烟（信息项，不计入断言）", "INFO");
    }

    printf("\nrx 帧 CRC 错: %d, STAT 帧: %d, 文本字节: %d\n", s_bad_rx_crc, s_stat_seen, s_text_bytes);
    CHECK(s_bad_rx_crc == 0, "T5 rx→web 帧格式/CRC 全部正确");
    printf("\n==== %s (%d 个用例失败) ====\n", fails ? "FAIL" : "ALL PASS", fails);
    return fails ? 1 : 0;
}
