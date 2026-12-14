#include "radio.h"

#include "esp_idf_version.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <stdio.h>
#include <string.h>

/*
 * =====================================================================================
 * 接收端 ESP-NOW 发送层（A1 拥有）
 *
 * 本文件的正确性建立在一条**可证明**的性质上：
 *   "某一次提交的发送完成回调，只可能属于那一次提交。"
 *
 * IDF 6.0.1 的 esp_now_send_cb_t 是
 *     void cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
 * 而 esp_now_send_info_t 就是 wifi_tx_info_t:
 *     { des_addr, src_addr, ifidx, data, data_len, rate, tx_status }
 * 里面**没有任何应用层事务号/tag**（data 指向的是驱动自己组帧后的 MAC 头缓冲，
 * 不是我们传进去的那块内存），而且官方文档明说：
 *     "too short interval between sending two ESP-NOW data may lead to disorder of
 *      sending callback function. So, it is recommended that sending the next ESP-NOW
 *      data after the sending callback function of the previous sending has returned."
 * 也就是说：在途 > 1 时，回调可能乱序，且无法把回调映射回具体某一包。
 *
 * 旧实现（已确认为缺陷）用 FIFO 时间戳 + "300 ms 回调丢失就归还名额" 兜底：
 *   · 归还名额这一步本身就把账目做坏了 —— 迟到的旧回调回来时，会去 pop 掉
 *     **下一包**的登记并 give 一个名额，于是在途计数与真实空口状态永久错位，
 *     之后的等待全部算错，现场表现是"第二次升级开始就一包都发不出去 / 卡死"。
 *   · 更根本的是 FIFO pop 假设"先提交的先回调"，而文档明确说这个顺序不保证。
 *
 * 现在的做法（每个分支都写清楚了为什么可以证明）：
 *   1) OTA 数据包走 rx_radio_send_ota_sync()：**严格单包在途**（VK_TX_OTA_INFLIGHT=1）；
 *   2) 提交前必须先"排空"：等到在途计数为 0（= 之前每一包的自己回调都已经跑过）
 *      才提交，于是"提交之后出现的第一个回调"只能是这一包的；
 *   3) 排空 + 提交 + 等待这段窗口用 s_tx_excl 独占，异步路径（心跳/CTRL）一律不许插队；
 *   4) 回调没来 → **绝不归还名额**。直接进 RX_TX_STATE_FAULT，停止一切提交，
 *      等 ≥ VK_TX_QUIET_MS(400 ms) 没有任何新回调后，用单包"探针"恢复；
 *      恢复期间 OTA 发送返回 false，让上层在自己的预算内重试/重传；
 *   5) esp_now_send() 返回 ESP_OK 只代表**进了驱动 TX 队列**，不代表空口送达；
 *      唯一的送达判据是这个发送完成回调（ESP_NOW_SEND_SUCCESS）。
 *      代码与日志里一律不把它说成"已发送成功"。
 *
 * 回调里绝不做任何等待/打印：只做临界区内的整数更新 + 给信号量 + 置待处理标志，
 * 真正的状态迁移放在任务侧（tx_fault_progress）。
 * 中断上下文 / 回调上下文禁止调用发送入口（xPortInIsrContext() 直接拒绝）。
 * =====================================================================================
 */

static const char *TAG = "radio";
static const char *NVS_NS = "vibe";
static const char *NVS_PEER = "peer";
#define PAIR_WINDOW_MS 45000

/* ============================== TX 调度常量 ============================== */

/*
 * 异步（心跳/CTRL）在途上限。
 * 驱动侧是 32 个 dynamic TX buffer，一包 250 B 在 1 Mbps 下连同 802.11 头/ACK 约 3~5 ms，
 * 4 个在途刚好盖住这 5 ms 往返，又不至于在手持端写 flash（20~40 ms 不回 ACK）时堆出几十包。
 * 注意：这只是**异步**路径的上限；OTA 路径恒为 VK_TX_OTA_INFLIGHT(1)，两者互不隶属。
 */
#define VK_TX_MAX_INFLIGHT 4u

/* 回调停滞门限：有在途包、且这么久没有任何回调 → 回调已经丢了（不可证明送达） */
#define VK_TX_CB_TIMEOUT_MS 300u
/* FAULT 内孤儿包的放弃门限：超过这个时间还没等到迟到回调，就认定它不会再来。
 * 放弃后仍要求完整静默窗口才允许探针，所以迟到的旧回调不会污染新包的账。 */
#define VK_TX_FAULT_ORPHAN_MS 1000u
/* NO_MEM 的有限退避：1 ms → 2 ms → 4 ms，最多 3 次尝试，绝不无限重试 */
#define VK_TX_NO_MEM_TRIES 3u
/* 各优先级的等待基线（传进来的 timeout_ms 只会让它更短，不会更长） */
#define VK_TX_WAIT_BEAT_MS 0u
#define VK_TX_WAIT_CTRL_MS 60u
#define VK_TX_WAIT_OTA_MS 120u
/* 摘要日志的最小间隔（契约 §1：每 5 s 最多一条） */
#define VK_TX_SUMMARY_MIN_MS 5000u
/* FAULT 恢复探针的单包等待预算。
 * 探针是"恢复动作"，不是业务发送：即使调用方(心跳)传 timeout_ms=0，
 * 也必须给它一个极小的固定预算，否则永远恢复不了。30 ms 上限很低，
 * 且只在 FAULT 且静默窗口已满时才会走到。 */
#define VK_TX_PROBE_WAIT_MS 30u

/* ======================= ESP-NOW 发送完成回调签名 (IDF 6.0.1) =======================
 *
 * 签名不能再照抄旧版本: esp_now.h 在 IDF 6.0 里是
 *     typedef void (*esp_now_send_cb_t)(const esp_now_send_info_t *tx_info,
 *                                      esp_now_send_status_t status);
 * （5.3~5.5 是 wifi_tx_info_t，5.2 及以前是 const uint8_t *mac_addr。）
 * 这里用版本宏隔离，和手持端 radio.c 保持同一套写法。
 *
 * tx_info 里没有任何应用层事务号（见文件头的说明），所以它对本文件的账目**没有用**，
 * 只在需要时提供地址/速率等调试信息。
 */
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define VK_ESPNOW_SEND_ARG const esp_now_send_info_t *tx_info
#define VK_ESPNOW_SEND_UNUSED() (void)tx_info
#elif ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0)
#define VK_ESPNOW_SEND_ARG const wifi_tx_info_t *tx_info
#define VK_ESPNOW_SEND_UNUSED() (void)tx_info
#else
#define VK_ESPNOW_SEND_ARG const uint8_t *mac_addr
#define VK_ESPNOW_SEND_UNUSED() (void)mac_addr
#endif

/* ============================== 状态 ============================== */

static rx_radio_cb_t s_cb;
static void *s_ctx;
static uint8_t s_peer[6];
static bool s_have_peer;
static bool s_pair_open = true;
static uint32_t s_boot_ms;
static uint16_t s_seq;

/* 提交串行化：组帧 + 名额判定 + 提交 + 排空（也保护 s_tx_buf / s_seq）。
 * 回调路径**绝不**取这把锁（它只做临界区 + give），所以持有它去等回调不会死锁。 */
static SemaphoreHandle_t s_tx_mu;
/* 计数信号量：每来一个发送完成回调 give 一次。只用于"醒来重查"，不携带身份——
 * 身份由 s_tx_cb_seq 单调序号 + 排空不变量共同证明。 */
static SemaphoreHandle_t s_tx_cb_sem;

static portMUX_TYPE s_tx_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t s_tx_n;          /* 未收到回调的提交数（= inflight，含孤儿包） */
static uint8_t s_tx_peak;       /* 峰值 inflight */
static bool s_tx_excl;          /* OTA 独占窗口：为 true 时异步路径一律不提交 */
static uint32_t s_tx_cb_seq;    /* 回调单调序号（不是计数统计，只做"是否来过回调"的判据） */
static int64_t s_tx_last_cb_us; /* 最近一次回调时刻（含迟到回调） */
static bool s_tx_have_cb;       /* 是否已经来过回调 */
static int64_t s_tx_batch_us;   /* 当前这批在途包最早一次提交时刻（0 = 无在途） */
static esp_now_send_status_t s_tx_last_status;
static volatile int s_tx_state = RX_TX_STATE_OK;
static int64_t s_tx_fault_since_us;
static volatile bool s_tx_fault_pending; /* 回调侧发现异常（重复回调），由任务侧转 FAULT */
static uint32_t s_tx_abandoned;          /* FAULT 内被放弃的孤儿包数（本次 FAULT 内） */

static uint8_t s_tx_buf[VK_ESPNOW_MAX]; /* 组帧缓冲（每包提交前组，驱动会拷贝） */

/* 统计：每个字段只有一个记账点（见各自注释），禁止在多条路径上重复加 */
static volatile uint32_t s_st_submitted;      /* 记账点: tx_submit_once() 里 esp_now_send==ESP_OK */
static volatile uint32_t s_st_cb_ok;          /* 记账点: on_send() 独占 */
static volatile uint32_t s_st_cb_fail;        /* 记账点: on_send() 独占 */
static volatile uint32_t s_st_nomem;          /* 记账点: tx_submit_once() 里每次 NO_MEM */
static volatile uint32_t s_st_slot_timeout;   /* 记账点: 每个"放弃"分支各一次（局部保证唯一） */
static volatile uint32_t s_st_cb_lost;        /* 记账点: tx_enter_fault() 独占（一次 FAULT 一次） */
static volatile uint32_t s_st_dropped_lowprio; /* 记账点: BEAT 被放弃（心跳让路） */
static volatile uint32_t s_st_dropped_ctrl;    /* 记账点: CTRL/OTA 被拒（与心跳让路分开看） */
static volatile uint32_t s_st_short_budget;    /* 记账点: 调用方预算先用完，不足以判"回调丢失" */
static volatile int32_t s_st_last_err;
static volatile uint32_t s_st_max_wait_us;
static volatile uint32_t s_st_submit_err;     /* 非 NO_MEM 的 esp_now_send 错误 */
static volatile uint32_t s_st_spurious_cb;    /* 在途为 0 仍来回调（重复回调） */
static volatile uint32_t s_st_late_cb;        /* FAULT 内迟到的孤儿回调 */
static volatile uint32_t s_st_fault_reject;   /* FAULT 未满足静默窗口而拒绝的 OTA 提交 */
static volatile uint32_t s_st_summary;        /* 实际输出的摘要条数 */
static volatile uint32_t s_st_summary_skip;   /* 被 5 s 限流吞掉的调用 */
/* OTA 数据包专属分账（纯加法计数，不参与任何调度判定；契约 §4.3(b) 的 [RADIO] 日志用）。
 * 记账点：s_st_ota_submitted = tx_sync_send() 里 tx_submit_once() 返回 ESP_OK 一次；
 *         s_st_ota_ok / s_st_ota_fail = tx_sync_send() 里那一包的回调已回来的唯一出口一次。
 * 与全局 s_st_submitted / s_st_cb_ok / s_st_cb_fail 并存：那是整个发送层（含心跳/CTRL）的账。 */
static volatile uint32_t s_st_ota_submitted;
static volatile uint32_t s_st_ota_ok;
static volatile uint32_t s_st_ota_fail;

/* OTA 会话判据的两种注入方式（避免 include ota_relay.h 造成循环依赖） */
static bool (*s_ota_active_fn)(void);
static volatile bool s_ota_active_flag;

/* ============================== 小工具 ============================== */

static uint32_t radio_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* 中断 / WiFi 回调上下文禁止调用发送入口（那里不能阻塞、也没有栈预算）。 */
static bool tx_ctx_ok(void)
{
    return !xPortInIsrContext();
}

static void tx_note_wait_us(int64_t us)
{
    if (us <= 0) {
        return;
    }
    uint32_t v = (us > 0x7FFFFFFF) ? 0x7FFFFFFFu : (uint32_t)us;
    if (v > s_st_max_wait_us) {
        s_st_max_wait_us = v;
    }
}

static uint32_t tx_cb_seq_get(void)
{
    portENTER_CRITICAL(&s_tx_mux);
    const uint32_t v = s_tx_cb_seq;
    portEXIT_CRITICAL(&s_tx_mux);
    return v;
}

static uint8_t tx_inflight_get(void)
{
    portENTER_CRITICAL(&s_tx_mux);
    const uint8_t n = s_tx_n;
    portEXIT_CRITICAL(&s_tx_mux);
    return n;
}

static bool tx_excl_get(void)
{
    portENTER_CRITICAL(&s_tx_mux);
    const bool v = s_tx_excl;
    portEXIT_CRITICAL(&s_tx_mux);
    return v;
}

static void tx_excl_set(bool on)
{
    portENTER_CRITICAL(&s_tx_mux);
    s_tx_excl = on;
    portEXIT_CRITICAL(&s_tx_mux);
}

static esp_now_send_status_t tx_last_status_get(void)
{
    portENTER_CRITICAL(&s_tx_mux);
    const esp_now_send_status_t st = s_tx_last_status;
    portEXIT_CRITICAL(&s_tx_mux);
    return st;
}

static bool tx_ota_active(void)
{
    if (s_ota_active_flag) {
        return true;
    }
    if (s_ota_active_fn) {
        return s_ota_active_fn();
    }
    return false;
}

void rx_radio_set_ota_active_fn(bool (*fn)(void))
{
    s_ota_active_fn = fn;
    ESP_LOGI(TAG, "ota-active hook %s", fn ? "installed" : "cleared");
}

void rx_radio_set_ota_active(bool active)
{
    s_ota_active_flag = active;
}

/*
 * 等一个回调信号（绝对 deadline）。
 * 用"回调序号变化"判据而不是"信号量拿到没有"：信号量可能残留历史 token，
 * 序号变化才是真的来了一个新回调。返回 true = since 之后来过回调。
 */
static bool tx_wait_cb_since(uint32_t since, int64_t deadline_us)
{
    if (s_tx_cb_sem == NULL) {
        return false;
    }
    for (;;) {
        if (tx_cb_seq_get() != since) {
            return true;
        }
        const int64_t left = deadline_us - esp_timer_get_time();
        if (left <= 0) {
            return false;
        }
        TickType_t ticks = pdMS_TO_TICKS((uint32_t)((left + 999) / 1000));
        if (ticks == 0) {
            ticks = 1;
        }
        (void)xSemaphoreTake(s_tx_cb_sem, ticks); /* 醒来就重查序号；超时由上面的 left 判 */
    }
}

/* 有界地拿提交锁：绝不无界等待。
 * 预算已尽时退化成"非阻塞试一次"（0 tick）——这正是"传 0 就真的不等待"的含义：
 * 锁现在空着就发，被占就立刻失败。vk_usb.c 在 CDC 回调上下文里正是传 0 调用的，
 * 那里绝对不能阻塞。 */
static bool tx_take_mu(int64_t deadline_us)
{
    if (s_tx_mu == NULL) {
        return false;
    }
    const int64_t left = deadline_us - esp_timer_get_time();
    if (left <= 0) {
        return xSemaphoreTake(s_tx_mu, 0) == pdTRUE;
    }
    TickType_t ticks = pdMS_TO_TICKS((uint32_t)((left + 999) / 1000));
    if (ticks == 0) {
        ticks = 1;
    }
    return xSemaphoreTake(s_tx_mu, ticks) == pdTRUE;
}

/* ====================== 发送完成回调（WiFi 任务上下文） ======================
 *
 * 这里只允许：临界区内的整数更新 + 给信号量 + 置标志。
 * 不许等待、不许打印、不许调用可能阻塞的 API。
 *
 * 记账规则：cb_ok / cb_fail 只在这里加一次，任何调用方都不得再加。
 */
static void on_send(VK_ESPNOW_SEND_ARG, esp_now_send_status_t status)
{
    VK_ESPNOW_SEND_UNUSED();
    const int64_t now_us = esp_timer_get_time();
    bool spurious = false;
    bool late = false;

    portENTER_CRITICAL(&s_tx_mux);
    s_tx_last_status = status;
    s_tx_last_cb_us = now_us;
    s_tx_have_cb = true;
    s_tx_cb_seq++;
    if (s_tx_n > 0) {
        /* 正常：一包的在途登记被回收。
         * 注意这里**不做身份匹配**（做不到，见文件头）：inflight 只是"还有几个包
         * 没回来"的计数，正确性由"提交前排空到 0"这条不变量保证。 */
        s_tx_n--;
        if (s_tx_n == 0) {
            s_tx_batch_us = 0;
        }
    } else if (s_tx_state == RX_TX_STATE_FAULT) {
        /* FAULT 内、在途已清零：这是被放弃的孤儿包的迟到回调。
         * 它同时把静默窗口的起点刷新到"现在"（tx_last_cb_us），
         * 于是 tx_fault_ready() 会重新等满 VK_TX_QUIET_MS 才允许探针。 */
        late = true;
    } else {
        /* 在途为 0 却收到回调 = 重复回调/驱动记账异常。
         * 此时任何映射都不可信 → 标记，由任务侧转 FAULT（回调里不能做迁移+打印）。 */
        spurious = true;
        s_tx_fault_pending = true;
    }
    portEXIT_CRITICAL(&s_tx_mux);

    if (status == ESP_NOW_SEND_SUCCESS) {
        s_st_cb_ok++;
    } else {
        s_st_cb_fail++;
    }
    if (late) {
        s_st_late_cb++;
    }
    if (spurious) {
        s_st_spurious_cb++;
    }
    if (s_tx_cb_sem) {
        xSemaphoreGive(s_tx_cb_sem);
    }
}

/* ============================== FAULT 状态机 ==============================
 *
 * 状态：OK / FAULT。迁移只有三条：
 *   OK    → FAULT   tx_enter_fault()：回调丢失（等不到回调）或发现重复回调。
 *   FAULT → FAULT   （孤儿包被放弃 / 迟到回调刷新静默窗口），都还在 FAULT 里。
 *   FAULT → OK      tx_leave_fault()：**唯一**入口是"单包探针的回调回来了"。
 *
 * 为什么必须这样才安全：
 *   · 回调丢失后，我们无法证明"驱动里到底还剩几包、它们的回调还会不会来"。
 *     任何"归还一个名额然后继续发"的动作都会让迟到的旧回调冲掉新包的登记，
 *     在途计数从此与真实状态脱钩 —— 这正是旧实现 300 ms 自愈的缺陷。
 *   · 所以 FAULT 期间**停止一切提交**。回调只会减少在途，不会增加，
 *     于是孤儿一定会被它自己的回调排空（或在 VK_TX_FAULT_ORPHAN_MS 后被放弃）。
 *   · 排空后还要静默 VK_TX_QUIET_MS：只有"这么久都没有新回调"，
 *     才能认为"不会再有迟到的旧回调"落进我们探针的窗口里。
 *   · 探针只发一包，且它的回调无论 SUCCESS/FAIL 都算"回来了" → 状态回到 OK。
 *     若探针回调也丢失 → 重新进 FAULT（再记一次 cb_lost），绝不降级继续发。
 */
static void tx_enter_fault(const char *why)
{
    const int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_tx_mux);
    if (s_tx_state == RX_TX_STATE_FAULT) {
        /* 已经在 FAULT：不重复计数、不重置静默窗口（重置会让恢复被无限推迟）。
         * cb_lost 的语义是"OK → FAULT 的迁移次数"，所以探针再次丢回调不会再加一次；
         * 现场判断"链路一直不通"看 fault_ms / rej / maxwait 即可。 */
        portEXIT_CRITICAL(&s_tx_mux);
        return;
    }
    s_tx_state = RX_TX_STATE_FAULT;
    s_tx_fault_since_us = now_us;
    s_tx_fault_pending = false;
    s_tx_abandoned = 0;
    const uint8_t n = s_tx_n;
    portEXIT_CRITICAL(&s_tx_mux);

    s_st_cb_lost++; /* 记账点独占：一次"进入 FAULT" == 一次回调丢失事件 */
    ESP_LOGW(TAG, "TX FAULT (%s): %u pkt(s) unaccounted — stop submitting, quiet %u ms",
             why ? why : "?", (unsigned)n, (unsigned)VK_TX_QUIET_MS);
}

static void tx_leave_fault(const char *why)
{
    portENTER_CRITICAL(&s_tx_mux);
    if (s_tx_state != RX_TX_STATE_FAULT) {
        portEXIT_CRITICAL(&s_tx_mux);
        return;
    }
    s_tx_state = RX_TX_STATE_OK;
    s_tx_fault_since_us = 0;
    s_tx_fault_pending = false;
    s_tx_abandoned = 0;
    portEXIT_CRITICAL(&s_tx_mux);
    ESP_LOGW(TAG, "TX recovered (%s)", why ? why : "?");
}

/*
 * 状态机推进（只在任务上下文调用；发送入口与 rx_radio_tick 都会调）。
 * 只做判定与迁移，不做任何阻塞等待。
 */
static void tx_fault_progress(void)
{
    /* 1) 回调侧报告的异常（重复回调）在这里落地成 FAULT */
    if (s_tx_fault_pending) {
        tx_enter_fault("duplicate/late cb while idle");
    }
    if (s_tx_state != RX_TX_STATE_FAULT) {
        /* 2) OK 态的停滞检测：有在途包但太久没回调 → 判定回调丢失。
         * 参考时刻取 max(最近回调, 本批最早提交)：没有回调时用提交时刻，
         * 有回调在流动时用回调时刻，两者都不会把"正在正常流动"误判成丢失。 */
        const int64_t now_us = esp_timer_get_time();
        bool stalled = false;
        portENTER_CRITICAL(&s_tx_mux);
        if (s_tx_n > 0) {
            int64_t ref = s_tx_batch_us;
            if (s_tx_have_cb && s_tx_last_cb_us > ref) {
                ref = s_tx_last_cb_us;
            }
            if (ref != 0 && (now_us - ref) > (int64_t)VK_TX_CB_TIMEOUT_MS * 1000) {
                stalled = true;
            }
        }
        portEXIT_CRITICAL(&s_tx_mux);
        if (stalled) {
            tx_enter_fault("no send cb");
        }
        return;
    }

    /* 3) FAULT 内：孤儿包排不掉也要有界放弃。
     * 放弃只是把**我们的记账**清零（它们确实回不来了），并不代表能继续发 ——
     * 之后仍然要过 tx_fault_ready() 的静默窗口，所以迟到的旧回调只会：
     *   a) 在 FAULT 内到达 → 记 late_cb、刷新静默窗口起点（延迟恢复，不会错账）；
     *   b) 在探针窗口到达 → 由静默窗口保证此时不可能还有旧回调（假设已写进报告）。 */
    const int64_t now_us = esp_timer_get_time();
    uint8_t n = 0;
    int64_t since = 0;
    portENTER_CRITICAL(&s_tx_mux);
    n = s_tx_n;
    since = s_tx_fault_since_us;
    /* 起点必须取 max(进入 FAULT 的时刻, 最近一次回调)。
     * 只按 fault_since 计时的话，迟到回调明明还在陆续回来（说明驱动还活着），
     * 到 1000 ms 就照样把记账清零，随后那些回调落地时已经没有对应的在途包 ——
     * 它们会被当成"探针回调"，把一次只发送了一包的恢复误判成成功。 */
    if (s_tx_have_cb && s_tx_last_cb_us > since) {
        since = s_tx_last_cb_us;
    }
    portEXIT_CRITICAL(&s_tx_mux);
    if (n > 0 && (now_us - since) > (int64_t)VK_TX_FAULT_ORPHAN_MS * 1000) {
        portENTER_CRITICAL(&s_tx_mux);
        const uint8_t old = s_tx_n;
        s_tx_n = 0;
        s_tx_batch_us = 0;
        s_tx_abandoned += old;
        s_tx_last_cb_us = now_us; /* 静默窗口从现在重新计时 */
        s_tx_have_cb = true;
        portEXIT_CRITICAL(&s_tx_mux);
        ESP_LOGW(TAG, "TX FAULT: %u orphan cb(s) abandoned — quiet window restart",
                 (unsigned)old);
    }
}

/*
 * FAULT 内是否允许发一包探针。
 * 条件（全部满足才允许，全部可观测）：
 *   1) 在途已排空（孤儿已被放弃或已各自回来）；
 *   2) 距最近一次"可能相关的回调"已过 ≥ VK_TX_QUIET_MS。
 * 满足这两条才敢说"接下来提交的这一包，它的回调不会是别人的迟到回调"。
 */
static bool tx_fault_ready(void)
{
    const int64_t now_us = esp_timer_get_time();
    bool ready = false;
    portENTER_CRITICAL(&s_tx_mux);
    if (s_tx_state == RX_TX_STATE_FAULT && s_tx_n == 0) {
        int64_t ref = s_tx_fault_since_us;
        if (s_tx_have_cb && s_tx_last_cb_us > ref) {
            ref = s_tx_last_cb_us;
        }
        ready = (ref == 0) || ((now_us - ref) >= (int64_t)VK_TX_QUIET_MS * 1000);
    }
    portEXIT_CRITICAL(&s_tx_mux);
    return ready;
}

/* ============================== 单次提交 ============================== */

/*
 * 组帧并提交一包。**调用方必须持有 s_tx_mu**（组帧用 s_tx_buf / s_seq，
 * 名额判定必须和提交原子，否则两个任务会同时看到"还有空位"而超额）。
 *
 * 返回 ESP_OK = 已经进了驱动 TX 队列 —— **不代表空口送达**（送达只看 on_send）。
 * 返回 ESP_ERR_ESPNOW_NO_MEM 是唯一值得重试的错误（其他都重试无用）。
 */
static esp_err_t tx_submit_once(vk_pkt_type_t type, const void *payload, uint8_t len,
                               bool allow_fault)
{
    const size_t total = vk_pack(s_tx_buf, sizeof(s_tx_buf), type, s_seq++, payload, len);
    if (total == 0) {
        return ESP_ERR_INVALID_SIZE;
    }

    /*
     * 【A3 #4】提交前状态复检。
     * 调用方在入口判过一次 tx_state，但等锁/等名额/等排空可能花掉上百毫秒，
     * 期间别的任务完全可能把它推进 FAULT（tx_enter_fault 由回调侧触发，不持有 s_tx_mu）。
     * 在 FAULT 里提交的包会被孤儿门限提前放弃，却仍占着空口 —— 宁可明确失败。
     * 只有探针允许在 FAULT 中提交（它是恢复动作本身）。
     */
    if (!allow_fault) {
        bool ok_state = false;
        portENTER_CRITICAL(&s_tx_mux);
        ok_state = (s_tx_state == RX_TX_STATE_OK);
        portEXIT_CRITICAL(&s_tx_mux);
        if (!ok_state) {
            s_st_fault_reject++;
            return ESP_ERR_INVALID_STATE;
        }
    }

    const int64_t t_submit = esp_timer_get_time();
    portENTER_CRITICAL(&s_tx_mux);
    /* 登记在途（先登记后提交：万一回调来得极快，也不会出现"回调先于登记"） */
    if (s_tx_n < 0xFFu) {
        s_tx_n++;
    }
    if (s_tx_n > s_tx_peak) {
        s_tx_peak = s_tx_n;
    }
    if (s_tx_batch_us == 0) {
        s_tx_batch_us = t_submit;
    }
    portEXIT_CRITICAL(&s_tx_mux);

    const esp_err_t err = esp_now_send(s_peer, s_tx_buf, total);
    if (err != ESP_OK) {
        /* 没进队列 → 不会有这一包的回调，登记必须回滚（这不是"归还名额"，
         * 而是撤回一次根本没发生的提交；两者语义完全不同）。 */
        portENTER_CRITICAL(&s_tx_mux);
        if (s_tx_n > 0) {
            s_tx_n--;
        }
        if (s_tx_n == 0) {
            s_tx_batch_us = 0;
        }
        portEXIT_CRITICAL(&s_tx_mux);

        s_st_last_err = (int32_t)err;
        if (err == ESP_ERR_ESPNOW_NO_MEM) {
            s_st_nomem++; /* 记账点：每次 NO_MEM 一次 */
        } else {
            s_st_submit_err++; /* 记账点：非 NO_MEM 的提交错误一次 */
        }
        return err;
    }

    s_st_submitted++; /* 记账点独占：只有真的进了驱动队列才记"提交" */
    return ESP_OK;
}

/* NO_MEM 的有界退避：1 → 2 → 4 ms，且绝不越过 deadline。 */
static void tx_backoff(uint8_t attempt, int64_t deadline_us)
{
    const int64_t left_ms = (deadline_us - esp_timer_get_time()) / 1000;
    if (left_ms <= 0) {
        return; /* 预算已尽：不再退避，直接让上层拿到结果 */
    }
    uint32_t d = 1u << (attempt < 2u ? attempt : 2u);
    if ((int64_t)d > left_ms) {
        d = (uint32_t)left_ms;
    }
    if (d > 0) {
        vTaskDelay(pdMS_TO_TICKS(d));
    }
}

/* ==================== 严格单包在途的同步提交（契约 §1 核心） ====================
 *
 * 证明链（每一环都可观测，不依赖任何"应该会这样"的假设）：
 *   [P1] 排空：进入时先等在途计数为 0。计数只在 on_send 里减、只在提交时加，
 *        所以"读到 0"就意味着此前每一次提交的回调都已经执行过 → 不存在"还没派发的旧回调"。
 *   [P2] 独占：整个 排空+提交+等待 窗口持有 s_tx_excl，异步路径在锁内会拒绝提交，
 *        所以没有别的包会在 P1 之后插进来。
 *   [P3] 序号：排空完成后记录 s_tx_cb_seq 快照 seq0，然后才提交这一包。
 *        由 [P1][P2]，此后出现的第一个回调只可能来自这一包。
 *   [P4] 失败不归还：等不到回调就进 FAULT 且**不动在途计数**（它是真实的未知状态），
 *        停止一切提交，靠静默窗口 + 单包探针恢复。[P1] 的排空在 FAULT 恢复后
 *        会重新把账目拉回一致，所以旧的"迟到回调还错名额"路径不存在了。
 */
/*
 * 等待结束时判定"到底算不算回调丢失"。
 *
 * 只有等满 VK_TX_CB_TIMEOUT_MS 才有资格说"回调丢了"——在此之前超时，
 * 只说明**调用方的预算先用完**（ota_relay 的单包切片只有 120 ms）。
 * 把这种情况也判成丢失，就会造出"假 FAULT"：块预算尾部的最后一包最常命中，
 * 随后 radio 停发 400~1400 ms，而 web 的块重试只给 250 ms → 整次升级被 ABORT。
 * 所以这里只计数、不动账（在途计数保持原样，由 tx_claim 的孤儿门限收尾）。
 */
/*
 * 丢弃记账：分优先级。
 * 把"心跳让路"和"背光/OSD/配置包被拒"记在同一个计数里，
 * 现场排查"心跳为什么被丢"时会被 CTRL 的拒绝污染 —— 两件事的处置完全不同。
 */
static void tx_note_drop(rx_tx_prio_t prio)
{
    if (prio == RX_TX_PRIO_BEAT) {
        s_st_dropped_lowprio++;
    } else {
        s_st_dropped_ctrl++;
    }
}

static void tx_wait_timeout_verdict(int64_t waited_us, const char *why)
{
    if (waited_us < (int64_t)VK_TX_CB_TIMEOUT_MS * 1000) {
        s_st_short_budget++;
        return;
    }
    tx_enter_fault(why);
}

static bool tx_sync_send(vk_pkt_type_t type, const void *payload, uint8_t len, int64_t deadline_us,
                         bool probe)
{
    if (s_tx_mu == NULL || !s_have_peer) {
        return false;
    }
    if (!tx_take_mu(deadline_us)) {
        /* 连提交锁都拿不到：视为名额等待超时（同一个可观测事件：预算内没轮到） */
        s_st_slot_timeout++;
        return false;
    }

    /* [P2] 独占：从拿到锁到这一包的回调返回，异步路径不得提交 */
    tx_excl_set(true);

    /* [P1] 排空：等到所有已提交的包都拿到回调 */
    while (tx_inflight_get() > 0) {
        const int64_t left = deadline_us - esp_timer_get_time();
        if (left <= 0) {
            s_st_slot_timeout++; /* 排空超时：名额等待事件，只记一次 */
            tx_excl_set(false);
            (void)xSemaphoreGive(s_tx_mu);
            return false;
        }
        const uint32_t snap = tx_cb_seq_get();
        /* 竞态收口：刚才那一包的回调可能正好在"读到 inflight>0"和"取 seq 快照"
         * 之间跑完（回调在同一次临界区里既加 seq 又减 inflight）。
         * 这里再看一眼 inflight：已经是 0 就直接结束排空，
         * 否则我们会去等一个永远不会再来的下一次回调，然后误判成回调丢失。 */
        if (tx_inflight_get() == 0) {
            break;
        }
        const int64_t t0 = esp_timer_get_time();
        const bool got = tx_wait_cb_since(snap, deadline_us);
        const int64_t waited = esp_timer_get_time() - t0;
        tx_note_wait_us(waited);
        if (!got) {
            /* 排空等不到回调：够久才是"丢"，不够久只是预算不够（见 verdict 的说明） */
            tx_wait_timeout_verdict(waited, "drain no cb");
            tx_excl_set(false);
            (void)xSemaphoreGive(s_tx_mu);
            return false;
        }
    }

    /* [P3] 快照回调序号：此刻在途为 0，之后的第一个回调只能是本包的 */
    const uint32_t seq0 = tx_cb_seq_get();

    /*
     * 排空完成后、提交之前再核一次静默窗口（A3 #1b）：
     * 入口 tx_fault_ready() 之后到这里可能已经过了"等锁 + 排空"，
     * 期间若有迟到回调进来，窗口要重新算 —— 否则它会被当成"探针的回调"，
     * 让 tx_leave_fault() 提前恢复，产生一拍在途漂移。
     */
    if (probe || rx_radio_tx_state() != RX_TX_STATE_OK) {
        tx_fault_progress();
        if (!tx_fault_ready()) {
            s_st_fault_reject++;
            tx_excl_set(false);
            (void)xSemaphoreGive(s_tx_mu);
            return false;
        }
    }

    const esp_err_t err = tx_submit_once(type, payload, len, probe);
    if (err != ESP_OK) {
        /* 没进驱动队列 → 本包不会有回调，直接返回；在途计数已在 tx_submit_once 回滚 */
        tx_excl_set(false);
        (void)xSemaphoreGive(s_tx_mu);
        return false;
    }
    if (type == VK_PKT_OTA_DATA) {
        s_st_ota_submitted++; /* 纯加法：OTA 数据包真的进了驱动队列 */
    }
    const int64_t t_submit = esp_timer_get_time();

    /* 等这一包自己的回调（绝对 deadline） */
    const bool got = tx_wait_cb_since(seq0, deadline_us);
    const int64_t waited = esp_timer_get_time() - t_submit;
    tx_note_wait_us(waited);

    if (!got) {
        /* 回调丢失（或只是预算不够）：不归还名额、不继续发。
         * 在途计数保持原样（真实的"未知"），由 tx_fault_progress 在静默窗口/
         * 放弃门限后收尾。 */
        tx_wait_timeout_verdict(waited, probe ? "probe cb lost" : "ota cb lost");
        tx_excl_set(false);
        (void)xSemaphoreGive(s_tx_mu);
        return false;
    }

    const esp_now_send_status_t st = tx_last_status_get();
    if (type == VK_PKT_OTA_DATA) {
        /* OTA 分账：这一包的回调已经回来了，只有 SUCCESS 才算成功。
         * 全局的 cb_ok/cb_fail 已在 on_send 里记过，这里是 OTA 子集，不重复计全局账。 */
        if (st == ESP_NOW_SEND_SUCCESS) {
            s_st_ota_ok++;
        } else {
            s_st_ota_fail++;
        }
    }
    tx_excl_set(false);
    (void)xSemaphoreGive(s_tx_mu);

    if (probe) {
        /* 探针回调回来了 → 状态重新可信（FAIL 只是空口失败，不是账目问题） */
        tx_leave_fault("probe answered");
    }
    /* 注意：cb_ok / cb_fail 已经在 on_send 里记过，这里只翻译返回值 */
    return st == ESP_NOW_SEND_SUCCESS;
}

/* ============================== 对外：OTA 同步发送 ============================== */

bool rx_radio_send_ota_sync(const void *payload, uint8_t len, int64_t deadline_us)
{
    if (!s_have_peer || s_tx_mu == NULL) {
        return false;
    }
    if (!tx_ctx_ok()) {
        return false; /* 中断/回调上下文禁止发送 */
    }
    if (len > VK_ESPNOW_MAX) {
        return false; /* 硬约束：ESP-NOW 单包 ≤ 250 B（vk_pack 还会再扣包头） */
    }
    if (deadline_us <= 0) {
        deadline_us = esp_timer_get_time(); /* 0/负 = 立即到期：只做无等待尝试 */
    }

    tx_fault_progress();

    const bool probe = (rx_radio_tx_state() != RX_TX_STATE_OK);
    if (probe && !tx_fault_ready()) {
        /* 静默窗口没到：明确失败，让上层在自己的预算内重试/重传。
         * 这里**不**"先归还名额再试一次" —— 那正是被修掉的缺陷。 */
        s_st_fault_reject++;
        return false;
    }
    return tx_sync_send(VK_PKT_OTA_DATA, payload, len, deadline_us, probe);
}

rx_tx_state_t rx_radio_tx_state(void)
{
    return (rx_tx_state_t)s_tx_state;
}

/* ============================== 对外：异步发送 ============================== */

/* 有效等待上限 = min(传入 timeout_ms, 优先级基线)。传 0 就真的不等待。 */
static uint32_t tx_wait_cap(rx_tx_prio_t prio, uint32_t timeout_ms)
{
    uint32_t cap = VK_TX_WAIT_OTA_MS;
    if (prio == RX_TX_PRIO_BEAT) {
        cap = VK_TX_WAIT_BEAT_MS;
    } else if (prio == RX_TX_PRIO_CTRL) {
        cap = VK_TX_WAIT_CTRL_MS;
    }
    return (timeout_ms < cap) ? timeout_ms : cap;
}

bool rx_radio_send_prio(vk_pkt_type_t type, const void *payload, uint8_t len, rx_tx_prio_t prio,
                        uint32_t timeout_ms)
{
    if (!s_have_peer || s_tx_mu == NULL) {
        return false; /* 还没 init / 没配对：静默失败比空指针好 */
    }
    if (!tx_ctx_ok()) {
        return false;
    }

    /* 等待预算：**服从传入的 timeout_ms**，且不超过该优先级的基线。
     * 传 0 就是"不等待"（vk_usb.c 在 CDC 回调上下文里正是这样调的）。 */
    const uint32_t wait_ms = tx_wait_cap(prio, timeout_ms);
    const int64_t deadline = esp_timer_get_time() + (int64_t)wait_ms * 1000;

    /* OTA 会话进行中：心跳直接放弃（它 400 ms~1 s 后还会再来，而空口要留给 OTA）。*/
    if (prio == RX_TX_PRIO_BEAT && tx_ota_active()) {
        tx_note_drop(prio);
        return false;
    }

    tx_fault_progress();

    if (rx_radio_tx_state() != RX_TX_STATE_OK) {
        /* FAULT：只允许"满足静默窗口的单包探针"，其余一律明确丢弃。
         * 探针同样走 tx_sync_send（排空 + 独占 + 单包 + 等自己的回调），
         * 所以恢复动作本身不会把账目搞乱。
         *
         * 【P3】探针预算 = min(固定 30 ms, 调用方 deadline)：
         * vk_usb.c 在 tud_cdc_rx_cb 里明确传 0（"CDC 回调里多等 1 ms 都可能让 UAC
         * 麦克风断流"），这里如果无视它用固定 30 ms，就把 USB 回调卡住了。
         * 调用方给 0 时不发探针，只计数 —— 恢复改由心跳/诊断节拍发起（它们能等）。 */
        if (!tx_fault_ready()) {
            tx_note_drop(prio);
            return false;
        }
        if (wait_ms == 0) {
            s_st_short_budget++;
            return false; /* 非阻塞上下文不做探针 */
        }
        const int64_t probe_now = esp_timer_get_time();
        const int64_t probe_cap = probe_now + (int64_t)VK_TX_PROBE_WAIT_MS * 1000;
        const int64_t probe_deadline = (deadline < probe_cap) ? deadline : probe_cap;
        if (probe_deadline <= probe_now) {
            s_st_short_budget++;
            return false;
        }
        return tx_sync_send(type, payload, len, probe_deadline, true);
    }

    /*
     * 保险丝：OTA 数据包**只能**严格单包在途。
     *
     * 契约 §1 要求 OTA_DATA 走 rx_radio_send_ota_sync()。这里再做一层收敛：
     * 万一某个调用点还按 rx_radio_send_prio(VK_PKT_OTA_DATA, RX_TX_PRIO_OTA) 发，
     * 也强制转到同步单包路径 —— 宁可慢，也不回到"多包在途、回调无法归属"的老问题。
     * 语义差异只有一点：返回 true 现在表示"这一包的回调已经回来且为 SUCCESS"，
     * 比异步路径的"已入队"更强。
     */
    if (type == VK_PKT_OTA_DATA) {
        return tx_sync_send(type, payload, len, deadline, false);
    }

    /*
     * 正常异步路径：允许最多 VK_TX_MAX_INFLIGHT 个在途。
     * 这里只关心"还有几个没回来"，不关心"哪个回调是谁的"（异步包不需要身份），
     * 但只要 OTA 独占窗口开着，就绝不能插队 —— 否则 OTA 那包的回调归属就不可证了。
     *
     * 三个放弃点（每个事件只记一次）：
     *   · 锁/名额等不到预算      → slot_timeout
     *   · BEAT 遇到名额紧张/独占 → dropped_lowprio（心跳下一轮还会来）
     *   · NO_MEM                 → nomem（在 tx_submit_once 里按次数记）
     */
    esp_err_t err = ESP_OK;
    for (uint8_t spin = 0; spin < 4u; spin++) {
        if (!tx_take_mu(deadline)) {
            s_st_slot_timeout++;
            return false;
        }

        if (tx_excl_get()) {
            (void)xSemaphoreGive(s_tx_mu);
            /* 有 OTA 包在途/正在排空：不插队。BEAT 直接弃，CTRL 在预算内等一等。 */
            if (prio == RX_TX_PRIO_BEAT) {
                tx_note_drop(prio);
                return false;
            }
            const uint32_t snap = tx_cb_seq_get();
            const int64_t t0 = esp_timer_get_time();
            const bool got = tx_wait_cb_since(snap, deadline);
            tx_note_wait_us(esp_timer_get_time() - t0);
            if (!got) {
                tx_note_drop(prio);
                return false;
            }
            continue;
        }

        if (tx_inflight_get() < VK_TX_MAX_INFLIGHT) {
            err = tx_submit_once(type, payload, len, false);
            (void)xSemaphoreGive(s_tx_mu);
            if (err == ESP_OK) {
                return true; /* 进了驱动队列；送达与否看回调，不在这里下结论 */
            }
            if (err != ESP_ERR_ESPNOW_NO_MEM) {
                return false; /* NOT_FOUND / IF / CHAN / ARG 之类重试无用 */
            }
            if (prio == RX_TX_PRIO_BEAT) {
                /* 心跳不为 NO_MEM 排队：nomem 已计数，这里只放弃本次 */
                return false;
            }
            /* NO_MEM：有限退避后重试（退避不占锁、不占名额，且不越过 deadline） */
            tx_backoff(spin, deadline);
            continue;
        }

        (void)xSemaphoreGive(s_tx_mu);
        if (prio == RX_TX_PRIO_BEAT) {
            /* 名额紧张：心跳直接放弃（优先级仲裁的唯一落点） */
            tx_note_drop(prio);
            return false;
        }
        /* 名额满：等一个回调回来（门铃），超时即失败 */
        const uint32_t snap = tx_cb_seq_get();
        const int64_t t0 = esp_timer_get_time();
        const bool got = tx_wait_cb_since(snap, deadline);
        tx_note_wait_us(esp_timer_get_time() - t0);
        if (!got) {
            s_st_slot_timeout++; /* 名额等待超时：本分支是唯一出口，只记一次 */
            return false;
        }
    }

    /* 尝试次数/预算用尽 */
    if (err == ESP_ERR_ESPNOW_NO_MEM) {
        /* nomem 已在 tx_submit_once 里按次数记过；这里是"最终因名额放弃"的另一次事件 */
        s_st_slot_timeout++;
    } else if (err == ESP_OK) {
        /* 一路都在等独占窗口/名额，没提交成功过一次：同样是名额等待事件 */
        s_st_slot_timeout++;
    }
    return false;
}

bool rx_radio_send(vk_pkt_type_t type, const void *payload, uint8_t len)
{
    return rx_radio_send_prio(type, payload, len, RX_TX_PRIO_BEAT, 0);
}

bool rx_radio_tx_congested(void)
{
    /*
     * 只用"当前在途数 / FAULT / 独占"判，绝不把 s_st_nomem 并进来：
     * 那是累计计数（只增不清），拿它当状态会让"出现一次 NO_MEM"变成永久拥塞，
     * 心跳与 rx_radio_flush_peer() 从此停摆。
     * FAULT 也算拥塞：此时发送必然被拒，调用方应直接跳过而不是白等。
     */
    if (rx_radio_tx_state() != RX_TX_STATE_OK) {
        return true;
    }
    if (tx_excl_get()) {
        return true;
    }
    return tx_inflight_get() >= VK_TX_MAX_INFLIGHT;
}

/* ============================== 统计与日志 ============================== */

void rx_radio_tx_stats(rx_tx_stats_t *out)
{
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->submitted = s_st_submitted;
    out->cb_ok = s_st_cb_ok;
    out->cb_fail = s_st_cb_fail;
    out->nomem = s_st_nomem;
    out->slot_timeout = s_st_slot_timeout;
    out->cb_lost = s_st_cb_lost;
    out->dropped_lowprio = s_st_dropped_lowprio;
    out->last_err = s_st_last_err;
    out->max_wait_us = s_st_max_wait_us;
    out->mode_inflight = (uint32_t)VK_TX_OTA_INFLIGHT;
    portENTER_CRITICAL(&s_tx_mux);
    out->inflight = s_tx_n;
    out->peak_inflight = s_tx_peak;
    portEXIT_CRITICAL(&s_tx_mux);
}

/*
 * 一行式摘要。契约 §1 的所有计数都在这一行里，外加 FAULT 诊断用的附加计数。
 * 内部 5 s 限流：调用方按 5 s 节奏调即可，调密了也不会刷屏（计入 skip）。
 * 每包路径绝不打印日志 —— 现场排查只有这一个出口。
 */
void rx_radio_tx_log_summary(const char *why)
{
    const int64_t now_us = esp_timer_get_time();
    static int64_t s_summary_last_us;
    if (s_summary_last_us != 0 &&
        (now_us - s_summary_last_us) < (int64_t)VK_TX_SUMMARY_MIN_MS * 1000) {
        s_st_summary_skip++;
        return;
    }
    s_summary_last_us = now_us;
    s_st_summary++;

    rx_tx_stats_t st;
    rx_radio_tx_stats(&st);

    uint32_t fault_ms = 0;
    portENTER_CRITICAL(&s_tx_mux);
    if (s_tx_state == RX_TX_STATE_FAULT && s_tx_fault_since_us != 0) {
        const int64_t d = now_us - s_tx_fault_since_us;
        fault_ms = (d > 0) ? (uint32_t)(d / 1000) : 0;
    }
    const uint32_t abandoned = s_tx_abandoned;
    portEXIT_CRITICAL(&s_tx_mux);

    /* 一行内包含契约 §1 的全部计数：submitted/cb_ok/cb_fail/nomem/slot_timeout/
     * cb_lost/dropped_lowprio/inflight/peak_inflight/last_err/max_wait_us/mode_inflight */
    ESP_LOGI(TAG,
             "tx[%s] state=%s sub=%lu ok=%lu fail=%lu nomem=%lu slotto=%lu cblost=%lu drop=%lu "
             "inflight=%lu peak=%lu mode=%lu maxwait=%luus lasterr=%ld suberr=%lu spurious=%lu "
             "late=%lu abandon=%lu rej=%lu fault_ms=%lu",
             why ? why : "-", (rx_radio_tx_state() == RX_TX_STATE_OK) ? "OK" : "FAULT",
             (unsigned long)st.submitted, (unsigned long)st.cb_ok, (unsigned long)st.cb_fail,
             (unsigned long)st.nomem, (unsigned long)st.slot_timeout, (unsigned long)st.cb_lost,
             (unsigned long)st.dropped_lowprio, (unsigned long)st.inflight,
             (unsigned long)st.peak_inflight, (unsigned long)st.mode_inflight,
             (unsigned long)st.max_wait_us, (long)st.last_err,
             (unsigned long)s_st_submit_err, (unsigned long)s_st_spurious_cb,
             (unsigned long)s_st_late_cb, (unsigned long)abandoned,
             (unsigned long)s_st_fault_reject, (unsigned long)fault_ms);
}

uint32_t rx_radio_tx_ok(void) { return s_st_cb_ok; }
uint32_t rx_radio_tx_nomem(void) { return s_st_nomem; }
uint32_t rx_radio_tx_fail(void) { return s_st_cb_fail; }
uint32_t rx_radio_tx_timeout(void) { return s_st_slot_timeout; }
uint32_t rx_radio_tx_cb_lost(void) { return s_st_cb_lost; }
uint32_t rx_radio_tx_dropped_lowprio(void) { return s_st_dropped_lowprio; }
int rx_radio_last_error(void) { return (int)s_st_last_err; }
uint32_t rx_radio_tx_spurious_cb(void) { return s_st_spurious_cb; }
uint32_t rx_radio_tx_late_cb(void) { return s_st_late_cb; }
uint32_t rx_radio_tx_submit_err(void) { return s_st_submit_err; }

uint32_t rx_radio_tx_fault_up_ms(void)
{
    const int64_t now_us = esp_timer_get_time();
    uint32_t ms = 0;
    portENTER_CRITICAL(&s_tx_mux);
    if (s_tx_state == RX_TX_STATE_FAULT && s_tx_fault_since_us != 0) {
        const int64_t d = now_us - s_tx_fault_since_us;
        ms = (d > 0) ? (uint32_t)(d / 1000) : 0;
    }
    portEXIT_CRITICAL(&s_tx_mux);
    return ms;
}

uint32_t rx_radio_tx_inflight(void)
{
    return tx_inflight_get();
}

/* ==================== OTA 发射功率档（契约 §4.3(b)）====================
 *
 * 口径先写在前面，避免被误读：
 *   · 这里所有数值都是 **驱动配置档位**，即 esp_wifi_set_max_tx_power() /
 *     esp_wifi_get_max_tx_power() 的入参/出参：单位 **0.25 dBm**，范围 [8, 84]
 *     （2 dBm ~ 20 dBm，见 esp_wifi.h 该函数的 @attention 4）。
 *   · 驱动还会把请求值按映射表对齐（attention 3/5）：
 *       {Power, max_tx_power} = {{8,2},{20,5},{28,7},{34,8},{44,11},{52,13},
 *                               {56,14},{60,15},{66,16},{72,18},{80,20}}
 *       且 {set range, actual} = {{[56,59],56}, ...} —— 所以 **set 进去的值不等于
 *       你会读回来的值**，更不等于 PA 实际输出。
 *   · 它 **不是射频实测功率**：实际上限还要过 PHY init data bin（attention 1）、
 *     wifi_country_t.max_tx_power 映射（attention 2）、供电跌落、天线/屏蔽罩插损。
 *     本接口只回答"驱动被配成了哪一档"，不能作为空口功率证据。
 *   · 因此必须读回：请求值只能证明"我们调了 set"，只有 get 才能证明"驱动现在是什么"。
 *     （比如超过国家码上限时驱动会夹到 country 档位，此时日志里 requested≠actual，
 *     上层看 actual 就知道目标没生效，而不是相信 56 已经下去了。）
 *
 * 上下文约束：这两个 API 会走 WiFi 锁并可能等 PHY 生效，属于阻塞调用。
 * 只在任务上下文调用；**绝不允许**从 ESP-NOW 的 on_send / on_recv 回调（WiFi 任务）
 * 或中断里调用 —— 那里不能阻塞，而且回调路径本身就在 WiFi 侧上下文里。
 * 本文件也**没有**在任何回调里做 Wi-Fi 配置：on_send/on_recv 只做临界区整数更新。
 */
static volatile bool s_wifi_ready; /* rx_radio_init() 末尾置位：esp_wifi_init + esp_now_init 都过了 */
static bool s_pwr_saved;           /* 真的保存过原值（exit 的唯一判据，保证"只恢复一次"） */
static int8_t s_pwr_saved_qdbm;    /* 保存的原值，0.25 dBm 单位 */
static bool s_pwr_ota_on;          /* 已进入 OTA 档（enter 幂等判据） */
static esp_err_t s_pwr_last_err;   /* 最后一次 enter/exit 的错误码（幂等重复调用原样返回） */

/* 0.25 dBm 单位 → "X.XX" 十进制字符串。纯整数运算（qdbm*25 = 百分之一 dBm），
 * 不用浮点 printf，避免带 FP 支持的 printf 变体和 -0.00 之类的显示问题。 */
static void pwr_fmt_dbm(int qdbm, char *out, size_t n)
{
    int h = qdbm * 25; /* 百分之一 dBm */
    const char *sign = (h < 0) ? "-" : "";
    if (h < 0) {
        h = -h;
    }
    (void)snprintf(out, n, "%s%d.%02d", sign, h / 100, h % 100);
}

/* 任务上下文自检。configASSERT 把"误用"变成可定位的断言（IDF 默认开启），
 * 同时留一条不改状态的返回路径，避免断言被关掉后继续往下调 WiFi API。 */
static bool pwr_task_ctx(void)
{
    configASSERT(!xPortInIsrContext());
    return !xPortInIsrContext();
}

esp_err_t rx_radio_ota_power_enter(void)
{
    /* 未就绪 / 上下文不对：返回 ESP_ERR_INVALID_STATE 且**不改任何状态**
     * （连 s_pwr_last_err 都不动，避免把"没就绪"混进"上次操作的结果"）。 */
    if (!pwr_task_ctx() || !s_wifi_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_pwr_ota_on) {
        return s_pwr_last_err; /* 幂等：已进入 → 不重复保存、不重复设置 */
    }

    /* 1) 保存原值。读不到就整次失败：没有原值就没有回滚依据，不能先改了再说。 */
    int8_t orig = 0;
    esp_err_t err = esp_wifi_get_max_tx_power(&orig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[POWER] save failed: get_max_tx_power=%s (no change made)",
                 esp_err_to_name(err));
        s_pwr_last_err = err;
        return err;
    }
    s_pwr_saved_qdbm = orig;
    s_pwr_saved = true;

    /* 2) 设目标档。 */
    const int8_t req = (int8_t)RECEIVER_OTA_TX_POWER_QDBM;
    err = esp_wifi_set_max_tx_power(req);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[POWER] set requested=%d failed (%s), rolling back saved=%d",
                 (int)req, esp_err_to_name(err), (int)orig);
        /* 3) 回滚原值（best effort）：
         *    回滚成功 → 驱动里已经是原值，保存标记撤销（exit 不再恢复）；
         *    回滚失败 → 驱动档位未知，**保留**保存标记，让 exit 再试一次恢复。 */
        const esp_err_t rb = esp_wifi_set_max_tx_power(orig);
        if (rb == ESP_OK) {
            s_pwr_saved = false;
        } else {
            ESP_LOGE(TAG, "[POWER] rollback failed (%s) — saved=%d kept for exit()",
                     esp_err_to_name(rb), (int)orig);
        }
        s_pwr_ota_on = false; /* 设置失败：不置"已进入"标志 */
        s_pwr_last_err = err;
        return err;
    }

    /* 4) 读回实际档位并照实打日志（requested 只代表请求，actual 才是驱动现状）。 */
    s_pwr_ota_on = true; /* 写入已经生效；读回校验只负责把事实记下来 */
    int8_t actual = 0;
    const esp_err_t rerr = esp_wifi_get_max_tx_power(&actual);
    char b_saved[16];
    char b_actual[16];
    pwr_fmt_dbm(orig, b_saved, sizeof(b_saved));
    if (rerr == ESP_OK) {
        pwr_fmt_dbm(actual, b_actual, sizeof(b_actual));
        ESP_LOGI(TAG, "[POWER] ota_tx_power_saved=%sdBm requested=%d actual=%sdBm", b_saved,
                 (int)req, b_actual);
        s_pwr_last_err = ESP_OK;
    } else {
        /* set 成功但读不回来：档位标志照置（写入确实发生了），错误照报（无法验证）。 */
        ESP_LOGE(TAG, "[POWER] ota_tx_power_saved=%sdBm requested=%d actual=unreadable(%s)",
                 b_saved, (int)req, esp_err_to_name(rerr));
        s_pwr_last_err = rerr;
    }
    return s_pwr_last_err;
}

esp_err_t rx_radio_ota_power_exit(void)
{
    if (!pwr_task_ctx() || !s_wifi_ready) {
        return ESP_ERR_INVALID_STATE; /* 未就绪：不改任何状态 */
    }
    if (!s_pwr_saved) {
        /* 没保存过（从未进入 / 已恢复过）→ 什么都不做，这才是"只恢复一次"。
         * 这里返回 ESP_OK 而不是上一次 enter 的错误码：本次确实无事可做。 */
        return ESP_OK;
    }

    const int8_t saved = s_pwr_saved_qdbm;
    esp_err_t err = esp_wifi_set_max_tx_power(saved);
    if (err != ESP_OK) {
        /* 恢复失败：保留 saved/ota_on 标记，exit 可以重来一次；日志照实打。 */
        ESP_LOGE(TAG, "[POWER] restore to saved=%d failed (%s) — kept for retry", (int)saved,
                 esp_err_to_name(err));
        s_pwr_last_err = err;
        return err;
    }

    int8_t actual = 0;
    const esp_err_t rerr = esp_wifi_get_max_tx_power(&actual);
    char b_saved[16];
    char b_actual[16];
    pwr_fmt_dbm(saved, b_saved, sizeof(b_saved));
    if (rerr == ESP_OK) {
        pwr_fmt_dbm(actual, b_actual, sizeof(b_actual));
        ESP_LOGI(TAG, "[POWER] restoring_tx_power=%sdBm actual=%sdBm", b_saved, b_actual);
    } else {
        ESP_LOGE(TAG, "[POWER] restoring_tx_power=%sdBm actual=unreadable(%s)", b_saved,
                 esp_err_to_name(rerr));
    }
    /* 写入已经完成：无论读回成功与否，保存/进入标记都清掉（恢复动作已执行一次）。 */
    s_pwr_saved = false;
    s_pwr_ota_on = false;
    s_pwr_last_err = rerr;
    return rerr;
}

int rx_radio_tx_power_get(void)
{
    /* 只读诊断口：未就绪 / 上下文不对不做断言，直接返回 -1（"尚不可读"）。 */
    if (!s_wifi_ready || xPortInIsrContext()) {
        return -1;
    }
    int8_t p = 0;
    if (esp_wifi_get_max_tx_power(&p) != ESP_OK) {
        return -1;
    }
    return (int)p;
}

/*
 * OTA 发送统计一行式只读出口（契约 §4.3(b) 的 [RADIO] 行）。
 * 不改任何状态、不做限流（节奏由调用方控制，例如 5 s 节拍）。
 *
 * 字段来源（写清楚，避免把不同口径混成一个数）：
 *   ota_tx_total / ota_tx_success / ota_tx_fail —— OTA 数据包专属分账
 *       （tx_sync_send 里 type==VK_PKT_OTA_DATA 的两个记账点：进队列一次、
 *        回调已回来的出口一次），所以它不含心跳/CTRL。
 *   max_inflight —— 配置的 OTA 在途上限（VK_TX_OTA_INFLIGHT = 1）。
 *   peak / nomem / cblost —— 整个发送层的计数（含异步心跳包），
 *       语义与 rx_tx_stats_t 一致，不另造一套。
 *   ota_retry / ack_timeout —— **块级**统计（块重传次数、ACK 超时次数），
 *       radio 层只看到单包提交与回调，没有"块"这个概念，拿不到这两个数 →
 *       照实打 0。块级统计由 ota_relay 打印，这里不造数。
 */
void rx_radio_log_ota_stats(const char *why)
{
    rx_tx_stats_t st;
    rx_radio_tx_stats(&st);
    ESP_LOGI(TAG,
             "[RADIO] ota_tx_total=%lu ota_tx_success=%lu ota_tx_fail=%lu ota_retry=0 "
             "ack_timeout=0 max_inflight=%lu peak=%lu nomem=%lu cblost=%lu why=%s",
             (unsigned long)s_st_ota_submitted, (unsigned long)s_st_ota_ok,
             (unsigned long)s_st_ota_fail, (unsigned long)st.mode_inflight,
             (unsigned long)st.peak_inflight, (unsigned long)st.nomem,
             (unsigned long)st.cb_lost, why ? why : "-");
}

/* ============================== WiFi / NVS / peer ============================== */

static void wifi_init_sta(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(VK_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
}

/*
 * 脏位 + 节流。
 *
 * 如果 NVS 持续写失败 (分区满 / 扇区坏), 每次 PAIR_REQ 都重试就会退化成
 * "逐条 commit" —— 正好是我们想避免的高频 flash 写。
 * 所以限制重试次数, 并且两次重试之间至少隔 5 s。
 *
 * s_nvs_paused: OTA 期间一律不写。擦页会禁用 cache/中断, 一旦超过
 * CONFIG_ESP_INT_WDT_TIMEOUT_MS(300 ms) 就是 INT_WDT panic；
 * 而 OTA 期间手持端重连/授时会频繁走到 save_peer 这条路。
 */
static bool     s_peer_dirty;
static bool     s_peer_erase_pending; /* OTA 期间被推迟的"清 peer"擦写 */
static uint8_t  s_dirty_tries;
static uint32_t s_dirty_last_ms;
static volatile bool s_nvs_paused;
#define PEER_DIRTY_MAX_TRIES 3u
#define PEER_DIRTY_GAP_MS    5000u

static bool peer_save_locked(const uint8_t mac[6], const char *why)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        s_peer_dirty = true;
        ESP_LOGW(TAG, "save_peer(%s): nvs_open failed", why);
        return false;
    }
    esp_err_t e1 = nvs_set_blob(h, NVS_PEER, mac, 6);
    esp_err_t e2 = nvs_commit(h);
    nvs_close(h);
    const bool ok = (e1 == ESP_OK && e2 == ESP_OK);
    s_peer_dirty = !ok;
    if (ok) {
        s_dirty_tries = 0;
    } else {
        if (s_dirty_tries < 255u) {
            s_dirty_tries++;
        }
        ESP_LOGW(TAG, "save_peer(%s) FAILED set=%s commit=%s (try %u/%u)", why,
                 esp_err_to_name(e1), esp_err_to_name(e2), (unsigned)s_dirty_tries,
                 (unsigned)PEER_DIRTY_MAX_TRIES);
    }
    return ok;
}

static bool save_peer(const uint8_t mac[6])
{
    if (s_nvs_paused) {
        /* OTA 期间推迟: 只置脏位, 由 app 任务在会话结束后 flush */
        s_peer_dirty = true;
        ESP_LOGW(TAG, "save_peer deferred (OTA in progress)");
        return false;
    }
    /* 打点: 写 NVS 期间 cache/中断会被禁用, 这段耗时是"重启"排查的关键数据 */
    const int64_t t0 = esp_timer_get_time();
    const bool ok = peer_save_locked(mac, "pair");
    if (ok) {
        ESP_LOGI(TAG, "save_peer ok in %lld us", (long long)(esp_timer_get_time() - t0));
    }
    return ok;
}

void rx_radio_set_nvs_paused(bool paused)
{
    if (paused == s_nvs_paused) {
        return;
    }
    s_nvs_paused = paused;
    ESP_LOGI(TAG, "nvs writes %s", paused ? "paused (OTA)" : "resumed");
}

bool rx_radio_peer_needs_save(void)
{
    if (!s_peer_dirty) {
        return false;
    }
    if (s_nvs_paused) {
        return false; /* OTA 期间不写；会话结束后由 rx_radio_flush_peer 落地 */
    }
    /* 重试次数用尽就别再写了: 高频 flash 写比丢 peer 更糟 */
    if (s_dirty_tries >= PEER_DIRTY_MAX_TRIES) {
        return false;
    }
    /* 两次重试之间留间隔, 避免 PAIR_REQ 风暴时连续写 */
    if ((radio_now_ms() - s_dirty_last_ms) < PEER_DIRTY_GAP_MS) {
        return false;
    }
    s_dirty_last_ms = radio_now_ms();
    return true;
}

bool rx_radio_flush_peer(void)
{
    if (s_nvs_paused) {
        return false;
    }
    /* 先补"清 peer"（P! 命令在 OTA 期间被推迟的那次擦写） */
    if (s_peer_erase_pending) {
        s_peer_erase_pending = false;
        nvs_handle_t h;
        if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
            nvs_erase_key(h, NVS_PEER);
            nvs_commit(h);
            nvs_close(h);
            ESP_LOGI(TAG, "deferred peer erase done");
            return true;
        }
        ESP_LOGW(TAG, "deferred peer erase failed (nvs_open)");
        return false;
    }
    if (!s_peer_dirty || !s_have_peer) {
        return false;
    }
    if (s_dirty_tries >= PEER_DIRTY_MAX_TRIES) {
        return false;
    }
    if ((radio_now_ms() - s_dirty_last_ms) < PEER_DIRTY_GAP_MS) {
        return false;
    }
    s_dirty_last_ms = radio_now_ms();
    return peer_save_locked(s_peer, "deferred");
}

static void load_peer(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    size_t len = 6;
    if (nvs_get_blob(h, NVS_PEER, s_peer, &len) == ESP_OK && len == 6) {
        s_have_peer = true;
    }
    nvs_close(h);
}

static void add_peer(const uint8_t mac[6])
{
    if (esp_now_is_peer_exist(mac)) {
        return;
    }
    esp_now_peer_info_t p = {0};
    memcpy(p.peer_addr, mac, 6);
    p.channel = VK_ESPNOW_CHANNEL;
    p.encrypt = false;
    p.ifidx = WIFI_IF_STA;
    esp_err_t err = esp_now_add_peer(&p);
    if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
        ESP_LOGW(TAG, "add_peer failed %s", esp_err_to_name(err));
    }
}

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (!info || !data || len <= 0) {
        return;
    }
    vk_hdr_t hdr;
    const uint8_t *payload = NULL;
    if (!vk_parse(data, (size_t)len, &hdr, &payload)) {
        return;
    }
    if (s_cb) {
        s_cb(info->src_addr, &hdr, payload, s_ctx);
    }
}

/* ============================== 生命周期 ============================== */

void rx_radio_init(rx_radio_cb_t cb, void *ctx)
{
    s_cb = cb;
    s_ctx = ctx;
    s_boot_ms = 0;
    s_wifi_ready = false; /* 在 WiFi/ESP-NOW 真的 init 完之前，功率接口一律 INVALID_STATE */

    s_tx_mu = xSemaphoreCreateMutex();
    /* 计数信号量只做"回调来了"的唤醒源，不携带身份（最多 8，溢出也只丢唤醒，
     * 因为等待方每次都用 s_tx_cb_seq 判据重查）。 */
    s_tx_cb_sem = xSemaphoreCreateCounting(8, 0);
    if (s_tx_mu == NULL || s_tx_cb_sem == NULL) {
        ESP_LOGE(TAG, "tx scheduler init failed — sends will be refused");
    }

    portENTER_CRITICAL(&s_tx_mux);
    s_tx_n = 0;
    s_tx_peak = 0;
    s_tx_excl = false;
    s_tx_cb_seq = 0;
    s_tx_last_cb_us = 0;
    s_tx_have_cb = false;
    s_tx_batch_us = 0;
    s_tx_state = RX_TX_STATE_OK;
    s_tx_fault_since_us = 0;
    s_tx_fault_pending = false;
    s_tx_abandoned = 0;
    portEXIT_CRITICAL(&s_tx_mux);

    wifi_init_sta();
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));
    /* 发送完成回调是"在途名额回收 + 是否送达"的唯一来源，必须注册 */
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_send));

    /* WiFi/ESP-NOW 都初始化成功之后才允许功率接口动作（契约 §4.3(b) 的就绪判据）。
     * 复位功率档的记账：重复 init 时不允许残留上一次的"已保存/已进入"状态。 */
    s_pwr_saved = false;
    s_pwr_saved_qdbm = 0;
    s_pwr_ota_on = false;
    s_pwr_last_err = ESP_OK;
    s_wifi_ready = true;

    uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    add_peer(bcast);
    load_peer();
    if (s_have_peer) {
        add_peer(s_peer);
        ESP_LOGI(TAG, "peer " MACSTR, MAC2STR(s_peer));
    } else {
        ESP_LOGI(TAG, "unpaired — pairing open");
    }
    s_pair_open = true;
    ESP_LOGI(TAG,
             "tx ready: ota inflight=%u quiet=%u ms, async inflight=%u, buf %u B "
             "(esp_now_send OK == queued, not delivered)",
             (unsigned)VK_TX_OTA_INFLIGHT, (unsigned)VK_TX_QUIET_MS, (unsigned)VK_TX_MAX_INFLIGHT,
             (unsigned)sizeof(s_tx_buf));
}

bool rx_radio_has_peer(void)
{
    return s_have_peer;
}

bool rx_radio_is_peer(const uint8_t mac[6])
{
    return s_have_peer && mac && memcmp(s_peer, mac, 6) == 0;
}

void rx_radio_get_peer(uint8_t mac[6])
{
    memcpy(mac, s_peer, 6);
}

void rx_radio_set_peer(const uint8_t mac[6])
{
    memcpy(s_peer, mac, 6);
    s_have_peer = true;
    add_peer(mac);
    (void)save_peer(mac); /* 失败/被推迟会置 s_peer_dirty, 之后 flush */
    s_pair_open = false;
    ESP_LOGI(TAG, "paired " MACSTR, MAC2STR(mac));
}

void rx_radio_clear_peer(void)
{
    if (s_have_peer) {
        esp_now_del_peer(s_peer);
    }
    s_have_peer = false;
    memset(s_peer, 0, 6);
    s_peer_dirty = false; /* 主动清 peer 后, 脏位不再有意义 */
    s_dirty_tries = 0;
    s_pair_open = true;
    if (s_nvs_paused) {
        /* OTA 期间不碰 flash：擦写推迟到会话结束（rx_radio_flush_peer 补做） */
        s_peer_erase_pending = true;
        ESP_LOGW(TAG, "peer erase deferred (OTA in progress)");
        return;
    }
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, NVS_PEER);
        nvs_commit(h);
        nvs_close(h);
    }
}

bool rx_radio_pairing_open(void)
{
    return s_pair_open || !s_have_peer;
}

void rx_radio_tick(uint32_t now_ms)
{
    if (s_boot_ms == 0) {
        s_boot_ms = now_ms ? now_ms : 1;
    }
    if (s_have_peer && s_pair_open && (now_ms - s_boot_ms) > PAIR_WINDOW_MS) {
        s_pair_open = false;
        ESP_LOGI(TAG, "pairing window closed");
    }
    /* FAULT 推进放在 tick 里：即使没有任何发送调用（空闲期），孤儿放弃与
     * 静默窗口计时也能继续走，恢复不会被"没人发包"卡住。非阻塞。 */
    tx_fault_progress();
}
