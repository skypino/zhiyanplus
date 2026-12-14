#include "radio.h"

#include "esp_idf_version.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "radio";
static const char *NVS_NS = "vibe";
static const char *NVS_PEER = "peer";

static radio_rx_cb_t s_cb;
static void *s_ctx;
static uint8_t s_peer[6];
static bool s_have_peer;
static uint16_t s_seq;
static portMUX_TYPE s_peer_mux = portMUX_INITIALIZER_UNLOCKED; /* 保护 s_peer / s_have_peer */

/* ============================================================================
 * 发送事务：代际令牌（gen_token）
 * ============================================================================
 *
 * 为什么需要（旧实现的故障）:
 *   旧代码是"二值信号量 = 发送名额" —— radio_send 里 Take，on_send 回调里 Give，
 *   外加 tx_busy_heal() 在 busy 超过 200 ms 时**主动 Give** 一次, 于是:
 *     · 旧事务的发送完成回调迟到时, 会在新事务已经开始之后到达;
 *     · 它照样 Give → 信号量多算了一次名额, 并且顺手把 s_tx_busy 清成 false;
 *     · 结果两个发送者(比如 app 任务的心跳 + tx_task 的 OTA ACK)同时认为自己
 *       拥有发送权, 空中出现两包交错, 且名额账目永久偏移一次, 再也对不上。
 *
 * 为什么不能靠回调参数区分:
 *   esp_now_send_info_t == wifi_tx_info_t，字段只有 des_addr/src_addr/ifidx/
 *   data/data_len/rate/tx_status —— **没有任何可以回带应用层 tag 的位置**
 *   (data 指向驱动自己的帧缓冲, 偏移未公开, 读它就是猜 ABI)。所以事务归属
 *   只能由发送侧记账。
 *
 * 机制（严格单包在途 + 同一时刻只允许一个持有者）:
 *   ① 提交前在临界区里领令牌: s_tx_owner = ++s_tx_gen (0 表示空闲), 同时写 deadline;
 *   ② 回调只做一件事: 若 s_tx_owner != 0 则清零（= 结束在途事务）;
 *      若 s_tx_owner == 0 说明没有任何在途事务 → 这是已判死事务的迟到回调,
 *      计入 stale_cb 丢弃, **绝不触碰发送权**;
 *   ③ 超过 VK_TX_BUSY_TIMEOUT_MS 的持有者不会被"归还名额": 它被判死
 *      (s_tx_dead_gen = 令牌), 通道进入 FAULT 并**停止提交**;
 *   ④ 退出 FAULT 的唯一条件: 进入 FAULT 之后 ≥ VK_TX_QUIET_MS, 且最后一个
 *      回调也静默 ≥ VK_TX_QUIET_MS。禁止"超时就归还名额继续发"。
 *
 * 迟到回调为什么不会污染新事务（证明）:
 *   P1 所有权是单向的: s_tx_owner 只能由领令牌者 0→t, 只能由 ① 回调看到
 *      owner==t 时 t→0, 或 ② 超时判死时 t→0 并同时置 FAULT。
 *   P2 FAULT 期间 tx_claim 一律不领令牌 → FAULT 期间不存在任何在途事务。
 *   P3 因此在 FAULT 期间到达的任何回调必然看到 owner==0, 走 stale_cb 分支,
 *      不可能清除(也不存在)在途事务, 更不可能"多给一次名额"——名额已经不是
 *      信号量计数, 而是一个必须被显式拥有的字。
 *   P4 判死之后到退出 FAULT 之间至少隔 VK_TX_QUIET_MS 的**观测静默**:
 *      driver 对每一包都会回调(成功/失败都算回来), 正常上限是个位数毫秒,
 *      1.6 倍的余量足以把迟到回调吸收在隔离期内。若驱动真的在隔离期之后
 *      再回调一次(违反上述前提), 账目不变式 cb_total <= submitted 会被打破,
 *      代码检测到后立即重新进入 FAULT 并打印 ERROR —— 也就是"能证明的场合
 *      不可能发生, 不能证明的场合一定被检测到", 不会静默错配。
 */

#define VK_TX_BUSY_TIMEOUT_MS 200u /* 单包在途的完成回调兜底期限 */
#define VK_TX_QUIET_MS        400u /* FAULT 恢复所需的静默窗口 (≥400 ms) */
#define VK_TX_CLAIM_WAIT_MS   30u  /* 常规发送等名额上限 */
#define VK_TX_AUDIO_WAIT_MS   8u   /* 音频宁可直接放弃也不拖住麦克风任务 */

static portMUX_TYPE s_tx_mux = portMUX_INITIALIZER_UNLOCKED;

static volatile uint8_t s_tx_gen;      /* 令牌发生器, 0 保留为"无" */
static volatile uint8_t s_tx_owner;    /* 在途事务令牌, 0 = 空闲 */
static volatile uint8_t s_tx_dead_gen; /* 最近一次被判死的令牌（诊断用） */
static volatile uint32_t s_tx_deadline_ms;
static volatile uint8_t s_tx_state; /* radio_tx_state_t */
static volatile uint32_t s_tx_last_cb_ms;
static volatile uint32_t s_tx_fault_ms;

static uint32_t s_tx_submitted;
static uint32_t s_tx_cb_total;
static uint32_t s_tx_cb_ok;
static uint32_t s_tx_cb_fail;
static uint32_t s_tx_stale_cb;
static uint32_t s_tx_lost_cb;
static uint32_t s_tx_fault_enter;
static uint32_t s_tx_blocked;

static bool s_modem_sleep;
static bool s_boosted;

/* ============================================================================
 * 异步发送通道（实现见文件末尾 radio_send_async 一段）
 * ============================================================================
 *
 * 深度取舍（原来是一个深度 4 的队列，ACK 与 INFO 混在一起）:
 *   · OTA 块 ACK 的产生节奏是"每块一条"，块间隔 ≈ 空口 18 包 + 写 flash 20~40 ms，
 *     所以正常情况下 1 条在队就够。
 *   · 真正会堆起来的是**故障期**: 写 flash 期间 cache 关闭 → WiFi 任务被挂起 →
 *     发送完成回调迟到 → tx_task 卡在等名额上 30 ms → 这一块的重传 ACK
 *     (BUSY/RETRY/OK) 连续到达。一个块最多 3 条，两个块的重传风暴 ≈ 6 条。
 *   · 取 8: 覆盖两轮重传风暴; 再深只会让**已经过期**的 ACK 滞留并占用空口
 *     (接收端按 block 号匹配, 过期 ACK 到得越晚越可能撞进下一块的等待窗口)。
 *     队列满时的策略是挤掉最旧的那条而不是阻塞——阻塞发生在 WiFi 回调里就是灾难。
 *   · 代价: 8×242 + 4×242 + 1×242 ≈ 3.1 KB. 手持端无 PSRAM, 但仍可接受;
 *     用一个队列装全部通道反而更省, 但那样 INFO 就能挤掉块 ACK, 违反硬约束。
 */
#define VK_ASYNC_ACK_Q_LEN  8
#define VK_ASYNC_LO_Q_LEN   4
#define VK_ASYNC_ACK_RETRY  3 /* 块 ACK 的额外重试次数（有界退避 2/4/6 ms） */
#define VK_ASYNC_INFO_RETRY 1
/* 载荷上限 = 单包上限 - 头部: 超过它的载荷 vk_pack 必然失败, 在入口就拒收 */
#define VK_ASYNC_PAYLOAD_MAX (VK_ESPNOW_MAX - VK_HDR_SIZE)

typedef struct {
    uint8_t chan; /* radio_async_chan_t */
    uint8_t type;
    uint8_t len;
    uint8_t data[VK_ASYNC_PAYLOAD_MAX];
} tx_item_t;

static QueueHandle_t s_ack_q; /* OTA ACK: 独占, FIFO, 顺序与块一致 */
static QueueHandle_t s_lo_q;  /* 普通业务: 可丢 */
static SemaphoreHandle_t s_work; /* 有活干（队列里有东西）就 Give 一次 */
static tx_item_t s_info_slot;            /* INFO: 单槽合并, 只保留最新快照 */
static volatile bool s_info_valid;
static bool s_async_ready;
static uint8_t s_async_peak;
static uint32_t s_q_queued[3];
static uint32_t s_q_dropped[3];
static uint32_t s_q_evicted;
static uint32_t s_q_info_merged;
static uint32_t s_q_retry_ok;
static uint32_t s_q_retry_fail;
static void tx_task(void *arg);

/* ESP-NOW connectionless PS (no AP). Needs CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE. */
#define ECO_WAKE_INTERVAL_MS 400
#define ECO_WAKE_WINDOW_MS   160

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
    /* Default always-on RF; eco uses connectionless wake window after esp_now_init. */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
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

static void save_peer(const uint8_t mac[6])
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, NVS_PEER, mac, 6);
    nvs_commit(h);
    nvs_close(h);
}

static void add_peer(const uint8_t mac[6], bool broadcast)
{
    if (esp_now_is_peer_exist(mac)) {
        return;
    }
    esp_now_peer_info_t p = {0};
    memcpy(p.peer_addr, mac, 6);
    p.channel = VK_ESPNOW_CHANNEL;
    p.encrypt = false;
    p.ifidx = WIFI_IF_STA;
    if (broadcast) {
        p.peer_addr[0] = 0xFF;
        p.peer_addr[1] = 0xFF;
        p.peer_addr[2] = 0xFF;
        p.peer_addr[3] = 0xFF;
        p.peer_addr[4] = 0xFF;
        p.peer_addr[5] = 0xFF;
    }
    esp_err_t err = esp_now_add_peer(&p);
    if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
        ESP_LOGW(TAG, "add_peer failed %s", esp_err_to_name(err));
    }
}

/* esp_now_send_cb_t's first parameter has been renamed twice:
 *   IDF < 5.3        : const uint8_t *mac_addr
 *   IDF 5.3 ... 5.5  : const wifi_tx_info_t     *tx_info
 *   IDF >= 6.0       : const esp_now_send_info_t *tx_info
 * (verified against esp_wifi/include/esp_now.h in 5.5.5 and 6.0.1).
 * 三者都没有可回带的应用层 tag —— 见文件头的事务令牌说明。 */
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

static uint32_t radio_now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

/* ---------------------------------------------------------------- 事务令牌 */

/*
 * 领令牌。返回令牌 (1..255), 0 = 没领到（FAULT / 等到超时）。
 *
 * 调用者必须在任务上下文（要 vTaskDelay 轮询），绝不能在 ESP-NOW 回调里调用。
 * 轮询而不是信号量: 名额已经不是"计数", 用信号量会再次引入"多给一次"的可能。
 */
static uint8_t tx_claim(uint32_t wait_ms, uint16_t *seq_out)
{
    const uint32_t t0 = radio_now_ms();

    for (;;) {
        uint8_t token = 0;
        uint8_t dead = 0;
        bool faulted = false;
        bool recovered = false;
        uint32_t quiet_ms = 0;

        portENTER_CRITICAL(&s_tx_mux);
        const uint32_t now = radio_now_ms();

        /* ① 在途事务过期: 判死 + 进 FAULT。**不**归还名额。 */
        if (s_tx_owner != 0 && (int32_t)(now - s_tx_deadline_ms) >= 0) {
            dead = s_tx_owner;
            s_tx_dead_gen = s_tx_owner;
            s_tx_owner = 0;
            s_tx_lost_cb++;
            s_tx_state = RADIO_TX_FAULT;
            s_tx_fault_ms = now;
            s_tx_fault_enter++;
        }

        /* ② FAULT 退出: 进入 FAULT 与最后一个回调都要静默满 VK_TX_QUIET_MS */
        if (s_tx_state == RADIO_TX_FAULT) {
            const uint32_t q_fault = now - s_tx_fault_ms;
            const uint32_t q_cb = now - s_tx_last_cb_ms;
            quiet_ms = (q_fault < q_cb) ? q_fault : q_cb;
            if (q_fault >= VK_TX_QUIET_MS && q_cb >= VK_TX_QUIET_MS) {
                s_tx_state = RADIO_TX_OK;
                recovered = true;
            }
        }

        /* ③ 领令牌: 必须 OK 且确实空闲 */
        if (s_tx_state == RADIO_TX_OK && s_tx_owner == 0) {
            uint8_t t = (uint8_t)(s_tx_gen + 1u);
            if (t == 0) {
                t = 1; /* 0 保留给"无持有者" */
            }
            s_tx_gen = t;
            s_tx_owner = t;
            s_tx_deadline_ms = now + VK_TX_BUSY_TIMEOUT_MS;
            s_tx_submitted++;
            if (seq_out) {
                *seq_out = s_seq++;
            }
            token = t;
        }
        faulted = (s_tx_state == RADIO_TX_FAULT);
        portEXIT_CRITICAL(&s_tx_mux);

        if (dead != 0) {
            ESP_LOGW(TAG, "tx gen %u lost its send cb in %u ms — FAULT, quiet %u ms",
                     (unsigned)dead, (unsigned)VK_TX_BUSY_TIMEOUT_MS, (unsigned)VK_TX_QUIET_MS);
        }
        if (recovered) {
            ESP_LOGW(TAG, "tx recovered from FAULT after %lu ms quiet", (unsigned long)quiet_ms);
        }
        if (token != 0) {
            return token;
        }

        /* FAULT 期间等下去没有意义: 最少要静默 400 ms。直接拒绝,
         * 由调用者(发送任务)决定要不要有界重试。 */
        if (faulted) {
            portENTER_CRITICAL(&s_tx_mux);
            s_tx_blocked++;
            portEXIT_CRITICAL(&s_tx_mux);
            return 0;
        }
        if ((uint32_t)(radio_now_ms() - t0) >= wait_ms) {
            portENTER_CRITICAL(&s_tx_mux);
            s_tx_blocked++;
            portEXIT_CRITICAL(&s_tx_mux);
            return 0;
        }
        /* CONFIG_FREERTOS_HZ=1000: 1 个 tick = 1 ms，粒度足够 */
        vTaskDelay(1);
    }
}

/* 只释放自己的令牌（pack 失败 / esp_now_send 直接报错时用）。
 * 注意判死路径已经把 owner 清零了, 所以这里必须比对令牌本身。 */
static void tx_release(uint8_t token)
{
    bool lost = true;
    portENTER_CRITICAL(&s_tx_mux);
    if (s_tx_owner == token) {
        s_tx_owner = 0;
        lost = false;
    }
    portEXIT_CRITICAL(&s_tx_mux);
    if (lost) {
        ESP_LOGW(TAG, "tx token %u already settled (dead gen %u)", (unsigned)token,
                 (unsigned)s_tx_dead_gen);
    }
}

/*
 * 发送完成回调。跑在 WiFi 任务里，只做记账 —— 不打印、不阻塞、不做长操作
 * （打印走 ESP_LOG 有锁，可能被别的任务持有的控制台锁挡住，所以 stale 只计数，
 * 由统计接口输出）。
 */
static void on_send(VK_ESPNOW_SEND_ARG, esp_now_send_status_t status)
{
    VK_ESPNOW_SEND_UNUSED();
    const uint32_t now = radio_now_ms();
    bool stale = false;
    bool resync = false;
    uint8_t dead = 0;

    portENTER_CRITICAL(&s_tx_mux);
    s_tx_cb_total++;
    s_tx_last_cb_ms = now;
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_tx_cb_ok++;
    } else {
        s_tx_cb_fail++;
    }
    if (s_tx_owner == 0) {
        /* 没有在途事务: 只能是已判死事务的迟到回调。丢弃, 不清任何东西。 */
        s_tx_stale_cb++;
        dead = s_tx_dead_gen;
        stale = true;
    } else {
        s_tx_owner = 0; /* 结束在途事务: 唯一合法的清除者 */
    }
    if (s_tx_cb_total > s_tx_submitted) {
        /* 账目不变式被打破 = 驱动对同一包回了两次回调。
         * 事实不可信 → 重新对齐并进 FAULT 静默, 不给错配留机会。 */
        s_tx_submitted = s_tx_cb_total;
        resync = true;
        if (s_tx_state == RADIO_TX_OK) {
            s_tx_state = RADIO_TX_FAULT;
            s_tx_fault_ms = now;
            s_tx_fault_enter++;
        }
    }
    portEXIT_CRITICAL(&s_tx_mux);

    if (stale) {
        ESP_LOGD(TAG, "stale send cb dropped (dead gen %u)", (unsigned)dead);
    }
    if (resync) {
        ESP_LOGE(TAG, "send cb ledger diverged — resync + FAULT");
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

void radio_init(radio_rx_cb_t cb, void *ctx)
{
    s_cb = cb;
    s_ctx = ctx;
    /* 异步通道必须在 esp_now_init 之前建好: 回调随时可能进来 */
    s_ack_q = xQueueCreate(VK_ASYNC_ACK_Q_LEN, sizeof(tx_item_t));
    s_lo_q = xQueueCreate(VK_ASYNC_LO_Q_LEN, sizeof(tx_item_t));
    s_work = xSemaphoreCreateBinary();
    if (s_ack_q != NULL && s_lo_q != NULL && s_work != NULL) {
        if (xTaskCreate(tx_task, "radio_tx", 3072, NULL, 3, NULL) != pdPASS) {
            ESP_LOGE(TAG, "tx task create failed — async sends disabled");
            vQueueDelete(s_ack_q);
            vQueueDelete(s_lo_q);
            vSemaphoreDelete(s_work);
            s_ack_q = NULL;
            s_lo_q = NULL;
            s_work = NULL;
        } else {
            s_async_ready = true;
        }
    } else {
        ESP_LOGE(TAG, "async tx alloc failed");
        if (s_ack_q) {
            vQueueDelete(s_ack_q);
            s_ack_q = NULL;
        }
        if (s_lo_q) {
            vQueueDelete(s_lo_q);
            s_lo_q = NULL;
        }
        if (s_work) {
            vSemaphoreDelete(s_work);
            s_work = NULL;
        }
    }
    /* 起始状态: OK, 空闲, 没有任何在途事务 */
    s_tx_state = RADIO_TX_OK;
    s_tx_owner = 0;
    s_tx_gen = 0;
    s_tx_dead_gen = 0;
    s_tx_last_cb_ms = radio_now_ms();

    wifi_init_sta();
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_send));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));

    uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    add_peer(bcast, true);

    load_peer();
    if (s_have_peer) {
        add_peer(s_peer, false);
        ESP_LOGI(TAG, "peer " MACSTR, MAC2STR(s_peer));
    } else {
        ESP_LOGI(TAG, "no peer — will pair");
    }
}

void radio_set_modem_sleep(bool enable)
{
    s_modem_sleep = enable;
    if (s_boosted) {
        (void)esp_wifi_force_wakeup_release();
        s_boosted = false;
    }
    if (enable) {
        /*
         * Pure ESP-NOW (no AP): WIFI_PS_MIN_MODEM alone does almost nothing.
         * Connectionless wake interval + ESP-NOW window is the real saver
         * (needs CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE — already on).
         */
        (void)esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
        esp_err_t e1 = esp_wifi_connectionless_module_set_wake_interval(ECO_WAKE_INTERVAL_MS);
        esp_err_t e2 = esp_now_set_wake_window(ECO_WAKE_WINDOW_MS);
        ESP_LOGI(TAG, "espnow eco PS interval=%ums window=%ums (%s/%s)",
                 (unsigned)ECO_WAKE_INTERVAL_MS, (unsigned)ECO_WAKE_WINDOW_MS,
                 esp_err_to_name(e1), esp_err_to_name(e2));
    } else {
        (void)esp_wifi_connectionless_module_set_wake_interval(
            ESP_WIFI_CONNECTIONLESS_INTERVAL_DEFAULT_MODE);
        (void)esp_now_set_wake_window(65535);
        (void)esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "espnow PS off (always RX)");
    }
}

void radio_modem_boost(void)
{
    if (!s_modem_sleep || s_boosted) {
        return;
    }
    /* Keep RF up for Voice TX; ignore listen-window sleeping. */
    if (esp_wifi_force_wakeup_acquire() != ESP_OK) {
        return;
    }
    (void)esp_now_set_wake_window(65535);
    s_boosted = true;
}

void radio_modem_unboost(void)
{
    if (!s_modem_sleep || !s_boosted) {
        return;
    }
    (void)esp_wifi_force_wakeup_release();
    (void)esp_now_set_wake_window(ECO_WAKE_WINDOW_MS);
    s_boosted = false;
}

bool radio_has_peer(void)
{
    portENTER_CRITICAL(&s_peer_mux);
    bool have = s_have_peer;
    portEXIT_CRITICAL(&s_peer_mux);
    return have;
}

void radio_get_peer(uint8_t mac[6])
{
    portENTER_CRITICAL(&s_peer_mux);
    memcpy(mac, s_peer, 6);
    portEXIT_CRITICAL(&s_peer_mux);
}

bool radio_peer_matches(const uint8_t mac[6])
{
    portENTER_CRITICAL(&s_peer_mux);
    bool ok = s_have_peer && memcmp(s_peer, mac, 6) == 0;
    portEXIT_CRITICAL(&s_peer_mux);
    return ok;
}

/* 取一份 peer 快照: 发送路径 (app 任务 / mic 任务) 与配对路径 (app 任务) 并发。 */
static bool peer_copy(uint8_t mac[6])
{
    portENTER_CRITICAL(&s_peer_mux);
    bool have = s_have_peer;
    if (have) {
        memcpy(mac, s_peer, 6);
    }
    portEXIT_CRITICAL(&s_peer_mux);
    return have;
}

void radio_clear_peer(void)
{
    uint8_t old[6];
    bool had;
    portENTER_CRITICAL(&s_peer_mux);
    had = s_have_peer;
    memcpy(old, s_peer, sizeof(old));
    s_have_peer = false;
    memset(s_peer, 0, sizeof(s_peer));
    portEXIT_CRITICAL(&s_peer_mux);
    if (had) {
        esp_now_del_peer(old);
    }
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_key(h, NVS_PEER);
        nvs_commit(h);
        nvs_close(h);
    }
}

void radio_set_peer(const uint8_t mac[6])
{
    /* 顺序: 先注册 peer, 再对外发布。
     * 反过来会有一个窗口 —— 发送路径已拿到新 MAC, 但 esp_now 还没注册它,
     * 这段窗口里的包会以 ESP_ERR_ESPNOW_NOT_FOUND 静默失败。 */
    add_peer(mac, false);
    portENTER_CRITICAL(&s_peer_mux);
    memcpy(s_peer, mac, 6);
    s_have_peer = true;
    portEXIT_CRITICAL(&s_peer_mux);
    save_peer(mac);
    ESP_LOGI(TAG, "paired " MACSTR, MAC2STR(mac));
}

bool radio_tx_ready(void)
{
    /* FAULT 期间一律不可发（要等静默窗口），在途期间也不可发。 */
    bool ready;
    portENTER_CRITICAL(&s_tx_mux);
    ready = (s_tx_state == RADIO_TX_OK) && (s_tx_owner == 0);
    portEXIT_CRITICAL(&s_tx_mux);
    return ready;
}

radio_tx_state_t radio_tx_state_get(void)
{
    radio_tx_state_t st;
    portENTER_CRITICAL(&s_tx_mux);
    st = (radio_tx_state_t)s_tx_state;
    portEXIT_CRITICAL(&s_tx_mux);
    return st;
}

void radio_tx_stats(radio_tx_stats_t *out)
{
    if (!out) {
        return;
    }
    portENTER_CRITICAL(&s_tx_mux);
    out->submitted = s_tx_submitted;
    out->cb_total = s_tx_cb_total;
    out->cb_ok = s_tx_cb_ok;
    out->cb_fail = s_tx_cb_fail;
    out->stale_cb = s_tx_stale_cb;
    out->lost_cb = s_tx_lost_cb;
    out->fault_enter = s_tx_fault_enter;
    out->blocked = s_tx_blocked;
    out->inflight = (s_tx_owner != 0) ? 1u : 0u;
    out->dead_gen = s_tx_dead_gen;
    portEXIT_CRITICAL(&s_tx_mux);
}

/* 单包提交: 领令牌 → pack → esp_now_send。任务上下文。 */
static bool radio_send_ex(vk_pkt_type_t type, const void *payload, uint8_t len, uint32_t wait_ms)
{
    uint8_t dst[6];
    if (type == VK_PKT_PAIR_REQ) {
        memset(dst, 0xFF, 6);
    } else if (!peer_copy(dst)) {
        return false;
    }
    if (len > 0 && payload == NULL) {
        return false;
    }

    uint16_t seq = 0;
    const uint8_t token = tx_claim(wait_ms, &seq);
    if (token == 0) {
        return false;
    }

    /* 序号在领令牌的临界区里自增: app 任务 (按键/心跳) 与 mic 任务 (音频)
     * 以及 tx_task (OTA ACK) 并发发送, 在锁外自增会让两个包拿到同一序号。
     * 失败路径 (pack / send 失败) 也会消耗一个序号 —— 允许跳号:
     * 协议里 seq 只用于抓包排查, 收发两侧都不做连续性校验。 */
    uint8_t buf[VK_ESPNOW_MAX];
    size_t n = vk_pack(buf, sizeof(buf), type, seq, payload, len);
    if (n == 0) {
        tx_release(token);
        return false;
    }

    const esp_err_t err = esp_now_send(dst, buf, n);
    if (err != ESP_OK) {
        tx_release(token); /* send 都没成功, 不会有回调: 自己回收令牌 */
        if (err == ESP_ERR_ESPNOW_NO_MEM) {
            ESP_LOGD(TAG, "esp_now_send nomem");
        } else {
            ESP_LOGW(TAG, "esp_now_send: %s", esp_err_to_name(err));
        }
        return false;
    }
    return true;
}

bool radio_send(vk_pkt_type_t type, const void *payload, uint8_t len)
{
    return radio_send_ex(type, payload, len, VK_TX_CLAIM_WAIT_MS);
}

bool radio_send_audio(const int16_t *samples, size_t count)
{
    if (!radio_has_peer() || samples == NULL || count == 0) {
        return false;
    }
    if (count > VK_AUDIO_SAMPLES) {
        count = VK_AUDIO_SAMPLES;
    }
    /* 短等待: 宁可让这一帧晚几毫秒, 也别把整条音频链丢掉。 */
    return radio_send_ex(VK_PKT_AUDIO, samples, (uint8_t)(count * sizeof(int16_t)),
                         VK_TX_AUDIO_WAIT_MS);
}

/* ======================= 异步发送通道（回调安全） =======================
 *
 * 背景（ESP-IDF 6.0.1 esp_now.h / esp_now.rst）:
 *   · recv_cb 与 send_cb 都从 WiFi 任务里跑；
 *   · 在 recv_cb 里等"发送完成" = 自己等自己，必然超时；
 *   · 在回调里做长操作会阻塞整个 WiFi 任务（心跳/音频/ACK 全停）。
 *
 * 所以 OTA 的 ACK / INFO 回复走这条通道：回调里只 memcpy + 投递，
 * 真正的 esp_now_send 在 tx_task（prio 3）里做，可以安全地等令牌。
 */

static void txq_note_peak(void)
{
    unsigned a = (s_ack_q != NULL) ? (unsigned)uxQueueMessagesWaiting(s_ack_q) : 0u;
    unsigned l = (s_lo_q != NULL) ? (unsigned)uxQueueMessagesWaiting(s_lo_q) : 0u;
    uint8_t total = (uint8_t)(a + l + (s_info_valid ? 1u : 0u));
    portENTER_CRITICAL(&s_tx_mux);
    if (total > s_async_peak) {
        s_async_peak = total;
    }
    portEXIT_CRITICAL(&s_tx_mux);
}

/* 入队。返回 false = 明确丢弃（已计数）。运行在 WiFi 回调里: 一律非阻塞。 */
static bool async_enqueue(const tx_item_t *it)
{
    if (!s_async_ready) {
        return false;
    }
    const uint8_t ch = (it->chan < 3) ? it->chan : 0;

    if (ch == RADIO_ASYNC_INFO) {
        /* INFO 是状态快照: 合并成一份, 新的直接覆盖旧的, 不进队列。
         * 这样它永远抢不到块 ACK 的队列名额, 也不会把过期状态送到接收端。
         * 覆盖动作放临界区里做 (约 250 B memcpy, 亚微秒级), 否则 tx_drain
         * 可能拷到写了一半的结构。 */
        portENTER_CRITICAL(&s_tx_mux);
        const bool merged = s_info_valid;
        s_info_slot = *it;
        s_info_slot.chan = RADIO_ASYNC_INFO;
        s_info_valid = true;
        s_q_queued[ch]++;
        if (merged) {
            s_q_info_merged++;
        }
        portEXIT_CRITICAL(&s_tx_mux);
        xSemaphoreGive(s_work);
        txq_note_peak();
        return true;
    }

    QueueHandle_t q = (ch == RADIO_ASYNC_OTA_ACK) ? s_ack_q : s_lo_q;
    if (xQueueSend(q, it, 0) == pdTRUE) {
        portENTER_CRITICAL(&s_tx_mux);
        s_q_queued[ch]++;
        portEXIT_CRITICAL(&s_tx_mux);
        xSemaphoreGive(s_work);
        txq_note_peak();
        return true;
    }

    if (ch == RADIO_ASYNC_OTA_ACK) {
        /*
         * 队列满。块 ACK 不可丢 —— 但也不能阻塞在回调里。
         * 策略: 挤掉**最旧**的一条 ACK, 保最新的一条进队。
         * 理由: 最旧那条对应的块, 接收端早就等超时并重传了, 它的 ACK 已经
         *       没有价值 (block 号不匹配就会被接收端丢弃); 而最新的 ACK
         *       正是接收端此刻在等的那一条。挤掉后队列内剩下的仍是升序,
         *       顺序一致性不受影响。
         */
        tx_item_t evicted;
        bool ok = false;
        if (xQueueReceive(s_ack_q, &evicted, 0) == pdTRUE) {
            ok = (xQueueSend(s_ack_q, it, 0) == pdTRUE);
        }
        portENTER_CRITICAL(&s_tx_mux);
        s_q_evicted++;
        s_q_dropped[ch]++; /* 被挤掉的那条确实是丢了 */
        portEXIT_CRITICAL(&s_tx_mux);
        if (ok) {
            xSemaphoreGive(s_work);
        }
        return ok;
    }

    portENTER_CRITICAL(&s_tx_mux);
    s_q_dropped[ch]++;
    portEXIT_CRITICAL(&s_tx_mux);
    return false;
}

bool radio_send_async_chan(radio_async_chan_t chan, vk_pkt_type_t type, const void *payload, uint8_t len)
{
    if (!s_async_ready) {
        return false;
    }
    if (len > VK_ASYNC_PAYLOAD_MAX) {
        ESP_LOGE(TAG, "async payload %u > %u — refused (would fail vk_pack)", (unsigned)len,
                 (unsigned)VK_ASYNC_PAYLOAD_MAX);
        return false;
    }
    if (len && payload == NULL) {
        return false;
    }
    tx_item_t it;
    memset(&it, 0, sizeof(it));
    it.chan = (uint8_t)chan;
    it.type = (uint8_t)type;
    it.len = len;
    if (len && payload) {
        memcpy(it.data, payload, len);
    }
    return async_enqueue(&it);
}

bool radio_send_async(vk_pkt_type_t type, const void *payload, uint8_t len)
{
    radio_async_chan_t ch = RADIO_ASYNC_NORMAL;
    if (type == VK_PKT_OTA_ACK) {
        ch = RADIO_ASYNC_OTA_ACK;
    } else if (type == VK_PKT_OTA_INFO) {
        ch = RADIO_ASYNC_INFO;
    }
    return radio_send_async_chan(ch, type, payload, len);
}

uint32_t radio_async_dropped(void)
{
    uint32_t sum;
    portENTER_CRITICAL(&s_tx_mux);
    sum = s_q_dropped[0] + s_q_dropped[1] + s_q_dropped[2];
    portEXIT_CRITICAL(&s_tx_mux);
    return sum;
}

void radio_txq_stats(radio_txq_stats_t *out)
{
    if (!out) {
        return;
    }
    portENTER_CRITICAL(&s_tx_mux);
    out->ota_ack_queued = s_q_queued[RADIO_ASYNC_OTA_ACK];
    out->ota_ack_drop = s_q_dropped[RADIO_ASYNC_OTA_ACK];
    out->ota_info_queued = s_q_queued[RADIO_ASYNC_INFO];
    out->ota_info_drop = s_q_dropped[RADIO_ASYNC_INFO];
    out->ota_info_merged = s_q_info_merged;
    out->biz_queued = s_q_queued[RADIO_ASYNC_NORMAL];
    out->biz_drop = s_q_dropped[RADIO_ASYNC_NORMAL];
    out->q_evicted = s_q_evicted;
    out->q_peak = s_async_peak;
    out->retry_ok = s_q_retry_ok;
    out->retry_fail = s_q_retry_fail;
    portEXIT_CRITICAL(&s_tx_mux);
}

void radio_txq_log(const char *why)
{
    radio_txq_stats_t q;
    radio_tx_stats_t tx;
    radio_txq_stats(&q);
    radio_tx_stats(&tx);
    ESP_LOGW(TAG,
             "txq[%s] ack q/d=%lu/%lu info q/d/merged=%lu/%lu/%lu biz q/d=%lu/%lu peak=%lu "
             "evict=%lu retry ok/fail=%lu/%lu | tx sub/cb=%lu/%lu ok/fail=%lu/%lu "
             "stale=%lu lost=%lu fault=%lu blocked=%lu state=%d",
             why ? why : "-", (unsigned long)q.ota_ack_queued, (unsigned long)q.ota_ack_drop,
             (unsigned long)q.ota_info_queued, (unsigned long)q.ota_info_drop,
             (unsigned long)q.ota_info_merged, (unsigned long)q.biz_queued, (unsigned long)q.biz_drop,
             (unsigned long)q.q_peak, (unsigned long)q.q_evicted, (unsigned long)q.retry_ok,
             (unsigned long)q.retry_fail, (unsigned long)tx.submitted, (unsigned long)tx.cb_total,
             (unsigned long)tx.cb_ok, (unsigned long)tx.cb_fail, (unsigned long)tx.stale_cb,
             (unsigned long)tx.lost_cb, (unsigned long)tx.fault_enter, (unsigned long)tx.blocked,
             (int)radio_tx_state_get());
}

/* 一次投递（含通道级的有界退避重试）。
 *
 * 重试只在这里做 —— 队列投递侧（WiFi 回调）绝不重试, 否则就会出现
 * "两处同时重试" 的重复发送。重试是安全的: radio_send_ex 返回 false 表示
 * 这一包**没有**进入空中 (没领到令牌 / pack 失败 / esp_now_send 直接报错),
 * 所以重试不会产生重复包。 */
static void tx_emit(const tx_item_t *it)
{
    int retries = 0;
    switch (it->chan) {
    case RADIO_ASYNC_OTA_ACK:
        retries = VK_ASYNC_ACK_RETRY; /* 块 ACK: 丢一条就是整块重传 18 包 */
        break;
    case RADIO_ASYNC_INFO:
        retries = VK_ASYNC_INFO_RETRY; /* INFO 有更新会覆盖, 少试 */
        break;
    default:
        retries = 0;
        break;
    }

    for (int i = 0; i <= retries; i++) {
        if (i > 0) {
            vTaskDelay(pdMS_TO_TICKS(2 * i)); /* 有界退避: 2/4/6 ms */
        }
        if (radio_send_ex((vk_pkt_type_t)it->type, it->data, it->len, VK_TX_CLAIM_WAIT_MS)) {
            portENTER_CRITICAL(&s_tx_mux);
            if (i > 0) {
                s_q_retry_ok++;
            }
            portEXIT_CRITICAL(&s_tx_mux);
            return;
        }
        /* FAULT 期间继续重试没有意义: 退出循环, 计入丢弃。 */
        if (radio_tx_state_get() == RADIO_TX_FAULT) {
            break;
        }
    }

    const uint8_t ch = (it->chan < 3) ? it->chan : 0;
    portENTER_CRITICAL(&s_tx_mux);
    s_q_dropped[ch]++;
    s_q_retry_fail++;
    portEXIT_CRITICAL(&s_tx_mux);
    if (ch == RADIO_ASYNC_OTA_ACK) {
        /* 块 ACK 发不出去必须可见: 静默丢 ACK 会直接打穿接收端的块预算。 */
        ESP_LOGW(TAG, "OTA ack (type %u) dropped — receiver will retransmit the block",
                 (unsigned)it->type);
    }
}

static void tx_drain(void)
{
    tx_item_t it;

    /* ① OTA ACK 绝对优先, 且严格 FIFO —— 保证同块/跨块顺序与块顺序一致,
     *    后到的 INFO 不可能插到块 ACK 前面。 */
    while (s_ack_q && xQueueReceive(s_ack_q, &it, 0) == pdTRUE) {
        it.chan = RADIO_ASYNC_OTA_ACK;
        tx_emit(&it);
    }

    /* ② INFO: 单槽快照, 只在 ACK 队列清空后发一次 */
    bool have_info = false;
    tx_item_t info;
    portENTER_CRITICAL(&s_tx_mux);
    if (s_info_valid) {
        info = s_info_slot;
        s_info_valid = false;
        have_info = true;
    }
    portEXIT_CRITICAL(&s_tx_mux);
    if (have_info) {
        tx_emit(&info);
    }

    /* ③ 普通业务 */
    while (s_lo_q && xQueueReceive(s_lo_q, &it, 0) == pdTRUE) {
        it.chan = RADIO_ASYNC_NORMAL;
        tx_emit(&it);
    }
}

static void tx_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (xSemaphoreTake(s_work, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        tx_drain();
    }
}

void radio_send_pair_req(void)
{
    vk_pair_req_t req = {0};
    esp_wifi_get_mac(WIFI_IF_STA, req.mac);
    req.ver = VK_PROTO_VER;
    radio_send(VK_PKT_PAIR_REQ, &req, sizeof(req));
}
