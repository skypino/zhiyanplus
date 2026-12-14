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

#include <string.h>

static const char *TAG = "radio";
static const char *NVS_NS = "vibe";
static const char *NVS_PEER = "peer";
#define PAIR_WINDOW_MS 45000

static rx_radio_cb_t s_cb;
static void *s_ctx;
static uint8_t s_peer[6];
static bool s_have_peer;
static bool s_pair_open = true;
static uint32_t s_boot_ms;
static uint16_t s_seq;

/* ======================= ESP-NOW 发送完成回调 (IDF 6.0.1) =======================
 *
 * 签名不能再照抄旧版本: esp_now.h 在 IDF 6.0 里是
 *     typedef void (*esp_now_send_cb_t)(const esp_now_send_info_t *tx_info,
 *                                      esp_now_send_status_t status);
 * （5.3~5.5 是 wifi_tx_info_t，5.2 及以前是 const uint8_t *mac_addr。）
 * 这里用版本宏隔离，和手持端 radio.c 保持同一套写法。
 *
 * 为什么接收端以前完全没有这个回调是个真问题:
 *   esp_now_send() 返回 ESP_OK 只表示"已进入驱动 TX 队列"，**不代表发出去**。
 *   唯一能知道"这一包的 TX buffer 已经还给驱动"的信号就是这个回调。
 *   没有它，接收端只能盲发: 一块 18 包连着塞、失败了再整块重发 3 次，
 *   最多一次会话峰值 54 包直冲驱动的 32 个 dynamic TX buffer
 *   (CONFIG_ESP_WIFI_DYNAMIC_TX_BUFFER_NUM=32)。
 *   IDF 文档原话: "too short interval between sending two ESP-NOW data may lead to
 *   disorder of sending callback function. So, it is recommended that sending the
 *   next ESP-NOW data after the sending callback function of the previous sending
 *   has returned."（docs/en/api-reference/network/esp_now.rst §Send ESP-NOW Data）
 *   盲发正好违反这条，表现就是 NO_MEM 风暴 + 回调失序 + 堆碎片，
 *   而 S3 内部 RAM 没有 PSRAM 兜底。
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

/* ============================== 统一 TX 调度 ============================== */

/*
 * 名额（在途包上限）。
 *
 * 太小 → 吞吐掉；太大 → 又把驱动 TX buffer 塞满，回到今天的问题。
 * 驱动侧是 32 个 dynamic buffer，但真正卡住的是**空口**: 一包 250 B 在 1 Mbps
 * 下连同 802.11 头/ACK 大约 3~5 ms。4 个在途刚好盖住这 5 ms 的往返，
 * 又不至于在手持端写 flash（20~40 ms 不回 ACK）时堆出几十包。
 */
#define VK_TX_MAX_INFLIGHT   4u
/* 发送完成回调丢失的自愈阈值: 超过这个时间在途数不降，就判定回调丢了 */
#define VK_TX_CB_TIMEOUT_MS  300u
/* NO_MEM 的有限退避: 1 ms → 2 ms → 4 ms，最多 3 次尝试，绝不无限重试 */
#define VK_TX_NO_MEM_TRIES   3u
/* 低优先级包"可以等多久": 0 = 不等，名额紧张直接放弃 */
#define VK_TX_WAIT_BEAT_MS   0u
#define VK_TX_WAIT_CTRL_MS   60u
#define VK_TX_WAIT_OTA_MS    120u

static SemaphoreHandle_t s_tx_mu;   /* 串行化 组帧+提交（也保护 s_tx_buf / s_seq） */
static SemaphoreHandle_t s_tx_free; /* 二值信号量: "有空出来的名额" 的门铃 */
/*
 * 在途包登记表（FIFO，长度 = 名额上限）。
 *
 * 为什么不是"一个 inflight 计数 + 一个最近提交时刻":
 *   · 计数被 WiFi 任务(on_send) 与任务侧(提交/自愈) 同时改，无锁就会丢失更新，
 *     偏小会超发、偏大会永久拒发；
 *   · 用"最近提交时刻"判超时也不成立 —— 连续发流时它每 4 ms 就被刷新，
 *     真正的回调丢失永远等不到 300 ms 的静默期，名额就此永久泄漏。
 * 这里改成登记每包的提交时刻：完成回调按 FIFO 摘掉最老的一条，
 * 于是"最老在途包已经等了多久"是精确的，自愈只摘真正超龄的那一条。
 */
static portMUX_TYPE s_tx_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_tx_stamp[VK_TX_MAX_INFLIGHT];
static uint8_t s_tx_n; /* == 在途包数 */
static volatile uint32_t s_tx_ok;
static volatile uint32_t s_tx_nomem;
static volatile uint32_t s_tx_fail;
static volatile uint32_t s_tx_timeout;
static volatile uint32_t s_tx_cb_lost;
static volatile uint32_t s_tx_dropped_lowprio;
static volatile int s_tx_last_err;
static uint8_t s_tx_buf[VK_ESPNOW_MAX];

static uint32_t radio_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* 登记一个在途包（临界区内，不做任何阻塞调用）。 */
static void tx_track_add(void)
{
    portENTER_CRITICAL(&s_tx_mux);
    if (s_tx_n < VK_TX_MAX_INFLIGHT) {
        s_tx_stamp[s_tx_n] = radio_now_ms();
        s_tx_n++;
    }
    portEXIT_CRITICAL(&s_tx_mux);
}

/* 摘掉最老的一个在途包。返回 true = 确实摘掉了一个。 */
static bool tx_track_pop(void)
{
    bool ok = false;
    portENTER_CRITICAL(&s_tx_mux);
    if (s_tx_n > 0) {
        for (uint8_t i = 1; i < s_tx_n; i++) {
            s_tx_stamp[i - 1] = s_tx_stamp[i];
        }
        s_tx_n--;
        ok = true;
    }
    portEXIT_CRITICAL(&s_tx_mux);
    return ok;
}

uint32_t rx_radio_tx_inflight(void)
{
    portENTER_CRITICAL(&s_tx_mux);
    const uint32_t n = s_tx_n;
    portEXIT_CRITICAL(&s_tx_mux);
    return n;
}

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

/* 发送完成: 还名额。这里只做计数与 give，绝不阻塞（运行在 WiFi 任务里）。 */
static void on_send(VK_ESPNOW_SEND_ARG, esp_now_send_status_t status)
{
    VK_ESPNOW_SEND_UNUSED();
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_tx_ok++;
    } else {
        s_tx_fail++;
    }
    (void)tx_track_pop();
    if (s_tx_free) {
        xSemaphoreGive(s_tx_free);
    }
}

/*
 * 回调丢失自愈。
 *
 * 二值/计数信号量的约定是"提交时 Take, 回调里 Give"。回调一旦丢了
 * (驱动丢事件、对端消失、信道异常), 名额就再也回不来, 之后所有发送在
 * 超时窗口里失败 —— 现场表现是"第二次升级开始就一包都发不出去"。
 * 这里按时间兜底: 在途数超过阈值仍未下降, 就主动归还一个名额并计数。
 */
static void tx_heal_if_stuck(void)
{
    if (s_tx_free == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_tx_mux);
    const uint8_t n = s_tx_n;
    const uint32_t oldest = (n > 0) ? s_tx_stamp[0] : 0;
    portEXIT_CRITICAL(&s_tx_mux);
    if (n == 0) {
        return;
    }
    if ((uint32_t)(radio_now_ms() - oldest) < VK_TX_CB_TIMEOUT_MS) {
        return;
    }
    if (!tx_track_pop()) {
        return;
    }
    s_tx_cb_lost++;
    xSemaphoreGive(s_tx_free);
    ESP_LOGW(TAG, "tx cb lost (inflight was %u, total %lu)", (unsigned)n,
             (unsigned long)s_tx_cb_lost);
}

/* 单次提交（不重试）。返回 esp_now_send 的错误码。 */
static esp_err_t tx_submit_once(vk_pkt_type_t type, const void *payload, uint8_t len)
{
    size_t n = vk_pack(s_tx_buf, sizeof(s_tx_buf), type, s_seq++, payload, len);
    if (n == 0) {
        return ESP_ERR_INVALID_SIZE;
    }
    /* 名额的"判定"在调用方的 mutex 内，这里只登记时间戳（临界区，极短） */
    tx_track_add();
    esp_err_t err = esp_now_send(s_peer, s_tx_buf, n);
    if (err != ESP_OK) {
        (void)tx_track_pop();
        /* 没进队列: 名额立刻还回去，并敲一下门铃（可能有人在等名额） */
        if (s_tx_free) {
            xSemaphoreGive(s_tx_free);
        }
    }
    return err;
}

bool rx_radio_send_prio(vk_pkt_type_t type, const void *payload, uint8_t len, rx_tx_prio_t prio,
                        uint32_t timeout_ms)
{
    if (!s_have_peer) {
        return false;
    }
    if (s_tx_mu == NULL || s_tx_free == NULL) {
        return false; /* 还没 init: 静默失败比空指针好 */
    }

    /*
     * 优先级仲裁（唯一的公平性来源）:
     *   · 名额紧张时 **心跳直接放弃** —— 它下一轮 400 ms 还会再来，
     *     而 OTA 那一包丢了就是整块重传 (18 包)。这是"稳定性 > 吞吐"的具体落点。
     *   · CTRL（配对应答/授时）允许短等；OTA 允许稍长。
     * 等待时间全部有上限，不存在无限等的路径。
     */
    uint32_t wait_ms = timeout_ms;
    if (prio == RX_TX_PRIO_BEAT) {
        if (rx_radio_tx_inflight() >= VK_TX_MAX_INFLIGHT) {
            s_tx_dropped_lowprio++;
            return false;
        }
        if (wait_ms > VK_TX_WAIT_BEAT_MS) {
            wait_ms = VK_TX_WAIT_BEAT_MS;
        }
    } else if (prio == RX_TX_PRIO_CTRL && wait_ms > VK_TX_WAIT_CTRL_MS) {
        wait_ms = VK_TX_WAIT_CTRL_MS;
    } else if (prio == RX_TX_PRIO_OTA && wait_ms > VK_TX_WAIT_OTA_MS) {
        wait_ms = VK_TX_WAIT_OTA_MS;
    }

    const int64_t deadline = esp_timer_get_time() + (int64_t)wait_ms * 1000;
    esp_err_t err = ESP_OK;
    for (uint8_t attempt = 0; attempt < VK_TX_NO_MEM_TRIES; attempt++) {
        tx_heal_if_stuck();

        /* 名额判定与预留都在 mutex 内做，不会出现"两个任务同时看到还有空位"的超额 */
        TickType_t mu_ticks = (prio == RX_TX_PRIO_BEAT) ? pdMS_TO_TICKS(5) : pdMS_TO_TICKS(wait_ms);
        if (mu_ticks == 0) {
            mu_ticks = 1;
        }
        if (xSemaphoreTake(s_tx_mu, mu_ticks) != pdTRUE) {
            s_tx_timeout++;
            return false;
        }
        if (rx_radio_tx_inflight() < VK_TX_MAX_INFLIGHT) {
            err = tx_submit_once(type, payload, len);
            xSemaphoreGive(s_tx_mu);
            if (err == ESP_OK) {
                return true;
            }
            if (err != ESP_ERR_ESPNOW_NO_MEM) {
                break; /* NOT_FOUND / IF / CHAN 之类重试也没用 */
            }
            s_tx_nomem++;
            if (attempt + 1u < VK_TX_NO_MEM_TRIES) {
                /* 有限退避: 1 → 2 ms。退避期间**不占 mutex、不占名额** */
                vTaskDelay(pdMS_TO_TICKS(1u << attempt));
            }
            continue;
        }
        xSemaphoreGive(s_tx_mu);

        /* 名额满: 等门铃（有回调归还名额时敲响），超时即失败 */
        const int64_t left_us = deadline - esp_timer_get_time();
        if (left_us <= 0) {
            s_tx_timeout++;
            return false;
        }
        TickType_t ticks = pdMS_TO_TICKS((uint32_t)(left_us / 1000) + 1u);
        if (ticks == 0) {
            ticks = 1;
        }
        if (xSemaphoreTake(s_tx_free, ticks) != pdTRUE) {
            s_tx_timeout++;
            ESP_LOGW(TAG, "tx no free slot (type %d, inflight %u)", (int)type,
                     (unsigned)rx_radio_tx_inflight());
            return false;
        }
    }

    s_tx_last_err = (int)err;
    if (err != ESP_ERR_ESPNOW_NO_MEM) {
        s_tx_fail++;
    }
    static uint32_t s_last_log_ms;
    const uint32_t now = radio_now_ms();
    if ((uint32_t)(now - s_last_log_ms) > 1000u) {
        s_last_log_ms = now;
        ESP_LOGW(TAG, "esp_now_send(type %d) failed: %s (nomem %lu fail %lu timeout %lu lost %lu)",
                 (int)type, esp_err_to_name(err), (unsigned long)s_tx_nomem,
                 (unsigned long)s_tx_fail, (unsigned long)s_tx_timeout, (unsigned long)s_tx_cb_lost);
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
     * 只用"当前在途数"判，绝不把 s_tx_nomem 并进来。
     * s_tx_nomem 是累计计数（只增不清），拿它当状态会让"出现一次 NO_MEM"
     * 变成永久拥塞：app_task 的心跳与 rx_radio_flush_peer() 从此停摆，
     * 被推迟的 peer 永不落盘，手持端又因为 1600 ms 链路超时反复重配 →
     * 每次重配都要擦一次 flash 页。那比原来的问题更糟。
     */
    return rx_radio_tx_inflight() >= VK_TX_MAX_INFLIGHT;
}

uint32_t rx_radio_tx_ok(void) { return s_tx_ok; }
uint32_t rx_radio_tx_nomem(void) { return s_tx_nomem; }
uint32_t rx_radio_tx_fail(void) { return s_tx_fail; }
uint32_t rx_radio_tx_timeout(void) { return s_tx_timeout; }
uint32_t rx_radio_tx_cb_lost(void) { return s_tx_cb_lost; }
uint32_t rx_radio_tx_dropped_lowprio(void) { return s_tx_dropped_lowprio; }
int rx_radio_last_error(void) { return s_tx_last_err; }

/* ============================== 生命周期 ============================== */

void rx_radio_init(rx_radio_cb_t cb, void *ctx)
{
    s_cb = cb;
    s_ctx = ctx;
    s_boot_ms = 0;

    s_tx_mu = xSemaphoreCreateMutex();
    s_tx_free = xSemaphoreCreateBinary();
    if (s_tx_mu == NULL || s_tx_free == NULL) {
        ESP_LOGE(TAG, "tx scheduler init failed — sends will be refused");
    }

    wifi_init_sta();
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));
    /* 发送完成回调是名额回收的唯一来源，必须注册（旧代码漏了这一步） */
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_send));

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
    ESP_LOGI(TAG, "tx scheduler ready (max inflight %u, buf %u B)", (unsigned)VK_TX_MAX_INFLIGHT,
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
}
