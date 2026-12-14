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
static SemaphoreHandle_t s_tx_sem;
static volatile bool s_tx_busy;
static volatile uint32_t s_tx_busy_ms; /* 进入 busy 的时刻, 用于超时自愈 */
#define VK_TX_BUSY_TIMEOUT_MS 200u     /* 发送完成回调丢失时的兜底 */

static bool s_modem_sleep;
static bool s_boosted;

/* 异步发送通道（实现见文件末尾 radio_send_async 一段）*/
#define VK_ASYNC_Q_LEN 4
typedef struct {
    uint8_t type;
    uint8_t len;
    uint8_t data[VK_ESPNOW_MAX];
} tx_item_t;

static QueueHandle_t s_async_q;
static uint32_t s_async_drop;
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
 * (verified against esp_wifi/include/esp_now.h in 5.5.5 and 6.0.1). */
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

static void on_send(VK_ESPNOW_SEND_ARG, esp_now_send_status_t status)
{
    VK_ESPNOW_SEND_UNUSED();
    (void)status;
    s_tx_busy = false;
    if (s_tx_sem) {
        xSemaphoreGive(s_tx_sem);
    }
}

/*
 * 发送完成回调丢失的自愈。
 *
 * 二值信号量的约定: 发送成功时在 radio_send 里 Take, 在 on_send 回调里 Give。
 * 一旦回调没来 (驱动丢事件 / 设备被拔 / 信道异常), 信号量就永远不再被 Give,
 * 之后所有发送在 30ms 后超时失败 —— 现象是"突然整个遥控器不响应, 重启才好"。
 * 这里在 Take 之前检查 busy 已持续多久, 超过阈值就主动归还一次。
 */
static void tx_busy_heal(void)
{
    if (!s_tx_busy || s_tx_sem == NULL) {
        return;
    }
    if ((uint32_t)(radio_now_ms() - s_tx_busy_ms) < VK_TX_BUSY_TIMEOUT_MS) {
        return;
    }
    s_tx_busy = false;
    xSemaphoreGive(s_tx_sem); /* 已被 Give 过则返回 err, 无害 */
    ESP_LOGW(TAG, "tx busy timeout, force recover");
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
    s_tx_sem = xSemaphoreCreateBinary();
    xSemaphoreGive(s_tx_sem);
    /* 异步通道必须在 esp_now_init 之前建好: 回调随时可能进来 */
    s_async_q = xQueueCreate(VK_ASYNC_Q_LEN, sizeof(tx_item_t));
    if (s_async_q != NULL) {
        if (xTaskCreate(tx_task, "radio_tx", 3072, NULL, 3, NULL) != pdPASS) {
            ESP_LOGE(TAG, "tx task create failed — async sends disabled");
            vQueueDelete(s_async_q);
            s_async_q = NULL;
        }
    } else {
        ESP_LOGE(TAG, "async tx queue alloc failed");
    }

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
    if (!s_tx_busy) {
        return true;
    }
    if ((uint32_t)(radio_now_ms() - s_tx_busy_ms) >= VK_TX_BUSY_TIMEOUT_MS) {
        return true; /* 让调用方继续, radio_send 内部会自愈 */
    }
    return false;
}

bool radio_send(vk_pkt_type_t type, const void *payload, uint8_t len)
{
    uint8_t dst[6];
    if (type == VK_PKT_PAIR_REQ) {
        memset(dst, 0xFF, 6);
    } else if (!peer_copy(dst)) {
        return false;
    }

    tx_busy_heal();
    if (xSemaphoreTake(s_tx_sem, pdMS_TO_TICKS(30)) != pdTRUE) {
        return false;
    }
    /* 序号自增必须在锁内: app 任务 (按键/心跳) 与 mic 任务 (音频) 并发调用,
     * 在锁外 s_seq++ 会让两个包拿到同一个序号。
     * 失败路径 (pack 失败 / send 失败) 也会消耗一个序号 —— 允许跳号:
     * 协议里 seq 只用于抓包排查, 收发两侧都不做连续性校验 (见 vk_protocol.c)。 */
    uint8_t buf[VK_ESPNOW_MAX];
    size_t n = vk_pack(buf, sizeof(buf), type, s_seq++, payload, len);
    if (n == 0) {
        xSemaphoreGive(s_tx_sem);
        return false;
    }
    s_tx_busy = true;
    s_tx_busy_ms = radio_now_ms();
    esp_err_t err = esp_now_send(dst, buf, n);
    if (err != ESP_OK) {
        s_tx_busy = false;
        xSemaphoreGive(s_tx_sem);
        return false;
    }
    return true;
}

bool radio_send_audio(const int16_t *samples, size_t count)
{
    if (!radio_has_peer() || samples == NULL || count == 0) {
        return false;
    }
    if (count > VK_AUDIO_SAMPLES) {
        count = VK_AUDIO_SAMPLES;
    }
    /* Short wait — prefer slight delay over hard-dropping every busy tick. */
    if (s_tx_busy) {
        if (xSemaphoreTake(s_tx_sem, pdMS_TO_TICKS(8)) != pdTRUE) {
            return false;
        }
        xSemaphoreGive(s_tx_sem);
    }
    return radio_send(VK_PKT_AUDIO, samples, (uint8_t)(count * sizeof(int16_t)));
}

/* ======================= 异步发送通道（回调安全） =======================
 *
 * 背景（ESP-IDF 6.0.1 esp_now.h / esp_now.rst）:
 *   · recv_cb 与 send_cb 都从 WiFi 任务里跑；
 *   · 在 recv_cb 里等"发送完成" = 自己等自己，必然超时；
 *   · 在回调里做长操作会阻塞整个 WiFi 任务（心跳/音频/ACK 全停）。
 *
 * 所以 OTA 的 ACK / INFO 回复走这条通道：回调里只 memcpy + 投递，
 * 真正的 esp_now_send 在 tx_task（prio 3）里做，可以安全地等信号量。
 * 深度 4 足够: 块 ACK 是严格串行的，突发的 BUSY/RETRY 也就几条。
 */
static void tx_task(void *arg)
{
    (void)arg;
    tx_item_t it;
    for (;;) {
        if (xQueueReceive(s_async_q, &it, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        /* 这里是任务上下文, 等发送信号量是安全的（最多 30 ms） */
        (void)radio_send((vk_pkt_type_t)it.type, it.data, it.len);
    }
}

bool radio_send_async(vk_pkt_type_t type, const void *payload, uint8_t len)
{
    if (s_async_q == NULL) {
        return false;
    }
    if (len > VK_ESPNOW_MAX) {
        return false;
    }
    tx_item_t it;
    it.type = (uint8_t)type;
    it.len = len;
    if (len && payload) {
        memcpy(it.data, payload, len);
    }
    if (xQueueSend(s_async_q, &it, 0) != pdTRUE) {
        /* 队列满: 丢这一条。ACK 丢了接收端会整块重传，代价远小于阻塞回调。 */
        s_async_drop++;
        return false;
    }
    return true;
}

uint32_t radio_async_dropped(void)
{
    return s_async_drop;
}

void radio_send_pair_req(void)
{
    vk_pair_req_t req = {0};
    esp_wifi_get_mac(WIFI_IF_STA, req.mac);
    req.ver = VK_PROTO_VER;
    radio_send(VK_PKT_PAIR_REQ, &req, sizeof(req));
}
