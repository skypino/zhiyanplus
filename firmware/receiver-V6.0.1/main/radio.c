#include "radio.h"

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

/*
 * 返回 false 表示没写进去 (nvs 打开失败 / 提交失败)。
 *
 * 为什么要回传: 调用方已经先把 s_have_peer 置位了, 如果这里静默失败,
 * 上层去重逻辑 (send_pair_ack 里 !is_peer 才写) 就再也不会重试,
 * 一旦掉电 peer 就永久丢失, 而配对窗口是关闭的 —— 只能靠 CLI 手动清。
 */
/*
 * 脏位 + 节流。
 *
 * 如果 NVS 持续写失败 (分区满 / 扇区坏), 每次 PAIR_REQ 都重试就会退化成
 * "逐条 commit" —— 正好是我们想避免的高频 flash 写。
 * 所以限制重试次数, 并且两次重试之间至少隔 5 s。
 */
static bool     s_peer_dirty;
static uint8_t  s_dirty_tries;
static uint32_t s_dirty_last_ms;
#define PEER_DIRTY_MAX_TRIES 3u
#define PEER_DIRTY_GAP_MS    5000u

static uint32_t radio_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static bool save_peer(const uint8_t mac[6])
{
    /* 打点: 写 NVS 期间 cache/中断会被禁用, 这段耗时是"重启"排查的关键数据 */
    const int64_t t0 = esp_timer_get_time();
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        s_peer_dirty = true;
        ESP_LOGW(TAG, "save_peer: nvs_open failed (%u/%u)", (unsigned)s_dirty_tries,
                 (unsigned)PEER_DIRTY_MAX_TRIES);
        return false;
    }
    esp_err_t e1 = nvs_set_blob(h, NVS_PEER, mac, 6);
    esp_err_t e2 = nvs_commit(h);
    nvs_close(h);
    const int64_t dt_us = esp_timer_get_time() - t0;
    const bool ok = (e1 == ESP_OK && e2 == ESP_OK);
    s_peer_dirty = !ok;
    if (ok) {
        s_dirty_tries = 0;
        ESP_LOGI(TAG, "save_peer ok in %lld us", (long long)dt_us);
    } else {
        if (s_dirty_tries < 255u) {
            s_dirty_tries++;
        }
        ESP_LOGW(TAG, "save_peer FAILED in %lld us (set=%s commit=%s, try %u/%u)",
                 (long long)dt_us, esp_err_to_name(e1), esp_err_to_name(e2),
                 (unsigned)s_dirty_tries, (unsigned)PEER_DIRTY_MAX_TRIES);
    }
    return ok;
}

bool rx_radio_peer_needs_save(void)
{
    if (!s_peer_dirty) {
        return false;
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
    esp_now_add_peer(&p);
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

void rx_radio_init(rx_radio_cb_t cb, void *ctx)
{
    s_cb = cb;
    s_ctx = ctx;
    s_boot_ms = 0;
    wifi_init_sta();
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));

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
    (void)save_peer(mac); /* 失败会置 s_peer_dirty, 下次 send_pair_ack 重试 */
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

bool rx_radio_send(vk_pkt_type_t type, const void *payload, uint8_t len)
{
    if (!s_have_peer) {
        return false;
    }
    uint8_t buf[VK_ESPNOW_MAX];
    size_t n = vk_pack(buf, sizeof(buf), type, s_seq++, payload, len);
    if (n == 0) {
        return false;
    }
    esp_err_t err = esp_now_send(s_peer, buf, n);
    if (err != ESP_OK) {
        /* 不静默: 队列满 (NO_MEM) 是 OTA 期间最常见的问题,
         * 没有日志就只能靠猜。限流打印避免刷屏。 */
        static uint32_t s_last_log;
        static uint32_t s_fail;
        s_fail++;
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if ((now - s_last_log) > 1000u) {
            s_last_log = now;
            ESP_LOGW(TAG, "esp_now_send failed: %s (total %lu)",
                     esp_err_to_name(err), (unsigned long)s_fail);
        }
        return false;
    }
    return true;
}
