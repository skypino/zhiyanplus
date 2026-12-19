#include "audio_ring.h"
#include "chip_temp_monitor.h"
#include "ota_relay.h"
#include "radio.h"
#include "status_led.h"
#include "usb/vk_usb.h"

#include "vk_hid.h"
#include "vk_protocol.h"

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include <string.h>

static const char *TAG = "app";

typedef struct {
    uint8_t mac[6];
    vk_hdr_t hdr;
    uint8_t payload[VK_ESPNOW_MAX];
} rx_msg_t;

static QueueHandle_t s_q;      /* audio / telemetry / pair */
static QueueHandle_t s_q_key;  /* keys only — must not drop under audio flood */

static bool s_voice_held;
static uint32_t s_voice_held_ms;
static uint32_t s_last_voice_audio_ms;
static uint8_t s_want_mod;
static uint8_t s_want_key;
static bool s_hid_pending;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void hid_set(uint8_t modifiers, uint8_t keycode)
{
    s_want_mod = modifiers;
    s_want_key = keycode;
    s_hid_pending = true;
}

static void hid_flush(void)
{
    if (!s_hid_pending) {
        return;
    }
    if (vk_usb_try_report(s_want_mod, s_want_key)) {
        s_hid_pending = false;
    }
}

static void force_keys_up(const char *why)
{
    hid_set(0, 0);
    if (!s_voice_held) {
        return;
    }
    audio_ring_set_live(false);
    s_voice_held = false;
    vk_usb_cdc_printf("key 0 up\r\n"); /* mirror Voice release */
    ESP_LOGW(TAG, "force keys up (%s)", why);
}

static void on_radio(const uint8_t mac[6], const vk_hdr_t *hdr, const uint8_t *payload, void *ctx)
{
    (void)ctx;
    /* OTA 的 ACK 必须立刻生效，不能进 app 队列排队：
     * ota_relay 正在 2 s 的窗口里等它，被音频包挤掉一次就是一次整块重传。 */
    if (hdr->type == VK_PKT_OTA_ACK || hdr->type == VK_PKT_OTA_INFO) {
        if (!rx_radio_has_peer() || rx_radio_is_peer(mac)) {
            ota_relay_on_radio(hdr->type, payload, hdr->len);
        }
        return;
    }

    rx_msg_t msg = {0};
    memcpy(msg.mac, mac, 6);
    msg.hdr = *hdr;
    if (payload && hdr->len) {
        uint8_t n = hdr->len;
        if (n > sizeof(msg.payload)) {
            n = sizeof(msg.payload);
        }
        memcpy(msg.payload, payload, n);
        msg.hdr.len = n;
    }
    /* Keys get a dedicated queue so audio never starves Voice UP.
     * If the queue is full, never evict a queued UP to store a DOWN. */
    if (hdr->type == VK_PKT_KEY) {
        if (xQueueSend(s_q_key, &msg, 0) != pdTRUE) {
            rx_msg_t dump;
            bool incoming_up = payload && hdr->len >= 2 && payload[1] == VK_ACT_UP;
            if (xQueueReceive(s_q_key, &dump, 0) == pdTRUE) {
                bool oldest_up = dump.hdr.len >= 2 && dump.payload[1] == VK_ACT_UP;
                if (oldest_up && !incoming_up) {
                    (void)xQueueSend(s_q_key, &dump, 0);
                } else {
                    (void)xQueueSend(s_q_key, &msg, 0);
                }
            }
        }
        return;
    }
    (void)xQueueSend(s_q, &msg, 0); /* audio/etc: OK to drop when busy */
}

static void send_pair_ack(const uint8_t mac[6])
{
    /*
     * 只有"真的换了 peer"才写 NVS。
     *
     * rx_radio_set_peer() 内部会 nvs_set_blob + nvs_commit —— 那是**擦 flash 页**,
     * 擦页期间 cache 和中断都会被禁用, 一旦超过 CONFIG_ESP_INT_WDT_TIMEOUT_MS(300ms)
     * 就触发中断看门狗 panic → 重启。
     *
     * 而 handle_pair_req() 对"已配对的设备"也会走到这里: 手持端只要链路抖动
     * 发一次 PAIR_REQ, 接收端就擦一次 flash。OTA 期间频繁重连 = 频繁擦页
     * = 发着发着就重启。这就是"接收端在发送过程中重启"的真因。
     */
    if (!rx_radio_is_peer(mac) || rx_radio_peer_needs_save()) {
        /* peer_needs_save: 上次 NVS 写失败/被 OTA 推迟, 这里补一次 (仍然只写一次)。
         * OTA 期间 rx_radio_set_peer 内部只会置脏位, 不会真的擦 flash ——
         * 会话结束后由 app_task 调 rx_radio_flush_peer() 落地。 */
        rx_radio_set_peer(mac);
    }
    vk_pair_ack_t ack = {0};
    esp_wifi_get_mac(WIFI_IF_STA, ack.mac);
    ack.ver = VK_PROTO_VER;
    ack.unix_time = vk_usb_unix_time();
    /* CTRL 优先级: 配对应答是链路恢复的必要条件, 可以等名额, 但不该抢 OTA 的。 */
    (void)rx_radio_send_prio(VK_PKT_PAIR_ACK, &ack, sizeof(ack), RX_TX_PRIO_CTRL, 60u);
    vk_usb_push_backlight();
    vk_usb_push_idle();
    vk_usb_push_eco();
    /* Pair ACK already carries unix_time; push a heartbeat too so a missed ACK
     * still lands the clock, and a later host T sync can refresh the same path. */
    vk_usb_push_time();
    char pair_ts[24];
    vk_usb_format_time(ack.unix_time, pair_ts, sizeof(pair_ts));
    vk_usb_cdc_printf("paired %02X:%02X:%02X:%02X:%02X:%02X time=%s\r\n",
                      mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                      pair_ts);
}

static void handle_pair_req(const uint8_t mac[6], const uint8_t *payload, uint8_t len)
{
    (void)payload;
    (void)len;
    if (!mac) {
        return;
    }
    /* Already bound to this handheld → refresh ACK (clock / link recover). */
    if (rx_radio_is_peer(mac)) {
        send_pair_ack(mac);
        return;
    }
    /* Bound to someone else → only accept during boot pairing window / after clear. */
    if (rx_radio_has_peer() && !rx_radio_pairing_open()) {
        ESP_LOGW(TAG, "ignore PAIR_REQ from " MACSTR " (bound)", MAC2STR(mac));
        vk_usb_cdc_printf("pair ignore (bound to another)\r\n");
        return;
    }
    if (rx_radio_has_peer()) {
        ESP_LOGI(TAG, "re-pair during window ← " MACSTR, MAC2STR(mac));
    }
    send_pair_ack(mac);
}

static void handle_key(const uint8_t *payload, uint8_t len)
{
    if (!payload || len < sizeof(vk_key_t)) {
        return;
    }
    const vk_key_t *k = (const vk_key_t *)payload;
    /* Always mirror to CDC so the config page can animate, even if HID ignores UP. */
    vk_usb_cdc_printf("key %u %s\r\n", k->key, k->action == VK_ACT_DOWN ? "down" : "up");

    if (k->key == VK_KEY_VOICE) {
        if (k->action == VK_ACT_DOWN) {
            uint32_t held_for = now_ms() - s_voice_held_ms;
            bool release_pending = s_hid_pending && s_want_mod == 0 && s_want_key == 0;
            /* Already stuck, or the all-zero report still hasn't reached the host:
             * this press only unlocks. It must not put Ctrl/Cmd back down. */
            bool stuck = s_voice_held && held_for > 400;
            if (release_pending || stuck) {
                force_keys_up("voice key unlock");
                return;
            }
            if (s_voice_held) {
                return; /* duplicate DOWN of the press we already applied */
            }
            s_voice_held = true;
            s_voice_held_ms = now_ms();
            s_last_voice_audio_ms = s_voice_held_ms;
            audio_ring_set_live(true);
        } else {
            s_voice_held = false;
            audio_ring_set_live(false);
        }
    }

    vk_hid_report_t report;
    if (!vk_hid_from_key((vk_key_id_t)k->key, (vk_act_t)k->action, &report)) {
        return;
    }
    /* Latch the report. USB may be busy with the mic; app_task retries until the host takes it. */
    hid_set(report.modifiers, report.keycode);
}

static void handle_audio(const uint8_t *payload, uint8_t len)
{
    if (!payload || len < 2) {
        return;
    }
    if (!audio_ring_is_live()) {
        /* Counted separately from "arrived": if A? shows drop>0 with pkts=0, the
         * handheld is streaming while this side thinks Voice is not held. */
        vk_usb_audio_stat_drop();
        return;
    }
    if (s_voice_held) {
        s_last_voice_audio_ms = now_ms();
    }
    size_t samples = len / sizeof(int16_t);
    audio_ring_write((const int16_t *)payload, samples);
    /* Feeds the CDC "A?" counters: pkts / samples / peak over the PCM that
     * actually made it into the UAC path. */
    vk_usb_audio_stat_rx((const int16_t *)payload, samples);
}

static void handle_hh_telemetry(const uint8_t *payload, uint8_t len)
{
    if (!payload || len < 2) {
        return;
    }
    /* STATUS is 2 bytes; HEARTBEAT starts with battery+flags too.
     * Handheld only heartbeats while NOT talking (and, after this fix, also while talking
     * with VK_STAT_TALKING set). A quiet heartbeat after the press means Voice was released
     * even if the KEY UP packet was lost on the air. */
    vk_usb_hh_update(payload[0], payload[1]);
    if (s_voice_held && (payload[1] & VK_STAT_TALKING) == 0 &&
        (now_ms() - s_voice_held_ms) > 300) {
        force_keys_up("heartbeat says not talking");
    }
}

static void handle_msg(const rx_msg_t *msg)
{
    switch (msg->hdr.type) {
    case VK_PKT_PAIR_REQ:
        handle_pair_req(msg->mac, msg->payload, msg->hdr.len);
        break;
    case VK_PKT_KEY:
        /* Drop keys from non-bound handhelds so two sets don't cross-talk. */
        if (rx_radio_has_peer() && !rx_radio_is_peer(msg->mac)) {
            break;
        }
        handle_key(msg->payload, msg->hdr.len);
        break;
    case VK_PKT_AUDIO:
        if (rx_radio_has_peer() && !rx_radio_is_peer(msg->mac)) {
            break;
        }
        handle_audio(msg->payload, msg->hdr.len);
        break;
    case VK_PKT_HEARTBEAT:
    case VK_PKT_STATUS:
        if (rx_radio_has_peer() && !rx_radio_is_peer(msg->mac)) {
            break;
        }
        handle_hh_telemetry(msg->payload, msg->hdr.len);
        if (!rx_radio_has_peer()) {
            send_pair_ack(msg->mac);
        }
        break;
    default:
        break;
    }
}

static void app_task(void *arg)
{
    (void)arg;
    uint32_t last_hb = 0;
    bool hh_was_linked = false;
    rx_msg_t msg;

    while (true) {
        /* Prefer keys: drain key queue fully before one general packet. */
        while (xQueueReceive(s_q_key, &msg, 0) == pdTRUE) {
            handle_msg(&msg);
        }
        if (xQueueReceive(s_q, &msg, pdMS_TO_TICKS(20)) == pdTRUE) {
            handle_msg(&msg);
            while (xQueueReceive(s_q_key, &msg, 0) == pdTRUE) {
                handle_msg(&msg);
            }
        }

        uint32_t t = now_ms();
        rx_radio_tick(t);
        vk_usb_hh_tick(t);
        hid_flush();

        /* Handheld just came online → push wall clock immediately (pair ACK may have been lost). */
        bool hh_linked = vk_usb_hh_linked();
        if (hh_linked && !hh_was_linked) {
            vk_usb_push_time();
            vk_usb_push_backlight();
            vk_usb_push_idle();
            vk_usb_push_eco();
            ESP_LOGI(TAG, "handheld link-up → push time/bl/idle/eco");
        }
        hh_was_linked = hh_linked;

        /*
         * Voice UP lost while talking: audio stops shortly after handheld releases,
         * but HID modifiers stay down. Silence, or a long hold with no release, forces UP.
         * hid_flush keeps retrying the all-zero report until the host accepts it.
         */
        if (s_voice_held) {
            uint32_t silence = t - s_last_voice_audio_ms;
            uint32_t held = t - s_voice_held_ms;
            if ((silence > 250 && held > 150) || held > 120000) {
                force_keys_up(silence > 250 ? "audio silence" : "held too long");
            }
        }

        status_led_tick(t, hh_linked, s_voice_held);

        /*
         * 接收端心跳：OTA 期间必须让路。
         *
         * 这条心跳只是给手持端维持"接收端还在"的判据，丢一两次没有后果；
         * 而 OTA 的每一包丢了都是 18 包整块重传。所以:
         *   · 优先级 BEAT（名额紧张时发送函数直接放弃本次）；
         *   · OTA 期间把周期放宽到 1 s（手持端 OTA 期链路超时已放宽到 10 s，
         *     1 s 的心跳完全够用，省下的空口全给 OTA 数据）。
         */
        const bool ota_run = ota_relay_active();

        /*
         * 片内温度：唯一的采样点，就在本任务里（Wi-Fi/ESP-NOW 回调与 ISR 一律不碰传感器）。
         * 内部自己按 now 判断是否到点：OTA 期 1 s 一个点，空闲 4 s 一个点；没到点直接返回。
         * 只采样/记录/预警，任何保护动作（重启/降频/停 flash 写）都不在这里做。
         */
        chip_temp_monitor_tick(t, ota_run);

        const uint32_t hb_period = ota_run ? (VK_HB_MS * 5u / 2u) : VK_HB_MS;
        if (rx_radio_has_peer() && (t - last_hb) > hb_period) {
            last_hb = t;
            if (!rx_radio_tx_congested()) {
                vk_heartbeat_t hb = {
                    .battery = 0,
                    .flags = 0,
                    .unix_time = vk_usb_unix_time(),
                };
                (void)rx_radio_send_prio(VK_PKT_HEARTBEAT, &hb, sizeof(hb), RX_TX_PRIO_BEAT, 0);
            }
        }
        /* 被 OTA 推迟的 NVS 写：与无线拥塞无关，一律尝试一次
         * （内部各自带门禁、节流与次数上限，不会变成高频 flash 写） */
        (void)rx_radio_flush_peer();
        vk_usb_nvs_flush();
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(err);
    }

    /*
     * 片内温度诊断：nvs 之后、任务启动之前装一次（驱动一次性 install/enable，
     * 句柄常驻，之后只在 app_task 的 tick 里读）。装不上只是没有温度诊断，
     * 其它功能照常启动 —— 所以这里只打日志，不 abort。
     */
    esp_err_t terr = chip_temp_monitor_init();
    if (terr != ESP_OK) {
        ESP_LOGW(TAG, "[THERM] sensor init failed: %s — 温度诊断关闭, 继续启动",
                 esp_err_to_name(terr));
    }

    s_q = xQueueCreate(24, sizeof(rx_msg_t));
    s_q_key = xQueueCreate(16, sizeof(rx_msg_t));
    status_led_init();
    /* 先读崩溃标记再建任务: 反过来的话 ota_task 已经可能在动 s_mark */
    ota_relay_report_last_crash();
    ota_relay_init();
    vk_usb_init();
    rx_radio_init(on_radio, NULL);

    xTaskCreate(app_task, "app", 6144, NULL, 5, NULL);
    ESP_LOGI(TAG, "receiver ready — Zhiyan Receiver");
    vk_usb_cdc_printf("Zhiyan Receiver ready. T?/T; S?; A?; K?/K; B?/B; I?/I; E?/E; P?/P!; O/#RGB WORD.\r\n");
}








