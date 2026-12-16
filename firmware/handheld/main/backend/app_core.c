/*
 * app_core.c —— 后台控制任务 (Core 0)
 *
 * 从旧 app_main.c 的单任务循环拆分而来。相对旧版的实质改动:
 *
 *  ① 跨任务解耦: ESP-NOW 接收回调 (WiFi 任务上下文) 不再直接改 UI/写 NVS/调
 *     esp_wifi_set_ps / esp_now_add_peer, 只做两件事:
 *       · 时间类 (心跳): 写 volatile 时间戳 + 序号, 由后台任务择优应用;
 *       · 控制类 (配对/背光/息屏/eco/OSD): 打包进队列, 后台任务串行处理。
 *     旧实现在回调里 nvs_commit + 改背光 + 改 s_idle, 阻塞协议栈且有竞态。
 *  ② 息屏状态从本任务移出: 只调 idle_* 接口 (idle_monitor 自己一个任务)。
 *  ③ UI 模型用"覆盖式邮箱"投递给前台, 本任务不做任何绘制。
 *  ④ NVS 读写集中到 app_settings。
 */
#include "app_core.h"

#include "app_settings.h"
#include "backlight.h"
#include "battery_hw.h"
#include "buttons.h"
#include "idle_monitor.h"
#include "ota_client.h"
#include "power/power_state.h"
#include "mic.h"
#include "radio.h"
#include "ui_task.h"

#include "vk_keys.h"
#include "vk_protocol.h"
#include "vk_ui.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

static const char *TAG = "app";

#define APP_TASK_STACK 6144
#define APP_TASK_PRIO  5
#define APP_TASK_CORE  0
#define APP_RXQ_LEN    8
#define APP_LOOP_MS    20
#define APP_LOOP_BLANK_MS 50

#define VK_HB_MS_ECO      900
#define VK_HB_TIMEOUT_ECO 2800

typedef enum {
    APP_PAIRING = 0,
    APP_LINKED,
    APP_AWAY,
} app_link_t;

/* WiFi 回调 → 后台任务 的控制类事件 */
typedef enum {
    RX_PAIR_ACK = 0,
    RX_BACKLIGHT,
    RX_IDLE_BLANK,
    RX_ECO,
    RX_OSD,
} rx_kind_t;

typedef struct {
    rx_kind_t kind;
    uint8_t mac[6];
    uint32_t unix_time;
    uint8_t enabled;
    uint8_t duty;
    uint16_t timeout_sec;
    uint16_t color;
    uint8_t flags;
    uint8_t len;
    char text[VK_OSD_TEXT_MAX + 1];
} rx_evt_t;

static vk_keys_t s_keys;
static app_link_t s_link = APP_PAIRING;
static volatile uint32_t s_last_rx_ms;
static volatile uint32_t s_rx_unix;
static volatile uint32_t s_rx_unix_seq;
static uint32_t s_unix_applied_seq;
static bool s_time_ok;
/* true = 当前时间来自深睡恢复的估算值, 还没被接收端的 unix 校正过。 */
static bool s_time_approx;
static int16_t s_tz = VK_TZ_DEFAULT_MIN;
static battery_sample_t s_bat;
static vk_ui_mode_t s_hold = VK_UI_IDLE;
static bool s_talking;
static bool s_osd_on;
static uint16_t s_osd_color;
static char s_osd_text[VK_OSD_TEXT_MAX + 1];
static bool s_eco;
static QueueHandle_t s_rxq;
static vk_ui_model_t s_last_ui;
static bool s_ui_valid;
/* 已持久化的值缓存: 主机可能每 400ms 重复下发同样的配置, 不必每次都擦写 NVS。 */
static uint8_t s_saved_bl;
static bool s_saved_idle_en;
static uint32_t s_saved_idle_ms;
static bool s_saved_eco;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

/* ------------------------------------------------------------------ 时间 */

static void apply_unix(uint32_t unix_time)
{
    if (!vk_unix_is_valid(unix_time)) {
        return;
    }
    bool first = !s_time_ok;
    time_t cur = time(NULL);
    bool big_jump = (cur > 0) && (llabs((long long)unix_time - (long long)cur) > 120LL);

    /* 从深睡估算值校正到真实时间时, 把偏差打出来 —— 它就是 RTC_SLOW_CLK
     * 的累计漂移, 想评估"内部 RC 还是外部晶振"时看这一行最直接。 */
    if (s_time_approx && cur > 0) {
        long long drift = (long long)unix_time - (long long)cur;
        ESP_LOGI(TAG, "time corrected from estimate: drift %+lld s", drift);
    }

    s_time_ok = true;
    s_time_approx = false; /* 收到真实时间, 估算值作废 */
    struct timeval tv = {
        .tv_sec = (time_t)unix_time,
        .tv_usec = 0,
    };
    settimeofday(&tv, NULL);

    /* 首次同步 / 分钟变化 / 断电后大跳变 才写 NVS, 避免每 400ms 一次擦写。 */
    static uint32_t s_saved_min;
    uint32_t min = unix_time / 60u;
    if (first || big_jump || min != s_saved_min) {
        s_saved_min = min;
        settings_save_unix(unix_time);
        if (first || big_jump) {
            ESP_LOGI(TAG, "time sync %lu", (unsigned long)unix_time);
        }
    }
}

/* ------------------------------------------------------------------ 主机指令 */

static void eco_apply_off(void)
{
    s_eco = false;
    radio_set_modem_sleep(false);
    idle_set_eco(false);
}

static void apply_backlight(uint8_t duty)
{
    bool changed = (duty != s_saved_bl);
    if (changed) {
        s_saved_bl = duty;
        settings_save_backlight(duty);
        idle_note_activity();
    }
    backlight_set(duty);
    ESP_LOGI(TAG, "backlight %u", (unsigned)duty);
}

static void apply_idle_blank(bool enabled)
{
    bool changed = (enabled != s_saved_idle_en);
    if (changed) {
        s_saved_idle_en = enabled;
        settings_save_idle_enabled(enabled);
        idle_note_activity();
    }
    idle_set_enabled(enabled);
    ESP_LOGI(TAG, "idle blank %s", enabled ? "on" : "off");
}

static void apply_idle_timeout(uint16_t timeout_sec)
{
    if (timeout_sec == 0) {
        return; /* 0 = 保持当前设定 (eco 的覆盖由 idle_monitor 处理) */
    }
    idle_set_timeout_ms((uint32_t)timeout_sec * 1000u);
    uint32_t cur = idle_get_timeout_ms();
    if (cur != s_saved_idle_ms) {
        s_saved_idle_ms = cur;
        settings_save_idle_timeout_ms(s_saved_idle_ms);
        idle_note_activity();
    }
    ESP_LOGI(TAG, "idle timeout %u ms", (unsigned)cur);
}

static void apply_eco_radio(bool enabled)
{
    if (enabled != s_saved_eco) {
        s_saved_eco = enabled;
        settings_save_eco(enabled);
    }
    /*
     * OTA 期间无论如何不打开 modem sleep。
     */
    if (enabled && ota_client_is_active()) {
        ESP_LOGW(TAG, "eco suppressed during OTA");
        eco_apply_off();
        return;
    }
    bool changed = (enabled != s_eco);
    s_eco = enabled;
    radio_set_modem_sleep(enabled);
    idle_set_eco(enabled);
    if (changed) {
        idle_note_activity();
    }
    ESP_LOGI(TAG, "eco radio %s", enabled ? "on" : "off");
}

static void apply_osd(const rx_evt_t *ev)
{
    idle_note_activity();
    if (ev->flags & VK_OSD_FLAG_CLEAR) {
        s_osd_on = false;
        s_osd_text[0] = 0;
        ESP_LOGI(TAG, "osd clear");
        return;
    }
    char tmp[VK_OSD_TEXT_MAX + 1];
    uint8_t n = ev->len;
    if (n > VK_OSD_TEXT_MAX) {
        n = VK_OSD_TEXT_MAX;
    }
    memcpy(tmp, ev->text, n);
    tmp[n] = 0;
    s_osd_color = ev->color;
    s_osd_on = vk_osd_sanitize(s_osd_text, sizeof(s_osd_text), tmp) > 0;
    ESP_LOGI(TAG, "osd %s", s_osd_on ? s_osd_text : "(empty)");
}

static void handle_pair_ack(const rx_evt_t *ev)
{
    const uint8_t *peer = ev->mac;
    if (!(peer[0] | peer[1] | peer[2] | peer[3] | peer[4] | peer[5])) {
        return;
    }
    bool new_peer = !radio_has_peer() || !radio_peer_matches(peer);
    if (new_peer) {
        radio_set_peer(peer);
        idle_note_activity();
    }
    apply_unix(ev->unix_time);
    s_link = APP_LINKED;
    ESP_LOGI(TAG, "pair ack%s", new_peer ? " (new)" : "");
}

/* ------------------------------------------------------------------ RX */

/*
 * 是否来自已配对的接收端。
 *
 * 为什么要过滤: s_last_rx_ms 是"链路还活着"的唯一依据, 原来对**任意源 MAC**
 * 都刷新。解配对之后 s_last_rx_ms 虽然被清零, 但同信道里任何一台设备发出的
 * 合法 VK 包都会立刻把它写回, 于是下一轮判定把状态推回 LINKED ——
 * 现象是"按了取消配对了, 界面还显示在线", 而且不再发 pair_req 去重连。
 * PAIR_ACK 例外: 它就是配对握手本身, 首次配对时还没有 peer 可比。
 */
static bool from_peer_or_pairing(const uint8_t mac[6], vk_pkt_type_t type)
{
    if (type == VK_PKT_PAIR_ACK) {
        /* 配对握手本身: 未配对时任何设备都可应答; 但已配对之后必须验 MAC,
         * 否则陌生设备发一条 ACK 就能把 peer 覆盖掉 (重新配对)。 */
        return !radio_has_peer() || radio_peer_matches(mac);
    }
    if (!radio_has_peer()) {
        /* 未配对: 只等 PAIR_ACK。其它包若放行, 陌生设备就能刷新
         * s_last_rx_ms, 让状态机误判 LINKED 并停止发 pair_req。 */
        return false;
    }
    /* 一次原子比较, 避免 has_peer / get_peer 之间被解配对插队。 */
    return radio_peer_matches(mac);
}

static void on_radio(const uint8_t mac[6], const vk_hdr_t *hdr, const uint8_t *payload, void *ctx)
{
    (void)ctx;

    if (!from_peer_or_pairing(mac, hdr->type)) {
        return; /* 陌生来源: 不计链路活性, 也不处理 */
    }
    s_last_rx_ms = now_ms();

    /*
     * OTA 包直接在这里处理, 不排队。
     *
     * 原因: 一个 4 KB 块要 18 个包连发, 排队会多一层调度延迟, 而且
     * 队列满时丢包会让整块重传。OTA 处理本身很短 (memcpy 到块缓冲,
     * 满块时才写 flash), 放在 WiFi 回调里可以接受。
     * 真正耗时的 esp_ota_write 只在每块最后一个包触发一次。
     */
    if (hdr->type >= VK_PKT_OTA_BEGIN && hdr->type <= VK_PKT_OTA_ABORT) {
        if (ota_client_on_packet(hdr->type, payload, hdr->len)) {
            return;
        }
    }

    /* 心跳: 只存时间, NVS/UI 交给后台任务。 */
    if (hdr->type == VK_PKT_HEARTBEAT && payload && hdr->len >= sizeof(vk_heartbeat_t)) {
        const vk_heartbeat_t *hb = (const vk_heartbeat_t *)payload;
        s_rx_unix = hb->unix_time;
        s_rx_unix_seq++;
        return;
    }

    rx_evt_t ev = {0};
    switch (hdr->type) {
    case VK_PKT_PAIR_ACK:
        if (!payload || hdr->len < sizeof(vk_pair_ack_t)) {
            return;
        }
        {
            const vk_pair_ack_t *ack = (const vk_pair_ack_t *)payload;
            ev.kind = RX_PAIR_ACK;
            /* 旧行为保留: ACK 里的 mac 全 0 时, 用发送方 mac 兜底。 */
            const uint8_t *peer = ack->mac;
            if (!(peer[0] | peer[1] | peer[2] | peer[3] | peer[4] | peer[5])) {
                peer = mac;
            }
            memcpy(ev.mac, peer, sizeof(ev.mac));
            ev.unix_time = ack->unix_time;
        }
        break;
    case VK_PKT_BACKLIGHT:
        if (!payload || hdr->len < sizeof(vk_backlight_t)) {
            return;
        }
        ev.kind = RX_BACKLIGHT;
        ev.duty = ((const vk_backlight_t *)payload)->duty;
        break;
    case VK_PKT_IDLE_BLANK:
        if (!payload || hdr->len < sizeof(vk_idle_blank_t)) {
            return;
        }
        {
            const vk_idle_blank_t *cfg = (const vk_idle_blank_t *)payload;
            ev.kind = RX_IDLE_BLANK;
            ev.enabled = cfg->enabled;
            ev.timeout_sec = cfg->timeout_sec;
        }
        break;
    case VK_PKT_ECO:
        if (!payload || hdr->len < sizeof(vk_eco_t)) {
            return;
        }
        ev.kind = RX_ECO;
        ev.enabled = ((const vk_eco_t *)payload)->enabled;
        break;
    case VK_PKT_OSD:
        if (!payload || hdr->len < sizeof(vk_osd_t)) {
            return;
        }
        {
            const vk_osd_t *osd = (const vk_osd_t *)payload;
            ev.kind = RX_OSD;
            ev.color = osd->color;
            ev.flags = osd->flags;
            ev.len = osd->len;
            uint8_t n = osd->len > VK_OSD_TEXT_MAX ? VK_OSD_TEXT_MAX : osd->len;
            memcpy(ev.text, osd->text, n);
        }
        break;
    default:
        return;
    }

    if (xQueueSend(s_rxq, &ev, 0) != pdTRUE) {
        /* 队列满: 丢最旧的一条, 保住最新的控制包 (配对 ACK / OSD 清屏)。 */
        rx_evt_t old;
        if (xQueueReceive(s_rxq, &old, 0) == pdTRUE) {
            ESP_LOGW(TAG, "rx queue full, drop kind %d", (int)old.kind);
        }
        xQueueSend(s_rxq, &ev, 0);
    }
}

static void drain_rx(void)
{
    rx_evt_t ev;
    while (xQueueReceive(s_rxq, &ev, 0) == pdTRUE) {
        switch (ev.kind) {
        case RX_PAIR_ACK:
            handle_pair_ack(&ev);
            break;
        case RX_BACKLIGHT:
            apply_backlight(ev.duty);
            break;
        case RX_IDLE_BLANK:
            apply_idle_blank(ev.enabled != 0);
            apply_idle_timeout(ev.timeout_sec);
            break;
        case RX_ECO:
            apply_eco_radio(ev.enabled != 0);
            break;
        case RX_OSD:
            apply_osd(&ev);
            break;
        }
    }
}

/* ------------------------------------------------------------------ UI 模型 */

static vk_ui_model_t make_ui(void)
{
    vk_ui_model_t m = {0};
    m.battery = s_bat.percent;
    m.chg_full = s_bat.done && !s_bat.charging;
    m.charging = s_bat.charging && !m.chg_full;
    /* 只在充电时脉冲; 否则每 400ms 变一次模型, 白白唤醒前台。 */
    m.blink = m.charging ? (uint8_t)((now_ms() / 400) & 1u) : 0;
    m.linked = (s_link == APP_LINKED);
    m.time_valid = s_time_ok;

    time_t now = time(NULL);
    if (s_time_ok && now > 0) {
        vk_unix_to_hm((uint32_t)now, s_tz, &m.hour, &m.minute);
    }

    /* OTA 优先级最高: 升级期间屏幕上只显示进度, 避免用户以为设备卡住 */
    if (ota_client_is_active()) {
        m.mode = VK_UI_OSD;
        m.linked = 1;
        m.time_valid = 0;
        m.osd_color = vk_rgb888_to_565(0x60, 0xC4, 0x84); /* sage 绿 */
        uint8_t p = ota_client_progress();
        /* OSD 只放得下 8 个字符, "OTA 42%" 正好 7 个 */
        snprintf(m.osd_text, sizeof(m.osd_text), "OTA %u%%", (unsigned)p);
        return m;
    }

    if (s_talking) {
        m.mode = VK_UI_TALK;
    } else if (s_hold == VK_UI_YES || s_hold == VK_UI_NO) {
        m.mode = s_hold;
    } else if (s_link == APP_PAIRING) {
        m.mode = VK_UI_PAIR;
    } else if (s_link == APP_AWAY) {
        m.mode = VK_UI_AWAY;
    } else if (s_osd_on) {
        m.mode = VK_UI_OSD;
        m.osd_color = s_osd_color;
        memcpy(m.osd_text, s_osd_text, sizeof(m.osd_text));
    } else {
        m.mode = VK_UI_IDLE;
    }

    /* 没有墙上时钟时才让等待宠物动起来。 */
    if ((m.mode == VK_UI_AWAY || m.mode == VK_UI_IDLE) && !m.time_valid) {
        m.anim = (uint8_t)((now_ms() / 500) & 0xFFu);
    }
    return m;
}

static const char *link_state_name(app_link_t link)
{
    switch (link) {
    case APP_PAIRING:
        return "PAIRING";
    case APP_LINKED:
        return "LINKED";
    case APP_AWAY:
        return "AWAY";
    default:
        return "UNKNOWN";
    }
}

typedef struct {
    bool valid;
    bool enabled;
    uint32_t timeout_ms;
    bool blanked;
    bool ota_active;
    app_link_t link_state;
    bool eco_enabled;
    bool talking;
    bool osd_active;
    bool key_hold;
    const char *reason;
} sleep_diag_t;

static void log_sleep_diag_if_changed(bool ota_active)
{
    static sleep_diag_t s_prev;

    const bool enabled = idle_get_enabled();
    const uint32_t timeout_ms = idle_get_timeout_ms();
    const bool blanked = idle_is_blanked();
    const bool key_hold = (s_hold == VK_UI_YES || s_hold == VK_UI_NO);
    const char *reason = "IDLE_COUNTING";
    if (ota_active) {
        reason = "OTA_ACTIVE";
    } else if (!enabled && !s_eco) {
        reason = "AUTO_BLANK_DISABLED";
    } else if (s_talking) {
        reason = "TALKING";
    } else if (key_hold) {
        reason = "KEY_HOLD";
    } else if (s_osd_on) {
        reason = "OSD_ACTIVE";
    } else if (blanked) {
        reason = "BLANKED";
    }

    const sleep_diag_t cur = {
        .valid = true,
        .enabled = enabled,
        .timeout_ms = timeout_ms,
        .blanked = blanked,
        .ota_active = ota_active,
        .link_state = s_link,
        .eco_enabled = s_eco,
        .talking = s_talking,
        .osd_active = s_osd_on,
        .key_hold = key_hold,
        .reason = reason,
    };

    if (!s_prev.valid ||
        s_prev.enabled != cur.enabled ||
        s_prev.timeout_ms != cur.timeout_ms ||
        s_prev.blanked != cur.blanked ||
        s_prev.ota_active != cur.ota_active ||
        s_prev.link_state != cur.link_state ||
        s_prev.eco_enabled != cur.eco_enabled ||
        s_prev.talking != cur.talking ||
        s_prev.osd_active != cur.osd_active ||
        s_prev.key_hold != cur.key_hold ||
        s_prev.reason == NULL ||
        strcmp(s_prev.reason, cur.reason) != 0) {
        s_prev = cur;
        ESP_LOGI(TAG,
                 "[SLEEP] idle_diag reason=%s enabled=%d timeout_ms=%lu blanked=%d "
                 "ota_active=%d link_state=%s eco_enabled=%d talking=%d "
                 "osd_active=%d key_hold=%d",
                 cur.reason, (int)cur.enabled, (unsigned long)cur.timeout_ms,
                 (int)cur.blanked, (int)cur.ota_active,
                 link_state_name(cur.link_state), (int)cur.eco_enabled,
                 (int)cur.talking, (int)cur.osd_active, (int)cur.key_hold);
    }
}

static void publish_ui(void)
{
    vk_ui_model_t ui = make_ui();
    if (!s_ui_valid || memcmp(&ui, &s_last_ui, sizeof(ui)) != 0) {
        s_last_ui = ui;
        s_ui_valid = true;
        ui_task_post_model(&ui);
    }
}

/* ------------------------------------------------------------------ 按键 */

static void send_key(vk_key_id_t key, vk_act_t act)
{
    vk_key_t payload = {
        .key = (uint8_t)key,
        .action = (uint8_t)act,
    };
    /* UP 必须送达, 否则主机侧修饰键会一直按住。 */
    int tries = (act == VK_ACT_UP) ? 8 : 3;
    for (int i = 0; i < tries; i++) {
        if (radio_send(VK_PKT_KEY, &payload, sizeof(payload))) {
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(4));
    }
    ESP_LOGW(TAG, "key %u %s TX failed", (unsigned)key, act == VK_ACT_DOWN ? "down" : "up");
}

static void on_mic_frame(const int16_t *samples, size_t count, void *ctx)
{
    (void)ctx;
    /* 升级期间不推音频: 语音会抢 ESP-NOW 带宽, 让 OTA 重传率飙升 */
    if (ota_client_is_active()) {
        return;
    }
    radio_send_audio(samples, count);
}

static void handle_events(uint8_t ev)
{
    if (ev) {
        idle_note_activity();
    }
    if (ev & VK_EV_UNPAIR) {
        ESP_LOGW(TAG, "unpair");
        radio_clear_peer();
        s_last_rx_ms = 0; /* 否则"最近收包 ⇒ LINKED"会立刻把状态推回已连接 */
        s_link = APP_PAIRING;
        s_talking = false;
        s_hold = VK_UI_IDLE;
        s_osd_on = false;
        mic_set_streaming(false);
        return;
    }
    if (ev & VK_EV_VOICE_DOWN) {
        s_talking = true;
        radio_modem_boost();
        mic_set_streaming(true);
        send_key(VK_KEY_VOICE, VK_ACT_DOWN);
    }
    if (ev & VK_EV_VOICE_UP) {
        s_talking = false;
        mic_set_streaming(false);
        for (int i = 0; i < 15 && !radio_tx_ready(); i++) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        vTaskDelay(pdMS_TO_TICKS(8));
        for (int n = 0; n < 3; n++) {
            send_key(VK_KEY_VOICE, VK_ACT_UP);
            if (n + 1 < 3) {
                vTaskDelay(pdMS_TO_TICKS(6));
            }
        }
        radio_modem_unboost();
    }
    if (ev & VK_EV_YES_DOWN) {
        send_key(VK_KEY_YES, VK_ACT_DOWN);
        s_hold = VK_UI_YES;
    }
    if (ev & VK_EV_YES_UP) {
        send_key(VK_KEY_YES, VK_ACT_UP);
        if (s_hold == VK_UI_YES) {
            s_hold = VK_UI_IDLE;
        }
    }
    if (ev & VK_EV_NO_DOWN) {
        send_key(VK_KEY_NO, VK_ACT_DOWN);
        s_hold = VK_UI_NO;
    }
    if (ev & VK_EV_NO_UP) {
        send_key(VK_KEY_NO, VK_ACT_UP);
        if (s_hold == VK_UI_NO) {
            s_hold = VK_UI_IDLE;
        }
    }
}

/* ------------------------------------------------------------------ 主循环 */

static void app_task(void *arg)
{
    (void)arg;
    uint32_t last_pair = 0;
    uint32_t last_hb = 0;
    uint32_t last_bat = 0;

    for (;;) {
        uint32_t t = now_ms();

        drain_rx();

        /* 心跳带来的时间: 成对读取 (先值后序号), 序号没变才应用。 */
        uint32_t seq = s_rx_unix_seq;
        if (seq != s_unix_applied_seq) {
            uint32_t u = s_rx_unix;
            if (seq == s_rx_unix_seq) {
                s_unix_applied_seq = seq;
                apply_unix(u);
            }
        }

        uint8_t ev = vk_keys_feed(&s_keys, buttons_raw_mask(), t);
        if (ev) {
            handle_events(ev);
        }

        /* OTA 超时检查 (30 s 无包自动中止, 避免卡在 RECEIVING) */
        ota_client_tick(t);

        /* 说话 / 按住 Yes-No / OSD 常亮期间保持活动 (正常连接与未配对空闲不阻断自动息屏)。 */
        if (s_talking || s_osd_on || s_hold == VK_UI_YES || s_hold == VK_UI_NO) {
            idle_note_activity();
        }

        /*
         * OTA 是否在进行 —— 必须在链路判定之前算出来, 下面三处都要用。
         */
        const bool ota = ota_client_is_active();

        /* 链路状态完全由"最近一次收包时间"推导, 回调里不再写 s_link。 */
        uint32_t rx = s_last_rx_ms;
        /*
         * OTA 期间链路超时必须放宽。
         *
         * 为什么: 接收端发完一整块 (18 包) 之后要等手持端回 ACK,
         * 最长等 OTA_ACK_TIMEOUT_MS = 2000 ms。这 2000 ms 里接收端
         * **一个包都不发**, 而手持端默认 1600 ms 收不到包就判 APP_AWAY。
         * 于是每传一块就可能"掉线"一次:
         *   AWAY → 每 800 ms 发 pair_req → 挤占 ESP-NOW 发送队列
         *        → 手持端的 OTA ACK 也排不出去 → 接收端超时重传
         *        → 越传越慢 → 3 次重传耗尽 → 整次升级失败。
         * 这条链就是"发着发着 ESP-NOW 就断了"的真正原因。
         */
        uint32_t hb_timeout;
        if (ota) {
            hb_timeout = 10000u; /* 远大于接收端 2000 ms 的等 ACK 窗口 */
        } else {
            hb_timeout = s_eco ? VK_HB_TIMEOUT_ECO : VK_HB_TIMEOUT_MS;
        }
        if (rx) {
            if ((t - rx) > hb_timeout) {
                if (s_link == APP_LINKED) {
                    s_link = APP_AWAY;
                    ESP_LOGW(TAG, "link timeout");
                }
            } else if (s_link != APP_LINKED) {
                s_link = APP_LINKED;
            }
        }

        /* 未连接时持续探测 (避免 AWAY + 已存 peer 的死锁)。
         * OTA 期间不探测: pair_req/pair_ack 会与 OTA 包抢同一个发送队列。 */
        uint32_t pair_gap = s_eco ? 1500u : 800u;
        if (!ota && s_link != APP_LINKED && (t - last_pair) > pair_gap) {
            last_pair = t;
            radio_send_pair_req();
            if (!radio_has_peer()) {
                s_link = APP_PAIRING;
            }
        }

        /*
         * 升级期间必须 RF 常开:
         *   eco 的占空比唤醒会丢掉大量 OTA 包, 导致反复重传。
         */
        static bool ota_was_active;
        if (ota && s_eco) {
            eco_apply_off();
            ESP_LOGW(TAG, "eco off for OTA");
        }
        /* 升级结束 (成功重启除外) 要把用户设的 eco 偏好恢复回去,
         * 否则一次升级之后设备就一直全速跑, 电池白耗。 */
        if (!ota && ota_was_active) {
            ota_was_active = false;
            if (s_saved_eco) {
                apply_eco_radio(true);
                ESP_LOGI(TAG, "eco restored after OTA");
            }
        }
        if (ota) {
            ota_was_active = true;
        }
        /*
         * 心跳间隔: OTA 期间**保持不变**(VK_HB_MS = 400 ms), 不要为了"省带宽"
         * 降到 1 Hz。降到 1 Hz 时, 对端 1600 ms 的超时只剩 1.6 次余量,
         * 手持端写 flash 的 40 ms 里丢一次心跳就可能被判掉线。
         * 400 ms 的心跳只占 250 B/400 ms ≈ 0.6 KB/s, 相对 OTA 的 10~20 KB/s
         * 完全可以忽略, 根本没有省的必要。
         */
        uint32_t hb_ms = (s_eco && !s_talking && !ota) ? VK_HB_MS_ECO : VK_HB_MS;
        if (radio_has_peer() && (t - last_hb) > hb_ms) {
            last_hb = t;
            vk_heartbeat_t hb = {
                .battery = s_bat.percent,
                .flags = 0,
                .unix_time = 0,
            };
            if (s_bat.charging) {
                hb.flags |= VK_STAT_CHARGING;
            }
            if (s_bat.done) {
                hb.flags |= VK_STAT_CHG_DONE;
            }
            if (s_talking) {
                hb.flags |= VK_STAT_TALKING;
            }
            radio_send(VK_PKT_HEARTBEAT, &hb, sizeof(hb));
        }

        if ((t - last_bat) > 2000) {
            last_bat = t;
            s_bat = battery_hw_read();

            /* 电压回到阈值以上 → 重新武装 ULP 的低电量报警。
             * 这是"不清标记"策略的配对动作: ULP 只在 0→1 跳变时唤醒主核,
             * 主核在电量恢复后清零, 下一轮跌落才会再次报警。 */
            if (s_bat.vbat_mv >= 3450) {
                battery_hw_ulp_clear_low();
                power_rtc_state_t *st = power_state();
                if (st->low_wake_count != 0) {
                    st->low_wake_count = 0;
                }
            }
        }

        log_sleep_diag_if_changed(ota);
        publish_ui();
        vTaskDelay(pdMS_TO_TICKS(idle_is_blanked() ? APP_LOOP_BLANK_MS : APP_LOOP_MS));
    }
}

void app_core_start(void)
{
    /* 记录通道: 深度睡眠唤醒后据此决定回 BLE 还是 ESP-NOW。 */
    power_state_set_mode(POWER_MODE_ESPNOW);

    /*
     * 判断系统时间是否已经可用。
     * 冷启动时 time(NULL) 是 1970 (约 0), 只有 app_main 里的深睡恢复会把它
     * 设到一个合理值 —— 所以这里判 > 2023-11 就等价于"已从睡眠基线恢复"。
     * 标记成 approx: 后续收到接收端 unix 时会覆盖并清掉这个标记。
     */
    {
        const time_t wall = time(NULL);
        if (wall > (time_t)1700000000) {
            s_time_ok = true;
            s_time_approx = true;
            ESP_LOGI(TAG, "time usable from sleep baseline (approx) %ld", (long)wall);
        }
    }

    s_rxq = xQueueCreate(APP_RXQ_LEN, sizeof(rx_evt_t));
    if (s_rxq == NULL) {
        ESP_LOGE(TAG, "rx queue alloc failed");
        abort();
    }
    vk_keys_init(&s_keys);
    s_bat = battery_hw_read();

    radio_init(on_radio, NULL);

    s_saved_bl = backlight_get();
    s_saved_idle_en = settings_load_idle_enabled();
    s_saved_idle_ms = settings_load_idle_timeout_ms();
    s_eco = settings_load_eco();
    s_saved_eco = s_eco;
    if (s_eco) {
        radio_set_modem_sleep(true);
        idle_set_eco(true);
    }
    mic_init(on_mic_frame, NULL);

    if (radio_has_peer()) {
        s_link = APP_AWAY; /* 等接收端心跳 / 重新配对 */
        s_last_rx_ms = 0;
    }

    /* 开机首帧: 不恢复 NVS 里的旧时间 (它停在上次拔电那一刻)。 */
    vk_ui_model_t boot_ui = {
        .mode = VK_UI_OSD,
        .battery = s_bat.percent,
        .charging = s_bat.charging && !s_bat.done,
        .chg_full = s_bat.done && !s_bat.charging,
        .linked = 0,
        .time_valid = 0,
        .anim = 5,
        .osd_color = s_eco ? vk_rgb888_to_565(0x60, 0xC4, 0x84)
                           : vk_rgb888_to_565(0xEC, 0xB0, 0x48),
    };
    if (s_eco) {
        snprintf(boot_ui.osd_text, sizeof(boot_ui.osd_text), "ECO");
    } else if (radio_has_peer()) {
        boot_ui.mode = VK_UI_AWAY;
    } else {
        boot_ui.mode = VK_UI_PAIR;
    }
    s_last_ui = boot_ui;
    s_ui_valid = true;
    ui_task_post_model(&boot_ui);

    /*
     * 确认新镜像 (取消回滚)。
     *
     * 放在这里而不是 app_main 第一行: 走到这里说明 NVS 正常、radio 初始化完成、
     * 后台任务即将启动 —— 已经越过了"固件能跑起来"的最低门槛。
     * 放在 app_main 第一行等于"只要进 main 就算成功", 那时连 flash/NVS 都还没验,
     * CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE 就形同虚设。
     */
    ota_client_init();
    ota_client_confirm_boot();

    if (xTaskCreatePinnedToCore(app_task, "app", APP_TASK_STACK, NULL, APP_TASK_PRIO, NULL,
                                APP_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "app task create failed");
        abort();
    }
    ESP_LOGI(TAG, "handheld ready%s", s_eco ? " (eco)" : "");
}
