#include "vk_usb.h"

#include "audio_ring.h"
#include "ota_relay.h"
#include "radio.h"
#include "usb_descriptors.h"
#include "vk_protocol.h"

#include "tusb.h"
#include "class/audio/audio_device.h"
#include "esp_log.h"
#include "esp_private/usb_phy.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

#include <stdlib.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

static const char *TAG = "usb";

/* ============================ NVS 写门禁 ============================
 *
 * OTA 期间一律不允许写 NVS。
 *
 * nvs_commit 会擦 flash 页，擦页时 cache 与中断被禁用；只要超过
 * CONFIG_ESP_INT_WDT_TIMEOUT_MS(300 ms) 就是 INT_WDT panic + 重启 ——
 * 表现正是"升级途中接收端自己重启"。
 *
 * 之前只挡住了 peer 保存（radio.c）和授时（本文件 T 命令）。可是
 * web 在升级页面上照样能发 B / I / E / K 这些配置命令（旧标签页、状态轮询、
 * 用户手滑都算），每一次都会擦一页。所以改成**统一脏位 + 延后落盘**：
 *   · OTA 期间只置脏位，值本身已经保存在 RAM（s_bl_duty 等），功能立即生效；
 *   · 会话结束由 app_task 周期性调 vk_usb_nvs_flush() 补写一次。
 */
#define VK_CFG_BL     0x01u
#define VK_CFG_IDLE   0x02u
#define VK_CFG_ECO    0x04u
#define VK_CFG_KEYMAP 0x08u
#define VK_CFG_TIME   0x10u
static volatile uint8_t s_cfg_dirty;
static volatile uint32_t s_cfg_time_pending;

static void keymap_nvs_save(const vk_hid_map_t *map);

/* 从 CDC 命令回调里"顺手发一包"时不能等名额：那是 USB 任务上下文 */
static bool s_in_cdc_cb;
static uint32_t radio_tx_wait(void)
{
    return s_in_cdc_cb ? 0u : 60u;
}

static bool nvs_write_allowed(void)
{
    return !ota_relay_active();
}

static usb_phy_handle_t s_phy;
static SemaphoreHandle_t s_hid_mu;

/* ======================= CDC 出站队列（单写者 TX 任务） =======================
 * 契约：docs/OTA_STABILITY_CONTRACT.md §3。
 *
 * 为什么必须是队列，而不是"抢锁直接写"：
 *   · 旧实现拿 50 ms 互斥锁，抢不到就整帧丢掉。抢锁的对手恰好是每块都会刷的
 *     文本日志，所以 OTA 的 ACK/STAT 有两种死法：被锁挡掉整帧丢、或被文本插进
 *     半帧。两种都表现为"Web 干等到 ACK 超时"，而接收端认为自己已经回过了。
 *   · tud_cdc_write 在宿主没及时取走时是短写（TX FIFO 只有 256 B），边写边等
 *     要占着锁 20 ms —— 持锁期间所有日志都在排队，越堵越糟。
 *
 * 现在的模型：
 *   唯一写入者 = cdc_tx_task。生产者（usb/ota/app 任务）只做一次 µs 级入队：
 *   OTA 通道 4 槽 × 128 B，TEXT 通道 8 槽 × 64 B；出队时 OTA 恒优先于 TEXT。
 *   记录是"先拷贝出队、再写 FIFO"，所以一帧在写的过程中不可能被改写或拆散 ——
 *   半帧在这条路径上不可达。文本可以拆成多条记录（它本来就是按行重组的），
 *   二进制帧一条记录一帧，超长整帧拒绝而不是截断。
 *
 * RAM 代价（接收端无 PSRAM，DIRAM 已用 ~117 KB / 341 KB）：
 *   OTA 槽 4×128 + len 4×2      =  520 B
 *   TEXT 槽 8×64 + len 8×1      =  520 B
 *   环下标 6×1 + 统计 20 + 杂项 20 =   46 B
 *   小计（静态）：               = 1086 B
 *   cdc_tx_task 栈              = 3072 B
 *   TCB（xTaskCreate 内部堆）     ≈  600 B
 *   ----------------------------------------
 *   合计 ≈ 4.7 KB，占 DIRAM ≈ 1.4%。想再省就砍 TEXT 槽（日志可丢），
 *   OTA 槽不要再减：4 槽 = 允许 3 帧在途（ACK/STAT 突发）加一帧正在写。
 */
#define VK_CDC_OTA_SLOTS      4u    /* OTA 帧槽数：不可静默丢，宁少勿滥 */
#define VK_CDC_OTA_SLOT_BYTES 128u  /* ≥ ACK(10) / STAT(16+扩展≈80) 的整帧长 */
#define VK_CDC_TXT_SLOTS      8u    /* 文本日志槽：可丢，够吸收突发即可 */
#define VK_CDC_TXT_SLOT_BYTES 64u
/* 生产者拿槽位的绝对上限：OTA 给 20 ms（≈ 一个 USB 帧时间 + 余量）。 */
#define VK_CDC_OTA_WAIT_MS        20u
/* 文本也给 1 个 tick：命令回执（S= / K= / B=）本身走这条通道，0 等待会让一次
 * 锁碰撞就吃掉一整行回执，web 端 readUntil 只能等到超时。1 ms 有界、够用。 */
#define VK_CDC_TXT_WAIT_MS        1u
/* 一条记录写进 TinyUSB FIFO 的绝对预算。二进制帧给足（宿主慢不能丢帧），
 * 文本给 50 ms（丢了只是少一行日志）。 */
#define VK_CDC_OTA_WRITE_MS       250u
#define VK_CDC_TXT_WRITE_MS       50u
/* 一次文本调用最多占几个槽：vk_usb_cdc_printf 的 buf 是 192 B → 3 槽。 */
#define VK_CDC_TXT_MAX_RECORDS    4u
/* 未 mounted / 队列满的告警节流：UART 日志自己也会抢 CPU，别刷成雪崩。 */
#define VK_CDC_LOG_MIN_GAP_MS     1000u

static SemaphoreHandle_t s_cdc_tx_mu; /* 只保护两个槽环，持锁时间 = 一次 memcpy */
static uint8_t s_cdc_ota_buf[VK_CDC_OTA_SLOTS][VK_CDC_OTA_SLOT_BYTES];
static uint16_t s_cdc_ota_len[VK_CDC_OTA_SLOTS];
static uint8_t s_cdc_ota_head, s_cdc_ota_tail, s_cdc_ota_count;
static uint8_t s_cdc_txt_buf[VK_CDC_TXT_SLOTS][VK_CDC_TXT_SLOT_BYTES];
static uint8_t s_cdc_txt_len[VK_CDC_TXT_SLOTS];
static uint8_t s_cdc_txt_head, s_cdc_txt_tail, s_cdc_txt_count;
static TaskHandle_t s_cdc_tx_task;
static vk_cdc_tx_stats_t s_cdc_stats;
static uint32_t s_cdc_log_ms;      /* 上一次告警的时间戳（节流用） */
static uint32_t s_cdc_ota_dropped; /* 细分计数：只进日志，不进契约结构体 */
static uint32_t s_cdc_txt_dropped;
static uint32_t s_unix;
static bool s_time_from_host; /* CDC T this USB session — NVS restore is not wall clock */
static uint8_t s_bl_duty = VK_BL_DEFAULT;
static uint8_t s_idle_blank = 1; /* default on — opt out via CDC I 0 / keymap */
static uint8_t s_eco_radio; /* default off — opt in via CDC E 1 / keymap */
static uint8_t s_hh_battery;
static uint8_t s_hh_flags;
static uint32_t s_hh_last_ms;
static bool s_hh_seen;
static bool s_mute[CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX + 1];
static uint16_t s_volume[CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX + 1];
static uint32_t s_samp_freq = CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE;
static uint8_t s_clk_valid = 1;
static audio_control_range_4_n_t(1) s_sample_freq_rng;
static int16_t s_audio_buf[(CFG_TUD_AUDIO_EP_SZ_IN - 2) / 2];
/* Host selected alt 1 on the audio streaming interface (see tud_audio_set_itf_cb). */
static volatile bool s_audio_streaming;

/* Audio path diagnostics, readable over CDC with "A?" — they answer the only
 * question that matters when the host records silence: did PCM arrive from the
 * handheld, did it survive the live gate, and did it reach the UAC FIFO. */
/* Written from app_task (handle_audio) and from the USB task (audio_pump),
 * read from the USB task only. Aligned 32-bit accesses are atomic on this core,
 * so a query can only ever see a slightly stale delta, never a torn value. */
static volatile uint32_t s_stat_pkts;
static volatile uint32_t s_stat_samples;
static volatile uint32_t s_stat_drops;
static volatile uint32_t s_stat_uac_bytes;
static volatile int32_t s_stat_peak;     /* peak of PCM received from the handheld */
static volatile int32_t s_stat_out_peak; /* peak of PCM actually written to the UAC FIFO */
static uint32_t s_stat_q_pkts, s_stat_q_samples, s_stat_q_drops, s_stat_q_uac_bytes;

static void bl_nvs_save(uint8_t duty)
{
    if (!nvs_write_allowed()) {
        s_cfg_dirty |= VK_CFG_BL;
        ESP_LOGW(TAG, "backlight nvs save deferred (OTA in progress)");
        return;
    }
    s_cfg_dirty &= (uint8_t)~VK_CFG_BL;
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, "bl", duty);
    nvs_commit(h);
    nvs_close(h);
}

static void bl_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t duty = VK_BL_DEFAULT;
    if (nvs_get_u8(h, "bl", &duty) == ESP_OK) {
        s_bl_duty = duty;
    }
    nvs_close(h);
}

static bool bl_send(uint8_t duty)
{
    vk_backlight_t bl = {.duty = duty};
    /* CTRL: 这类包是"用户可见的状态同步", 可以等名额, 但不该与 OTA 抢； */
    return rx_radio_send_prio(VK_PKT_BACKLIGHT, &bl, sizeof(bl), RX_TX_PRIO_CTRL, radio_tx_wait());
}

static void idle_nvs_save(uint8_t enabled)
{
    if (!nvs_write_allowed()) {
        s_cfg_dirty |= VK_CFG_IDLE;
        ESP_LOGW(TAG, "idle nvs save deferred (OTA in progress)");
        return;
    }
    s_cfg_dirty &= (uint8_t)~VK_CFG_IDLE;
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, "idle", enabled ? 1u : 0u);
    nvs_commit(h);
    nvs_close(h);
}

static void idle_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t v = 0;
    if (nvs_get_u8(h, "idle", &v) == ESP_OK) {
        s_idle_blank = v ? 1u : 0u;
    }
    nvs_close(h);
}

static bool idle_send(uint8_t enabled)
{
    vk_idle_blank_t cfg = {
        .enabled = enabled ? 1u : 0u,
        .timeout_sec = 0, /* handheld default 20s */
    };
    return rx_radio_send_prio(VK_PKT_IDLE_BLANK, &cfg, sizeof(cfg), RX_TX_PRIO_CTRL, radio_tx_wait());
}

static void parse_idle_cmd(char *rest)
{
    while (*rest == ' ' || *rest == '\t' || *rest == '=') {
        rest++;
    }
    if (*rest == '?' || *rest == 0) {
        vk_usb_cdc_printf("I=%u\r\n", (unsigned)s_idle_blank);
        return;
    }
    int on = -1;
    if (*rest == '1' || *rest == 'y' || *rest == 'Y') {
        on = 1;
    } else if (*rest == '0' || *rest == 'n' || *rest == 'N') {
        on = 0;
    } else if (strncmp(rest, "on", 2) == 0) {
        on = 1;
    } else if (strncmp(rest, "off", 3) == 0) {
        on = 0;
    }
    if (on < 0) {
        vk_usb_cdc_printf("I? | I 0|1 | I on|off\r\n");
        return;
    }
    s_idle_blank = (uint8_t)on;
    idle_nvs_save(s_idle_blank);
    bool sent = idle_send(s_idle_blank);
    vk_usb_cdc_printf("I ok%s\r\n", sent ? "" : " (no peer)");
    vk_usb_cdc_printf("I=%u\r\n", (unsigned)s_idle_blank);
}

static void eco_nvs_save(uint8_t enabled)
{
    if (!nvs_write_allowed()) {
        s_cfg_dirty |= VK_CFG_ECO;
        ESP_LOGW(TAG, "eco nvs save deferred (OTA in progress)");
        return;
    }
    s_cfg_dirty &= (uint8_t)~VK_CFG_ECO;
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, "eco", enabled ? 1u : 0u);
    nvs_commit(h);
    nvs_close(h);
}

static void eco_nvs_load(void)
{
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t v = 0;
    if (nvs_get_u8(h, "eco", &v) == ESP_OK) {
        s_eco_radio = v ? 1u : 0u;
    }
    nvs_close(h);
}

static bool eco_send(uint8_t enabled)
{
    vk_eco_t cfg = {
        .enabled = enabled ? 1u : 0u,
    };
    return rx_radio_send_prio(VK_PKT_ECO, &cfg, sizeof(cfg), RX_TX_PRIO_CTRL, radio_tx_wait());
}

static void parse_eco_cmd(char *rest)
{
    while (*rest == ' ' || *rest == '\t' || *rest == '=') {
        rest++;
    }
    if (*rest == '?' || *rest == 0) {
        vk_usb_cdc_printf("E=%u\r\n", (unsigned)s_eco_radio);
        return;
    }
    int on = -1;
    if (*rest == '1' || *rest == 'y' || *rest == 'Y') {
        on = 1;
    } else if (*rest == '0' || *rest == 'n' || *rest == 'N') {
        on = 0;
    } else if (strncmp(rest, "on", 2) == 0) {
        on = 1;
    } else if (strncmp(rest, "off", 3) == 0) {
        on = 0;
    }
    if (on < 0) {
        vk_usb_cdc_printf("E? | E 0|1 | E on|off\r\n");
        return;
    }
    s_eco_radio = (uint8_t)on;
    eco_nvs_save(s_eco_radio);
    bool sent = eco_send(s_eco_radio);
    vk_usb_cdc_printf("E ok%s\r\n", sent ? "" : " (no peer)");
    vk_usb_cdc_printf("E=%u\r\n", (unsigned)s_eco_radio);
}

static bool osd_send(const vk_osd_t *osd)
{
    return rx_radio_send_prio(VK_PKT_OSD, osd, sizeof(*osd), RX_TX_PRIO_CTRL, radio_tx_wait());
}

static void parse_osd_cmd(char *rest)
{
    while (*rest == ' ' || *rest == '\t') {
        rest++;
    }
    if (*rest == '!') {
        vk_osd_t osd = {.flags = VK_OSD_FLAG_CLEAR, .len = 0};
        bool sent = osd_send(&osd);
        vk_usb_cdc_printf("O cleared%s\r\n", sent ? "" : " (no peer)");
        return;
    }
    if (*rest != '#') {
        vk_usb_cdc_printf("O #RRGGBB WORD | O!\r\n");
        return;
    }
    rest++;
    if (strlen(rest) < 6) {
        vk_usb_cdc_printf("O err color\r\n");
        return;
    }
    char hex[7];
    memcpy(hex, rest, 6);
    hex[6] = 0;
    for (int i = 0; i < 6; i++) {
        char c = hex[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) {
            vk_usb_cdc_printf("O err color\r\n");
            return;
        }
    }
    unsigned long rgb = strtoul(hex, NULL, 16);
    uint8_t r = (uint8_t)((rgb >> 16) & 0xFFu);
    uint8_t g = (uint8_t)((rgb >> 8) & 0xFFu);
    uint8_t b = (uint8_t)(rgb & 0xFFu);
    rest += 6;
    while (*rest == ' ' || *rest == '\t') {
        rest++;
    }
    if (*rest == 0) {
        vk_usb_cdc_printf("O err word\r\n");
        return;
    }
    vk_osd_t osd = {0};
    osd.color = vk_rgb888_to_565(r, g, b);
    char tmp[VK_OSD_TEXT_MAX + 1];
    osd.len = vk_osd_sanitize(tmp, sizeof(tmp), rest);
    if (osd.len == 0) {
        vk_usb_cdc_printf("O err word\r\n");
        return;
    }
    memcpy(osd.text, tmp, VK_OSD_TEXT_MAX);
    bool sent = osd_send(&osd);
    vk_usb_cdc_printf("O ok %s%s\r\n", osd.text, sent ? "" : " (no peer)");
}

static void audio_pump(void);

static void usb_task(void *arg)
{
    (void)arg;
    while (true) {
        /* tud_task() blocks forever waiting for a USB event, so the audio feed
         * would only run when something happened on the bus — at stream start
         * the class arms a zero-length ISO transfer, and if the FIFO is empty
         * that can leave us waiting with nothing to do. Bounded 1 ms wait keeps
         * the feed on a real timebase instead of on bus events. */
        tud_task_ext(1, false);
        /* Keep the UAC TX FIFO topped up: TinyUSB 0.19+ has no pre_load hook,
         * so the PCM feed has to be driven from here (task context). */
        audio_pump();
    }
}

static void phy_init(void)
{
    usb_phy_config_t cfg = {
        .controller = USB_PHY_CTRL_OTG,
        .target = USB_PHY_TARGET_INT,
        .otg_mode = USB_OTG_MODE_DEVICE,
        .otg_speed = USB_PHY_SPEED_FULL,
    };
    ESP_ERROR_CHECK(usb_new_phy(&cfg, &s_phy));
}

static void time_nvs_save(uint32_t unix_time)
{
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u32(h, "unix", unix_time);
    nvs_commit(h);
    nvs_close(h);
}

static bool time_nvs_load(uint32_t *out)
{
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_get_u32(h, "unix", out);
    nvs_close(h);
    return err == ESP_OK && vk_unix_is_valid(*out);
}

/*
 * 把 OTA 期间被推迟的 NVS 写补上。
 * 由 app_task 周期性调用（OTA 进行中调用是安全的 no-op）。
 * 每一项都走各自带门禁的 save 函数，因此不会在这里绕开门禁。
 */
void vk_usb_nvs_flush(void)
{
    if (s_cfg_dirty == 0) {
        return;
    }
    if (ota_relay_active()) {
        return; /* 还在升级：继续推迟 */
    }
    if (s_cfg_dirty & VK_CFG_TIME) {
        time_nvs_save(s_cfg_time_pending);
        s_cfg_dirty &= (uint8_t)~VK_CFG_TIME;
        ESP_LOGI(TAG, "deferred time save %lu", (unsigned long)s_cfg_time_pending);
    }
    if (s_cfg_dirty & VK_CFG_BL) {
        bl_nvs_save(s_bl_duty);
    }
    if (s_cfg_dirty & VK_CFG_IDLE) {
        idle_nvs_save(s_idle_blank);
    }
    if (s_cfg_dirty & VK_CFG_ECO) {
        eco_nvs_save(s_eco_radio);
    }
    if (s_cfg_dirty & VK_CFG_KEYMAP) {
        keymap_nvs_save(vk_hid_map_get());
    }
}

void vk_usb_set_unix_time(uint32_t unix_time)
{
    if (!vk_unix_is_valid(unix_time)) {
        return;
    }
    s_unix = unix_time;
    s_time_from_host = true;
    struct timeval tv = {.tv_sec = (time_t)unix_time, .tv_usec = 0};
    settimeofday(&tv, NULL);
    /*
     * OTA 期间不写 NVS。
     *
     * nvs_commit 会擦 flash 页，擦页时 cache 与中断被禁用；一旦超过
     * CONFIG_ESP_INT_WDT_TIMEOUT_MS(300 ms) 就是 INT_WDT panic + 重启。
     * web 在升级流程里每次连接都会推一次 T，正好落在 OTA 的时间窗里，
     * 这是"升级中接收端重启"最容易被忽略的一条路径。
     * 落盘只是为了让掉电后时间不丢，推迟到会话结束完全无损。
     */
    if (!nvs_write_allowed()) {
        s_cfg_time_pending = unix_time;
        s_cfg_dirty |= VK_CFG_TIME;
        ESP_LOGW(TAG, "time nvs save deferred (OTA in progress)");
        return;
    }
    s_cfg_dirty &= (uint8_t)~VK_CFG_TIME;
    time_nvs_save(unix_time);
}

uint32_t vk_usb_unix_time(void)
{
    if (!s_time_from_host) {
        return 0;
    }
    time_t now = time(NULL);
    if (now > 0 && vk_unix_is_valid((uint32_t)now)) {
        return (uint32_t)now;
    }
    return s_unix;
}

void vk_usb_push_backlight(void)
{
    if (!rx_radio_has_peer()) {
        return;
    }
    bl_send(s_bl_duty);
}

void vk_usb_push_idle(void)
{
    if (!rx_radio_has_peer()) {
        return;
    }
    (void)idle_send(s_idle_blank);
}

void vk_usb_push_eco(void)
{
    if (!rx_radio_has_peer()) {
        return;
    }
    (void)eco_send(s_eco_radio);
}

void vk_usb_hh_update(uint8_t battery, uint8_t flags)
{
    s_hh_battery = battery;
    s_hh_flags = flags;
    s_hh_last_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    s_hh_seen = true;
}

void vk_usb_hh_tick(uint32_t now_ms)
{
    if (!s_hh_seen) {
        return;
    }
    /*
     * OTA 期间放宽在线判定。
     *
     * 手持端写 flash 时 (每块 20~40 ms) WiFi 中断会被短暂禁用, 心跳可能顺延;
     * 加上 OTA 本身占满 ESP-NOW 发送队列, 心跳偶尔排不出去。
     * 用默认 1600 ms 判的话, web 会在升级途中闪一下"断开",
     * 用户以为失败了 —— 实际上传输还在正常进行。
     *
     * 放宽到 10 s 不会掩盖真正掉线: 手持端侧有自己的 30 s OTA 超时,
     * 而且 OTA 包本身就在刷新 s_hh_last_ms。
     */
    const uint32_t timeout = ota_relay_active() ? 10000u : VK_HB_TIMEOUT_MS;
    if ((now_ms - s_hh_last_ms) > timeout) {
        s_hh_seen = false;
    }
}

bool vk_usb_hh_linked(void)
{
    return s_hh_seen && rx_radio_has_peer();
}

void vk_usb_push_time(void)
{
    if (!rx_radio_has_peer()) {
        return;
    }
    uint32_t now = vk_usb_unix_time();
    if (!vk_unix_is_valid(now)) {
        return;
    }
    vk_heartbeat_t hb = {
        .battery = s_hh_battery,
        .flags = s_hh_flags,
        .unix_time = now,
    };
    /* 授时是链路恢复的关键（手持端没时钟会一直显示等待），给 CTRL 优先级 */
    if (rx_radio_send_prio(VK_PKT_HEARTBEAT, &hb, sizeof(hb), RX_TX_PRIO_CTRL, radio_tx_wait())) {
        ESP_LOGI(TAG, "push time %lu → handheld", (unsigned long)now);
    }
}

/* ---- audio path diagnostics (CDC "A?") ---------------------------------- */

void vk_usb_audio_stat_rx(const int16_t *samples, size_t count)
{
    s_stat_pkts++;
    s_stat_samples += (uint32_t)count;
    if (samples) {
        for (size_t i = 0; i < count; i++) {
            int32_t a = samples[i] < 0 ? -(int32_t)samples[i] : (int32_t)samples[i];
            if (a > s_stat_peak) {
                s_stat_peak = a;
            }
        }
    }
}

void vk_usb_audio_stat_drop(void)
{
    s_stat_drops++;
}

static void cdc_print_audio_stats(void)
{
    /* Deltas since the previous A? — press Voice, wait, query, compare. */
    uint32_t pkts = s_stat_pkts - s_stat_q_pkts;
    uint32_t smp = s_stat_samples - s_stat_q_samples;
    uint32_t drop = s_stat_drops - s_stat_q_drops;
    uint32_t uac = s_stat_uac_bytes - s_stat_q_uac_bytes;
    int32_t peak = s_stat_peak; /* running max, reset by this query */
    uint16_t fill = 0;
    tu_fifo_t *ff = tud_audio_n_get_ep_in_ff(0);
    if (ff) {
        fill = tu_fifo_count(ff);
    }
    int32_t opeak = s_stat_out_peak;
    vk_usb_cdc_printf("A=pkts=%lu smp=%lu peak=%ld opeak=%ld drop=%lu uac=%lu fill=%u alt=%u\r\n",
                      (unsigned long)pkts, (unsigned long)smp, (long)peak, (long)opeak,
                      (unsigned long)drop, (unsigned long)uac, (unsigned)fill,
                      s_audio_streaming ? 1u : 0u);
    s_stat_q_pkts = s_stat_pkts;
    s_stat_q_samples = s_stat_samples;
    s_stat_q_drops = s_stat_drops;
    s_stat_q_uac_bytes = s_stat_uac_bytes;
    s_stat_peak = 0;
    s_stat_out_peak = 0;
}

static bool hh_linked(void)
{
    return vk_usb_hh_linked();
}

void vk_usb_format_time(uint32_t unix_time, char *out, size_t out_len)
{
    if (out == NULL || out_len == 0) {
        return;
    }
    if (unix_time == 0) {
        snprintf(out, out_len, "n/a");
        return;
    }
    /* 设备侧显示用北京时间 (UTC+8)。不依赖 TZ 环境变量：直接把偏移加到
     * 时间戳上再用 gmtime_r 分解，避免改全局时区影响其它日志。 */
    const time_t t = (time_t)unix_time + 8 * 3600;
    struct tm tm;
    if (gmtime_r(&t, &tm) == NULL) {
        snprintf(out, out_len, "%lu", (unsigned long)unix_time);
        return;
    }
    if (strftime(out, out_len, "%Y-%m-%d %H:%M:%S", &tm) == 0) {
        snprintf(out, out_len, "%lu", (unsigned long)unix_time);
    }
}

static void cdc_print_status(void)
{
    /* S=linked,bat,flags,time(北京时间 UTC+8)
     *   linked: 1=手持端在线  0=离线
     *   bat   : 手持端电池百分比
     *   flags : 十六进制位图: 0x01=充电中 0x02=充电完成 0x04=语音按住
     *   time  : 北京时间 YYYY-MM-DD HH:MM:SS (未授时输出 n/a)
     * 例: S=1,53,00,2026-12-19 10:06:07 */
    char ts[24];
    vk_usb_format_time(vk_usb_unix_time(), ts, sizeof(ts));
    vk_usb_cdc_printf("S=%u,%u,%02X,%s\r\n",
                      hh_linked() ? 1u : 0u,
                      (unsigned)s_hh_battery,
                      (unsigned)s_hh_flags,
                      ts);
}

void vk_usb_cdc_printf(const char *fmt, ...)
{
    char buf[192];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if (n > (int)sizeof(buf) - 1) {
        n = (int)sizeof(buf) - 1; /* vsnprintf reports the untruncated length */
    }
    vk_usb_cdc_write(buf, (size_t)n);
}

/* ---- CDC 出站：入队侧 -------------------------------------------------- */

static bool cdc_log_allowed(void)
{
    /* 无符号减法自带回绕处理：esp_timer_get_time() 每 49.7 天回绕一次也成立 */
    const uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
    if ((uint32_t)(now - s_cdc_log_ms) < VK_CDC_LOG_MIN_GAP_MS) {
        return false;
    }
    s_cdc_log_ms = now;
    return true;
}

static void cdc_tx_kick(void)
{
    if (s_cdc_tx_task != NULL) {
        xTaskNotifyGive(s_cdc_tx_task);
    }
}

/* 槽环的入队：拿锁 → 有空槽就拷一条记录 → 放锁。超时返回 false（调用者已计数）。 */
static bool cdc_push(vk_cdc_chan_t ch, const uint8_t *p, size_t len, uint32_t wait_ms)
{
    if (s_cdc_tx_mu == NULL || p == NULL || len == 0) {
        return false;
    }
    const int64_t deadline = esp_timer_get_time() + (int64_t)wait_ms * 1000;
    for (;;) {
        uint32_t left_ms = 0;
        const int64_t left_us = deadline - esp_timer_get_time();
        if (left_us > 0) {
            left_ms = (uint32_t)(left_us / 1000);
            if (left_ms == 0) {
                left_ms = 1; /* 还剩 <1 ms：按一个 tick 试，不忙等 */
            }
        }
        const bool got = (xSemaphoreTake(s_cdc_tx_mu, pdMS_TO_TICKS(left_ms)) == pdTRUE);
        if (!got) {
            s_cdc_stats.lock_timeouts++;
            return false;
        }
        bool pushed = false;
        if (ch == VK_CDC_CH_OTA) {
            if (len <= VK_CDC_OTA_SLOT_BYTES && s_cdc_ota_count < VK_CDC_OTA_SLOTS) {
                const uint8_t i = s_cdc_ota_head;
                memcpy(s_cdc_ota_buf[i], p, len); /* 锁内只有这一次拷贝（≤128 B） */
                s_cdc_ota_len[i] = (uint16_t)len;
                s_cdc_ota_head = (uint8_t)((i + 1u) % VK_CDC_OTA_SLOTS);
                s_cdc_ota_count++;
                s_cdc_stats.queued++;
                pushed = true;
            }
        } else {
            if (len <= VK_CDC_TXT_SLOT_BYTES && s_cdc_txt_count < VK_CDC_TXT_SLOTS) {
                const uint8_t i = s_cdc_txt_head;
                memcpy(s_cdc_txt_buf[i], p, len);
                s_cdc_txt_len[i] = (uint8_t)len;
                s_cdc_txt_head = (uint8_t)((i + 1u) % VK_CDC_TXT_SLOTS);
                s_cdc_txt_count++;
                s_cdc_stats.queued++;
                pushed = true;
            }
        }
        xSemaphoreGive(s_cdc_tx_mu);
        if (pushed) {
            cdc_tx_kick();
            return true;
        }
        /* 槽环满：还有预算就放掉锁睡 1 ms 再来（让 TX 任务把队列抽走） */
        if (esp_timer_get_time() >= deadline) {
            s_cdc_stats.lock_timeouts++;
            return false;
        }
        vTaskDelay(1);
    }
}

/* 契约入口：二进制帧。整帧进、整帧出；超长帧拒绝（绝不截断成半帧）。 */
bool vk_usb_cdc_send_frame(const void *data, size_t len, uint32_t timeout_ms)
{
    if (data == NULL || len == 0) {
        return false;
    }
    if (len > VK_CDC_OTA_SLOT_BYTES) {
        s_cdc_stats.dropped++;
        s_cdc_ota_dropped++;
        ESP_LOGE(TAG, "cdc ota frame %u B > slot %u — refused whole", (unsigned)len,
                 (unsigned)VK_CDC_OTA_SLOT_BYTES);
        return false;
    }
    if (!tud_mounted()) {
        /* USB 没 mounted：入队视为丢弃（计数），不阻塞 —— 宿主收不到，等也没意义 */
        s_cdc_stats.dropped++;
        s_cdc_ota_dropped++;
        if (cdc_log_allowed()) {
            ESP_LOGW(TAG, "cdc ota frame dropped (unmounted) ota_drop=%lu", (unsigned long)s_cdc_ota_dropped);
        }
        return false;
    }
    /* 硬上限：任何调用者（含 CDC 回调上下文）最多等 VK_CDC_OTA_WAIT_MS */
    uint32_t wait = timeout_ms;
    if (wait > VK_CDC_OTA_WAIT_MS) {
        wait = VK_CDC_OTA_WAIT_MS;
    }
    if (s_in_cdc_cb) {
        wait = 0; /* usb 任务上下文：多等 1 ms 都可能让 UAC 麦克风断流 */
    }
    if (cdc_push(VK_CDC_CH_OTA, (const uint8_t *)data, len, wait)) {
        return true;
    }
    s_cdc_stats.dropped++;
    s_cdc_ota_dropped++;
    if (cdc_log_allowed()) {
        ESP_LOGW(TAG, "cdc ota frame dropped (%u B, queue full) ota_drop=%lu", (unsigned)len,
                 (unsigned long)s_cdc_ota_dropped);
    }
    return false;
}

/* 文本侧：可丢。长文本按槽长拆成多条记录（文本按行重组，拆开无害）。 */
static void cdc_enqueue_text(const uint8_t *p, size_t len)
{
    if (!tud_mounted()) {
        s_cdc_stats.dropped++;
        s_cdc_txt_dropped++;
        return;
    }
    size_t off = 0;
    uint8_t recs = 0;
    while (off < len && recs < VK_CDC_TXT_MAX_RECORDS) {
        const size_t n = (len - off > VK_CDC_TXT_SLOT_BYTES) ? VK_CDC_TXT_SLOT_BYTES : (len - off);
        if (!cdc_push(VK_CDC_CH_TEXT, p + off, n, VK_CDC_TXT_WAIT_MS)) {
            break; /* 队列满：剩下的丢掉（这一行可能不完整，web 按前缀解析不会误判） */
        }
        off += n;
        recs++;
    }
    if (off < len) {
        s_cdc_stats.dropped++;
        s_cdc_txt_dropped++;
        if (cdc_log_allowed()) {
            ESP_LOGW(TAG, "cdc text dropped (%u/%u B) txt_drop=%lu", (unsigned)off, (unsigned)len,
                     (unsigned long)s_cdc_txt_dropped);
        }
    }
}

void vk_usb_cdc_write(const void *data, size_t len)
{
    if (data == NULL || len == 0) {
        return;
    }
    const uint8_t *p = (const uint8_t *)data;
    /* 兼容口：ota_relay 的 uart_send() 历史上直接用这个函数发二进制帧。
     * 那里应该改调 vk_usb_cdc_send_frame()（A2 负责）；在它改完之前，命中
     * 0xA5 0x5A 的写入继续走 OTA 通道（有界等待、不可静默丢），绝不进文本通道 ——
     * 否则 ACK/STAT 就变回"可丢"，契约 §3 白改。 */
    if (len >= 7u && p[0] == OTA_UART_SOF0 && p[1] == OTA_UART_SOF1) {
        (void)vk_usb_cdc_send_frame(p, len, VK_CDC_OTA_WAIT_MS);
        return;
    }
    cdc_enqueue_text(p, len);
}

void vk_usb_cdc_tx_stats(vk_cdc_tx_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = s_cdc_stats; /* 每个字段自身 32 位原子：snapshot 可能落后一拍，展示够用 */
}

/* ---- CDC 出站：TX 任务侧 ------------------------------------------------ */

/* 一条记录写进 TinyUSB FIFO。返回已写字节数；< len 表示宿主这一拍没取走。 */
static size_t cdc_write_blocking(const uint8_t *p, size_t len, uint32_t budget_ms)
{
    const int64_t deadline = esp_timer_get_time() + (int64_t)budget_ms * 1000;
    size_t off = 0;
    while (off < len) {
        if (!tud_mounted()) {
            break;
        }
        if (tud_cdc_write_available() > 0) {
            const uint32_t n = tud_cdc_write(p + off, (uint32_t)(len - off));
            if (n > 0) {
                off += n;
                tud_cdc_write_flush();
                continue;
            }
        }
        if (esp_timer_get_time() >= deadline) {
            break;
        }
        tud_cdc_write_flush();
        vTaskDelay(1); /* 宿主一拍没取走就等一个 tick，不忙等 */
    }
    return off;
}

static bool cdc_pop(vk_cdc_chan_t ch, uint8_t *out, size_t cap, size_t *len)
{
    bool ok = false;
    if (s_cdc_tx_mu == NULL ||
        xSemaphoreTake(s_cdc_tx_mu, portMAX_DELAY) != pdTRUE) {
        return false;
    }
    if (ch == VK_CDC_CH_OTA && s_cdc_ota_count) {
        const uint8_t i = s_cdc_ota_tail;
        *len = s_cdc_ota_len[i];
        if (*len <= cap) {
            memcpy(out, s_cdc_ota_buf[i], *len); /* 出队即拷贝：写的时候槽可以被复用 */
            ok = true;
        }
        s_cdc_ota_tail = (uint8_t)((i + 1u) % VK_CDC_OTA_SLOTS);
        s_cdc_ota_count--;
    } else if (ch == VK_CDC_CH_TEXT && s_cdc_txt_count) {
        const uint8_t i = s_cdc_txt_tail;
        *len = s_cdc_txt_len[i];
        if (*len <= cap) {
            memcpy(out, s_cdc_txt_buf[i], *len);
            ok = true;
        }
        s_cdc_txt_tail = (uint8_t)((i + 1u) % VK_CDC_TXT_SLOTS);
        s_cdc_txt_count--;
    }
    xSemaphoreGive(s_cdc_tx_mu);
    return ok;
}

/* 断链/未 mounted 时把残留记录整批清掉并计数：宿主要么不在，要么重新枚举过了，
 * 旧帧发出去只会混淆下一根线的解析。 */
static void cdc_tx_drop_all(void)
{
    if (s_cdc_tx_mu == NULL ||
        xSemaphoreTake(s_cdc_tx_mu, portMAX_DELAY) != pdTRUE) {
        return;
    }
    const uint32_t n = (uint32_t)s_cdc_ota_count + (uint32_t)s_cdc_txt_count;
    if (n) {
        s_cdc_stats.dropped += n;
        s_cdc_ota_dropped += s_cdc_ota_count;
        s_cdc_txt_dropped += s_cdc_txt_count;
        s_cdc_ota_head = s_cdc_ota_tail = s_cdc_ota_count = 0;
        s_cdc_txt_head = s_cdc_txt_tail = s_cdc_txt_count = 0;
    }
    xSemaphoreGive(s_cdc_tx_mu);
    if (n) {
        ESP_LOGW(TAG, "cdc tx queue flushed (%lu records) — usb not mounted", (unsigned long)n);
    }
}

static void cdc_tx_emit(const uint8_t *p, size_t len, bool is_ota)
{
    const size_t off = cdc_write_blocking(p, len, is_ota ? VK_CDC_OTA_WRITE_MS : VK_CDC_TXT_WRITE_MS);
    if (off == len) {
        s_cdc_stats.sent++;
        return;
    }
    s_cdc_stats.short_writes++;
    if (is_ota) {
        /* 二进制帧没写完：宿主那边已经从帧头开始数了，剩下的字节只会让它把下一帧
         * 当成这一帧的尾巴。清掉 FIFO 里的残片，让它按 CRC 失配退回"找帧头"，
         * 下一个 SOF 就能重新同步（web 端 cdcFeed 的 text 状态就是干这个的）。
         * 说明：队列这一侧永远不会把一帧拆成两条记录，所以"半帧"不是我们发出来
         * 的，只可能是宿主自己停止取数造成的；这里只是尽快把它收场并计数。 */
        tud_cdc_write_clear();
    }
    if (cdc_log_allowed()) {
        ESP_LOGW(TAG, "cdc write short %u/%u B (%s) short=%lu", (unsigned)off, (unsigned)len,
                 is_ota ? "ota" : "text", (unsigned long)s_cdc_stats.short_writes);
    }
}

/* 唯一的 CDC 写入者。出队顺序：OTA 恒优先（每条文本之前都再看一眼 OTA），
 * 所以二进制帧之间只会出现完整文本，二进制帧内部不会被插入任何字节。 */
static void cdc_tx_drain(void)
{
    uint8_t rec[VK_CDC_OTA_SLOT_BYTES > VK_CDC_TXT_SLOT_BYTES ? VK_CDC_OTA_SLOT_BYTES : VK_CDC_TXT_SLOT_BYTES];
    for (;;) {
        size_t len = 0;
        if (cdc_pop(VK_CDC_CH_OTA, rec, sizeof(rec), &len)) {
            cdc_tx_emit(rec, len, true);
            continue;
        }
        len = 0;
        if (cdc_pop(VK_CDC_CH_TEXT, rec, sizeof(rec), &len)) {
            cdc_tx_emit(rec, len, false);
            continue;
        }
        return;
    }
}

static void cdc_tx_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (!tud_mounted()) {
            cdc_tx_drop_all();
            /* 没 mounted 不轮询 USB：等下一个通知或兜底醒来（50 ms） */
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));
            continue;
        }
        cdc_tx_drain();
        /* 通知可能被合并（多条记录只给一次）：所以先排空再睡，不数信号量 */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    }
}

bool vk_usb_hid_ready(void)
{
    return tud_mounted() && tud_hid_ready();
}

bool vk_usb_try_report(uint8_t modifiers, uint8_t keycode)
{
    if (!s_hid_mu) {
        return false;
    }
    if (xSemaphoreTake(s_hid_mu, 0) != pdTRUE) {
        return false;
    }
    bool ok = false;
    if (vk_usb_hid_ready()) {
        uint8_t report[8] = {modifiers, 0, keycode, 0, 0, 0, 0, 0};
        ok = tud_hid_n_report(0, 0, report, sizeof(report));
    }
    xSemaphoreGive(s_hid_mu);
    return ok;
}

void vk_usb_send_report(const vk_hid_report_t *r)
{
    if (!r) {
        return;
    }
    /* Pulse is unused by the keymap; still release afterwards so a modifier cannot stick. */
    if (r->pulse) {
        for (int i = 0; i < 8 && !vk_usb_try_report(r->modifiers, r->keycode); i++) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        vTaskDelay(pdMS_TO_TICKS(12));
    }
    for (int i = 0; i < 8 && !vk_usb_try_report(r->pulse ? 0 : r->modifiers, r->pulse ? 0 : r->keycode); i++) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

static void keymap_nvs_save(const vk_hid_map_t *map)
{
    if (!nvs_write_allowed()) {
        s_cfg_dirty |= VK_CFG_KEYMAP;
        ESP_LOGW(TAG, "keymap nvs save deferred (OTA in progress)");
        return;
    }
    s_cfg_dirty &= (uint8_t)~VK_CFG_KEYMAP;
    uint8_t blob[6] = {
        map->voice.modifiers, map->voice.keycode,
        map->yes.modifiers, map->yes.keycode,
        map->no.modifiers, map->no.keycode,
    };
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_blob(h, "keymap", blob, sizeof(blob));
    nvs_commit(h);
    nvs_close(h);
}

static bool keymap_nvs_load(vk_hid_map_t *map)
{
    uint8_t blob[6];
    size_t len = sizeof(blob);
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    esp_err_t err = nvs_get_blob(h, "keymap", blob, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(blob)) {
        return false;
    }
    map->voice.modifiers = blob[0];
    map->voice.keycode = blob[1];
    map->yes.modifiers = blob[2];
    map->yes.keycode = blob[3];
    map->no.modifiers = blob[4];
    map->no.keycode = blob[5];
    return true;
}

static void keymap_apply_default(void)
{
    vk_hid_map_t map;
    vk_hid_map_default(&map);
    vk_hid_map_set(&map);
}

static void cdc_print_keymap(void)
{
    const vk_hid_map_t *m = vk_hid_map_get();
    vk_usb_cdc_printf("K=%02X:%02X,%02X:%02X,%02X:%02X\r\n",
                      m->voice.modifiers, m->voice.keycode,
                      m->yes.modifiers, m->yes.keycode,
                      m->no.modifiers, m->no.keycode);
}

static int parse_binding(const char *s, vk_hid_binding_t *b)
{
    /* MM:CC */
    unsigned mod = 0, code = 0;
    if (sscanf(s, "%2x:%2x", &mod, &code) != 2) {
        return -1;
    }
    b->modifiers = (uint8_t)mod;
    b->keycode = (uint8_t)code;
    return 0;
}

static void parse_keymap_cmd(char *line)
{
    /* line points at after 'K'/'k' */
    while (*line == ' ' || *line == '\t' || *line == '=') {
        line++;
    }
    if (*line == '?' || *line == 0) {
        cdc_print_keymap();
        return;
    }
    if (*line == '!') {
        keymap_apply_default();
        keymap_nvs_save(vk_hid_map_get());
        vk_usb_cdc_printf("K ok\r\n");
        cdc_print_keymap();
        return;
    }

    char *p1 = line;
    char *c1 = strchr(p1, ',');
    if (!c1) {
        vk_usb_cdc_printf("K err\r\n");
        return;
    }
    *c1 = 0;
    char *p2 = c1 + 1;
    char *c2 = strchr(p2, ',');
    if (!c2) {
        vk_usb_cdc_printf("K err\r\n");
        return;
    }
    *c2 = 0;
    char *p3 = c2 + 1;

    vk_hid_map_t map;
    if (parse_binding(p1, &map.voice) || parse_binding(p2, &map.yes) || parse_binding(p3, &map.no)) {
        vk_usb_cdc_printf("K err\r\n");
        return;
    }
    vk_hid_map_set(&map);
    keymap_nvs_save(&map);
    vk_usb_cdc_printf("K ok\r\n");
    cdc_print_keymap();
}

static void parse_backlight_cmd(char *line)
{
    while (*line == ' ' || *line == '\t' || *line == '=') {
        line++;
    }
    if (*line == '?' || *line == 0) {
        vk_usb_cdc_printf("B=%u\r\n", (unsigned)s_bl_duty);
        return;
    }

    char *end = NULL;
    unsigned long duty = strtoul(line, &end, 10);
    if (end == line || duty > 255ul) {
        vk_usb_cdc_printf("B err\r\n");
        return;
    }
    s_bl_duty = (uint8_t)duty;
    bl_nvs_save(s_bl_duty);
    bool sent = bl_send(s_bl_duty);
    vk_usb_cdc_printf("B ok%s\r\n", sent ? "" : " (no peer)");
    vk_usb_cdc_printf("B=%u\r\n", (unsigned)s_bl_duty);
}

static void parse_cdc_line(char *line)
{
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (line[0] == 'T' || line[0] == 't') {
        char *rest = line + 1;
        while (*rest == ' ' || *rest == '\t' || *rest == '=') {
            rest++;
        }
        if (*rest == '?' || *rest == 0) {
            char ts[24];
            vk_usb_format_time(vk_usb_unix_time(), ts, sizeof(ts));
            vk_usb_cdc_printf("T=%s\r\n", ts);
            return;
        }
        char *end = NULL;
        unsigned long unix_time = strtoul(rest, &end, 10);
        if (end != rest && unix_time > 1000000000ul) {
            vk_usb_set_unix_time((uint32_t)unix_time);
            vk_usb_push_time();
            char ts[24];
            vk_usb_format_time((uint32_t)unix_time, ts, sizeof(ts));
            vk_usb_cdc_printf("time set %s\r\n", ts);
            ESP_LOGI(TAG, "time set %s", ts);
        } else {
            vk_usb_cdc_printf("T err\r\n");
        }
        return;
    }
    if (line[0] == 'K' || line[0] == 'k') {
        parse_keymap_cmd(line + 1);
        return;
    }
    if (line[0] == 'B' || line[0] == 'b') {
        parse_backlight_cmd(line + 1);
        return;
    }
    if (line[0] == 'I' || line[0] == 'i') {
        parse_idle_cmd(line + 1);
        return;
    }
    if (line[0] == 'E' || line[0] == 'e') {
        parse_eco_cmd(line + 1);
        return;
    }
    if (line[0] == 'O' || line[0] == 'o') {
        parse_osd_cmd(line + 1);
        return;
    }
    if (line[0] == 'A' || line[0] == 'a') {
        cdc_print_audio_stats();
        return;
    }
    if (line[0] == 'S' || line[0] == 's') {
        char *rest = line + 1;
        while (*rest == ' ' || *rest == '\t' || *rest == '=') {
            rest++;
        }
        if (*rest == '?' || *rest == 0) {
            cdc_print_status();
        }
        return;
    }
    if (line[0] == 'P' || line[0] == 'p') {
        char *rest = line + 1;
        while (*rest == ' ' || *rest == '\t' || *rest == '=') {
            rest++;
        }
        if (*rest == '?') {
            if (!rx_radio_has_peer()) {
                vk_usb_cdc_printf("P=none open=%u\r\n", rx_radio_pairing_open() ? 1u : 0u);
            } else {
                uint8_t mac[6];
                rx_radio_get_peer(mac);
                vk_usb_cdc_printf("P=%02X:%02X:%02X:%02X:%02X:%02X open=%u\r\n",
                                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                                  rx_radio_pairing_open() ? 1u : 0u);
            }
            return;
        }
        if (*rest == '!') {
            rx_radio_clear_peer();
            vk_usb_cdc_printf("P cleared — pairing open\r\n");
            return;
        }
        vk_usb_cdc_printf("P? peer; P! clear peer\r\n");
    }
}

void tud_cdc_rx_cb(uint8_t itf)
{
    (void)itf;
    static char line[64];
    static size_t len;
    while (tud_cdc_available()) {
        const uint8_t b = (uint8_t)tud_cdc_read_char();

        /* OTA 二进制帧（0xA5 0x5A…）走并行分支：ota_relay 只组帧入队，
         * 真正的 ESP-NOW 转发和等 ACK 在它自己的任务里做 —— 这里绝不能阻塞，
         * 否则 USB（含 UAC 麦克风）会被一起卡住。 */
        switch (ota_relay_cdc_feed(b)) {
        case OTA_RELAY_BYTE_BINARY:
            continue; /* 这个字节属于二进制帧 */
        case OTA_RELAY_BYTE_RESYNC:
            len = 0; /* 假帧头：已攒的文本行不完整，丢掉 */
            continue;
        case OTA_RELAY_BYTE_TEXT:
        default:
            break;
        }

        const char c = (char)b;
        if (c == '\r' || c == '\n') {
            if (len) {
                line[len] = 0;
                /* 这里的命令处理可能"顺手发一包"（B/I/E/O/T）——
                 * 这是 USB 任务上下文，绝不能等无线名额，见 radio_tx_wait() */
                s_in_cdc_cb = true;
                parse_cdc_line(line);
                s_in_cdc_cb = false;
                len = 0;
            }
        } else if (len + 1 < sizeof(line)) {
            line[len++] = c;
        } else {
            len = 0;
        }
    }
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type,
                               uint8_t *buffer, uint16_t reqlen)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)reqlen;
    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type,
                           uint8_t const *buffer, uint16_t bufsize)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)bufsize;
}

/* TinyUSB 0.19+ removed the "pre_load" hook: the UAC class no longer asks the
 * application to fill a buffer right before queueing a packet. The feed now has
 * to be pushed from a task, and it has to stay AHEAD of the class, because the
 * class's packet-size algorithm (audio_device.c: audiod_tx_packet_size) emits a
 * ZERO-BYTE packet as soon as the FIFO drops below one nominal frame:
 *
 *     if (data_count < nominal_size[0]) packet_size = 0;   // 30 B for 16 kHz mono
 *
 * The software FIFO is only CFG_TUD_AUDIO_FUNC_1_EP_IN_SW_BUF_SZ = 136 B (4
 * frames), so feeding exactly one frame per millisecond sits right on the
 * starvation edge — any late tick, any zero-length transfer at stream start and
 * the host records pure silence while the device still reports "streaming".
 * Keep AUDIO_PREFILL_FRAMES queued instead, which is 2-3 ms of headroom. */
/* FIFO 是 136 B = 4.25 帧；填满到 4 帧（128 B）才有抗抖余量：
 * 宿主每帧抽走 30~34 B，单次漏 tick 仍远高于 30 B 的零包阈值。 */
enum { AUDIO_PREFILL_FRAMES = 4 };

/* Host selected alt 1 on the streaming interface. Set from tud_task context;
 * used to drop stale PCM across a stop/start cycle and for the A? diagnostics. */
bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    const uint8_t itf = TU_U16_LOW(p_request->wIndex);
    const uint8_t alt = TU_U16_LOW(p_request->wValue);
    if (itf == ITF_NUM_AUDIO_STREAMING) {
        if (alt != 0) {
            (void)tud_audio_n_clear_ep_in_ff(0); /* drop whatever was queued while idle */
        }
        s_audio_streaming = (alt != 0);
    }
    return true; /* true = let the class finish the request */
}

static void audio_pump(void)
{
    if (!tud_mounted()) {
        if (s_audio_streaming) {
            s_audio_streaming = false;
            (void)tud_audio_n_clear_ep_in_ff(0); /* unplugged: drop queued PCM */
        }
        return;
    }
    tu_fifo_t *ff = tud_audio_n_get_ep_in_ff(0);
    if (!ff) {
        return;
    }

    const size_t bytes = sizeof(s_audio_buf);           /* 16 samples = 32 B = 1 ms */
    const size_t samples = bytes / sizeof(s_audio_buf[0]);
    /* Only pull from the ring while the host is really listening: at alt 0 the
     * class would just drop it, and the live ring is the only buffer the
     * handheld's audio has. */
    const bool take = s_audio_streaming && audio_ring_is_live() && !s_mute[0] && !s_mute[1];
    size_t queued = tu_fifo_count(ff) / bytes;

    while (queued < AUDIO_PREFILL_FRAMES) {
        if (take) {
            audio_ring_read(s_audio_buf, samples);
            for (size_t i = 0; i < samples; i++) {
                int32_t a = s_audio_buf[i] < 0 ? -(int32_t)s_audio_buf[i] : (int32_t)s_audio_buf[i];
                if (a > s_stat_out_peak) {
                    s_stat_out_peak = a;
                }
            }
        } else {
            memset(s_audio_buf, 0, bytes);
        }
        uint16_t wrote = tud_audio_write((uint8_t *)s_audio_buf, bytes);
        if (s_audio_streaming) {
            s_stat_uac_bytes += wrote; /* bytes actually queued for a listening host */
        }
        if (wrote < bytes) {
            break; /* FIFO full — the class will drain a frame and we retry */
        }
        queued++;
    }
}

bool tud_audio_tx_done_isr(uint8_t rhport, uint16_t n_bytes_sent, uint8_t func_id, uint8_t ep_in,
                           uint8_t cur_alt_setting)
{
    (void)rhport;
    (void)n_bytes_sent;
    (void)func_id;
    (void)ep_in;
    (void)cur_alt_setting;
    /* Refill happens in usb_task(); an ISR must not touch the audio ring
     * (it is a FreeRTOS stream buffer driven from task context). */
    return true;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;
    uint8_t channelNum = TU_U16_LOW(p_request->wValue);
    uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
    uint8_t entityID = TU_U16_HIGH(p_request->wIndex);

    TU_VERIFY(p_request->bRequest == AUDIO_CS_REQ_CUR);
    if (channelNum >= sizeof(s_mute) / sizeof(s_mute[0])) {
        return false; /* bChannelNumber out of range — never index past the arrays */
    }
    if (entityID == 2) {
        switch (ctrlSel) {
        case AUDIO_FU_CTRL_MUTE:
            TU_VERIFY(p_request->wLength == sizeof(audio_control_cur_1_t));
            s_mute[channelNum] = ((audio_control_cur_1_t *)pBuff)->bCur;
            return true;
        case AUDIO_FU_CTRL_VOLUME:
            TU_VERIFY(p_request->wLength == sizeof(audio_control_cur_2_t));
            s_volume[channelNum] = (uint16_t)((audio_control_cur_2_t *)pBuff)->bCur;
            return true;
        default:
            return false;
        }
    }
    if (entityID == 4 && ctrlSel == AUDIO_CS_CTRL_SAM_FREQ) {
        /* UAC2 clock source (entity 4). The descriptor advertises bmControls =
         * R only, so a conforming host never SETs it — but some hosts push
         * SET_CUR anyway, and stalling the control transfer makes them give up
         * on the stream. Accept the value instead: the driver has already
         * latched it for TX packet sizing before calling us. */
        TU_VERIFY(p_request->wLength == sizeof(s_samp_freq));
        uint32_t rate = tu_unaligned_read32(pBuff);
        /* The function is wired for one rate only (descriptor + EP size + the
         * mic side all assume it); accepting e.g. 48 kHz would make the class
         * driver resize packets (98 B > 34 B EP) and fail its own assert, and
         * the audio would play back at the wrong speed. Clamp instead. */
        if (rate != CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE) {
            ESP_LOGW(TAG, "clock SET_CUR %lu Hz ignored (fixed at %d)",
                     (unsigned long)rate, CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE);
        } else {
            s_samp_freq = rate;
        }
        return true;
    }
    return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    uint8_t channelNum = TU_U16_LOW(p_request->wValue);
    uint8_t ctrlSel = TU_U16_HIGH(p_request->wValue);
    uint8_t entityID = TU_U16_HIGH(p_request->wIndex);

    if (channelNum >= sizeof(s_mute) / sizeof(s_mute[0])) {
        return false; /* bChannelNumber out of range — never index past the arrays */
    }
    if (entityID == 1 && ctrlSel == AUDIO_TE_CTRL_CONNECTOR) {
        /* Connector control exists only in UAC2 descriptors (our mic is UAC1,
         * so a host never asks). TinyUSB 0.21 dropped the protocol-agnostic
         * audio_desc_channel_cluster_t; the UAC2 layout is used here. */
        audio20_desc_channel_cluster_t ret = {
            .bNrChannels = 1,
            .bmChannelConfig = 0,
            .iChannelNames = 0,
        };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &ret, sizeof(ret));
    }

    if (entityID == 2) {
        if (ctrlSel == AUDIO_FU_CTRL_MUTE) {
            return tud_control_xfer(rhport, p_request, &s_mute[channelNum], 1);
        }
        if (ctrlSel == AUDIO_FU_CTRL_VOLUME) {
            if (p_request->bRequest == AUDIO_CS_REQ_CUR) {
                return tud_control_xfer(rhport, p_request, &s_volume[channelNum], sizeof(s_volume[channelNum]));
            }
            if (p_request->bRequest == AUDIO_CS_REQ_RANGE) {
                audio_control_range_2_n_t(1) ret;
                ret.wNumSubRanges = 1;
                ret.subrange[0].bMin = -90;
                ret.subrange[0].bMax = 90;
                ret.subrange[0].bRes = 1;
                return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &ret, sizeof(ret));
            }
        }
    }

    if (entityID == 4) {
        if (ctrlSel == AUDIO_CS_CTRL_SAM_FREQ) {
            if (p_request->bRequest == AUDIO_CS_REQ_CUR) {
                return tud_control_xfer(rhport, p_request, &s_samp_freq, sizeof(s_samp_freq));
            }
            if (p_request->bRequest == AUDIO_CS_REQ_RANGE) {
                return tud_control_xfer(rhport, p_request, &s_sample_freq_rng, sizeof(s_sample_freq_rng));
            }
        }
        if (ctrlSel == AUDIO_CS_CTRL_CLK_VALID) {
            return tud_control_xfer(rhport, p_request, &s_clk_valid, sizeof(s_clk_valid));
        }
    }
    return false;
}

bool tud_audio_set_req_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;
    (void)p_request;
    (void)pBuff;
    return false;
}

bool tud_audio_set_req_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;
    (void)p_request;
    (void)pBuff;
    return false;
}

bool tud_audio_get_req_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    (void)p_request;
    return false;
}

bool tud_audio_get_req_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    (void)p_request;
    return false;
}

void vk_usb_init(void)
{
    s_hid_mu = xSemaphoreCreateMutex();
    /* CDC 出站队列：先建锁和 TX 任务，再起 tusb —— 否则上电头几百毫秒的日志
     * 会因为 s_cdc_tx_mu 还没建好而全部计成 dropped（USB 也没 mounted，本来也发不出去）。 */
    s_cdc_tx_mu = xSemaphoreCreateMutex();
    /* 让开机第一条 dropped 告警不被节流窗口吞掉 */
    s_cdc_log_ms = (uint32_t)(esp_timer_get_time() / 1000) - VK_CDC_LOG_MIN_GAP_MS;
    if (s_cdc_tx_mu != NULL) {
        /* 栈 3072：任务本身只做 memcpy + tud_cdc_write + 偶尔一条 ESP_LOGW。 */
        if (xTaskCreatePinnedToCore(cdc_tx_task, "cdc_tx", 3072, NULL, 3, &s_cdc_tx_task, 0) != pdPASS) {
            ESP_LOGE(TAG, "cdc_tx task create failed — cdc output will be dropped");
            s_cdc_tx_task = NULL;
        }
    } else {
        ESP_LOGE(TAG, "cdc tx mutex create failed");
    }
    audio_ring_init();
    phy_init();

    s_sample_freq_rng.wNumSubRanges = 1;
    s_sample_freq_rng.subrange[0].bMin = CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE;
    s_sample_freq_rng.subrange[0].bMax = CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE;
    s_sample_freq_rng.subrange[0].bRes = 0;
    s_volume[0] = 0;
    s_volume[1] = 0;

    uint32_t saved = 0;
    if (time_nvs_load(&saved)) {
        /* Keep last T for logs only — do not treat as host time until CDC T. */
        ESP_LOGI(TAG, "nvs time %lu (wait for host T)", (unsigned long)saved);
    }

    vk_hid_map_t kmap;
    if (keymap_nvs_load(&kmap)) {
        vk_hid_map_set(&kmap);
        ESP_LOGI(TAG, "restored keymap");
    } else {
        keymap_apply_default();
    }

    bl_nvs_load();
    idle_nvs_load();
    eco_nvs_load();
    ESP_LOGI(TAG, "backlight duty %u idle_blank %u eco %u",
             (unsigned)s_bl_duty, (unsigned)s_idle_blank, (unsigned)s_eco_radio);

    if (!tusb_init()) {
        ESP_LOGE(TAG, "tusb_init failed");
        return;
    }
    xTaskCreatePinnedToCore(usb_task, "tusb", 4096, NULL, 5, NULL, 0);
    ESP_LOGI(TAG, "Zhiyan Receiver USB up");
}
