#include "host_link.h"

#include "ble_hid.h"
#include "radio.h"

#include "vk_protocol.h"

#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

static const char *TAG = "host";

/* The S3 build talked to the PC over a TinyUSB composite device. The C3 has no
 * USB OTG, so:
 *   - keys leave through BLE HID (ble_hid.c),
 *   - the K?/T?/... command channel is the on-chip USB-Serial/JTAG CDC,
 *   - logs stay on UART0 (console, see sdkconfig.defaults), so the two never
 *     fight over one peripheral.
 * Command grammar and every reply string are kept byte-identical to the S3
 * receiver so web/keymap/ keeps working unchanged. */

static bool s_console_up;
static uint32_t s_unix;
static bool s_time_from_host; /* CDC T this session — NVS restore is not wall clock */
static uint8_t s_bl_duty = VK_BL_DEFAULT;
static uint8_t s_idle_blank = 1; /* default on — opt out via CDC I 0 / keymap */
static uint8_t s_eco_radio;      /* default off — opt in via CDC E 1 / keymap */
static uint8_t s_hh_battery;
static uint8_t s_hh_flags;
static uint32_t s_hh_last_ms;
static bool s_hh_seen;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

/* ------------------------------------------------------------------ console */

void host_console_printf(const char *fmt, ...)
{
    if (!s_console_up) {
        return;
    }
    char buf[192];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    if (n > (int)sizeof(buf) - 1) {
        n = (int)sizeof(buf) - 1;
    }
    usb_serial_jtag_write_bytes(buf, (size_t)n, pdMS_TO_TICKS(10));
}

/* ---------------------------------------------------------------------- nvs */

static void nvs_save_u8(const char *key, uint8_t v)
{
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, key, v);
    nvs_commit(h);
    nvs_close(h);
}

static void nvs_load_u8(const char *key, uint8_t *v)
{
    nvs_handle_t h;
    if (nvs_open("vk", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    uint8_t tmp = 0;
    if (nvs_get_u8(h, key, &tmp) == ESP_OK) {
        *v = tmp;
    }
    nvs_close(h);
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

/* --------------------------------------------------------------------- time */

void host_set_unix_time(uint32_t unix_time)
{
    if (!vk_unix_is_valid(unix_time)) {
        return;
    }
    s_unix = unix_time;
    s_time_from_host = true;
    struct timeval tv = {.tv_sec = (time_t)unix_time, .tv_usec = 0};
    settimeofday(&tv, NULL);
    time_nvs_save(unix_time);
}

uint32_t host_unix_time(void)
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

/* ------------------------------------------------- handheld-linked traffic */

static bool bl_send(uint8_t duty)
{
    vk_backlight_t bl = {.duty = duty};
    return rx_radio_send(VK_PKT_BACKLIGHT, &bl, sizeof(bl));
}

static bool idle_send(uint8_t enabled)
{
    vk_idle_blank_t cfg = {
        .enabled = enabled ? 1u : 0u,
        .timeout_sec = 0, /* handheld default 20s */
    };
    return rx_radio_send(VK_PKT_IDLE_BLANK, &cfg, sizeof(cfg));
}

static bool eco_send(uint8_t enabled)
{
    vk_eco_t cfg = {
        .enabled = enabled ? 1u : 0u,
    };
    return rx_radio_send(VK_PKT_ECO, &cfg, sizeof(cfg));
}

static bool osd_send(const vk_osd_t *osd)
{
    return rx_radio_send(VK_PKT_OSD, osd, sizeof(*osd));
}

void host_push_backlight(void)
{
    if (!rx_radio_has_peer()) {
        return;
    }
    (void)bl_send(s_bl_duty);
}

void host_push_idle(void)
{
    if (!rx_radio_has_peer()) {
        return;
    }
    (void)idle_send(s_idle_blank);
}

void host_push_eco(void)
{
    if (!rx_radio_has_peer()) {
        return;
    }
    (void)eco_send(s_eco_radio);
}

void host_hh_update(uint8_t battery, uint8_t flags)
{
    s_hh_battery = battery;
    s_hh_flags = flags;
    s_hh_last_ms = now_ms();
    s_hh_seen = true;
}

void host_hh_tick(uint32_t now_ms_in)
{
    if (!s_hh_seen) {
        return;
    }
    if ((now_ms_in - s_hh_last_ms) > VK_HB_TIMEOUT_MS) {
        s_hh_seen = false;
    }
}

bool host_hh_linked(void)
{
    return s_hh_seen && rx_radio_has_peer();
}

bool host_ble_connected(void)
{
    return ble_hid_host_connected();
}

void host_push_time(void)
{
    if (!rx_radio_has_peer()) {
        return;
    }
    uint32_t now = host_unix_time();
    if (!vk_unix_is_valid(now)) {
        return;
    }
    vk_heartbeat_t hb = {
        .battery = s_hh_battery,
        .flags = s_hh_flags,
        .unix_time = now,
    };
    if (rx_radio_send(VK_PKT_HEARTBEAT, &hb, sizeof(hb))) {
        ESP_LOGI(TAG, "push time %lu -> handheld", (unsigned long)now);
    }
}

/* ------------------------------------------------------------------ HID out */

bool host_hid_ready(void)
{
    return ble_hid_host_connected();
}

bool host_try_report(uint8_t modifiers, uint8_t keycode)
{
    return ble_hid_try_report(modifiers, keycode);
}

void host_send_report(const vk_hid_report_t *r)
{
    if (!r) {
        return;
    }
    /* Pulse is unused by the keymap; still release afterwards so a modifier
     * cannot stick — BLE notifications have no retry, so wait a frame between
     * the press and the release instead of hammering the link. */
    if (r->pulse) {
        for (int i = 0; i < 8 && !host_try_report(r->modifiers, r->keycode); i++) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        vTaskDelay(pdMS_TO_TICKS(12));
    }
    uint8_t mod = r->pulse ? 0 : r->modifiers;
    uint8_t key = r->pulse ? 0 : r->keycode;
    for (int i = 0; i < 8 && !host_try_report(mod, key); i++) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

/* ------------------------------------------------------------------ keymap */

static void keymap_nvs_save(const vk_hid_map_t *map)
{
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

static void console_print_keymap(void)
{
    const vk_hid_map_t *m = vk_hid_map_get();
    host_console_printf("K=%02X:%02X,%02X:%02X,%02X:%02X\r\n",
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

/* ---------------------------------------------------------------- commands */

static void parse_keymap_cmd(char *line)
{
    while (*line == ' ' || *line == '\t' || *line == '=') {
        line++;
    }
    if (*line == '?' || *line == 0) {
        console_print_keymap();
        return;
    }
    if (*line == '!') {
        keymap_apply_default();
        keymap_nvs_save(vk_hid_map_get());
        host_console_printf("K ok\r\n");
        console_print_keymap();
        return;
    }

    char *p1 = line;
    char *c1 = strchr(p1, ',');
    if (!c1) {
        host_console_printf("K err\r\n");
        return;
    }
    *c1 = 0;
    char *p2 = c1 + 1;
    char *c2 = strchr(p2, ',');
    if (!c2) {
        host_console_printf("K err\r\n");
        return;
    }
    *c2 = 0;
    char *p3 = c2 + 1;

    vk_hid_map_t map;
    if (parse_binding(p1, &map.voice) || parse_binding(p2, &map.yes) || parse_binding(p3, &map.no)) {
        host_console_printf("K err\r\n");
        return;
    }
    vk_hid_map_set(&map);
    keymap_nvs_save(&map);
    host_console_printf("K ok\r\n");
    console_print_keymap();
}

static void parse_backlight_cmd(char *line)
{
    while (*line == ' ' || *line == '\t' || *line == '=') {
        line++;
    }
    if (*line == '?' || *line == 0) {
        host_console_printf("B=%u\r\n", (unsigned)s_bl_duty);
        return;
    }

    char *end = NULL;
    unsigned long duty = strtoul(line, &end, 10);
    if (end == line || duty > 255ul) {
        host_console_printf("B err\r\n");
        return;
    }
    s_bl_duty = (uint8_t)duty;
    nvs_save_u8("bl", s_bl_duty);
    bool sent = bl_send(s_bl_duty);
    host_console_printf("B ok%s\r\n", sent ? "" : " (no peer)");
    host_console_printf("B=%u\r\n", (unsigned)s_bl_duty);
}

static void parse_idle_cmd(char *rest)
{
    while (*rest == ' ' || *rest == '\t' || *rest == '=') {
        rest++;
    }
    if (*rest == '?' || *rest == 0) {
        host_console_printf("I=%u\r\n", (unsigned)s_idle_blank);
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
        host_console_printf("I? | I 0|1 | I on|off\r\n");
        return;
    }
    s_idle_blank = (uint8_t)on;
    nvs_save_u8("idle", s_idle_blank);
    bool sent = idle_send(s_idle_blank);
    host_console_printf("I ok%s\r\n", sent ? "" : " (no peer)");
    host_console_printf("I=%u\r\n", (unsigned)s_idle_blank);
}

static void parse_eco_cmd(char *rest)
{
    while (*rest == ' ' || *rest == '\t' || *rest == '=') {
        rest++;
    }
    if (*rest == '?' || *rest == 0) {
        host_console_printf("E=%u\r\n", (unsigned)s_eco_radio);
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
        host_console_printf("E? | E 0|1 | E on|off\r\n");
        return;
    }
    s_eco_radio = (uint8_t)on;
    nvs_save_u8("eco", s_eco_radio);
    bool sent = eco_send(s_eco_radio);
    host_console_printf("E ok%s\r\n", sent ? "" : " (no peer)");
    host_console_printf("E=%u\r\n", (unsigned)s_eco_radio);
}

static void parse_osd_cmd(char *rest)
{
    while (*rest == ' ' || *rest == '\t') {
        rest++;
    }
    if (*rest == '!') {
        vk_osd_t osd = {.flags = VK_OSD_FLAG_CLEAR, .len = 0};
        bool sent = osd_send(&osd);
        host_console_printf("O cleared%s\r\n", sent ? "" : " (no peer)");
        return;
    }
    if (*rest != '#') {
        host_console_printf("O #RRGGBB WORD | O!\r\n");
        return;
    }
    rest++;
    if (strlen(rest) < 6) {
        host_console_printf("O err color\r\n");
        return;
    }
    char hex[7];
    memcpy(hex, rest, 6);
    hex[6] = 0;
    for (int i = 0; i < 6; i++) {
        char c = hex[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) {
            host_console_printf("O err color\r\n");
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
        host_console_printf("O err word\r\n");
        return;
    }
    vk_osd_t osd = {0};
    osd.color = vk_rgb888_to_565(r, g, b);
    char tmp[VK_OSD_TEXT_MAX + 1];
    osd.len = vk_osd_sanitize(tmp, sizeof(tmp), rest);
    if (osd.len == 0) {
        host_console_printf("O err word\r\n");
        return;
    }
    memcpy(osd.text, tmp, VK_OSD_TEXT_MAX);
    bool sent = osd_send(&osd);
    host_console_printf("O ok %s%s\r\n", osd.text, sent ? "" : " (no peer)");
}

static void console_print_status(void)
{
    /* S=linked,bat,flags,unix  e.g. S=1,87,01,1710000000 */
    host_console_printf("S=%u,%u,%02X,%lu\r\n",
                        host_hh_linked() ? 1u : 0u,
                        (unsigned)s_hh_battery,
                        (unsigned)s_hh_flags,
                        (unsigned long)host_unix_time());
}

static void parse_line(char *line)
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
            host_console_printf("T=%lu\r\n", (unsigned long)host_unix_time());
            return;
        }
        char *end = NULL;
        unsigned long unix_time = strtoul(rest, &end, 10);
        if (end != rest && unix_time > 1000000000ul) {
            host_set_unix_time((uint32_t)unix_time);
            host_push_time();
            host_console_printf("time set %lu\r\n", unix_time);
            ESP_LOGI(TAG, "time set %lu", unix_time);
        } else {
            host_console_printf("T err\r\n");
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
    if (line[0] == 'S' || line[0] == 's') {
        char *rest = line + 1;
        while (*rest == ' ' || *rest == '\t' || *rest == '=') {
            rest++;
        }
        if (*rest == '?' || *rest == 0) {
            console_print_status();
        }
        return;
    }
    if (line[0] == 'H' || line[0] == 'h') {
        /* New on the C3 build: BLE HID state. Unbonding is done on the host
         * side (Windows/macOS/Android forget the device). */
        char *rest = line + 1;
        while (*rest == ' ' || *rest == '\t' || *rest == '=') {
            rest++;
        }
        host_console_printf("H=host:%u,bonds:%d,adv:on\r\n",
                            ble_hid_host_connected() ? 1u : 0u, ble_hid_bond_count());
        return;
    }
    if (line[0] == 'P' || line[0] == 'p') {
        char *rest = line + 1;
        while (*rest == ' ' || *rest == '\t' || *rest == '=') {
            rest++;
        }
        if (*rest == '?') {
            if (!rx_radio_has_peer()) {
                host_console_printf("P=none open=%u\r\n", rx_radio_pairing_open() ? 1u : 0u);
            } else {
                uint8_t mac[6];
                rx_radio_get_peer(mac);
                host_console_printf("P=%02X:%02X:%02X:%02X:%02X:%02X open=%u\r\n",
                                    mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                                    rx_radio_pairing_open() ? 1u : 0u);
            }
            return;
        }
        if (*rest == '!') {
            rx_radio_clear_peer();
            host_console_printf("P cleared - pairing open\r\n");
            return;
        }
        host_console_printf("P? peer; P! clear peer\r\n");
    }
}

/* USB-Serial/JTAG CDC line reader. 20 ms timeout, non-blocking drain. */
static void console_task(void *arg)
{
    (void)arg;
    char line[64];
    size_t len = 0;
    char chunk[32];

    while (true) {
        int n = usb_serial_jtag_read_bytes(chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++) {
            char c = chunk[i];
            if (c == '\r' || c == '\n') {
                if (len) {
                    line[len] = 0;
                    parse_line(line);
                    len = 0;
                }
            } else if (len + 1 < sizeof(line)) {
                line[len++] = c;
            } else {
                len = 0;
            }
        }
    }
}

void host_init(void)
{
    /* --- console (USB-Serial/JTAG CDC) --------------------------------- */
    usb_serial_jtag_driver_config_t usj_cfg = {
        .tx_buffer_size = 1024,
        .rx_buffer_size = 512,
    };
    esp_err_t err = usb_serial_jtag_driver_install(&usj_cfg);
    if (err == ESP_OK) {
        s_console_up = true;
        xTaskCreate(console_task, "console", 4096, NULL, 4, NULL);
    } else {
        ESP_LOGW(TAG, "USB-Serial/JTAG driver: %s (commands stay UART-only)",
                 esp_err_to_name(err));
    }

    /* --- restored settings --------------------------------------------- */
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

    nvs_load_u8("bl", &s_bl_duty);
    nvs_load_u8("idle", &s_idle_blank);
    nvs_load_u8("eco", &s_eco_radio);
    ESP_LOGI(TAG, "backlight duty %u idle_blank %u eco %u",
             (unsigned)s_bl_duty, (unsigned)s_idle_blank, (unsigned)s_eco_radio);

    /* --- BLE HID keyboard ---------------------------------------------- */
    if (!ble_hid_init()) {
        ESP_LOGE(TAG, "BLE HID unavailable — keys only mirrored to the console");
    }
}
