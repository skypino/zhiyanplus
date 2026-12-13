#include "ble_hid.h"

#include "esp_hid_gap.h"
#include "esp_hidd.h"

#include "esp_event.h"
#include "esp_log.h"
#if CONFIG_BT_BLE_ENABLED
#include "esp_gatts_api.h"
#include "esp_hidd_gatts.h"
#endif

#include <string.h>

static const char *TAG = "ble_hid";

/* Same report layout as the handheld's BLE media mode and the S3 USB receiver:
 *   byte 0 = modifier bitmap, byte 2 = keycode, 6 key slots, Report ID 1. */
#define HID_RPT_ID_KB  1
#define HID_KB_RPT_LEN 8

static const uint8_t s_kb_map[] = {
    0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, HID_RPT_ID_KB,
    0x05, 0x07, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0x00, 0x25, 0x01,
    0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x95, 0x01, 0x75, 0x08,
    0x81, 0x01, 0x95, 0x05, 0x75, 0x01, 0x05, 0x08, 0x19, 0x01,
    0x29, 0x05, 0x91, 0x02, 0x95, 0x01, 0x75, 0x03, 0x91, 0x01,
    0x95, 0x06, 0x75, 0x08, 0x15, 0x00, 0x25, 0x65, 0x05, 0x07,
    0x19, 0x00, 0x29, 0x65, 0x81, 0x00, 0xC0,
};

static esp_hid_raw_report_map_t s_report_maps[] = {
    {.data = s_kb_map, .len = sizeof(s_kb_map)},
};

static esp_hid_device_config_t s_hid_cfg = {
    .vendor_id = 0x303A, /* Espressif example VID; production needs its own */
    .product_id = 0x100A,
    .version = 0x0100,
    .device_name = BLE_HID_NAME,
    .manufacturer_name = "Zhiyan",
    .serial_number = "VK-C3-01",
    .report_maps = s_report_maps,
    .report_maps_len = 1,
};

static esp_hidd_dev_t *s_dev;
static volatile bool s_connected;

static void kb_write(const uint8_t report[HID_KB_RPT_LEN])
{
    if (!s_dev || !s_connected) {
        return;
    }
    esp_err_t err = esp_hidd_dev_input_set(s_dev, 0, HID_RPT_ID_KB,
                                          (uint8_t *)report, HID_KB_RPT_LEN);
    if (err != ESP_OK) {
        ESP_LOGD(TAG, "input_set: %s", esp_err_to_name(err));
    }
}

void ble_hid_release_all(void)
{
    static const uint8_t zeros[HID_KB_RPT_LEN] = {0};
    kb_write(zeros);
}

void ble_hid_start_adv(void)
{
    esp_err_t err = esp_hid_ble_gap_adv_start();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "adv_start: %s", esp_err_to_name(err));
    }
}

bool ble_hid_host_connected(void)
{
    return s_connected;
}

bool ble_hid_try_report(uint8_t modifiers, uint8_t keycode)
{
    if (!s_dev || !s_connected) {
        return false;
    }
    uint8_t buf[HID_KB_RPT_LEN] = {0};
    buf[0] = modifiers;
    buf[2] = keycode;
    esp_err_t err = esp_hidd_dev_input_set(s_dev, 0, HID_RPT_ID_KB, buf, HID_KB_RPT_LEN);
    return err == ESP_OK;
}

int ble_hid_bond_count(void)
{
#if CONFIG_BT_BLE_ENABLED
    return esp_ble_get_bond_device_num();
#else
    return 0;
#endif
}

/* esp_hid_gap.c (shared with handheld) calls this hook after a successful BLE
 * authentication. On the S3 handheld it starts a demo task; here the keyboard
 * reports are driven by the ESP-NOW key path, so nothing to start. */
void ble_hid_task_start_up(void)
{
}

static void on_hidd(void *handler_args, esp_event_base_t base, int32_t id, void *event_data)
{
    (void)handler_args;
    (void)base;
    esp_hidd_event_t event = (esp_hidd_event_t)id;
    esp_hidd_event_data_t *param = (esp_hidd_event_data_t *)event_data;

    switch (event) {
    case ESP_HIDD_START_EVENT:
        ESP_LOGI(TAG, "HID ready - advertising as \"%s\"", BLE_HID_NAME);
        ble_hid_start_adv();
        break;

    case ESP_HIDD_CONNECT_EVENT:
        s_connected = true;
        /* Clear any modifier the previous session may have left latched. */
        ble_hid_release_all();
        ESP_LOGI(TAG, "host connected");
        break;

    case ESP_HIDD_DISCONNECT_EVENT:
        s_connected = false;
        ESP_LOGI(TAG, "host disconnected (reason %d) - re-advertising",
                 param ? param->disconnect.reason : -1);
        ble_hid_start_adv();
        break;

    case ESP_HIDD_PROTOCOL_MODE_EVENT:
        if (param) {
            ESP_LOGI(TAG, "protocol mode: %s",
                     param->protocol_mode.protocol_mode ? "REPORT" : "BOOT");
        }
        break;

    case ESP_HIDD_CONTROL_EVENT:
        if (param && !param->control.control) {
            ESP_LOGI(TAG, "host suspended the link");
        }
        break;

    default:
        break;
    }
}

bool ble_hid_init(void)
{
    esp_err_t err = esp_hid_gap_init(HIDD_BLE_MODE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_hid_gap_init: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_hid_ble_gap_adv_init(ESP_HID_APPEARANCE_KEYBOARD, s_hid_cfg.device_name);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "adv_init: %s", esp_err_to_name(err));
        return false;
    }

#if CONFIG_BT_BLE_ENABLED
    err = esp_ble_gatts_register_callback(esp_hidd_gatts_event_handler);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gatts register: %s", esp_err_to_name(err));
        return false;
    }
#endif

    err = esp_hidd_dev_init(&s_hid_cfg, ESP_HID_TRANSPORT_BLE, on_hidd, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "hidd_dev_init: %s", esp_err_to_name(err));
        s_dev = NULL;
        return false;
    }

    ESP_LOGI(TAG, "BLE HID keyboard up (name \"%s\")", BLE_HID_NAME);
    return true;
}
