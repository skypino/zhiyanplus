#pragma once
/* 真实 radio.h 的宿主桩：仅为把 ota_relay.c 编进 x86 程序（见 README.md） */
#include "esp_err.h"
#include "vk_protocol.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum { RX_TX_PRIO_OTA = 0, RX_TX_PRIO_CTRL = 1, RX_TX_PRIO_BEAT = 2 } rx_tx_prio_t;
typedef enum { RX_TX_STATE_OK = 0, RX_TX_STATE_FAULT = 1 } rx_tx_state_t;

typedef struct {
    uint32_t submitted;
    uint32_t cb_ok;
    uint32_t cb_fail;
    uint32_t nomem;
    uint32_t slot_timeout;
    uint32_t cb_lost;
    uint32_t dropped_lowprio;
    uint32_t inflight;
    uint32_t peak_inflight;
    int32_t  last_err;
    uint32_t max_wait_us;
    uint32_t mode_inflight;
} rx_tx_stats_t;

bool rx_radio_has_peer(void);
bool rx_radio_send(vk_pkt_type_t type, const void *payload, uint8_t len);
bool rx_radio_send_prio(vk_pkt_type_t type, const void *payload, uint8_t len, rx_tx_prio_t prio,
                        uint32_t timeout_ms);
bool rx_radio_send_ota_sync(const void *payload, uint8_t len, int64_t deadline_us);
rx_tx_state_t rx_radio_tx_state(void);
void rx_radio_tx_stats(rx_tx_stats_t *out);
void rx_radio_tx_log_summary(const char *why);
void rx_radio_set_ota_active_fn(bool (*fn)(void));
void rx_radio_set_ota_active(bool active);
bool rx_radio_tx_congested(void);
void rx_radio_set_nvs_paused(bool paused);
bool rx_radio_flush_peer(void);
uint32_t rx_radio_tx_ok(void);
uint32_t rx_radio_tx_nomem(void);
uint32_t rx_radio_tx_fail(void);
uint32_t rx_radio_tx_timeout(void);
uint32_t rx_radio_tx_cb_lost(void);
uint32_t rx_radio_tx_dropped_lowprio(void);
uint32_t rx_radio_tx_inflight(void);
int rx_radio_last_error(void);

/* ---- 低功耗三件套（契约 §4.3）---- */
#define RECEIVER_OTA_TX_POWER_QDBM 56
esp_err_t rx_radio_ota_power_enter(void);
esp_err_t rx_radio_ota_power_exit(void);
int rx_radio_tx_power_get(void);
void rx_radio_log_ota_stats(const char *why);
