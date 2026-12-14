#pragma once
/* 真实 radio.h 的宿主桩：只保留 ota_relay.c 用到的发送面 */
#include "vk_protocol.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum { RX_TX_PRIO_OTA = 0, RX_TX_PRIO_CTRL = 1, RX_TX_PRIO_BEAT = 2 } rx_tx_prio_t;

bool rx_radio_has_peer(void);
bool rx_radio_send(vk_pkt_type_t type, const void *payload, uint8_t len);
bool rx_radio_send_prio(vk_pkt_type_t type, const void *payload, uint8_t len, rx_tx_prio_t prio,
                        uint32_t timeout_ms);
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
