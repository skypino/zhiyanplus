#pragma once

#include "vk_protocol.h"

#include <stdbool.h>
#include <stdint.h>

typedef void (*rx_radio_cb_t)(const uint8_t mac[6], const vk_hdr_t *hdr, const uint8_t *payload, void *ctx);

/*
 * 发送优先级（统一 ESP-NOW TX 调度的仲裁依据）。
 *
 * 为什么要分优先级: 4 KB 一块要拆 18 个包, 而 app 任务的心跳每 400 ms 就要
 * 发一包、配对/授时又要突发几包。没有仲裁时三个上下文会同时压 esp_now_send,
 * 驱动的 TX buffer 立刻见底 (ESP_ERR_ESPNOW_NO_MEM), 之后谁都发不出去。
 *
 *   OTA    OTA_DATA / OTA_BEGIN / OTA_END / OTA_ABORT —— 升级本身, 优先拿名额
 *   CTRL   配对应答 / 授时 / 背光等一次性控制包 —— 链路恢复必需, 可等名额
 *   BEAT   心跳等周期性包 —— 名额紧张时**直接放弃本次**，绝不排队等
 */
typedef enum {
    RX_TX_PRIO_OTA = 0,
    RX_TX_PRIO_CTRL = 1,
    RX_TX_PRIO_BEAT = 2,
} rx_tx_prio_t;

void rx_radio_init(rx_radio_cb_t cb, void *ctx);
bool rx_radio_has_peer(void);
bool rx_radio_is_peer(const uint8_t mac[6]);
void rx_radio_get_peer(uint8_t mac[6]);
void rx_radio_set_peer(const uint8_t mac[6]);
/** 上次 set_peer 的 NVS 写入失败/被推迟了吗 (用于重试)。 */
bool rx_radio_peer_needs_save(void);
/** 补写一次脏掉的 peer（OTA 期间被推迟的写在这里落地）。返回 true = 本次写了。 */
bool rx_radio_flush_peer(void);
/** OTA 期间禁止一切 NVS 写（擦页会禁 cache/中断，可能触发 INT_WDT）。 */
void rx_radio_set_nvs_paused(bool paused);
void rx_radio_clear_peer(void);
bool rx_radio_pairing_open(void);
void rx_radio_tick(uint32_t now_ms);

/** 普通优先级发送（= RX_TX_PRIO_BEAT 语义, 保留给心跳/兼容旧调用点）。 */
bool rx_radio_send(vk_pkt_type_t type, const void *payload, uint8_t len);

/**
 * 经统一调度发送一包。timeout_ms 是"等在途名额"的上限（含 NO_MEM 退避预算）。
 * 返回 false 表示本包没发出去（原因见 rx_radio_last_error / 统计计数）。
 * 只允许在任务上下文调用；绝不能从 ESP-NOW 回调里调（回调里不能等）。
 */
bool rx_radio_send_prio(vk_pkt_type_t type, const void *payload, uint8_t len, rx_tx_prio_t prio,
                        uint32_t timeout_ms);

/** 在途包太多 → 周期性业务（心跳）应当降频或跳过。 */
bool rx_radio_tx_congested(void);

/* ---- 诊断计数（崩溃取证 / 现场排查用）---- */
uint32_t rx_radio_tx_ok(void);
uint32_t rx_radio_tx_nomem(void);
uint32_t rx_radio_tx_fail(void);
uint32_t rx_radio_tx_timeout(void);
uint32_t rx_radio_tx_cb_lost(void);
uint32_t rx_radio_tx_dropped_lowprio(void);
uint32_t rx_radio_tx_inflight(void);
/** 最近一次 esp_now_send 的错误码 (0 = 成功 / 还没发过)。 */
int rx_radio_last_error(void);
