#pragma once

#include "vk_protocol.h"

#include <stdbool.h>
#include <stdint.h>

typedef void (*radio_rx_cb_t)(const uint8_t mac[6], const vk_hdr_t *hdr, const uint8_t *payload, void *ctx);

void radio_init(radio_rx_cb_t cb, void *ctx);
/** Enable ESP-NOW connectionless power save (web/NVS eco). */
void radio_set_modem_sleep(bool enable);
/** Hold RF awake for Voice — call on PTT down. */
void radio_modem_boost(void);
/** Release RF hold after Voice up. */
void radio_modem_unboost(void);
bool radio_has_peer(void);
void radio_get_peer(uint8_t mac[6]);
/** 原子判断: 已配对且 peer 就是这个 mac (收包过滤用, 避免 has/get 之间的竞态)。 */
bool radio_peer_matches(const uint8_t mac[6]);
void radio_clear_peer(void);
void radio_set_peer(const uint8_t mac[6]);
bool radio_send(vk_pkt_type_t type, const void *payload, uint8_t len);
/**
 * 非阻塞发送：把包投进异步通道，由独立任务真正调用 radio_send。
 *
 * 存在的理由只有一条: **ESP-NOW 接收回调里绝对不能等发送信号量**。
 * 接收回调与发送完成回调跑在同一个 WiFi 任务里, 在回调里 xSemaphoreTake(s_tx_sem)
 * 等 30 ms 的结果必然是"等到超时"——因为唯一能 Give 它的 on_send 正被自己挡在后面。
 * OTA 的块 ACK 就是这样被丢掉的: 接收端等不到 ACK → 整块重传 (18 包) → 越传越糟。
 * 回调里只做一次 memcpy + 队列投递 (微秒级), 真正的发送交给 tx_task。
 */
bool radio_send_async(vk_pkt_type_t type, const void *payload, uint8_t len);
/** 异步通道因队列满丢掉的包数（诊断用）。 */
uint32_t radio_async_dropped(void);
bool radio_send_audio(const int16_t *samples, size_t count);
void radio_send_pair_req(void);
bool radio_tx_ready(void);
