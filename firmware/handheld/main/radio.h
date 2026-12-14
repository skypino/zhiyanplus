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

/* ---------------------------------------------------------------- 异步通道 */
/*
 * 异步发送通道（回调安全）。
 *
 * 存在的理由只有一条: **ESP-NOW 接收回调里绝对不能等发送完成**。
 * 接收回调与发送完成回调跑在同一个 WiFi 任务里, 在回调里
 * 等"上一包的发送完成" = 自己等自己, 必然超时 —— OTA 的块 ACK 就是这样
 * 被整批丢掉的。回调里只做一次 memcpy + 队列投递, 真正的发送交给 radio_tx。
 *
 * 通道分级（2024 修复: 原来只有一个深度 4 的队列, ACK 与 INFO 互相挤占,
 * 队列满就静默丢 ACK → 块预算被打穿）:
 *   · OTA_ACK —— 独占队列, 永不被 INFO/业务包挤掉; 队列满时挤掉最旧的 ACK
 *                (最旧的那条对应的块接收端早已重传, 保留它没有价值)。
 *   · INFO    —— 单槽合并 (coalesce): 只保留最新一份状态快照, 旧的自然作废;
 *                发送时排在所有 ACK 之后, 绝不抢占块 ACK。
 *   · NORMAL  —— 普通业务包, 可丢。
 */
typedef enum {
    RADIO_ASYNC_NORMAL = 0,  /* 普通业务: 可丢 */
    RADIO_ASYNC_INFO = 1,    /* OTA 状态快照: 合并, 可丢 (可被更新的覆盖) */
    RADIO_ASYNC_OTA_ACK = 2, /* OTA 块 ACK: 不可静默丢, 顺序必须与块一致 */
} radio_async_chan_t;

/** 显式指定通道投递（不阻塞，回调里可用）。返回 false = 已被丢弃（已计数）。 */
bool radio_send_async_chan(radio_async_chan_t chan, vk_pkt_type_t type, const void *payload, uint8_t len);

/**
 * 兼容入口：按包类型自动分通道
 * (VK_PKT_OTA_ACK → OTA_ACK；VK_PKT_OTA_INFO → INFO；其余 → NORMAL)。
 */
bool radio_send_async(vk_pkt_type_t type, const void *payload, uint8_t len);

/** 异步通道因丢弃/合并掉的包数之和（诊断用，保留旧语义）。 */
uint32_t radio_async_dropped(void);

typedef struct {
    uint32_t ota_ack_queued;  /* 块 ACK 成功入队次数 */
    uint32_t ota_ack_drop;    /* 块 ACK 被丢弃次数（含被新 ACK 挤掉的旧 ACK） */
    uint32_t ota_info_queued; /* INFO 入队(覆盖)次数 */
    uint32_t ota_info_drop;   /* INFO 丢弃次数 */
    uint32_t ota_info_merged; /* INFO 被更新的快照覆盖次数 */
    uint32_t biz_queued;      /* 普通业务包入队次数 */
    uint32_t biz_drop;        /* 普通业务包丢弃次数 */
    uint32_t q_evicted;       /* ACK 队列满时被挤掉的最旧 ACK 数（已计入 ota_ack_drop） */
    uint32_t q_peak;          /* 同时在队(pending)的包数峰值 */
    uint32_t retry_ok;        /* 发送任务内有界退避重试成功的次数 */
    uint32_t retry_fail;      /* 重试次数耗尽仍失败的次数（已计入对应 drop） */
} radio_txq_stats_t;

void radio_txq_stats(radio_txq_stats_t *out);
/** 打一行统计摘要到串口（why 只是标签，便于定位是谁在打印）。 */
void radio_txq_log(const char *why);

/* ------------------------------------------------- 发送事务（代际令牌） */
/*
 * ESP-NOW 的发送完成回调 (esp_now_send_info_t) **不携带任何应用层 tag** ——
 * 结构体里只有地址/速率/状态, 没有可以回带事务号的位置。所以"这次回调
 * 属于哪一次发送"必须由发送侧自己记账, 机制是**代际令牌 + FAULT 静默窗口**:
 *
 *   1. 提交前在临界区里领一个令牌 s_tx_owner = 新代数 (0 表示无人持有),
 *      同时记账 deadline。整个通道**严格单包在途**。
 *   2. 回调只要看到 s_tx_owner != 0 就把它清零 = 结束那次事务。
 *   3. 过期 (VK_TX_BUSY_TIMEOUT_MS) 的持有者**不会**被"归还名额":
 *      它被判死 (记录 s_tx_dead_gen), 通道进入 FAULT, 并停止一切提交。
 *      回调落在 FAULT 期间 → s_tx_owner == 0 → 判为 stale_cb 丢弃,
 *      它不可能清掉任何新事务 (因为 FAULT 期间根本不允许提交新的)。
 *   4. 只有"进入 FAULT 后 ≥ VK_TX_QUIET_MS 且最后一个回调也静默 ≥ VK_TX_QUIET_MS"
 *      才退出 FAULT。旧的 tx_busy_heal 直接 Give 信号量, 于是迟到的旧回调
 *      会去清掉**新**事务的 busy / 多给一次信号量 → 两个发送者同时以为
 *      自己拥有发送权。现在这条路被彻底删掉了。
 */
typedef enum {
    RADIO_TX_OK = 0,
    RADIO_TX_FAULT = 1, /* 回调丢失/账目不可信, 静默窗口内一律不许提交 */
} radio_tx_state_t;

radio_tx_state_t radio_tx_state_get(void);

typedef struct {
    uint32_t submitted;    /* 成功领取令牌并提交的次数 */
    uint32_t cb_total;     /* 收到的发送完成回调总数 */
    uint32_t cb_ok;        /* 其中 ESP_NOW_SEND_SUCCESS */
    uint32_t cb_fail;      /* 其中 ESP_NOW_SEND_FAIL（空口失败，算"回来了"） */
    uint32_t stale_cb;     /* 无在途事务时到达的迟到回调（已丢弃） */
    uint32_t lost_cb;      /* 超过 deadline 没有回调（进入 FAULT）的次数 */
    uint32_t fault_enter;  /* 进入 FAULT 的次数 */
    uint32_t blocked;      /* 因 FAULT / 等不到名额而拒绝提交的次数 */
    uint32_t inflight;     /* 当前在途 (0/1) */
    uint8_t  dead_gen;     /* 最近一次被判死的令牌 */
} radio_tx_stats_t;

void radio_tx_stats(radio_tx_stats_t *out);

bool radio_send_audio(const int16_t *samples, size_t count);
void radio_send_pair_req(void);
/** true = 现在可以立刻提交一包（无在途事务且不处于 FAULT）。 */
bool radio_tx_ready(void);
