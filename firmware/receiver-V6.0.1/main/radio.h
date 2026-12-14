#pragma once

#include "vk_protocol.h"

#include "esp_err.h"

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

/* ===================== 契约 §1（docs/OTA_STABILITY_CONTRACT.md）=====================
 * 以下声明由主 Agent 冻结，A1 只实现、不改签名。
 */

/* 发送状态：OK = 正常；FAULT = 检测到回调丢失/状态不可信，需要排空后才能恢复 */
typedef enum {
    RX_TX_STATE_OK = 0,
    RX_TX_STATE_FAULT = 1,
} rx_tx_state_t;

/*
 * OTA 专用：严格单包在途的同步提交。
 *   语义：成功返回 = "这一包的发送完成回调已经回来"（ESP_NOW_SEND_SUCCESS 或 FAIL 都算回来了，
 *   但只有 SUCCESS 才返回 true；FAIL 返回 false 并计入 tx_fail）。
 *   任何超过 deadline_us（esp_timer_get_time 的绝对微秒）的等待都以 false 返回。
 *   不允许在 ISP/回调上下文调用。
 */
bool rx_radio_send_ota_sync(const void *payload, uint8_t len, int64_t deadline_us);

rx_tx_state_t rx_radio_tx_state(void);

typedef struct {
    uint32_t submitted;      /* 提交次数 */
    uint32_t cb_ok;          /* 成功回调次数 */
    uint32_t cb_fail;        /* 失败回调次数（空口失败） */
    uint32_t nomem;          /* ESP_ERR_ESPNOW_NO_MEM 次数 */
    uint32_t slot_timeout;   /* 等名额超时次数 */
    uint32_t cb_lost;        /* 回调丢失（进入 FAULT）次数 */
    uint32_t dropped_lowprio;/* 心跳等低优先级被放弃次数 */
    uint32_t inflight;       /* 当前在途 */
    uint32_t peak_inflight;  /* 峰值在途 */
    int32_t  last_err;       /* 最近一次 esp_now_send 错误码 */
    uint32_t max_wait_us;    /* 观测到的最长一次名额/回调等待 */
    uint32_t mode_inflight;  /* 当前配置的在途上限（OTA 基线应为 1） */
} rx_tx_stats_t;

void rx_radio_tx_stats(rx_tx_stats_t *out);

/* ============================ 契约 §1 之外的新增 ============================ */

/* OTA 严格单包在途基线（契约 §1 要求 == 1，且是硬编码不变量，不做可调参数）：
 * inflight > 1 时，回调与包的对应关系在 IDF 6.0.1 里无法证明
 * （esp_now_send_info_t = wifi_tx_info_t，只有地址/ifidx/速率/状态，没有任何应用层 tag）。 */
#define VK_TX_OTA_INFLIGHT 1u
/* FAULT 恢复前的静默窗口：这段时间内没有新回调，才允许单包试探恢复。 */
#define VK_TX_QUIET_MS 400u

/*
 * 注入"OTA 会话是否进行中"的判据（避免 radio.c include ota_relay.h 造成循环依赖）。
 * 由 app_main.c / ota_relay.c 侧在 init 之后调用一次即可；不调用时默认为"不在 OTA"。
 * 作用：OTA 期间低优先级(BEAT)包直接放弃，把空口全给 OTA。
 */
void rx_radio_set_ota_active_fn(bool (*fn)(void));
/* 同上，直接置标志（两次调用之间由调用方自己维护 true/false）。两者取逻辑或。 */
void rx_radio_set_ota_active(bool active);

/*
 * 一行式 TX 摘要（契约 §1 全部计数 + FAULT 诊断）。
 * 内部自带 5 s 限流：调用方（A2/A5）可以按 5 s 节奏调，多调也不会刷屏。
 * 每包路径里绝不打印日志，所以现场排查只有这一个出口。
 */
void rx_radio_tx_log_summary(const char *why);

/* --- 额外诊断（不在冻结结构里，也不复用其语义，避免污染契约计数）--- */
uint32_t rx_radio_tx_spurious_cb(void); /* 在途为 0 时仍收到回调（重复/迟到）的次数 */
uint32_t rx_radio_tx_late_cb(void);     /* FAULT 内到达的迟到回调次数（孤儿归账） */
uint32_t rx_radio_tx_submit_err(void);  /* esp_now_send 的可重试错误(非 NO_MEM)次数 */
uint32_t rx_radio_tx_fault_up_ms(void); /* 当前 FAULT 已持续多久（OK 时为 0） */

/* ============================== 原有对外接口 ============================== */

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
 * 经统一调度发送一包（异步：提交成功 ≠ 空口送达）。
 * timeout_ms 是"等名额 / NO_MEM 退避"的**绝对上限**（两个等待都服从它，且不超过
 * 该优先级的基线：BEAT 0 ms、CTRL 60 ms、OTA 120 ms；传 0 就真的不等待）。
 * 返回 false 表示本包没发出去（原因见 rx_radio_last_error / 统计计数）。
 * 只允许在任务上下文调用；绝不能从 ESP-NOW 回调里调（回调里不能等）。
 */
bool rx_radio_send_prio(vk_pkt_type_t type, const void *payload, uint8_t len, rx_tx_prio_t prio,
                        uint32_t timeout_ms);

/** 在途包太多 / 发送状态不可信（FAULT）→ 周期性业务（心跳）应当降频或跳过。 */
bool rx_radio_tx_congested(void);

/* ---- 诊断计数（崩溃取证 / 现场排查用；语义见 rx_tx_stats_t）---- */
uint32_t rx_radio_tx_ok(void);              /* = cb_ok */
uint32_t rx_radio_tx_nomem(void);
uint32_t rx_radio_tx_fail(void);            /* = cb_fail（空口失败） */
uint32_t rx_radio_tx_timeout(void);         /* = slot_timeout */
uint32_t rx_radio_tx_cb_lost(void);
uint32_t rx_radio_tx_dropped_lowprio(void);
uint32_t rx_radio_tx_inflight(void);
/** 最近一次 esp_now_send 的错误码 (0 = 成功 / 还没发过)。 */
int rx_radio_last_error(void);

/* ===================== 契约 §4.3(b) ESP-NOW OTA 发射功率 =====================
 *
 * 单位约定（与 IDF esp_wifi_set_max_tx_power 一致）：参数是 **0.25 dBm 单位**的
 * 整数档位，不是 dBm。esp_wifi.h 注释给出的范围是 [8, 84]（= 2 dBm ~ 20 dBm），
 * 且驱动会按映射表对齐到 {8,20,28,34,44,52,56,60,66,72,80}，读回值可能与请求值不同。
 *
 * 重要口径：这里说的都是 **驱动配置档位**（esp_wifi_set_max_tx_power /
 * esp_wifi_get_max_tx_power 的值），**不是射频实测功率**。PA 输出还要受 PHY init
 * data、国家码 max_tx_power、供电跌落与天线插损影响；要看真实空口功率只能靠仪器/
 * 温升曲线，不能用这个返回值下结论。
 */

/* 请求档位（0.25 dBm 单位）：56 = 14 dBm。实测不稳才往上调 60(15dBm)/64(16dBm)。 */
#define RECEIVER_OTA_TX_POWER_QDBM 56

/* 进入 / 退出 OTA 功率档（契约 §1(b) 冻结签名）。
 *   enter: 保存原值 → 设 RECEIVER_OTA_TX_POWER_QDBM → 读回实际值并写日志；
 *          幂等（已进入则不重复保存/设置）；未 esp_wifi_init/esp_now_init 时返回
 *          ESP_ERR_INVALID_STATE 且**不改**任何状态。
 *   exit : 仅在真的保存过原值时恢复一次；幂等；未就绪同样返回 ESP_ERR_INVALID_STATE。
 * 只允许在任务上下文调用：内部会调 esp_wifi_set/get_max_tx_power（阻塞、走 WiFi 锁），
 * **绝不允许**从 ESP-NOW 的 on_send / on_recv 回调或中断里调。 */
esp_err_t rx_radio_ota_power_enter(void);
esp_err_t rx_radio_ota_power_exit(void);

/* 当前驱动档位（0.25 dBm 单位，esp_wifi_get_max_tx_power 的原值）。
 * 未就绪 / 读失败 / 处于中断上下文时返回 -1。 */
int rx_radio_tx_power_get(void);

/* OTA 发送统计一行式只读出口（诊断用，不改变任何状态）。
 * 格式：[RADIO] ota_tx_total=.. ota_tx_success=.. ota_tx_fail=.. ota_retry=..
 *             ack_timeout=.. max_inflight=.. peak=.. nomem=.. cblost=..
 * 其中 ota_retry / ack_timeout 是**块级**统计，radio 层没有这个信息，固定输出 0，
 * 由 ota_relay 侧打印（不要在这里造数）。 */
void rx_radio_log_ota_stats(const char *why);
