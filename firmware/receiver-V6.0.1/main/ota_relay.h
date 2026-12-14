#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * OTA 中继：浏览器 --USB CDC--> 接收端 --ESP-NOW--> 手持端
 * 设计文档：docs/OTA_DESIGN.md（§3 ESP-NOW 协议 / §4 串口帧 / §5.2 接收端职责）
 *
 * 【线程模型】—— 这三条是本文档的全部要点
 *   1. tud_cdc_rx_cb 里只做"组帧 + 入队"，绝不做 ESP-NOW 发送或等 ACK：
 *      那是 usb 任务上下文，阻塞它等于阻塞 USB（UAC 麦克风会直接断流）。
 *   2. ota_task（独立任务，栈 8192 / prio 4）负责拆包 → 连续发 OTA_DATA →
 *      阻塞等手持端 OTA_ACK → 回串口 ACK。
 *   3. 背压：串口 ACK 只在拿到手持端 ACK 之后才发，web 收到才发下一块。
 *      所以接收端同时只有一块（默认 4 KB）在飞，无 PSRAM 也够。
 *
 * 【为什么和文本命令互不影响】
 *   只有帧头 0xA5 0x5A 才进二进制状态机，其余字节原样交给原来的文本行解析。
 *   组帧状态机按字节推进，USB 把一帧拆成任意段到达都能接上。
 */

/* ---- 串口二进制帧（web ↔ rx，小端）----
 *
 *   +------+------+------+--------+-------------+--------+
 *   | 0xA5 | 0x5A | type | len LE |  payload    | crc16  |
 *   +------+------+------+--------+-------------+--------+
 *      1      1      1       2        len          2
 *
 *   crc16 = vk_crc16(type + len + payload)，CCITT-FALSE（同 vk_protocol.c）
 */
#define OTA_UART_SOF0 0xA5u
#define OTA_UART_SOF1 0x5Au

#define OTA_UART_T_START  0x01u /* web→rx: total_size u32, crc32 u32, version u32, block_size u16 */
#define OTA_UART_T_CHUNK  0x02u /* web→rx: seq u16, data[]  (data <= OTA_UART_CHUNK_MAX) */
#define OTA_UART_T_FINISH 0x03u /* web→rx: 空 */
#define OTA_UART_T_ABORT  0x04u /* web→rx: 空 */
#define OTA_UART_T_ACK    0x81u /* rx→web: seq u16, status u8 */
#define OTA_UART_T_STAT   0x82u /* rx→web: sent u32, acked u32, state u8 */

/* 单块数据上限：与 web 端契约一致（一块 4 KB），超出这个数就拒绝 START。
 * 接收端缓冲 = 这个数 + 2（seq），无 PSRAM 也放得下。 */
#define OTA_UART_CHUNK_MAX 4096u
/* 允许的最长载荷（CHUNK: seq u16 + data） */
#define OTA_UART_PAYLOAD_MAX (OTA_UART_CHUNK_MAX + 2u)

/* ACK.status —— 与 web 的解读保持一致（web 把 1 当成"重发这一块"） */
#define OTA_UART_ST_OK   0u /* 该块已被手持端确认（或 START/FINISH 成功） */
#define OTA_UART_ST_FAIL 1u /* 本块没成功：重传耗尽 / 手持端报错 / 状态不对。
                             * web 会重发该块若干次；仍失败时应由 web 发 ABORT 收场。 */

/*
 * ACK.status 只有 0/1 两个值，**失败原因不进 status**（改它等于改协议，
 * 而且 web 把任何非 0 都当"重发这一块"）。原因分三处落地：
 *   1. 串口日志：一条 "blk N failed: <原因> after X attempts (连续失败 K 块…)"；
 *   2. STAT 扩展字节 +77（下面 ota_relay_blk_result_t 的枚举值）；
 *   3. RTC 崩溃标记（stage=5 + block/index）。
 * 这样"web 只看到 status=1"的时候，现场仍然能判断是预算/空口/对端哪一层的问题。
 */
typedef enum {
    OTA_RELAY_BLK_OK = 0,            /* 手持端确认 */
    OTA_RELAY_BLK_BUDGET = 1,        /* 本块总预算（6000 ms）耗尽 */
    OTA_RELAY_BLK_TXFAIL = 2,        /* 无线提交失败（名额/驱动/回调丢失） */
    OTA_RELAY_BLK_ACK_TIMEOUT = 3,   /* 发出去了，手持端没回 ACK */
    OTA_RELAY_BLK_HH_FAIL = 4,       /* 手持端明确 FAIL（分区/写入，不可恢复） */
    OTA_RELAY_BLK_BUSY_STUCK = 5,    /* 手持端一直 BUSY（旧 handle 没释放） */
    OTA_RELAY_BLK_RETRY = 6,         /* 手持端反复要求重传后次数耗尽 */
} ota_relay_blk_result_t;

/* ACK.seq 的特殊值：FINISH 没有 seq，用"总块数"回报（见 OTA_DESIGN §6 的 ACK(fin)） */
/*
 * STAT 是**按长度兼容解析**的可扩展帧（web/keymap/README.md「STAT 帧与诊断字段」）：
 *   +0  sent u32 / +4 acked u32 / +8 state u8           ← 老格式，任何版本都认
 *   +9  cdc.{queued,sent,dropped,shortWrites,lockTimeouts} 各 u32   （契约 §3）
 *   +29 radio.* 共 12 个 32 位（契约 §1 的 rx_tx_stats_t，lastErr 有符号）
 *   +77 blk_result u8（ota_relay_blk_result_t） / +78 flags u8       （本文件追加）
 *       flags: bit0 legacy（手持端从未回带 gen，代数校验降级）
 *              bit1 连续失败 ≥ 2 块
 *              bit2 radio TX 处于 FAULT
 * 短包 = 旧格式，解析器跳过缺失字段即可。
 */
/* STAT.state 与 vk_ota_info_t.state 同义：0 idle / 1 receiving / 2 verifying / 3 done */

/*
 * 会话代数（gen）与 legacy 判定（2026-02 修订）：
 *   接收端在 START 时把 s_gen（单调自增，0 保留）随 OTA_BEGIN 下发；手持端必须
 *   原样写进自己的 s_gen 并在每条 OTA_ACK / OTA_INFO 里回带。
 *   · 本会话收到过任何一条带 gen 的包 ⇒ 认定对端是新固件，此后**要求精确相等**，
 *     包括"对端回带 0"也按不匹配丢弃（旧实现是"任一方为 0 就放行"，等于
 *     一次短载荷就能把跨会话隔离静默拆掉）。
 *   · 整个会话一条都没收到 ⇒ 确认是旧固件，才允许不校验，且 legacy=true
 *     （日志 + STAT / +78 bit0）。
 *   · 迟到的旧 INFO 同样比对 gen，不匹配丢弃并计数（不许影响新会话判定）。
 */

/* ota_relay_cdc_feed() 的返回值 — 决定这个字节归谁 */
typedef enum {
    OTA_RELAY_BYTE_TEXT = 0, /* 与 OTA 无关，交给原来的文本行逻辑 */
    OTA_RELAY_BYTE_BINARY,   /* 已进入二进制帧状态机，文本路径不要再看它 */
    OTA_RELAY_BYTE_RESYNC,   /* 帧头假命中：丢掉已攒的残行，这个字节也不要 */
} ota_relay_byte_t;

/** 建队列/信号量/任务。必须在 vk_usb_init() 之前调用（CDC 回调会喂字节）。 */
void ota_relay_init(void);

/**
 * 开机自检: 上次如果是在 OTA 过程中重启的, 打印死在哪个阶段/块/包,
 * 以及当时栈与堆还剩多少。用来区分"栈溢出"与其他重启原因。
 * 必须在 ota_relay_init() 之后、开始收包之前调用。
 *
 * 记录里还带契约 §4 的片内温度字段（schema = 0x4F544132）。schema 不匹配时
 * 明确标注"旧记录、跳过不解析"，绝不把上一版结构留下的随机字节当温度报出来。
 * RTC 内存断电即失，所以这条串口输出才是主证据 —— 它必须能贴给别人看。
 */
void ota_relay_report_last_crash(void);

/**
 * 从 CDC 收到的下一个字节喂进组帧状态机。
 * 只允许在 tud_cdc_rx_cb（usb 任务）里调用：内部不阻塞，最多一次 4 KB memcpy。
 */
ota_relay_byte_t ota_relay_cdc_feed(uint8_t b);

/**
 * 手持端回来的 OTA 包（VK_PKT_OTA_ACK / VK_PKT_OTA_INFO）。
 * 由 ESP-NOW 接收回调调用：只记录 + 给信号量，不阻塞。
 * 迟到/异代的包在这里就被丢掉并计数（见上面 gen 说明）。
 */
void ota_relay_on_radio(uint8_t type, const uint8_t *payload, uint8_t len);

/** 是否正在升级（receiving/verifying）。可用于暂停音频等抢带宽的动作。 */
bool ota_relay_active(void);

/*
 * 【时序预算】所有等待都用 esp_timer 的绝对 deadline，嵌套等待一律取
 * min(名义超时, 剩余预算)，见 ota_relay.c 文件头"块预算 6000 ms 的推导"：
 *   块  : 6000 ms 时间闸门（贯穿到每个分包） < web OTA_ACK_TIMEOUT 8000 ms（余 2 s）
 *   BEGIN: 20000 ms < web OTA_START_TIMEOUT 25000 ms（余 5 s）
 *   FINISH:16000 ms < web OTA_FINISH_TIMEOUT 30000 ms（余 14 s）
 * 任何一端改数字都必须重算这张表（web 侧 otaAssertBudgets() 会在页面初始化时核对）。
 *
 * 【日志节奏】会话进行中每 5 s 一条诊断摘要（温度/无线/堆/栈由
 * chip_temp_log_ota_diag() 统一出口），BEGIN 成功、连续失败、进入 TX FAULT
 * 这三类状态变化立即输出。
 *
 * 【低功耗三件套的时机（契约 §4.3(d)，实现细节见 ota_relay.c 的配对表）】
 *   进入：on_start() 全部校验通过、上一代收摊（session_teardown）之后、发 OTA_BEGIN
 *         之前，各调一次 status_led_set_ota_mode(true) 与 rx_radio_ota_power_enter()；
 *         进入时固定三行 `[POWER] OTA START gen=%u size=%lu` /
 *         `[POWER] ota_tx_power_requested=%d` / `[POWER] espnow_inflight_limit=%d`；
 *         功率 enter 失败只记错并留在会话状态里，**不中止 OTA**（功率不是正确性前提）。
 *   退出：唯一两个出口是 session_teardown()（START 覆盖/ABORT/uart-idle/BEGIN 未确认/
 *         手持端 FAIL/END 未确认 都走它）与 on_finish() 的成功分支（DONE）；
 *         由 ota_relay.c 内部的 s_lp_entered 保证"进入几次就退出几次"，
 *         退出时先 `[POWER] OTA FINISH gen=%u acked=%u/%u`，再
 *         rx_radio_ota_power_exit()（`[POWER] restoring_tx_power=…` 由 radio.c 打）
 *         与 status_led_set_ota_mode(false)。
 *   统计：`[RADIO]` 两行只在 5 s 节拍与会话收口出现 —— 一行 rx_radio_log_ota_stats()，
 *         一行块级 `[RADIO] blk_retry=%lu ack_timeout=%lu blk_fail=%lu blk_ok=%lu gen=%u`
 *         （后 4 个计数按会话清零）；块失败另有 `[OTA-ABN]` 明细，每会话至多 3 条。
 *   上下文：以上接口只能从 ota_task 调用，ESP-NOW / USB 回调里一律不碰。
 */
