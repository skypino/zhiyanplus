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

/* ACK.seq 的特殊值：FINISH 没有 seq，用"总块数"回报（见 OTA_DESIGN §6 的 ACK(fin)） */
/* STAT.state 与 vk_ota_info_t.state 同义：0 idle / 1 receiving / 2 verifying / 3 done */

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
 */
void ota_relay_on_radio(uint8_t type, const uint8_t *payload, uint8_t len);

/** 是否正在升级（receiving/verifying）。可用于暂停音频等抢带宽的动作。 */
bool ota_relay_active(void);
