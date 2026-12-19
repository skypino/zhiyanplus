#pragma once

#include "vk_hid.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void vk_usb_init(void);
bool vk_usb_hid_ready(void);
/** One attempt. False if the host has not accepted the report yet — caller must retry.
 *  A dropped all-zero report leaves modifiers stuck until USB unplug. */
bool vk_usb_try_report(uint8_t modifiers, uint8_t keycode);
void vk_usb_send_report(const vk_hid_report_t *r);
void vk_usb_cdc_printf(const char *fmt, ...);

/* ---- CDC 出站（契约：docs/OTA_STABILITY_CONTRACT.md §3）----
 *
 * 只有一个写入者（内部 cdc_tx_task），生产者只往队列里放记录：
 *   · 文本日志走 VK_CDC_CH_TEXT：可丢，绝不阻塞调用者；
 *   · OTA 二进制帧走 VK_CDC_CH_OTA：整帧原子、优先出队、不允许静默丢弃。
 * 文本与二进制绝不交错：出队时 OTA 恒优先，且一帧 = 一条记录 = 一次完整写出。
 */
typedef enum {
    VK_CDC_CH_TEXT = 0, /* 普通日志：可丢 */
    VK_CDC_CH_OTA  = 1, /* OTA 二进制帧（ACK/STAT）：不可静默丢 */
} vk_cdc_chan_t;

/**
 * 二进制帧入队（不阻塞；最多等 timeout_ms 拿一个队列名额）。
 * 返回 false = 已明确丢弃（计数 + 日志），调用者不要再等它到达。
 * 内部另有一道硬上限：任何调用者最多等 VK_CDC_OTA_WAIT_MS(20 ms)，
 * 所以从 USB 回调上下文调用也不会把 UAC 麦克风卡住。
 * 帧长上限 = VK_CDC_OTA_SLOT_BYTES(128 B)：超长帧整帧拒绝，绝不会半帧出去。
 */
bool vk_usb_cdc_send_frame(const void *data, size_t len, uint32_t timeout_ms);

/** 出站统计：dropped 由接收端塞进 STAT 扩展字段给 Web 看（A2 负责）。
 *  queued/sent 按"记录"计（文本会按槽长拆成多条记录，OTA 一帧一条）；
 *  lock_timeouts = 拿不到槽位（队列满）或用满等待预算而放弃的次数。 */
typedef struct {
    uint32_t queued;
    uint32_t sent;
    uint32_t dropped;
    uint32_t short_writes;
    uint32_t lock_timeouts;
} vk_cdc_tx_stats_t;

/** 非原子的近似快照（每个字段自身是 32 位原子读写），够统计展示用。 */
void vk_usb_cdc_tx_stats(vk_cdc_tx_stats_t *out);

/** 纯文本日志入口（原语义保留）。命中 0xA5 0x5A 帧头的写入会自动改走
 *  vk_usb_cdc_send_frame()，防止历史调用者把二进制帧喂进可丢的文本通道。 */
void vk_usb_cdc_write(const void *data, size_t len);
uint32_t vk_usb_unix_time(void);
void vk_usb_set_unix_time(uint32_t unix_time);
/** 把 Unix 时间戳格式化为北京时间 "YYYY-MM-DD HH:MM:SS" (UTC+8, 不依赖 TZ);
 *  unix_time == 0 (未授时) 时输出 "n/a"。 */
void vk_usb_format_time(uint32_t unix_time, char *out, size_t out_len);
/** 把 OTA 期间被推迟的 NVS 写（时间）落盘；会话进行中调用是安全的 no-op。 */
void vk_usb_nvs_flush(void);
/** Re-send last backlight duty to the paired handheld (no-op if unpaired). */
void vk_usb_push_backlight(void);
/** Re-send idle-blank flag to the paired handheld (no-op if unpaired). */
void vk_usb_push_idle(void);
/** Re-send RF eco flag to the paired handheld (no-op if unpaired). */
void vk_usb_push_eco(void);
/** Cache handheld telemetry from ESP-NOW heartbeat/status. */
void vk_usb_hh_update(uint8_t battery, uint8_t flags);
void vk_usb_hh_tick(uint32_t now_ms);
/** True while a handheld has spoken recently and a peer is bound. */
bool vk_usb_hh_linked(void);
/** Immediately push wall clock to paired handheld via heartbeat. */
void vk_usb_push_time(void);
/** Audio path diagnostics for the CDC "A?" command. */
void vk_usb_audio_stat_rx(const int16_t *samples, size_t count);
void vk_usb_audio_stat_drop(void);
