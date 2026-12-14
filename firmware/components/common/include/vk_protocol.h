#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define VK_MAGIC            0x4B56u /* 'VK' */
#define VK_PROTO_VER        1u
#define VK_ESPNOW_CHANNEL   1
#define VK_ESPNOW_MAX       250
#define VK_HDR_SIZE         8
#define VK_AUDIO_SAMPLES    120
#define VK_AUDIO_BYTES      (VK_AUDIO_SAMPLES * 2)
#define VK_SAMPLE_HZ        16000
#define VK_TZ_DEFAULT_MIN   480 /* UTC+8 */
#define VK_HB_MS            400
#define VK_HB_TIMEOUT_MS    1600

typedef enum {
    VK_PKT_PAIR_REQ   = 1,
    VK_PKT_PAIR_ACK   = 2,
    VK_PKT_KEY        = 3,
    VK_PKT_AUDIO      = 4,
    VK_PKT_STATUS     = 5,
    VK_PKT_HEARTBEAT  = 6,
    VK_PKT_BACKLIGHT  = 7, /* rx → handheld: PWM duty 0–255 */
    VK_PKT_OSD        = 8, /* rx → handheld: colored English word / clear */
    VK_PKT_IDLE_BLANK = 9, /* rx → handheld: idle backlight blank enable */
    VK_PKT_ECO        = 10, /* rx → handheld: ESP-NOW connectionless RF eco */
    /* ---- OTA (rx → handheld 下发固件) ---- */
    VK_PKT_OTA_BEGIN  = 11, /* rx → hh: 总长/CRC32/版本/块大小 */
    VK_PKT_OTA_DATA   = 12, /* rx → hh: 块号 + 块内序号 + 数据 */
    VK_PKT_OTA_END    = 13, /* rx → hh: 请求校验并切换分区 */
    VK_PKT_OTA_ACK    = 14, /* hh → rx: 块确认 / 请求重传 */
    VK_PKT_OTA_INFO   = 15, /* hh → rx: 当前状态查询的响应 */
    VK_PKT_OTA_ABORT  = 16, /* 双向: 中止本次升级 */
} vk_pkt_type_t;

#define VK_BL_DEFAULT   64u /* ≈25% — matches board.h soft backlight */
#define VK_OSD_TEXT_MAX 8
#define VK_OSD_FLAG_CLEAR (1u << 0)

typedef enum {
    VK_KEY_VOICE = 0,
    VK_KEY_YES   = 1,
    VK_KEY_NO    = 2,
} vk_key_id_t;

typedef enum {
    VK_ACT_UP   = 0,
    VK_ACT_DOWN = 1,
} vk_act_t;

#define VK_STAT_CHARGING  (1u << 0)
#define VK_STAT_CHG_DONE  (1u << 1)
#define VK_STAT_TALKING   (1u << 2)

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t  ver;
    uint8_t  type;
    uint16_t seq;
    uint8_t  len;
    uint8_t  flags;
} vk_hdr_t;

typedef struct __attribute__((packed)) {
    uint8_t mac[6];
    uint8_t ver;
    uint8_t _pad;
} vk_pair_req_t;

typedef struct __attribute__((packed)) {
    uint8_t  mac[6];
    uint8_t  ver;
    uint8_t  _pad;
    uint32_t unix_time;
} vk_pair_ack_t;

typedef struct __attribute__((packed)) {
    uint8_t key;
    uint8_t action;
} vk_key_t;

typedef struct __attribute__((packed)) {
    uint8_t  battery;
    uint8_t  flags;
    uint16_t _pad;
    uint32_t unix_time;
} vk_heartbeat_t;

typedef struct __attribute__((packed)) {
    uint8_t battery;
    uint8_t flags;
} vk_status_t;

typedef struct __attribute__((packed)) {
    uint8_t duty; /* LEDC 8-bit: 0 = off, 255 = full */
} vk_backlight_t;

typedef struct __attribute__((packed)) {
    uint16_t color; /* RGB565 */
    uint8_t  flags; /* VK_OSD_FLAG_CLEAR */
    uint8_t  len;   /* bytes used in text[0..len) */
    char     text[VK_OSD_TEXT_MAX];
} vk_osd_t;

typedef struct __attribute__((packed)) {
    uint8_t enabled; /* 0 = off (always lit), 1 = blank after idle */
    uint8_t _pad;
    uint16_t timeout_sec; /* 0 = default (20s); reserved for Phase 1B */
} vk_idle_blank_t;

typedef struct __attribute__((packed)) {
    uint8_t enabled; /* 0 = RF always on, 1 = connectionless wake window */
    uint8_t _pad;
} vk_eco_t;

/*
 * ---- OTA 载荷 ----
 *
 * 尺寸约束: ESP-NOW 单包上限 VK_ESPNOW_MAX(250), 扣掉 VK_HDR_SIZE(8) 剩 242。
 * vk_ota_data_t = 2+2+1+1+2+234 = 242, 正好用满, 不要再加字段。
 *
 * 可靠性模型: ESP-NOW 无 ACK、会丢包, 所以做成"块"级传输 ——
 * 一块 = block_size 字节, 拆成多个 OTA_DATA; 手持端收齐一块后校验 CRC16,
 * 通过才回 OTA_ACK(OK), 否则回 OTA_ACK(RETRY), 接收端重发整块。
 * 全局再用 CRC32 兜底, 只有校验通过才允许切换启动分区。
 */
#define VK_OTA_DATA_MAX 234

/*
 * BEGIN / END 的 ACK 专用块号。
 *
 * 为什么必须与真实块号区分开:
 *   START 的 ACK 和"块 0 写成功"的 ACK 如果都用 block=0, 接收端在
 *   `wait_ota_ack(0)` 里分不出手里这条到底是哪一个。
 *   典型翻车: 擦除比预期慢, 接收端 1.2 s 超时后重发 BEGIN;
 *   手持端补发的 BEGIN ACK(0) 迟到, 正好落在"等块 0"的窗口里,
 *   于是块还没写就被判成功, 直到最后 CRC32 才发现 —— 整次升级报废。
 *   用 0xFFFF 这个不可能出现的块号 (1.6 MB / 4 KB = 410 块) 彻底隔离。
 */
#define VK_OTA_SEQ_BEGIN 0xFFFFu
#define VK_OTA_SEQ_END   0xFFFEu
#define VK_OTA_BLOCK_DEFAULT 4096u /* 一块 4 KB: 手持端 RAM 放得下, 重传代价也可接受 */
#define VK_OTA_BLOCK_MAX 8192u
#define VK_OTA_VER_LEN 16

typedef enum {
    VK_OTA_ACK_OK = 0,
    VK_OTA_ACK_RETRY = 1, /* 块校验失败, 请重发整块 */
    VK_OTA_ACK_FAIL = 2,  /* 不可恢复 (分区不够 / 写失败), 请中止 */
    VK_OTA_ACK_BUSY = 3,  /* 上一块还在写 flash */
} vk_ota_ack_t;

typedef struct __attribute__((packed)) {
    uint32_t total_size; /* 固件总字节数 */
    uint32_t crc32;      /* 全文件 CRC32 (OTA_END 时核对) */
    uint32_t version;    /* 供显示/回滚判断, 不做强制校验 */
    uint16_t block_size; /* 每块字节数, 必须 <= VK_OTA_BLOCK_MAX */
    uint16_t blocks;     /* 总块数 = ceil(total_size / block_size) */
    char     ver_str[VK_OTA_VER_LEN]; /* 人类可读版本, 可为空 */
    /*
     * 会话代数 (generation)。
     *
     * 为什么必须带: 接收端会先 ack_drain() 再发块, 但**迟到的旧 ACK** 只要落在
     * "本块发送 → 本块等待" 的窗口里, 就会被当成新会话的确认 —— 块号在不同会话里
     * 是从 0 重新开始的, 光靠 block 号根本区分不了。结果是"块还没写就被判成功",
     * 直到最后 CRC32 才发现, 整次升级报废 (第二次及后续升级最容易撞上, 因为第一次
     * 的重传/迟到包还留在空中)。
     *
     * 兼容性: 这是**追加字段**。旧固件 (32 B 结构) 收到 34 B 载荷时只取前 32 B,
     * 多余 2 B 忽略; 新固件读到短载荷则 gen=0, 退化成"不做代数校验"的旧行为。
     * 因此不需要改 VK_PROTO_VER —— 混版本仍能配对/升级, 只是少了这层保护。
     */
    uint16_t gen;        /* 0 = 旧固件/未提供 */
} vk_ota_begin_t;

typedef struct __attribute__((packed)) {
    uint16_t block; /* 块号, 从 0 开始 */
    uint16_t index; /* 块内包序号, 从 0 开始 */
    uint8_t  len;   /* 本包有效字节数 1..VK_OTA_DATA_MAX */
    uint8_t  last;  /* 1 = 本块最后一包 */
    /**
     * 整块的 CRC16 (vk_crc16), **只在 last 包有效**, 其余包填 0。
     *
     * 为什么必须有: 手持端把整块攒进 RAM 后, 靠它判断"这一块是不是收全且没被改坏"。
     * 没有它的话只能靠"序号连续"推断, 单比特翻转会静默写进 flash,
     * 直到 OTA_END 的全局 CRC32 才发现 —— 那时 1.7 MB 已经白传。
     */
    uint16_t block_crc;
    uint8_t  data[VK_OTA_DATA_MAX];
} vk_ota_data_t; /* 2+2+1+1+2+234 = 242, 恰好等于 ESP-NOW 载荷上限 */

typedef struct __attribute__((packed)) {
    uint16_t block;
    uint8_t  status;   /* vk_ota_ack_t */
    uint8_t  progress; /* 0..100 */
    /*
     * 本 ACK 属于哪一代会话 (echo 自 vk_ota_begin_t.gen)。
     * 追加字段: 旧固件只发前 4 B, 接收端按 len 判断, 缺失时按"不校验代数"处理。
     */
    uint16_t gen;
} vk_ota_ack_t_pkt;

typedef struct __attribute__((packed)) {
    uint32_t version;
    uint32_t total_size;
    uint8_t  state; /* 0=idle 1=receiving 2=verifying 3=done */
    uint8_t  progress;
    uint8_t  blocks_ok;
    uint8_t  _pad;
    uint16_t gen; /* 手持端当前会话代数, 供接收端判断"这只 handle 是哪一轮的" */
} vk_ota_info_t;

/* CRC32 (标准 IEEE 802.3 多项式), 用于整包校验 */
uint32_t vk_crc32(const void *data, size_t len);
/**
 * 增量 CRC32: 便于分块校验大文件而不必一次性载入内存。
 * 用法: crc = 0xFFFFFFFF; crc = vk_crc32_update(crc, buf, n); ... 最终取 ~crc。
 */
uint32_t vk_crc32_update(uint32_t crc, const void *data, size_t len);
/* CRC16-CCITT, 用于块级校验 */
uint16_t vk_crc16(const void *data, size_t len);

size_t vk_pack(uint8_t *out, size_t cap, vk_pkt_type_t type, uint16_t seq,
               const void *payload, uint8_t len);

bool vk_parse(const uint8_t *in, size_t n, vk_hdr_t *hdr, const uint8_t **payload);

bool vk_unix_is_valid(uint32_t unix_time);
void vk_unix_to_hm(uint32_t unix_time, int16_t tz_min, uint8_t *hour, uint8_t *minute);

uint16_t vk_rgb888_to_565(uint8_t r, uint8_t g, uint8_t b);
/** Keep A–Z a–z 0–9 ?!._- ; uppercase; truncate to VK_OSD_TEXT_MAX. Returns len. */
uint8_t vk_osd_sanitize(char *dst, size_t dst_cap, const char *src);
