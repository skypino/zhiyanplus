/*
 * ota_relay.c —— 接收端 OTA 中继（浏览器 → USB CDC → ESP-NOW → 手持端）
 *
 * 协议见 ../../docs/OTA_DESIGN.md，对外契约见 ota_relay.h。
 *
 * 【RAM 账】(无 PSRAM，S3 内部 SRAM 512 KB)
 *   组帧缓冲 2 槽 × 4104 B ≈ 8.2 KB + 任务栈 8 KB ≈ 16 KB 静态占用。
 *   不落盘、不留完整固件：一块 4 KB 转发完就回收，这是"背压"换来的。
 *
 * 【失败一律出声】
 *   每条错误路径都有 ESP_LOGW/ESP_LOGE；静默丢帧会让 web 端永远等 ACK，
 *   那种故障在现场最难查。
 */

#include "ota_relay.h"

#include "radio.h"
#include "vk_protocol.h"
#include "vk_usb.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "ota";

/* ============================== 可调参数 ============================== */

/*
 * 超时预算必须**小于** web 的等待预算（web/keymap/app.js），
 * 否则接收端还在重试、web 那边已经判超时并发 ABORT，两边各说各话。
 *
 *   BEGIN : 3 × 5000 + 50 × 100 = 20000 ms  <  web START  25000 ms  (余 5 s)
 *   收尾  : 8000 + 2000 + 6000 = 16000 ms   <  web FINISH 30000 ms  (余 14 s)
 *   块    : **由 OTA_BLOCK_BUDGET_MS(6000) 硬性截断** < web ACK 8000 ms (余 2 s)
 *
 * 块这一行以前写的是 "3 × 1500 + 15 × 100 = 6000 ms"，把发送时间漏在外面了：
 * 单包最坏 (名额 120 ms + 退避) × 3 次尝试 ≈ 370 ms，18 包 6.6 s，再乘 3 轮就是
 * 20 s —— 早就越过 web 的 8 s。所以块的预算不能靠"次数 × 超时"这个加和推算，
 * 必须有一个真正的时间闸门（见 OTA_BLOCK_BUDGET_MS）。
 */
/*
 * BEGIN 的等待预算。
 * 手持端收到 BEGIN 后要在 ota_wr 任务里执行 esp_ota_begin ——
 * 它会擦目标分区的首扇区, 分区越大、flash 越忙就越慢,
 * 加上任务调度, 原来 1.2 s 不够: 超时后会重发 BEGIN,
 * 而重发又撞上"擦除还没完成"的窗口, 形成连续重擦。
 * 5000 ms 是"擦首扇区 + 任务调度"的宽裕上界, 3 次重试合计 15 s,
 * 仍留在 web 的 25 s START 预算之内。
 */
#define OTA_BEGIN_TIMEOUT_MS 5000u
#define OTA_ACK_TIMEOUT_MS   1500u     /* 3 次共 4.5 s, 加 BUSY 1.5 s = 6 s < web 8 s */
#define OTA_END_TIMEOUT_MS     8000u    /* 手柄要算/读回整片 CRC32 再切分区 */
#define OTA_END_RETRY_TIMEOUT_MS 6000u
#define OTA_INFO_TIMEOUT_MS 2000u    /* 收尾失败时用 INFO 复核手柄状态 */
/* 最坏收尾 = 8 + 2 + 6 = 16 s < web 的 30 s */
#define OTA_MAX_ATTEMPT    3u        /* 一块最多发 3 次（首发 + 2 次重传） */
/*
 * 单块的**总预算**（含 18 包发送时间、重传、BUSY 等待）。
 *
 * 为什么必须有这条硬上限:
 *   重传次数 × (发送时间 + ACK 超时) 是乘积关系，不是加和 —— 一旦驱动 TX 队列
 *   被占住，单包最坏 (名额 120 ms + 退避) × 3 次尝试 ≈ 370 ms，18 包就是 6.6 s，
 *   乘 3 轮 = 20 s，早就越过 web 的 8 s 单块预算。倒挂的后果不是"慢"，而是
 *   **web 先发 ABORT 把还在跑的会话掐掉**，用户看到的是随机失败。
 * 这里把它钉成 6 s（web 8 s 的 75%），保证任何情况下都是接收端先给出结论，
 * web 的 8 s 只用来兜"接收端已经失联"。
 */
#define OTA_BLOCK_BUDGET_MS 6000u
#define OTA_ESP_NOW_PUSH   3u
/* 手持端报 BUSY 时的退避与上限: 写一块 20~40 ms, 100 ms 足够;
 * 上限 10 次 (1 s) 防止对方卡死时无限等。 */
#define OTA_BUSY_WAIT_MS   100u
/*
 * 单包发送预算（交给 radio.c 的统一 TX 调度，不是死等）。
 * 一块 18 包，每包最坏 120 ms 名额等待 → 理论最坏 2.2 s，
 * 但正常情况下一包 3~5 ms；真正的护栏是 OTA_ACK_TIMEOUT_MS 的块级预算。
 * 这里给 120 ms 是为了"队列满时短暂等待"，而不是把等待无限拉长。
 */
#define OTA_TX_WAIT_MS     120u
#define OTA_CTRL_TX_WAIT_MS 60u
/*
 * BUSY 上限分两处, 语义不同, 不要合并:
 *   · BEGIN 阶段: 手持端在擦分区, 可能要几秒 → 100 ms × 50 = 5 s;
 *   · 块传输阶段: 只等"写完上一块"(20~40 ms) → 100 ms × 15 = 2 s。
 * 块阶段若也用 50, 单块最坏 = 3×2000(重传) + 50×100(BUSY) = 11.1 s,
 * 直接超过 web 的 8 s 单块预算, 变成确定性倒挂。
 */
#define OTA_BUSY_MAX         50u /* BEGIN 阶段 */
#define OTA_BUSY_MAX_BLOCK   15u /* 块阶段 */
#define OTA_UART_IDLE_ABORT_MS 5000u /* web 掉线检测（OTA_DESIGN §7） */
#define OTA_FRAME_GAP_MS   1000u     /* 帧内字节间隔超时 → 丢半帧重新同步 */
#define OTA_STAT_EVERY     16u       /* 每 16 块主动推一次 STAT */
/*
 * 栈 8192。
 *
 * 这个任务会一路调用到 esp_now_send (WiFi 驱动), 调用链上还有
 *   · send_block 的 vk_ota_data_t (242 B, 已改 static 不再占栈)
 *   · rx_radio_send 的 uint8_t buf[VK_ESPNOW_MAX] (250 B)
 *   · ESP_LOGx 的格式化缓冲 (几百字节)
 *   · vk_usb_cdc_write (uart_ack 走这条路)
 * 4096 是贴着上限跑的: 单看每一层都不大, 叠到 WiFi 驱动里就成了
 * "升级发到一半设备重启" —— 栈溢出被 CANARY 抓到就是 panic + 重启。
 * 192 KB DRAM 里多 4 KB 换确定性, 值得。
 */
#define OTA_TASK_STACK     8192
#define OTA_TASK_PRIO      4
#define OTA_SLOT_COUNT     2u        /* 组帧中 1 槽 + 待处理 1 槽 */
#define OTA_FRAME_MAX      (3u + OTA_UART_PAYLOAD_MAX) /* type+len + payload */

/* ============================== 数据结构 ============================== */

typedef struct {
    /* buf[0]=type, buf[1..2]=len LE, buf[3..]=payload
     * crc16 正好覆盖 buf[0 .. 3+len)，所以三者必须连续存放。 */
    uint8_t  buf[OTA_FRAME_MAX];
    uint16_t len;
    bool     crc_ok;
} ota_frame_t;

/*
 * 崩溃点记录。
 *
 * 必须用 RTC_NOINIT_ATTR, 不能用 RTC_DATA_ATTR。
 * 原因: bootloader 对 RTC_DATA 段有"是否加载"的判断 (esp_image_format.c
 * 的 should_load()), 非深睡复位 (panic / INT_WDT / brownout / 软复位)
 * 会**强制把该段重新载入初始值** —— 也就是清零。
 * 结果就是: 明明崩过, 开机读到的 magic 永远是 0, 报告函数一次都不打印,
 * 这个诊断等于没做。RTC_NOINIT 段不参与这个加载判断, 复位后原样保留,
 * 所以配上 magic 校验正好 (首次上电是随机值, magic 不匹配就忽略)。
 *
 * 定义位置必须在使用点之前 —— on_finish 成功时要清 magic。
 */
typedef struct {
    uint32_t magic;
    uint32_t stage;   /* 1=begin 2=send_block 3=wait_ack 4=finish 5=abort 6=usb */
    uint32_t block;
    uint32_t index;
    uint32_t stack_left;
    uint32_t heap_free;
    uint32_t count;   /* 重启次数 */
    /* ---- 第二轮补充的取证字段（结构只能加在后面，旧值靠 magic 校验）---- */
    uint32_t gen;         /* 第几代 OTA 会话 */
    uint32_t heap_min;    /* 历史最小空闲堆 */
    uint32_t heap_largest;/* 最大连续空闲块（碎片指标） */
    uint32_t tx_err;      /* 最近一次 esp_now_send 错误码 */
    uint32_t tx_inflight; /* 崩前在途包数 */
    uint32_t ack_block;   /* 最近一次拿到的 ACK 块号 */
    uint32_t ack_status;  /* 最近一次 ACK 状态 */
    uint32_t reset_reason;/* 上一次复位原因（本段是否有效由 magic 决定） */
    uint32_t tx_nomem;    /* NO_MEM 累计 */
    uint32_t tx_timeout;  /* 名额等待超时累计 */
    uint32_t tx_cb_lost;  /* 发送完成回调丢失累计 */
} ota_crash_mark_t;

RTC_NOINIT_ATTR static ota_crash_mark_t s_mark;
#define OTA_MARK_MAGIC 0x4F54414Du /* 'OTAM' */

typedef enum {
    FR_IDLE = 0, /* 等 0xA5 */
    FR_SOF1,     /* 等 0x5A */
    FR_HDR,      /* 收 type + len */
    FR_PAYLOAD,  /* 收 payload */
    FR_CRC,      /* 收 crc16 */
} fr_state_t;

/* 会话状态，与 vk_ota_info_t.state 同义 */
typedef enum {
    OTA_ST_IDLE = 0,
    OTA_ST_RECEIVING = 1,
    OTA_ST_VERIFYING = 2,
    OTA_ST_DONE = 3,
} ota_st_t;

static QueueHandle_t s_q;         /* 队里放槽号（uint8_t），不搬 4 KB */
static SemaphoreHandle_t s_ack_sem;
static SemaphoreHandle_t s_info_sem;
static TaskHandle_t s_task;

static ota_frame_t s_slot[OTA_SLOT_COUNT];
static volatile bool s_slot_busy[OTA_SLOT_COUNT];

/*
 * ACK 的 block/status 必须原子地读与写。
 * 它们由 WiFi 任务写、由 ota_task 读, 是两个独立变量 ——
 * 分别读会读到"新的 block + 旧的 status"。
 */
static portMUX_TYPE s_ack_mux = portMUX_INITIALIZER_UNLOCKED;

/* 组帧状态（只在 usb 任务里读写） */
static fr_state_t s_fr;
static uint8_t  s_fr_hdr[3];
static uint16_t s_fr_hdr_n;
static uint16_t s_fr_need;   /* payload 长度 */
static uint16_t s_fr_pos;    /* payload 已收字节 */
static uint8_t  s_fr_crc[2];
static uint8_t  s_fr_crc_n;
static uint8_t  s_fr_slot;   /* 当前组帧占用的槽 */
static bool     s_fr_own_slot; /* 这个槽是本帧抢的（没有抢占时不能去释放别人的） */
static bool     s_fr_drop;   /* 没有空闲槽 → 只解析不存储 */
static uint32_t s_fr_gap_ms; /* 上一字节时刻，用于半帧超时 */
/* 半帧被丢弃后，后续载荷字节不能再按文本解析：那串字节里只要碰巧出现
 * "E\n"/"B 0\n"/"P!\n" 就会真的执行命令（审查记过的坑）。抑制到本行结束。 */
static bool s_text_suppress;

/* 手持端 ACK（wifi 任务写，ota 任务读） */
static volatile uint16_t s_ack_block;
static volatile uint8_t  s_ack_status;
/*
 * ACK 属于哪一代会话。
 * 0 = 手持端是旧固件（ACK 载荷只有 4 B），此时退化成"不校验代数"。
 * 非 0 时必须与 s_gen 相等才认，否则就是上一轮会话的迟到包 ——
 * 块号每轮都从 0 重新开始，只比块号根本挡不住跨会话误匹配。
 */
static volatile uint16_t s_ack_gen;
/* 最近一次 ACK 的快照，仅用于崩溃取证（与上面的临界区更新同步） */
static volatile uint32_t s_ack_seen_block;
static volatile uint32_t s_ack_seen_status;

/* 最近一次串口活动（usb 任务写，ota 任务读） */
static volatile uint32_t s_uart_ms;

/* 会话（只由 ota 任务读写） */
static volatile ota_st_t s_st; /* ota_task 写, app_task 读 (ota_relay_active) */
static uint16_t s_gen;         /* 会话代数: 每 START 自增, 用来隔离跨会话 ACK */
static uint32_t s_total_size;
static uint32_t s_crc32;
static uint32_t s_version;
static uint16_t s_block_size;
static uint16_t s_blocks;
static uint16_t s_acked_blocks;
static uint32_t s_sent_bytes;  /* 已发给手柄的字节（含重传） */
static uint32_t s_acked_bytes; /* 手柄确认收下的字节 */
static uint32_t s_sessions;    /* 统计: 本次上电做过几次 OTA 会话 */

/* 去重：web 的块超时比接收端的重传预算短时，它会把同一个 seq 再发一遍。
 * 已经确认过的块必须立刻回 OK，不能再走一次 ESP-NOW（手柄那边是陈旧块，只会丢）。 */
static bool     s_last_ok_valid;
static uint16_t s_last_ok_seq;

/* INFO 复核（wifi 任务写，ota 任务读） */
static volatile uint8_t s_info_state;

/* ============================== 小工具 ============================== */

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* ============================== 串口发送 ============================== */

/* 组一帧 rx→web 的二进制帧。载荷最长 9 B（STAT），buf 给到 16 B 足够。 */
static void uart_send(uint8_t type, const uint8_t *payload, uint16_t len)
{
    uint8_t buf[16];
    if ((size_t)len + 7u > sizeof(buf)) {
        ESP_LOGE(TAG, "uart frame type 0x%02x len %u too big", type, (unsigned)len);
        return;
    }
    buf[0] = OTA_UART_SOF0;
    buf[1] = OTA_UART_SOF1;
    buf[2] = type;
    buf[3] = (uint8_t)(len & 0xFFu);
    buf[4] = (uint8_t)((len >> 8) & 0xFFu);
    if (len) {
        memcpy(&buf[5], payload, len);
    }
    const uint16_t crc = vk_crc16(&buf[2], (size_t)3u + len); /* type + len + payload */
    buf[5 + len] = (uint8_t)(crc & 0xFFu);
    buf[6 + len] = (uint8_t)((crc >> 8) & 0xFFu);
    vk_usb_cdc_write(buf, (size_t)7u + len);

    /* 刚跟 web 说过话：刷新活跃时间，避免自己的块级等待被误判成 web 掉线 */
    s_uart_ms = now_ms();
}

static void uart_ack(uint16_t seq, uint8_t status)
{
    uint8_t p[3];
    p[0] = (uint8_t)(seq & 0xFFu);
    p[1] = (uint8_t)((seq >> 8) & 0xFFu);
    p[2] = status;
    uart_send(OTA_UART_T_ACK, p, sizeof(p));
}

static void uart_stat(void)
{
    uint8_t p[9];
    put_u32(&p[0], s_sent_bytes);
    put_u32(&p[4], s_acked_bytes);
    p[8] = (uint8_t)s_st;
    uart_send(OTA_UART_T_STAT, p, sizeof(p));
}

/* ============================== 手持端 ACK ============================== */

static void ack_drain(void)
{
    while (xSemaphoreTake(s_ack_sem, 0) == pdTRUE) {
        /* 迟到的上一轮 ACK：真正要的块由 wait_ota_ack 比对，这里只是清门铃 */
    }
}

/* 等手持端对某个块的 ACK。返回 false = 超时。
 * gen 非 0 时，只有同代 ACK 才认（跨会话的迟到包一律丢弃并计数）。 */
static bool wait_ota_ack(uint16_t block, uint16_t gen, uint8_t *status, uint32_t timeout_ms)
{
    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    for (;;) {
        const int64_t left_us = deadline - esp_timer_get_time();
        if (left_us <= 0) {
            return false;
        }
        TickType_t ticks = pdMS_TO_TICKS((uint32_t)(left_us / 1000) + 1u);
        if (ticks == 0) {
            ticks = 1;
        }
        if (xSemaphoreTake(s_ack_sem, ticks) != pdTRUE) {
            return false;
        }
        portENTER_CRITICAL(&s_ack_mux);
        const uint16_t got = s_ack_block;
        const uint8_t got_status = s_ack_status;
        const uint16_t got_gen = s_ack_gen;
        portEXIT_CRITICAL(&s_ack_mux);

        if (got_gen != 0 && gen != 0 && got_gen != gen) {
            /* 上一代会话的迟到 ACK：绝不能确认这一代的块 */
            ESP_LOGW(TAG, "drop stale ACK gen %u (current %u) block %u", (unsigned)got_gen,
                     (unsigned)gen, (unsigned)got);
            continue;
        }
        if (got == block) {
            *status = got_status;
            return true;
        }
        /* 别的块的 ACK（重传后迟到的）：丢掉继续等，不影响本块判定 */
        ESP_LOGW(TAG, "ignore OTA_ACK block %u while waiting %u", (unsigned)got, (unsigned)block);
    }
}

void ota_relay_on_radio(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (type == VK_PKT_OTA_INFO) {
        /* 收尾失败时用它复核手柄到底有没有升上去（收尾 ACK 丢了但镜像已生效） */
        /*
         * 长度门槛按**旧结构**12 B 判，不能按 8 B。
         * vk_ota_info_t 的 state 在偏移 8，len==8 时 memcpy 只到偏移 7，
         * state 会读成 0=IDLE —— 收尾复核会把"其实可能已 DONE"误判成失败。
         */
        if (payload && len >= 12) {
            /* 兼容旧固件: 老结构没有 gen 字段, 用 len 判断能读到多少 */
            vk_ota_info_t info;
            memset(&info, 0, sizeof(info));
            memcpy(&info, payload, len < sizeof(info) ? (size_t)len : sizeof(info));
            ESP_LOGI(TAG, "hh OTA info state=%u progress=%u%% gen=%u", (unsigned)info.state,
                     (unsigned)info.progress, (unsigned)info.gen);
            s_info_state = info.state;
            if (s_info_sem) {
                (void)xSemaphoreGive(s_info_sem);
            }
        }
        return;
    }
    if (type != VK_PKT_OTA_ACK) {
        return;
    }
    /* vk_ota_ack_t_pkt 是 packed 结构，用 memcpy 避免非对齐访问 */
    if (payload == NULL || len < 3) {
        ESP_LOGW(TAG, "short OTA_ACK (%u B)", (unsigned)len);
        return;
    }
    vk_ota_ack_t_pkt ack;
    memset(&ack, 0, sizeof(ack));
    memcpy(&ack, payload, len < sizeof(ack) ? (size_t)len : sizeof(ack));
    /* 与 wait_ota_ack 的读取配对: 必须同一临界区, 否则会读到
     * "新 block + 旧 status" 的撕裂组合。 */
    portENTER_CRITICAL(&s_ack_mux);
    s_ack_block = ack.block;
    s_ack_status = ack.status;
    s_ack_gen = (len >= 6) ? ack.gen : 0; /* 旧固件: 没有代数信息 */
    s_ack_seen_block = ack.block;
    s_ack_seen_status = ack.status;
    portEXIT_CRITICAL(&s_ack_mux);
    if (s_ack_sem) {
        (void)xSemaphoreGive(s_ack_sem);
    }
}

/* ============================== 组帧状态机 ============================== */

/* 把字节写进当前槽（丢弃模式下不存）。pos 是帧内偏移（含 3 B 帧头）。 */
static inline void frame_put(uint16_t pos, uint8_t b)
{
    if (!s_fr_drop && pos < OTA_FRAME_MAX) {
        s_slot[s_fr_slot].buf[pos] = b;
    }
}

static void frame_reset(void)
{
    if (s_fr != FR_IDLE) {
        s_text_suppress = true; /* 半帧作废：从这一刻到下一个换行前的字节一律吞掉 */
    }
    s_fr = FR_IDLE;
    s_fr_hdr_n = 0;
    s_fr_need = 0;
    s_fr_pos = 0;
    s_fr_crc_n = 0;
    /* 只还自己抢到的槽：已入队交给任务的槽不能在这里释放，
     * 否则状态机会复用任务正在读的缓冲。 */
    if (s_fr_own_slot) {
        s_slot_busy[s_fr_slot] = false;
        s_fr_own_slot = false;
    }
    s_fr_drop = false;
}

/* 一帧收完：校验 CRC16 后把槽号入队，交给 ota 任务 */
static void frame_complete(void)
{
    const uint16_t type = s_fr_hdr[0];
    const uint16_t len = s_fr_need;

    if (s_fr_drop) {
        ESP_LOGE(TAG, "dropped OTA uart frame type 0x%02x len %u — no free buffer", type, (unsigned)len);
        frame_reset();
        return;
    }

    ota_frame_t *f = &s_slot[s_fr_slot];
    const uint16_t want = rd_u16(s_fr_crc);
    const uint16_t got = vk_crc16(f->buf, (size_t)3u + len);
    f->len = len;
    f->crc_ok = (got == want);
    if (!f->crc_ok) {
        ESP_LOGE(TAG, "uart frame type 0x%02x len %u crc16 0x%04x want 0x%04x",
                 type, (unsigned)len, (unsigned)got, (unsigned)want);
    }

    const uint8_t slot = s_fr_slot;
    /* 抢占前先把状态清回 IDLE，但槽保留 busy：由 ota 任务处理完才释放 */
    s_fr_own_slot = false; /* 所有权交给任务 */
    s_fr = FR_IDLE;
    s_fr_hdr_n = 0;
    s_fr_need = 0;
    s_fr_pos = 0;
    s_fr_crc_n = 0;

    if (xQueueSend(s_q, &slot, 0) != pdTRUE) {
        ESP_LOGE(TAG, "uart frame type 0x%02x lost — ota queue full", type);
        s_slot_busy[slot] = false;
        return;
    }
    ESP_LOGD(TAG, "uart frame type 0x%02x len %u queued", type, (unsigned)len);
}

ota_relay_byte_t ota_relay_cdc_feed(uint8_t b)
{
    if (s_q == NULL) {
        return OTA_RELAY_BYTE_TEXT; /* 还没 init：全按文本处理，不会崩 */
    }

    const uint32_t now = now_ms();
    s_uart_ms = now;

    /* 半帧超时：USB 抖动 / 主机把一帧截断，丢掉重新同步变小概率的怪问题 */
    if (s_fr != FR_IDLE && (uint32_t)(now - s_fr_gap_ms) > OTA_FRAME_GAP_MS) {
        ESP_LOGW(TAG, "uart frame gap %u ms in state %d — resync",
                 (unsigned)(now - s_fr_gap_ms), (int)s_fr);
        frame_reset();
    }
    s_fr_gap_ms = now;

    switch (s_fr) {
    case FR_IDLE:
        if (b == OTA_UART_SOF0) {
            s_text_suppress = false; /* 新帧头：抑制解除，文本行本来就是空的 */
            s_fr = FR_SOF1;
            return OTA_RELAY_BYTE_BINARY;
        }
        if (s_text_suppress) {
            if (b == '\n') {
                s_text_suppress = false; /* 这一行整行丢掉，下一行恢复正常 */
            }
            return OTA_RELAY_BYTE_BINARY;
        }
        return OTA_RELAY_BYTE_TEXT;

    case FR_SOF1:
        if (b == OTA_UART_SOF1) {
            /* 找到帧头，拿一个槽开始组帧 */
            s_fr_slot = 0;
            s_fr_drop = true;
            s_fr_own_slot = false;
            for (uint8_t i = 0; i < OTA_SLOT_COUNT; i++) {
                if (!s_slot_busy[i]) {
                    s_fr_slot = i;
                    s_slot_busy[i] = true;
                    s_fr_own_slot = true;
                    s_fr_drop = false;
                    break;
                }
            }
            s_fr = FR_HDR;
            s_fr_hdr_n = 0;
            s_fr_pos = 0;
            s_fr_crc_n = 0;
            return OTA_RELAY_BYTE_BINARY;
        }
        if (b == OTA_UART_SOF0) {
            return OTA_RELAY_BYTE_BINARY; /* 连续 0xA5：还停在等 0x5A */
        }
        /* 假帧头：之前吃掉的 0xA5 已经让文本行不完整，让调用方丢掉残行 */
        s_fr = FR_IDLE;
        return OTA_RELAY_BYTE_RESYNC;

    case FR_HDR:
        s_fr_hdr[s_fr_hdr_n] = b;
        frame_put(s_fr_hdr_n, b);
        s_fr_hdr_n++;
        if (s_fr_hdr_n < 3) {
            return OTA_RELAY_BYTE_BINARY;
        }
        s_fr_need = rd_u16(&s_fr_hdr[1]);
        if (s_fr_need > OTA_UART_PAYLOAD_MAX) {
            ESP_LOGE(TAG, "uart frame type 0x%02x len %u exceeds %u",
                     s_fr_hdr[0], (unsigned)s_fr_need, (unsigned)OTA_UART_PAYLOAD_MAX);
            frame_reset();
            return OTA_RELAY_BYTE_RESYNC;
        }
        s_fr_pos = 0;
        s_fr_crc_n = 0;
        s_fr = (s_fr_need == 0) ? FR_CRC : FR_PAYLOAD;
        return OTA_RELAY_BYTE_BINARY;

    case FR_PAYLOAD:
        frame_put((uint16_t)(3u + s_fr_pos), b);
        s_fr_pos++;
        if (s_fr_pos >= s_fr_need) {
            s_fr_crc_n = 0;
            s_fr = FR_CRC;
        }
        return OTA_RELAY_BYTE_BINARY;

    case FR_CRC:
        s_fr_crc[s_fr_crc_n] = b;
        s_fr_crc_n++;
        if (s_fr_crc_n < 2) {
            return OTA_RELAY_BYTE_BINARY;
        }
        frame_complete();
        return OTA_RELAY_BYTE_BINARY;

    default:
        frame_reset();
        return OTA_RELAY_BYTE_TEXT;
    }
}

/* ============================== ESP-NOW 下发 ============================== */

/* 把一块数据拆成多个 OTA_DATA 连续发出（不等包级 ACK）。
 * 返回 false = 有一包实在发不出去，调用方按"整块重传"处理。 */
static void report_watermark(const char *when);
static void mark_stage(uint32_t stage, uint32_t block, uint32_t index);

static bool send_block(uint16_t seq, const uint8_t *data, uint16_t len)
{
    uint16_t off = 0;
    uint16_t index = 0;

    /*
     * 整块的 CRC16 只算一次, 随 last 包一起下发。
     * 手持端收到 last 后用自己攒的块数据算一遍比对 —— 这是"块是否收全且没被改坏"
     * 的唯一判据。逐包 CRC 没有意义 (单包由 ESP-NOW 自带 FCS 保护),
     * 而整块校验能同时覆盖丢包、重复、乱序三种情况。
     */
    const uint16_t block_crc = vk_crc16(data, len);

    while (off < len) {
        uint16_t n = (uint16_t)(len - off);
        if (n > VK_OTA_DATA_MAX) {
            n = VK_OTA_DATA_MAX;
        }

        /*
         * static 而不是栈上: 这个结构 242 B, 每轮循环都躺在 ota_task 的栈上,
         * 叠在 esp_now_send 的调用链下面就是实打实的栈压力。
         * send_block 只在 ota_task 里被调用, 不存在重入, 用 static 安全。
         */
        static vk_ota_data_t d;
        memset(&d, 0, sizeof(d));
        d.block = seq;
        d.index = index;
        d.len = (uint8_t)n;
        d.last = ((uint16_t)(off + n) >= len) ? 1u : 0u;
        d.block_crc = d.last ? block_crc : 0u;
        memcpy(d.data, data + off, n);

        bool ok = false;
        for (uint8_t t = 0; t < OTA_ESP_NOW_PUSH && !ok; t++) {
            /* 统一 TX 调度: OTA 抢名额, 心跳让路。单包最坏等 OTA_TX_WAIT_MS,
             * 失败原因 (NO_MEM / 名额超时 / 驱动错) 由 radio.c 计数。 */
            ok = rx_radio_send_prio(VK_PKT_OTA_DATA, &d, (uint8_t)sizeof(d), RX_TX_PRIO_OTA,
                                    OTA_TX_WAIT_MS);
            if (!ok) {
                ESP_LOGW(TAG, "esp-now busy: blk %u pkt %u retry %u (err %d, inflight %u)",
                         (unsigned)seq, (unsigned)index, (unsigned)(t + 1u),
                         rx_radio_last_error(), (unsigned)rx_radio_tx_inflight());
                /* 有界退避: 1 ms → 2 ms，绝不"快速无限重试" */
                vTaskDelay(pdMS_TO_TICKS(1u << t));
            }
        }
        if (!ok) {
            ESP_LOGE(TAG, "blk %u pkt %u/%u send failed (nomem %lu cb_lost %lu)",
                     (unsigned)seq, (unsigned)index,
                     (unsigned)((len + VK_OTA_DATA_MAX - 1) / VK_OTA_DATA_MAX),
                     (unsigned long)rx_radio_tx_nomem(), (unsigned long)rx_radio_tx_cb_lost());
            mark_stage(5, seq, index); /* 5 = 发送失败 */
            return false;
        }

        mark_stage(2, seq, index); /* 2 = send_block */
        s_sent_bytes += n;
        off = (uint16_t)(off + n);
        index++;
    }
    return true;
}

/* ============================== 会话控制 ============================== */

/* 当前 ota_task 正在处理的槽（-1 = 不在处理）。
 * 会话复位时绝不能把这个槽的忙标志清掉：清掉之后 CDC 侧会立刻复用它，
 * 而我们手上还握着指向它的 data 指针 —— 那就是教科书式的 use-after-free。 */
static int s_cur_slot = -1;

static void session_reset(void)
{
    s_st = OTA_ST_IDLE;
    s_total_size = 0;
    s_crc32 = 0;
    s_version = 0;
    s_block_size = 0;
    s_blocks = 0;
    s_acked_blocks = 0;
    s_sent_bytes = 0;
    s_acked_bytes = 0;
    s_last_ok_valid = false;
    s_last_ok_seq = 0;

    /* 清 ACK 记账: 上一代的块号/状态不能留给下一代比对 */
    portENTER_CRITICAL(&s_ack_mux);
    s_ack_block = 0;
    s_ack_status = 0xFF;
    s_ack_gen = 0;
    /* 取证快照也要清: 不清的话"这一代崩了"会报出上一代的 ACK 块号 */
    s_ack_seen_block = 0;
    s_ack_seen_status = 0xFF;
    portEXIT_CRITICAL(&s_ack_mux);
    ack_drain();
    if (s_info_sem) {
        while (xSemaphoreTake(s_info_sem, 0) == pdTRUE) {
            /* 丢掉上一代的 INFO 回包门铃 */
        }
    }

    /*
     * 丢掉队列里属于旧会话的帧。
     * 不做这一步的话，abort 之后 web 已经放弃的那一帧还会被处理，
     * 于是"会话已复位、却还在给 web 回 ACK"，两侧状态就此错位。
     */
    if (s_q) {
        uint8_t stale = 0;
        while (xQueueReceive(s_q, &stale, 0) == pdTRUE) {
            if (stale < OTA_SLOT_COUNT && (int)stale != s_cur_slot) {
                s_slot_busy[stale] = false;
            }
        }
    }

    /* 会话结束即放开 NVS 写（OTA 期间的推迟写由 app 任务 flush） */
    rx_radio_set_nvs_paused(false);
}

/*
 * 结束一次会话。
 *
 * notify_peer = true 时先给手持端发 OTA_ABORT, 让它把 esp_ota_handle 释放掉。
 * 顺序很重要: **先通知再清我方状态**。反过来会出现"接收端已 IDLE、手持端仍抱着
 * 一个有效 handle"的窗口 —— 下一个 START 撞上去只能拿到 BUSY, 连撞 3 次就整次失败。
 */
static void session_teardown(const char *why, bool notify_peer)
{
    const bool was_active = (s_st != OTA_ST_IDLE);
    ESP_LOGW(TAG, "ota teardown: %s (state %d, gen %u)", why, (int)s_st, (unsigned)s_gen);
    if (notify_peer && rx_radio_has_peer()) {
        (void)rx_radio_send_prio(VK_PKT_OTA_ABORT, NULL, 0, RX_TX_PRIO_OTA, OTA_TX_WAIT_MS);
        if (was_active) {
            /* 给对端留出执行 esp_ota_abort 的时间，避免它把随后的 BEGIN 当成"又一轮" */
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }
    session_reset();
    /*
     * 受控收摊 → 清掉崩溃标记。
     * 不清的话，web 取消一次、或 BEGIN 没等到确认而放弃，之后任何一次**正常**
     * 重启都会在开机时误报 "last run ended inside OTA" —— 假阳性会盖掉真正的原因。
     * （成功收尾的那条路径在 on_finish 里另有清理；崩溃时这个 magic 自然留着。）
     */
    s_mark.magic = 0;
}

/* ============================== 帧处理 ============================== */

static void on_start(const uint8_t *p, uint16_t len)
{
    if (len < 14) {
        ESP_LOGE(TAG, "START payload %u B (need 14)", (unsigned)len);
        uart_ack(0, OTA_UART_ST_FAIL);
        return;
    }

    const uint32_t total = rd_u32(&p[0]);
    const uint32_t crc32 = rd_u32(&p[4]);
    const uint32_t version = rd_u32(&p[8]);
    const uint16_t block = rd_u16(&p[12]);

    if (total == 0 || total > (8u * 1024u * 1024u)) {
        ESP_LOGE(TAG, "START total_size %lu out of range", (unsigned long)total);
        uart_ack(0, OTA_UART_ST_FAIL);
        return;
    }
    if (block == 0 || block > OTA_UART_CHUNK_MAX) {
        ESP_LOGE(TAG, "START block_size %u not in 1..%u", (unsigned)block,
                 (unsigned)OTA_UART_CHUNK_MAX);
        uart_ack(0, OTA_UART_ST_FAIL);
        return;
    }
    if (!rx_radio_has_peer()) {
        ESP_LOGE(TAG, "START but no paired handheld");
        uart_ack(0, OTA_UART_ST_FAIL);
        return;
    }

    const bool prev_live = (s_st == OTA_ST_RECEIVING || s_st == OTA_ST_VERIFYING);
    if (prev_live) {
        ESP_LOGW(TAG, "START while receiving — tear down previous session first");
    }
    /*
     * 先收掉上一代, 再开新的。
     *
     * 旧代码是 session_reset() 直接覆盖: 手上如果有一代还活着（例如上一轮 FINISH
     * 的 ACK 丢了、手持端还在 VERIFYING），复位只清了我方计数, 手持端的
     * esp_ota_handle 和分区擦除状态都还在, 下一个 BEGIN 只能换来 BUSY,
     * 连撞 3 次 → 整次升级失败。这就是"第一次成功、第二次卡住"的直接成因之一。
     */
    /*
     * 只有"上一代还活着"才给手持端发 OTA_ABORT。
     * 无条件发的话，每次正常升级开头都先送一个 ABORT —— 手持端把它当成
     * "作废当前 BEGIN"，于是紧接着的 BEGIN 被丢弃，接收端白等 5 s 再重发一次。
     * 那 5 s 正好压在使用户观的"开始升级"上。
     */
    if (prev_live) {
        session_teardown("new START", true);
    } else {
        session_reset();
    }

    s_gen++;
    if (s_gen == 0) {
        s_gen = 1; /* 0 保留给"旧固件/无代数" */
    }
    s_sessions++;
    s_st = OTA_ST_RECEIVING;
    /* OTA 期间禁止一切 NVS 写（擦页禁 cache/中断 → INT_WDT） */
    rx_radio_set_nvs_paused(true);
    mark_stage(1, 0, 0); /* 一进会话就留痕: 首包前崩溃也能被看到 */
    s_total_size = total;
    s_crc32 = crc32;
    s_version = version;
    s_block_size = block;
    s_blocks = (uint16_t)((total + block - 1u) / block);

    vk_ota_begin_t begin;
    memset(&begin, 0, sizeof(begin));
    begin.total_size = total;
    begin.crc32 = crc32;
    begin.version = version;
    begin.block_size = block;
    begin.blocks = s_blocks;
    begin.gen = s_gen;

    ESP_LOGI(TAG, "START #%u (gen %u) %lu B, %u blocks x %u B, crc32 0x%08lx, ver %lu",
             (unsigned)s_sessions, (unsigned)s_gen, (unsigned long)total, (unsigned)s_blocks,
             (unsigned)block, (unsigned long)crc32, (unsigned long)version);

    /* OTA_DESIGN §6 的时序：START → OTA_BEGIN → 手柄 esp_ota_begin → ACK(0,OK)
     * → 才回 web ACK(0)。手柄的 ota_client 收到 BEGIN 回 VK_OTA_SEQ_BEGIN 的 ACK。
     * 只清一次门铃：重传期间不再排空，否则会把"刚刚到手的本块 ACK"当垃圾丢掉。 */
    ack_drain();
    mark_stage(1, 0, 0); /* 1 = begin */
    bool ok = false;
    /*
     * BUSY 与"失败"必须分开计数。
     *
     * 手持端回 BUSY 表示"分区还在擦"或"上一代还没收干净", 属于正常流控。如果用
     * for(...attempt++) 再 continue, BUSY 照样吃掉一次尝试 ——
     * 擦除一旦超过 8 s, 两次毫秒级的 BUSY 就能把 3 次机会耗尽,
     * 于是接收端先 abort, web 那 25 s 预算根本用不上。
     */
    uint8_t attempt = 0;
    uint8_t busy = 0;
    bool abort_sent = false;
    while (attempt < OTA_MAX_ATTEMPT) {
        if (busy >= OTA_BUSY_MAX) {
            ESP_LOGE(TAG, "handheld busy too long during BEGIN — give up");
            mark_stage(5, 0, 0);
            break;
        }
        /*
         * 连续 BUSY 说明"对端手上还有一个旧 handle"（典型: 上一轮没收到 ABORT，
         * 或复位前 web 掉了线）。补一次 ABORT 把对端踢回 IDLE, 再重试 BEGIN；
         * 只补一次, 不能变成 ABORT 风暴。
         */
        if (busy >= 2 && !abort_sent) {
            abort_sent = true;
            ESP_LOGW(TAG, "handheld stuck busy — send OTA_ABORT then retry BEGIN");
            (void)rx_radio_send_prio(VK_PKT_OTA_ABORT, NULL, 0, RX_TX_PRIO_OTA, OTA_TX_WAIT_MS);
            vTaskDelay(pdMS_TO_TICKS(80));
            ack_drain();
        }
        if (!rx_radio_send_prio(VK_PKT_OTA_BEGIN, &begin, (uint8_t)sizeof(begin), RX_TX_PRIO_OTA,
                                OTA_TX_WAIT_MS)) {
            ESP_LOGE(TAG, "OTA_BEGIN send failed (%u/%u)", (unsigned)attempt + 1u, OTA_MAX_ATTEMPT);
            attempt++;
            continue;
        }
        uint8_t status = 0;
        if (!wait_ota_ack(VK_OTA_SEQ_BEGIN, s_gen, &status, OTA_BEGIN_TIMEOUT_MS)) {
            ESP_LOGW(TAG, "OTA_BEGIN ack timeout (%u/%u)", (unsigned)attempt + 1u, OTA_MAX_ATTEMPT);
            attempt++;
            continue;
        }
        if (status == VK_OTA_ACK_OK) {
            ok = true;
            break;
        }
        if (status == VK_OTA_ACK_BUSY) {
            busy++;
            vTaskDelay(pdMS_TO_TICKS(OTA_BUSY_WAIT_MS));
            continue; /* 不消耗 attempt */
        }
        ESP_LOGE(TAG, "handheld refused BEGIN (status %u)", (unsigned)status);
        break; /* FAIL 才是不可恢复: 分区不够 / 写不进去 */
    }

    if (!ok) {
        ESP_LOGE(TAG, "OTA_BEGIN failed — abort session");
        uart_ack(0, OTA_UART_ST_FAIL);
        session_teardown("begin not acknowledged", true);
        return;
    }

    uart_ack(0, OTA_UART_ST_OK);
    uart_stat();
    report_watermark("start");
}

static void on_chunk(const uint8_t *p, uint16_t len)
{
    if (len < 2) {
        ESP_LOGE(TAG, "CHUNK payload %u B (need >= 2)", (unsigned)len);
        uart_ack(0, OTA_UART_ST_FAIL);
        return;
    }
    const uint16_t seq = rd_u16(&p[0]);
    const uint8_t *data = &p[2];
    const uint16_t n = (uint16_t)(len - 2u);

    if (s_st != OTA_ST_RECEIVING) {
        ESP_LOGW(TAG, "CHUNK %u ignored (state %d)", (unsigned)seq, (int)s_st);
        uart_ack(seq, OTA_UART_ST_FAIL);
        return;
    }
    if (n == 0 || n > s_block_size) {
        ESP_LOGE(TAG, "CHUNK %u data %u B not in 1..%u", (unsigned)seq, (unsigned)n,
                 (unsigned)s_block_size);
        uart_ack(seq, OTA_UART_ST_FAIL);
        return;
    }
    if (seq >= s_blocks) {
        ESP_LOGE(TAG, "CHUNK seq %u >= blocks %u", (unsigned)seq, (unsigned)s_blocks);
        uart_ack(seq, OTA_UART_ST_FAIL);
        return;
    }

    /* web 的块超时比这里的重传预算短时，它会把同一个 seq 再发一遍：
     * 已经确认过的块必须立刻回 OK —— 手柄那边这块是"陈旧块"，只会静默丢弃，
     * 再走一轮 ESP-NOW 等于白等 6 s 然后掐掉整次升级。 */
    if (s_last_ok_valid && seq == s_last_ok_seq) {
        ESP_LOGW(TAG, "CHUNK %u already acked — reply OK without resending", (unsigned)seq);
        uart_ack(seq, OTA_UART_ST_OK);
        return;
    }

    /* 只在进块前排空：重传循环里排空会把本块的 ACK 误判成迟到包 */
    ack_drain();
    /*
     * BUSY 不消耗重传次数。
     *
     * 手持端回 BUSY 的意思是"上一块还在写 flash", 属于正常的流控反馈,
     * 不是传输失败。之前把它算进 OTA_MAX_ATTEMPT(3), 连续两次 BUSY 就
     * 直接把这一块判死 —— 而写一块只要 20~40 ms, 纯属误杀。
     * 单独计数并设上限, 防止手持端卡死时无限等待。
     */
    uint8_t attempt = 0;
    uint8_t busy = 0;
    const int64_t blk_deadline = esp_timer_get_time() + (int64_t)OTA_BLOCK_BUDGET_MS * 1000;
    while (attempt < OTA_MAX_ATTEMPT) {
        if (busy >= OTA_BUSY_MAX_BLOCK) {
            ESP_LOGE(TAG, "blk %u: handheld busy too long, give up", (unsigned)seq);
            break;
        }
        if (esp_timer_get_time() >= blk_deadline) {
            /* 见 OTA_BLOCK_BUDGET_MS 的说明: 先给出结论，绝不让 web 先超时 */
            ESP_LOGE(TAG, "blk %u: %u ms budget exhausted (%u/%u attempts)", (unsigned)seq,
                     (unsigned)OTA_BLOCK_BUDGET_MS, (unsigned)attempt, OTA_MAX_ATTEMPT);
            mark_stage(5, seq, 0);
            break;
        }
        if (!send_block(seq, data, n)) {
            ESP_LOGW(TAG, "blk %u send error (%u/%u)", (unsigned)seq,
                     (unsigned)attempt + 1u, OTA_MAX_ATTEMPT);
            attempt++;
            continue;
        }

        mark_stage(3, seq, 0); /* 3 = 等块 ACK */
        uint8_t status = 0;
        if (!wait_ota_ack(seq, s_gen, &status, OTA_ACK_TIMEOUT_MS)) {
            ESP_LOGW(TAG, "blk %u ack timeout %u ms (%u/%u)", (unsigned)seq,
                     (unsigned)OTA_ACK_TIMEOUT_MS, (unsigned)attempt + 1u, OTA_MAX_ATTEMPT);
            attempt++;
            continue; /* 超时按 RETRY 处理：整块重发 */
        }

        if (status == VK_OTA_ACK_OK) {
            s_acked_blocks++;
            s_acked_bytes += n;
            s_last_ok_valid = true;
            s_last_ok_seq = seq;
            uart_ack(seq, OTA_UART_ST_OK);
            if ((s_acked_blocks % 50u) == 0u) {
                report_watermark("mid");
            }
            ESP_LOGD(TAG, "blk %u ok (%u/%u)", (unsigned)seq, (unsigned)s_acked_blocks,
                     (unsigned)s_blocks);
            if ((s_acked_blocks % OTA_STAT_EVERY) == 0u) {
                uart_stat();
            }
            return;
        }
        if (status == VK_OTA_ACK_FAIL) {
            ESP_LOGE(TAG, "blk %u handheld reports FAIL — abort", (unsigned)seq);
            uart_ack(seq, OTA_UART_ST_FAIL);
            session_teardown("handheld FAIL", true);
            return;
        }
        /*
         * RETRY / BUSY：整块重发。
         *
         * BUSY 要额外等一下: 手持端回 BUSY 的意思正是"我上一块还在写 flash"。
         * 立即重发会再次撞上同一个 BUSY, 3 次尝试白白耗尽。
         * 写一块约 20~40 ms, 给 120 ms 让出余量。
         */
        if (status == VK_OTA_ACK_BUSY) {
            /* 正常流控: 等写 flash, 不消耗重传次数 */
            busy++;
            vTaskDelay(pdMS_TO_TICKS(OTA_BUSY_WAIT_MS));
            continue;
        }
        attempt++;
        ESP_LOGW(TAG, "blk %u status %u (%u/%u) — resend", (unsigned)seq, (unsigned)status,
                 (unsigned)attempt, OTA_MAX_ATTEMPT);
    }

    /* 自己重传耗尽只回 FAIL，不擅自掐会话：web 把 status=1 当"重发该块"，
     * 它还会再试 OTA_MAX_RETRY 次；真要放弃时 web 会发 ABORT 帧，由那边收场。
     * （手柄明确报 FAIL 才说明这条路走不通，那才是该中止的地方。） */
    ESP_LOGE(TAG, "blk %u failed after %u attempts — report FAIL, keep session",
             (unsigned)seq, OTA_MAX_ATTEMPT);
    uart_ack(seq, OTA_UART_ST_FAIL);
}

/* 问手柄当前 OTA 状态（VK_PKT_OTA_INFO 查询，手柄回 info 包） */
static bool query_hh_state(uint8_t *state, uint32_t timeout_ms)
{
    if (!rx_radio_has_peer()) {
        return false;
    }
    if (s_info_sem) {
        while (xSemaphoreTake(s_info_sem, 0) == pdTRUE) {
            /* 清掉更早的 info */
        }
    }
    if (!rx_radio_send_prio(VK_PKT_OTA_INFO, NULL, 0, RX_TX_PRIO_OTA, OTA_TX_WAIT_MS)) {
        return false;
    }
    if (s_info_sem == NULL || xSemaphoreTake(s_info_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return false;
    }
    *state = s_info_state;
    return true;
}

static void on_finish(uint16_t len)
{
    (void)len;
    /*
     * FINISH 必须幂等。
     *
     * web 的 FINISH 预算 30 s，期间它可能重发同一帧（用户切标签页把定时器饿死了、
     * 或者它自己的重发逻辑触发）。旧代码在非 RECEIVING 状态一律回 FAIL ——
     * 于是"镜像其实已经切好、手持端正在重启"的时刻收到一个重复 FINISH，
     * web 会把它当成最终失败，而设备其实升级成功了：下一次升级再撞上
     * 手持端重启中的链路 → 看起来就像"第二次升级必崩"。
     * 这里改成：已经 DONE 就直接再回一次 OK；VERIFYING 就保持沉默继续等。
     */
    if (s_st == OTA_ST_DONE) {
        ESP_LOGW(TAG, "FINISH repeated after DONE — reply OK (idempotent)");
        uart_ack(s_blocks, OTA_UART_ST_OK);
        return;
    }
    if (s_st == OTA_ST_VERIFYING) {
        ESP_LOGW(TAG, "FINISH while verifying — handheld ACK will follow");
        return;
    }
    if (s_st != OTA_ST_RECEIVING) {
        ESP_LOGW(TAG, "FINISH ignored (state %d)", (int)s_st);
        uart_ack(s_blocks, OTA_UART_ST_FAIL);
        return;
    }

    /* FINISH 没有 seq：用总块数作为 ACK 的 seq，web 端据此认收尾
     * （web 侧只认 seq === totalBlocks 的 ACK，别改成别的值）。
     * 手柄 ota_end() 回的是 s_cur_block，正好等于总块数，两边对得上。 */
    const uint16_t seq = s_blocks;
    s_st = OTA_ST_VERIFYING;

    ESP_LOGI(TAG, "FINISH: %u/%u blocks acked, %lu B — send OTA_END",
             (unsigned)s_acked_blocks, (unsigned)s_blocks, (unsigned long)s_acked_bytes);

    ack_drain();
    if (!rx_radio_send_prio(VK_PKT_OTA_END, NULL, 0, RX_TX_PRIO_OTA, OTA_TX_WAIT_MS)) {
        ESP_LOGE(TAG, "OTA_END send failed");
    }

    mark_stage(4, (uint32_t)s_blocks, 0); /* 4 = 收尾 */
    bool ok = false;
    uint8_t status = 0xFF;
    if (wait_ota_ack(VK_OTA_SEQ_END, s_gen, &status, OTA_END_TIMEOUT_MS) &&
        status == VK_OTA_ACK_OK) {
        ok = true;
    } else {
        /* 收尾 ACK 丢了，但镜像可能已经写好了：用 INFO 复核，别误报失败。
         * 预算：8 s 等待 + 2 s INFO + 6 s 重发 = 16 s < web 的 25 s。 */
        uint8_t st = 0xFF;
        ESP_LOGW(TAG, "OTA_END ack %s — ask handheld state",
                 (status == 0xFF) ? "timeout" : "refused");
        if (query_hh_state(&st, OTA_INFO_TIMEOUT_MS)) {
            ESP_LOGW(TAG, "handheld state %u after END", (unsigned)st);
            if (st == (uint8_t)OTA_ST_DONE) {
                ok = true; /* ACK 丢了而已，分区已经切了 */
            } else if (st == (uint8_t)OTA_ST_VERIFYING) {
                /*
                 * 手持端正在跑 esp_ota_end / CRC32 回读 —— 只是"还没完"，不是失败。
                 *
                 * 关键: **不要重发 END**。手持端在校验态收到 END 会保持沉默
                 * (它结束时本来就会主动发一次 ACK)，重发只会打乱节奏。
                 * 这里直接再等一轮，接那条迟早会到的 ACK。
                 */
                ESP_LOGW(TAG, "handheld still verifying — keep waiting");
                if (wait_ota_ack(VK_OTA_SEQ_END, s_gen, &status, OTA_END_RETRY_TIMEOUT_MS) &&
                    status == VK_OTA_ACK_OK) {
                    ok = true;
                }
            } else if (st == (uint8_t)OTA_ST_RECEIVING) {
                if (rx_radio_send_prio(VK_PKT_OTA_END, NULL, 0, RX_TX_PRIO_OTA, OTA_TX_WAIT_MS) &&
                    wait_ota_ack(VK_OTA_SEQ_END, s_gen, &status, OTA_END_RETRY_TIMEOUT_MS) &&
                    status == VK_OTA_ACK_OK) {
                    ok = true;
                } else {
                    ESP_LOGE(TAG, "OTA_END retry gave up");
                }
            }
        } else {
            ESP_LOGW(TAG, "no OTA_INFO reply from handheld");
        }
    }

    if (ok) {
        s_st = OTA_ST_DONE;
        ESP_LOGW(TAG, "OTA done — handheld verifies and reboots");
        /* 会话结束 → 放开 OTA 期间压住的 NVS 写（peer / 授时由 app 任务落盘） */
        rx_radio_set_nvs_paused(false);
        uart_ack(seq, OTA_UART_ST_OK);
        uart_stat();
        report_watermark("done");
        /*
         * 成功收尾 → 清掉崩溃标记。
         * 不清的话, 之后任何一次重启 (包括正常拔插 USB、断电重来)
         * 都会在开机时误报 "ended inside OTA", 假阳性会盖掉真正的原因。
         */
        s_mark.magic = 0;
    } else {
        ESP_LOGE(TAG, "OTA_END failed — handheld keeps the old image");
        uart_ack(seq, OTA_UART_ST_FAIL);
        session_teardown("end not acknowledged", true);
    }
}

static void on_abort(uint16_t len)
{
    (void)len;
    /*
     * ABORT 幂等：只在一代会话还活着时才真的收摊。
     * 旧代码不管状态一律发 OTA_ABORT + 复位 —— web 的取消路径和失败路径
     * 会各发一次，手持端收到两个 ABORT 就多跑两遍 esp_ota_abort，
     * 而第二次是在 handle 已经释放之后（对端只能靠幂等自保）。
     */
    if (s_st == OTA_ST_IDLE) {
        ESP_LOGI(TAG, "ABORT from web (already idle) — ignored");
        return;
    }
    ESP_LOGW(TAG, "ABORT from web — stop current session (state %d)", (int)s_st);
    session_teardown("web abort", true);
}

static void handle_frame(uint8_t slot)
{
    /* 会话复位要用它判断"哪个槽不能碰"（见 session_reset 的说明） */
    s_cur_slot = (int)slot;
    ota_frame_t *f = &s_slot[slot];
    const uint8_t type = f->buf[0];
    const uint16_t len = f->len;
    const uint8_t *payload = &f->buf[3];

    if (!f->crc_ok) {
        /* 帧本身坏了：仍然回一个 FAIL，让 web 别无限等下去 */
        const uint16_t seq = (type == OTA_UART_T_CHUNK && len >= 2) ? rd_u16(payload) : 0;
        ESP_LOGE(TAG, "type 0x%02x dropped (crc16 bad)", type);
        uart_ack(seq, OTA_UART_ST_FAIL);
        s_slot_busy[slot] = false;
        s_cur_slot = -1;
        return;
    }

    switch (type) {
    case OTA_UART_T_START:
        on_start(payload, len);
        break;
    case OTA_UART_T_CHUNK:
        on_chunk(payload, len);
        break;
    case OTA_UART_T_FINISH:
        on_finish(len);
        break;
    case OTA_UART_T_ABORT:
        on_abort(len);
        break;
    case OTA_UART_T_ACK:
    case OTA_UART_T_STAT:
        ESP_LOGW(TAG, "type 0x%02x is rx→web only, ignored", type);
        break;
    default:
        ESP_LOGW(TAG, "unknown uart frame type 0x%02x len %u", type, (unsigned)len);
        break;
    }

    s_slot_busy[slot] = false;
    s_cur_slot = -1;
}

/* ============================== 任务 ============================== */

/*
 * 崩溃点记录 (RTC 内存, 掉电/重启不丢)。
 *
 * 为什么需要: 接收端重启后串口日志会重新开始, 崩溃原因如果只打到串口,
 * 现场没有连线就彻底丢失, 只能靠猜"大概是栈溢出"。
 * 把"死在哪个块、第几包、当时栈/堆还剩多少"记在 RTC 里,
 * 下次启动第一条日志就能看到 —— 比任何推测都准。
 */

static uint32_t internal_free(void)
{
    return (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

static uint32_t internal_largest(void)
{
    return (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

/*
 * 阶段打点：把"死在哪、当时资源什么状态"写进 RTC。
 *
 * 只写串口没用：接收端重启后串口日志从头开始，而现场往往没接 USB 转串口。
 * 这些字段合起来能回答三个问题：
 *   · 是不是栈没了        → stack_left
 *   · 是不是内部 RAM 耗尽 → heap_free / heap_largest（碎片）
 *   · 是不是无线发不出去  → tx_err / tx_nomem / tx_timeout / tx_cb_lost / inflight
 * 再加 reset_reason，panic / INT_WDT / task WDT / brownout 就能直接区分，
 * 不必靠"大概是内存问题"这种猜测（供电问题也不会被误判成软件 bug）。
 */
static void mark_stage(uint32_t stage, uint32_t block, uint32_t index)
{
    s_mark.stage = stage;
    s_mark.block = block;
    s_mark.index = index;
    s_mark.stack_left = (uint32_t)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t));
    s_mark.heap_free = (uint32_t)esp_get_free_heap_size();
    s_mark.heap_min = (uint32_t)esp_get_minimum_free_heap_size();
    s_mark.heap_largest = internal_largest();
    s_mark.gen = (uint32_t)s_gen;
    s_mark.tx_err = (uint32_t)rx_radio_last_error();
    s_mark.tx_inflight = rx_radio_tx_inflight();
    s_mark.tx_nomem = rx_radio_tx_nomem();
    s_mark.tx_timeout = rx_radio_tx_timeout();
    s_mark.tx_cb_lost = rx_radio_tx_cb_lost();
    /* 与 ota_relay_on_radio 的写入配对: 同一临界区读，避免撕裂组合 */
    portENTER_CRITICAL(&s_ack_mux);
    s_mark.ack_block = s_ack_seen_block;
    s_mark.ack_status = s_ack_seen_status;
    portEXIT_CRITICAL(&s_ack_mux);
    /* 本段启动时的复位原因（与 report 里当场读的那次不是同一件事: 那个是"上一次"，
     * 这个是"启动这一次"，两者放在一起才能判断"是不是带病继续跑"） */
    s_mark.reset_reason = (uint32_t)esp_reset_reason();
    s_mark.magic = OTA_MARK_MAGIC;
}

/* 复位原因转字符串 —— 这是区分 panic / WDT / 欠压 的唯一硬证据 */
static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "POWERON (正常上电)";
    case ESP_RST_EXT:       return "EXT (外部复位)";
    case ESP_RST_SW:        return "SW (软件重启)";
    case ESP_RST_PANIC:     return "PANIC (异常/断言/栈溢出)";
    case ESP_RST_INT_WDT:   return "INT_WDT (中断看门狗超时!)";
    case ESP_RST_TASK_WDT:  return "TASK_WDT (任务看门狗)";
    case ESP_RST_WDT:       return "WDT (其它看门狗)";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (欠压!)";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
    }
}

/* 开机自检: 上次是不是在 OTA 里挂的? */
void ota_relay_report_last_crash(void)
{
    /*
     * 先无条件报复位原因。这一段和 OTA 状态无关, 但它是判断
     * "到底为什么重启"的唯一硬证据:
     *   INT_WDT   → 某处禁中断太久 (本工程最可能是 NVS 擦页)
     *   BROWNOUT  → 供电不足 (USB 声卡 + WiFi 发射峰值电流)
     *   PANIC     → 断言 / 非法访问 / 栈溢出
     *   SW        → 代码主动重启
     */
    const esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGW(TAG, "reset reason: %d — %s", (int)rr, reset_reason_str(rr));

    if (s_mark.magic != OTA_MARK_MAGIC) {
        return;
    }
    s_mark.count++;
    static const char *const stage_name[] = {
        "?", "BEGIN(擦分区)", "SEND(发块)", "WAIT_ACK(等确认)", "FINISH(收尾)",
        "ABORT/TX_FAIL", "USB",
    };
    const uint32_t st = s_mark.stage < (sizeof(stage_name) / sizeof(stage_name[0]))
                            ? s_mark.stage
                            : 0u;
    ESP_LOGW(TAG, "=== last run ended inside OTA ===");
    ESP_LOGW(TAG, "  stage=%lu (%s) gen=%lu block=%lu index=%lu",
             (unsigned long)s_mark.stage, stage_name[st], (unsigned long)s_mark.gen,
             (unsigned long)s_mark.block, (unsigned long)s_mark.index);
    ESP_LOGW(TAG, "  stack_left=%lu B  heap_free=%lu B  heap_min=%lu B  largest=%lu B  (crash #%lu)",
             (unsigned long)s_mark.stack_left, (unsigned long)s_mark.heap_free,
             (unsigned long)s_mark.heap_min, (unsigned long)s_mark.heap_largest,
             (unsigned long)s_mark.count);
    ESP_LOGW(TAG, "  radio: last_err=%ld inflight=%lu nomem=%lu timeout=%lu cb_lost=%lu",
             (long)s_mark.tx_err, (unsigned long)s_mark.tx_inflight,
             (unsigned long)s_mark.tx_nomem, (unsigned long)s_mark.tx_timeout,
             (unsigned long)s_mark.tx_cb_lost);
    ESP_LOGW(TAG, "  last ack: block=%lu status=%lu  boot_reset=%lu", (unsigned long)s_mark.ack_block,
             (unsigned long)s_mark.ack_status, (unsigned long)s_mark.reset_reason);
    if (s_mark.stack_left < 512u) {
        ESP_LOGE(TAG, "  >>> stack_left < 512 B — 栈溢出是最可能的原因");
    }
    if (s_mark.heap_largest < 4096u) {
        ESP_LOGE(TAG, "  >>> largest internal block < 4 KB — 内部 RAM 碎片化, WiFi 驱动分配会失败");
    }
    if (s_mark.tx_nomem > 0u || s_mark.tx_cb_lost > 0u) {
        ESP_LOGE(TAG, "  >>> esp_now TX 出现过 NO_MEM/回调丢失 — 发送路径压力是重点嫌疑");
    }
    s_mark.magic = 0; /* 只报一次 */
}

/* 实测水位: 栈还剩多少、堆还剩多少。升级失败时全靠这两个数定位。 */
static void report_watermark(const char *when)
{
    const UBaseType_t stack_left = uxTaskGetStackHighWaterMark(NULL);
    ESP_LOGW(TAG, "[%s] stack_left=%u B  heap_free=%lu B  min_ever=%lu B  int_free=%lu B"
                  "  int_largest=%lu B  tx(ok=%lu nomem=%lu timeout=%lu lost=%lu inflight=%lu)",
             when, (unsigned)(stack_left * sizeof(StackType_t)),
             (unsigned long)esp_get_free_heap_size(),
             (unsigned long)esp_get_minimum_free_heap_size(), (unsigned long)internal_free(),
             (unsigned long)internal_largest(), (unsigned long)rx_radio_tx_ok(),
             (unsigned long)rx_radio_tx_nomem(), (unsigned long)rx_radio_tx_timeout(),
             (unsigned long)rx_radio_tx_cb_lost(), (unsigned long)rx_radio_tx_inflight());
}

static void ota_task(void *arg)
{
    (void)arg;
    uint8_t slot;

    /* 开机就报一次, 建立基线 */
    report_watermark("boot");

    while (true) {
        if (xQueueReceive(s_q, &slot, pdMS_TO_TICKS(250)) == pdTRUE) {
            if (slot < OTA_SLOT_COUNT) {
                handle_frame(slot);
            } else {
                ESP_LOGE(TAG, "bad slot %u from queue", (unsigned)slot);
            }
        }

        /* web 掉线（拔线 / 浏览器关页）：中止，别让手柄抱着 ota 句柄等 30 s */
        if (s_st == OTA_ST_RECEIVING) {
            const uint32_t idle = now_ms() - s_uart_ms;
            if (idle > OTA_UART_IDLE_ABORT_MS) {
                ESP_LOGW(TAG, "no uart data for %lu ms", (unsigned long)idle);
                session_teardown("uart idle", false);
            }
        }
    }
}

bool ota_relay_active(void)
{
    return s_st == OTA_ST_RECEIVING || s_st == OTA_ST_VERIFYING;
}

void ota_relay_init(void)
{
    if (s_q != NULL) {
        return;
    }

    memset(s_slot, 0, sizeof(s_slot));
    memset((void *)s_slot_busy, 0, sizeof(s_slot_busy));
    s_fr = FR_IDLE;
    s_st = OTA_ST_IDLE;
    s_uart_ms = now_ms();

    s_q = xQueueCreate(OTA_SLOT_COUNT, sizeof(uint8_t));
    s_ack_sem = xSemaphoreCreateBinary();
    s_info_sem = xSemaphoreCreateBinary();
    if (s_q == NULL || s_ack_sem == NULL || s_info_sem == NULL) {
        ESP_LOGE(TAG, "init failed (queue/semaphore)");
        return;
    }

    if (xTaskCreate(ota_task, "ota_relay", OTA_TASK_STACK, NULL, OTA_TASK_PRIO, &s_task) != pdPASS) {
        ESP_LOGE(TAG, "task create failed");
        s_task = NULL;
        return;
    }
    ESP_LOGI(TAG, "OTA relay ready (%u B block max, %u slots, %u KB RAM)",
             (unsigned)OTA_UART_CHUNK_MAX, (unsigned)OTA_SLOT_COUNT,
             (unsigned)((sizeof(s_slot) + OTA_TASK_STACK) / 1024u));
}
