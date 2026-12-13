/*
 * ota_client.c —— 手持端 OTA 接收与写入
 *
 * 设计说明见 ota_client.h。
 *
 * ============================================================================
 * 线程模型（这份文件最重要的部分，改动前务必读完）
 * ============================================================================
 *
 * 有两个执行上下文会碰 OTA 状态：
 *   · **WiFi 回调**（esp_now 的 recv cb）—— 收包，必须极快，不能阻塞；
 *   · **ota_wr 任务**（prio 4）—— 所有 flash 操作、校验、回 ACK、重启。
 *
 * 为什么必须这样分：
 *   esp_ota_write 要擦写 flash（单块 20~40 ms），esp_ota_end 内部还要
 *   读全镜像算 SHA256（1.6 MB 几百毫秒到一秒），最后的整包 CRC32 又要
 *   把 1.6 MB 再读一遍。这些全部放在 WiFi 回调里会把 WiFi 任务彻底占死 ——
 *   心跳、音频、ESP-NOW ACK 全停摆，看门狗也可能直接报警。
 *
 * 所以：回调只做 memcpy（微秒级），攒满一块就把槽交给任务；
 *       任务做完 CRC16 → esp_ota_write → 回 ACK 之后才处理下一块。
 *
 * 双槽缓冲: 标签在任务写 flash 时, 回调仍可往另一个槽填下一块。
 *           若任务没跟上而两个槽都占着, 回调回 BUSY, 接收端会稍后重发。
 * ============================================================================
 */
#include "ota_client.h"

#include "radio.h"
#include "vk_protocol.h"

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "ota";

/* 无数据超时: 30 s。接收端在重传时可能停顿几秒, 留足余量。 */
#define OTA_IDLE_TIMEOUT_MS 30000u

/* 双槽: 一个在写 flash, 另一个可以继续收 */
#define OTA_SLOTS 2

typedef enum {
    OTA_IDLE = 0,
    OTA_RECEIVING,
    OTA_VERIFYING,
    OTA_DONE,
} ota_state_t;

/*
 * 跨核可见的"正在升级"标志。
 *
 * 为什么单独一个 volatile bool 而不是直接读 s_state:
 *   写它的在 **Core0** (WiFi 回调), 读它的在 **Core1** (power_task 判睡、
 *   idle_monitor 判息屏)。两个核有各自的 cache, 普通 static 变量写完之后
 *   另一个核可能长时间读到旧值 —— 表现就是"明明在升级, 却还是睡了"。
 *   volatile 保证每次都从内存读。
 */
static volatile bool s_active;
/*
 * 宽限截止时间 (ms)。
 * 覆盖"用户点了开始 → web 算 CRC32 → START 发到手持端"这段空窗:
 * 这期间手持端还没收到 OTA_BEGIN, 但它绝不能在此时睡过去。
 * 任何 OTA 包到达都会把窗口往后推。
 */
static volatile uint32_t s_guard_until;
#define OTA_GUARD_MS 120000u /* 2 分钟: 足够覆盖准备 + 一次中断重试 */

/* ---- 共享状态 (回调与任务都会读写, 用 s_lock 保护) ---- */
/* 跨任务可见: ota_wr 任务写, ESP-NOW 回调与 app 主循环读 */
static volatile ota_state_t s_state;
static volatile esp_ota_handle_t s_handle;
static const esp_partition_t *s_part;
static vk_ota_begin_t s_begin;
static uint32_t s_received;
static uint32_t s_total;
static volatile uint16_t s_cur_block;
static volatile uint32_t s_last_pkt_ms;
static volatile bool s_end_requested;

/* ---- 回调侧私有 (只在 WiFi 回调里读写) ---- */
static int s_fill_slot;  /* 正在填的槽 */
static uint32_t s_filled; /* 当前槽已填字节 */
static uint16_t s_cur_index; /* 当前槽已收包数 */
static uint16_t s_fill_block; /* 当前槽对应的块号 */

/* ---- 槽交接 ---- */
static uint8_t s_slot[OTA_SLOTS][VK_OTA_BLOCK_MAX];
static uint32_t s_slot_len[OTA_SLOTS];
static uint16_t s_slot_block[OTA_SLOTS];
static uint16_t s_slot_crc[OTA_SLOTS];
static volatile int s_ready_slot = -1; /* -1 = 无待处理块 */
/* 待处理的 BEGIN: esp_ota_begin 要擦分区 (数秒), 绝不能放在 WiFi 回调里 */
static volatile bool s_begin_pending;
static volatile bool s_abort_pending;
static volatile vk_ota_begin_t s_begin_req;
static SemaphoreHandle_t s_sem;
static StaticSemaphore_t s_sem_buf;

static SemaphoreHandle_t s_lock;
static StaticSemaphore_t s_lock_buf;

static TaskHandle_t s_task;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void send_ack(uint16_t block, uint8_t status)
{
    vk_ota_ack_t_pkt ack = {
        .block = block,
        .status = status,
        .progress = ota_client_progress(),
    };
    /* ACK 不重试: 丢了接收端会超时重发整块, 代价比逐包重试低得多 */
    radio_send(VK_PKT_OTA_ACK, &ack, sizeof(ack));
}

uint8_t ota_client_progress(void)
{
    if (s_state == OTA_DONE) {
        return 100;
    }
    if (s_total == 0) {
        return 0;
    }
    uint32_t p = (s_received * 100u) / s_total;
    return (uint8_t)(p > 100u ? 100u : p);
}

bool ota_client_is_active(void)
{
    return s_active;
}

bool ota_client_blocks_sleep(void)
{
    if (s_active) {
        return true;
    }
    /* 宽限窗口内也不许睡: 可能马上就有 OTA 包进来 */
    return (int32_t)(s_guard_until - now_ms()) > 0;
}

/* 任何 OTA 包到达时刷新宽限窗口 */
static void ota_touch_guard(void)
{
    s_guard_until = now_ms() + OTA_GUARD_MS;
}

/* ---------------------------------------------------------------- 生命周期 */

static void ota_reset_state(void)
{
    if (s_handle != 0) {
        const esp_ota_handle_t h = s_handle;
        esp_ota_abort(h);
        s_handle = 0;
    }
    s_part = NULL;
    s_state = OTA_IDLE;
    s_active = false;
    s_received = 0;
    s_total = 0;
    s_cur_block = 0;
    s_filled = 0;
    s_cur_index = 0;
    s_fill_block = 0;
    s_fill_slot = 0;
    s_ready_slot = -1;
    s_end_requested = false;
    s_begin_pending = false;
    s_abort_pending = false;
    /*
     * 必须一起清掉宽限窗口。
     * 不清的话, 升级中止后 ota_client_blocks_sleep() 还会继续返回 true 两分钟 ——
     * 表现为"升级失败之后设备死活不睡、屏幕常亮", 白白耗电。
     */
    s_guard_until = 0;
    memset(&s_begin, 0, sizeof(s_begin));
}

/* ---------------------------------------------------------------- 写任务 */

/* 处理一个已经攒满的槽: CRC16 → 写 flash → 回 ACK */
static void process_slot(int slot)
{
    const uint32_t len = s_slot_len[slot];
    const uint16_t blk = s_slot_block[slot];
    const uint16_t want_crc = s_slot_crc[slot];

    if (len == 0) {
        send_ack(blk, VK_OTA_ACK_RETRY);
        return;
    }

    /*
     * 块级 CRC16 必须真的比对。
     * 序号连续只说明"包没乱序", 说明不了"字节没被改坏" ——
     * 单比特翻转在序号上完全看不出来, 不比对就会静默写进 flash。
     */
    const uint16_t crc = vk_crc16(s_slot[slot], len);
    if (crc != want_crc) {
        ESP_LOGW(TAG, "blk %u crc16 mismatch: local 0x%04x sent 0x%04x (%lu B)",
                 blk, crc, want_crc, (unsigned long)len);
        send_ack(blk, VK_OTA_ACK_RETRY);
        return;
    }

    /*
     * 一次性快照句柄。
     * 先 if (s_handle != 0) 再读一次 s_handle 是经典 TOCTOU:
     * 中间被 ota_reset_state() 清掉就是 esp_ota_write(0)。
     */
    const esp_ota_handle_t h = s_handle;
    if (h == 0) {
        /*
         * 分区还在擦 (BEGIN 刚投递给任务, esp_ota_begin 未返回)。
         * 必须回 BUSY 而不是 FAIL —— FAIL 在接收端是"不可恢复, 立即中止"。
         */
        send_ack(blk, VK_OTA_ACK_BUSY);
        return;
    }

    esp_err_t err = esp_ota_write(h, s_slot[slot], len);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ota_write blk %u: %s", blk, esp_err_to_name(err));
        send_ack(blk, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_received += len;
    s_cur_block = (uint16_t)(blk + 1);
    xSemaphoreGive(s_lock);

    send_ack(blk, VK_OTA_ACK_OK);
    ESP_LOGD(TAG, "blk %u ok (%lu/%lu)", blk, (unsigned long)s_received,
             (unsigned long)s_total);
}

/* 收尾: esp_ota_end → 整包 CRC32 → set_boot → ACK → 重启 */
static void finish_session(void)
{
    if (s_handle == 0) {
        send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }

    s_state = OTA_VERIFYING;
    s_active = true; /* 校验期间同样不能睡 */
    /*
     * 这里**不能**先回一个 BUSY。
     *
     * 接收端收到非 OK 的 END ACK 会立刻改用 OTA_INFO 复核手持端状态;
     * 而此刻 state 正是 VERIFYING(2), 它的复核分支只认 DONE(3) 和
     * RECEIVING(1) —— 于是每次收尾都被判失败, 然后 ABORT。
     * 正确做法是静默把 esp_ota_end + CRC32 跑完, 只回最终结果;
     * 接收端 8000 ms 的 END 预算足够覆盖这段。
     */

    const esp_ota_handle_t h = s_handle;
    esp_err_t err = esp_ota_end(h);
    s_handle = 0;
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ota_end: %s", esp_err_to_name(err));
        send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }

    if (s_received != s_total) {
        ESP_LOGE(TAG, "size mismatch: got %lu want %lu",
                 (unsigned long)s_received, (unsigned long)s_total);
        send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }

    /* 校验过程中若用户取消, 尽快退出 (不必等 CRC32 读完 3 MB) */
    if (s_abort_pending) {
        ESP_LOGW(TAG, "abort during verify");
        s_abort_pending = false;
        ota_reset_state();
        return;
    }

    /* 整包 CRC32: 块级 CRC16 只保证"每块完整", 不保证"块与块拼起来对"
     * (中间某块被重复写、顺序错乱都看不出来)。这是最后一道闸门。 */
    if (s_begin.crc32 != 0) {
        uint32_t crc = 0xFFFFFFFFu;
        for (uint32_t off = 0; off < s_total; ) {
            size_t n = sizeof(s_slot[0]);
            if (n > (s_total - off)) {
                n = s_total - off;
            }
            if (esp_partition_read(s_part, off, s_slot[0], n) != ESP_OK) {
                ESP_LOGE(TAG, "readback @%lu failed", (unsigned long)off);
                send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
                ota_reset_state();
                return;
            }
            crc = vk_crc32_update(crc, s_slot[0], n);
            off += (uint32_t)n;
            vTaskDelay(1); /* 让出 CPU, 别饿死 UI/WiFi */
            if (s_abort_pending) {
                ESP_LOGW(TAG, "abort during CRC32 readback");
                s_abort_pending = false;
                ota_reset_state();
                return;
            }
        }
        crc = ~crc;
        if (crc != s_begin.crc32) {
            ESP_LOGE(TAG, "CRC32 mismatch: got 0x%08lx want 0x%08lx",
                     (unsigned long)crc, (unsigned long)s_begin.crc32);
            send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
            ota_reset_state();
            return;
        }
        ESP_LOGI(TAG, "CRC32 ok (0x%08lx)", (unsigned long)crc);
    } else {
        ESP_LOGW(TAG, "no CRC32 from host, skip full-image verify");
    }

    err = esp_ota_set_boot_partition(s_part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_boot: %s", esp_err_to_name(err));
        send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }

    s_state = OTA_DONE;
    s_active = true; /* 保持到 esp_restart(), 别在这 800 ms 里睡过去 */
    send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_OK);
    ESP_LOGW(TAG, "OTA complete (%lu B) — rebooting", (unsigned long)s_received);

    vTaskDelay(pdMS_TO_TICKS(800)); /* 让最后一帧 ACK 出去 */
    esp_restart();
}

static bool ota_begin(const vk_ota_begin_t *b);

static void ota_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (xSemaphoreTake(s_sem, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        /*
         * 先处理 BEGIN。
         *
         * esp_ota_begin() 会擦除目标分区 —— 3 MB 分区首扇区的擦除要**数秒**。
         * 这一步必须在这里做, 不能在 WiFi 回调里:
         *   · 擦除期间 WiFi 中断被长时间挡住, 心跳发不出去;
         *   · 更糟的是 callback 里 s_active 还没置位, 手持端会回落到 1600 ms
         *     的链路超时, 于是"擦除的这几秒"正好被判成掉线 → 发 pair_req
         *     → 抢 ESP-NOW 队列 → 这就是用户看到的"发着发着就断了"。
         * 现在回调只置 s_active + 记下参数, 擦除交给本任务。
         */
        if (s_abort_pending) {
            s_abort_pending = false;
            s_begin_pending = false; /* 擦除请求也一并作废 */
            ota_reset_state();
            ESP_LOGW(TAG, "aborted by peer");
        }

        if (s_begin_pending) {
            s_begin_pending = false;
            /* s_begin_req 是 volatile, esp_ota_begin 要普通指针: 先快照 */
            vk_ota_begin_t req = s_begin_req;
            if (ota_begin(&req)) {
                send_ack(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_OK);
            } else {
                /* 失败只回一次 FAIL, 不要先 OK 后 FAIL (双 ACK 会让接收端误判) */
                s_active = false;
                s_state = OTA_IDLE;
                s_handle = 0;
                s_part = NULL;
                s_guard_until = 0; /* 失败就放开: 否则白白 2 分钟不睡 */
                send_ack(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_FAIL);
            }
        }

        const int slot = s_ready_slot;
        s_ready_slot = -1;

        if (slot >= 0 && slot < OTA_SLOTS) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            const bool active = (s_state == OTA_RECEIVING);
            xSemaphoreGive(s_lock);

            if (active) {
                process_slot(slot);
            }
        }

        /* 收尾请求在最后一个块处理完之后执行 */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        const bool do_finish = s_end_requested && s_state == OTA_RECEIVING;
        if (do_finish) {
            s_end_requested = false;
        }
        xSemaphoreGive(s_lock);

        if (do_finish) {
            finish_session();
        }
    }
}

/* ---------------------------------------------------------------- 回调侧 */

static bool ota_begin(const vk_ota_begin_t *b)
{
    /* 不在这里 reset: 调用方 (ota_task) 已经在进入前确认过状态,
     * 而且 reset 会清 s_active —— 那会让"擦除期间保持活跃"的防护失效。 */
    if (b->block_size == 0 || b->block_size > VK_OTA_BLOCK_MAX) {
        ESP_LOGE(TAG, "bad block_size %u", b->block_size);
        return false;
    }
    if (b->total_size == 0) {
        ESP_LOGE(TAG, "bad total_size 0");
        return false;
    }

    s_part = esp_ota_get_next_update_partition(NULL);
    if (s_part == NULL) {
        ESP_LOGE(TAG, "no update partition — partitions.csv 缺 ota_0/ota_1?");
        return false;
    }
    if (b->total_size > s_part->size) {
        ESP_LOGE(TAG, "image %lu > partition %lu",
                 (unsigned long)b->total_size, (unsigned long)s_part->size);
        return false;
    }

    /* esp_ota_begin 要非 volatile 指针: 先落到局部, 成功后再给跨任务的 s_handle */
    esp_ota_handle_t h = 0;
    esp_err_t err = esp_ota_begin(s_part, b->total_size, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ota_begin: %s", esp_err_to_name(err));
        s_handle = 0;
        s_part = NULL;
        return false;
    }
    s_handle = h;

    s_begin = *b;
    s_total = b->total_size;
    s_received = 0;
    s_cur_block = 0;
    s_filled = 0;
    s_cur_index = 0;
    s_fill_block = 0;
    s_fill_slot = 0;
    s_ready_slot = -1;
    s_end_requested = false;
    s_last_pkt_ms = now_ms();
    s_state = OTA_RECEIVING;
    s_active = true; /* 从这一刻起禁止深睡/息屏 */

    ESP_LOGI(TAG, "begin: %lu B, blk %u, crc32 0x%08lx -> %s",
             (unsigned long)b->total_size, b->block_size,
             (unsigned long)b->crc32, s_part->label);
    return true;
}

/* 回调里只做这个: 攒包, 满了交槽。不做 CRC、不碰 flash。 */
static void ota_data(const vk_ota_data_t *d)
{
    if (s_state != OTA_RECEIVING) {
        return;
    }
    if (d->len == 0 || d->len > VK_OTA_DATA_MAX) {
        return;
    }

    /* 已完成块的重传: 补 ACK, 免得接收端一直重试到耗尽 */
    if (d->block < s_cur_block) {
        if (d->last) {
            send_ack(d->block, VK_OTA_ACK_OK);
        }
        return;
    }
    if (d->block > s_cur_block) {
        return; /* 未来块: 等当前块收完 */
    }

    /*
     * index == 0 表示"这块从头开始" —— 新块或重传。
     * 必须在这里重置: 之前只在写成功后才清 s_cur_index, 一旦块内丢了某个包,
     * s_cur_index 就永久卡住, 而重传是从 index=0 开始的, 于是全被判为乱序丢弃,
     * 3 次重试必然失败 —— 这就是"首次丢包即整次升级失败"的根因。
     */
    if (d->index == 0) {
        s_filled = 0;
        s_cur_index = 0;
        s_fill_block = d->block;
    }
    if (d->index != s_cur_index || d->block != s_fill_block) {
        return; /* 乱序/重复: 丢弃, 等整块重传 */
    }

    if (s_filled + d->len > VK_OTA_BLOCK_MAX) {
        ESP_LOGE(TAG, "block overflow (%lu + %u)", (unsigned long)s_filled, d->len);
        s_filled = 0;
        s_cur_index = 0;
        return;
    }

    memcpy(&s_slot[s_fill_slot][s_filled], d->data, d->len);
    s_filled += d->len;
    s_cur_index++;
    s_last_pkt_ms = now_ms();

    if (!d->last) {
        return;
    }

    /* 一块收齐: 交给写任务 */
    if (s_ready_slot >= 0) {
        /* 任务还没处理完上一块: 告诉接收端稍后再试 */
        send_ack(d->block, VK_OTA_ACK_BUSY);
        s_filled = 0;
        s_cur_index = 0;
        return;
    }

    s_slot_len[s_fill_slot] = s_filled;
    s_slot_block[s_fill_slot] = d->block;
    s_slot_crc[s_fill_slot] = d->block_crc;
    s_ready_slot = s_fill_slot;
    s_fill_slot = (s_fill_slot + 1) % OTA_SLOTS;
    s_filled = 0;
    s_cur_index = 0;

    xSemaphoreGive(s_sem);
}

/* ---------------------------------------------------------------- 对外 */

void ota_client_init(void)
{
    if (s_sem != NULL) {
        return;
    }
    s_sem = xSemaphoreCreateBinaryStatic(&s_sem_buf);
    s_lock = xSemaphoreCreateMutexStatic(&s_lock_buf);

    /*
     * 栈 6144 (不是 4096)。
     *
     * 这个任务要调用 esp_ota_begin / esp_ota_write / esp_ota_end,
     * 其中 esp_ota_end 内部会跑 esp_image_verify 解析镜像头与段表,
     * 栈需求比"只做 memcpy"大得多。4096 属于贴着上限跑,
     * 一旦某个版本 IDF 内部多用几百字节就是栈溢出 panic ——
     * 表现正好是"升级到一半设备重启、连接断开"。
     */
    if (xTaskCreate(ota_task, "ota_wr", 6144, NULL, 4, &s_task) != pdPASS) {
        ESP_LOGE(TAG, "ota_wr task create failed — OTA unavailable");
        s_task = NULL;
    }
    ota_reset_state();
}

bool ota_client_on_packet(uint8_t type, const uint8_t *payload, uint8_t len)
{
    ota_touch_guard(); /* 收到任何 OTA 包 → 2 分钟内不许睡 */

    /* 任务没建好 (init 未调用 / 创建失败) 时不能往下走:
     * ota_data 会 xSemaphoreGive(s_sem) 而 s_sem 是 NULL。 */
    if (s_sem == NULL) {
        ESP_LOGW(TAG, "OTA packet ignored: ota_wr task not ready");
        send_ack(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_FAIL);
        return true;
    }

    switch (type) {
    case VK_PKT_OTA_BEGIN: {
        if (payload == NULL || len < sizeof(vk_ota_begin_t)) {
            return true;
        }
        const vk_ota_begin_t *b = (const vk_ota_begin_t *)payload;

        /*
         * 幂等: 接收端没等到 ACK 会重发 BEGIN (最多 3 次)。
         * 参数完全相同就再回一次 OK, 而不是当成"又要重开一次" ——
         * 否则会连续擦除分区, 每次都静默数秒。
         */
        if (s_state != OTA_IDLE) {
            if (b->total_size == s_begin.total_size && b->crc32 == s_begin.crc32 &&
                b->block_size == s_begin.block_size && b->version == s_begin.version) {
                /*
                 * 幂等重发: 参数完全相同就再回一次 OK。
                 *
                 * 但必须等擦除真的完成 (s_handle != 0) 才能回 OK ——
                 * 否则接收端拿到 OK 立刻开流, 而这边分区还没准备好,
                 * 收到的 DATA 只能回 BUSY, 几轮就把重试次数耗尽。
                 */
                if (s_handle != 0) {
                    ESP_LOGI(TAG, "BEGIN resend — reply OK (idempotent)");
                    send_ack(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_OK);
                } else {
                    ESP_LOGW(TAG, "BEGIN resend while erasing — reply BUSY");
                    send_ack(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_BUSY);
                }
            } else {
                ESP_LOGW(TAG, "BEGIN ignored in state %d", (int)s_state);
                send_ack(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_BUSY);
            }
            return true;
        }

        /*
         * 先置 s_active, 再投递擦除任务。
         * 顺序不能反: 擦除的几秒里, app_core 的链路判定必须已经能看到"在升级",
         * 否则会回落到 1600 ms 超时并恢复 pair_req。
         */
        s_active = true;
        s_state = OTA_RECEIVING;
        s_begin = *b;
        s_total = b->total_size;
        s_received = 0;
        s_cur_block = 0;
        s_filled = 0;
        s_cur_index = 0;
        s_fill_block = 0;
        s_fill_slot = 0;
        s_ready_slot = -1;
        s_end_requested = false;
        s_last_pkt_ms = now_ms();

        s_begin_req = *b;
        s_begin_pending = true;
        xSemaphoreGive(s_sem);
        return true;
    }

    case VK_PKT_OTA_DATA:
        if (payload == NULL || len < sizeof(vk_ota_data_t)) {
            /* 必须按完整结构体长度判: 只判 6 字节的话 d->data 会读到载荷之外 */
            return true;
        }
        ota_data((const vk_ota_data_t *)payload);
        return true;

    case VK_PKT_OTA_END:
        if (s_state == OTA_RECEIVING) {
            s_end_requested = true;
            xSemaphoreGive(s_sem); /* 唤醒任务去收尾 */
        } else if (s_state == OTA_VERIFYING) {
            /*
             * 正在跑 esp_ota_end / CRC32，本来就还没结论。
             * 这里**不能回 FAIL**: 接收端在 INFO 复核看到 VERIFYING 后会重发 END,
             * 收到 FAIL 就直接中止了。保持沉默 —— finish_session 结束时
             * 会主动发一次真正的 ACK，接收端那侧在继续等。
             */
            ESP_LOGI(TAG, "END while verifying — ACK will follow");
        } else {
            send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        }
        return true;

    case VK_PKT_OTA_ABORT:
        /*
         * 不在回调里直接 ota_reset_state():
         * 它会 esp_ota_abort(), 而擦写 flash 要几十毫秒到更久,
         * 在 ESP-NOW 接收回调里做会把 WiFi 任务卡住。交给 ota_wr 任务。
         */
        ESP_LOGW(TAG, "abort by peer (deferred)");
        s_abort_pending = true;
        if (s_sem != NULL) {
            xSemaphoreGive(s_sem);
        }
        return true;

    case VK_PKT_OTA_INFO: {
        vk_ota_info_t info = {
            .version = s_begin.version,
            .total_size = s_total,
            .state = (uint8_t)s_state,
            .progress = ota_client_progress(),
            .blocks_ok = (uint8_t)(s_cur_block & 0xFF),
        };
        radio_send(VK_PKT_OTA_INFO, &info, sizeof(info));
        return true;
    }

    default:
        return false;
    }
}

void ota_client_tick(uint32_t t)
{
    if (s_state != OTA_RECEIVING) {
        return;
    }
    if ((t - s_last_pkt_ms) > OTA_IDLE_TIMEOUT_MS) {
        ESP_LOGW(TAG, "no data for %u ms, abort", (unsigned)OTA_IDLE_TIMEOUT_MS);
        send_ack((uint16_t)s_cur_block, VK_OTA_ACK_FAIL);
        /*
         * 不要在这里直接 ota_reset_state()。
         * tick 跑在 app 任务里, 而 ota_wr 任务可能正在 esp_ota_write / esp_ota_end;
         * 两个任务共用同一个 handle, 直接 abort 就是 use-after-free。
         * 投递给 ota_wr, 由它串行处理。
         */
        s_abort_pending = true;
        if (s_sem != NULL) {
            xSemaphoreGive(s_sem);
        }
    }
}

void ota_client_confirm_boot(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t st;

    if (running == NULL) {
        return;
    }
    if (esp_ota_get_state_partition(running, &st) != ESP_OK) {
        return; /* 串口烧录的分区, 没有回滚状态 */
    }
    if (st == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "new image confirmed, rollback cancelled");
        } else {
            ESP_LOGW(TAG, "mark valid: %s", esp_err_to_name(err));
        }
    }
}
