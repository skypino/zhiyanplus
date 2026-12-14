/*
 * ota_client.c —— 手持端 OTA 接收与写入
 *
 * 设计说明见 ota_client.h。
 *
 * ============================================================================
 * 线程模型（这份文件最重要的部分，改动前务必读完）
 * ============================================================================
 *
 * 只有两个执行上下文会碰 OTA 状态（ota_client_tick 跑在 app 任务里，但它
 * 只置标志位，不碰 flash、不改句柄）：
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
 * ACK 本身也不能在回调里"直接发"：radio_send() 会等发送完成，而发送完成
 * 回调同样跑在 WiFi 任务里 —— 自己等自己。因此块 ACK / INFO 走
 * radio_send_async_chan()（radio.c 的 tx_task），并且 OTA ACK 独占一条队列，
 * 顺序与会话内块顺序严格一致（见 radio.h 的通道分级说明）。
 *
 * 双槽缓冲: 标签在任务写 flash 时, 回调仍可往另一个槽填下一块。
 *           若任务没跟上而两个槽都占着, 回调回 BUSY, 接收端会稍后重发。
 *
 * ============================================================================
 * 变量所有权表（★ = 唯一写入者；"回调" = ESP-NOW 接收回调 / WiFi 任务）
 * ============================================================================
 *
 *  变量                 ★写入者                            读取者                 保护
 *  名字                 （唯一）                             （可有多个）
 *  ---------------------------------------------------------------------------
 *  s_active           回调(BEGIN/ABORT) + 任务(begin/end/reset)   app/idle/power  volatile
 *  s_state            回调(只允许 IDLE→RECEIVING 这一条单向边)      回调/app        volatile
 *                     任务(begin→RECEIVING, verify→VERIFYING,
 *                     收尾→DONE, reset→IDLE)
 *  s_handle           任务（begin/write/end/abort 全部在此）        回调(BEGIN 幂等) volatile
 *  s_part             任务                                       任务            —
 *  s_begin            任务(ota_begin) + 回调（BEGIN 即时快照，仅用于    回调/任务       字段级容忍
 *                     BUSY/幂等回复与收尾参数）
 *  s_received         任务                                        tasks/progress  s_lock
 *  s_total            回调(BEGIN) + 任务(begin)                  progress/回调   —
 *  s_cur_block        任务（写成功后 +1，且只在写成功后 +1）        回调(判旧块)     volatile
 *  s_fill_slot        回调                                       —               —
 *  s_filled           回调                                       —               —
 *  s_cur_index        回调                                       —               —
 *  s_fill_block       回调                                       —               —
 *  s_slot[]           回调写 fill_slot / 任务读 ready_slot（不同槽） 双方           无需锁*
 *  s_slot_len[]       同上                                       同上            同上
 *  s_slot_block[]     同上                                       同上            同上
 *  s_slot_crc[]       同上                                       同上            同上
 *  s_ready_slot       回调置 / 任务取置-1                          双方            volatile
 *  s_begin_pending    回调置 / 任务清+执行                         任务            volatile
 *  s_abort_pending    回调 + tick + END 置 / 任务清+执行            任务            volatile
 *  s_begin_req        回调置 / 任务读快照                         任务            volatile
 *  s_gen              回调(BEGIN 即时) + 任务(ota_begin)          回调/ACK        —
 *  s_rebegin_valid    回调置 / 任务清+执行                         任务            volatile
 *  s_end_requested    回调(END) 置 / 任务清                       任务            s_lock
 *  s_sem / s_lock     —                                           —              FreeRTOS
 *
 *  *"无需锁"的依据: 交接之后 s_fill_slot 立刻切到另一个槽，所以
 *   "任务正在读的槽" 与 "回调正在写的槽" 永远不是同一个下标；
 *   且同一时刻至多有一个槽处于 ready 状态（第二个块收齐时回 BUSY）。
 *
 * ----------------------------------------------------------------------------
 * flash API 的串行化（硬约束）
 * ----------------------------------------------------------------------------
 *  esp_ota_begin / write / end / abort + esp_partition_read + set_boot_partition
 *  只允许在 ota_wr 任务里出现，并且用 flash_enter()/flash_exit() 做短作用域
 *  守护: 非本任务上下文或重入会直接拒绝（打 ERROR），不再"碰一下试试"。
 *  历史上唯一真实的越界风险是 ota_client_init()：它在建任务之后才调
 *  ota_reset_state()，那段窗口里回调可能已经投递了 BEGIN，任务正在
 *  esp_ota_begin，而主任务同时在 abort —— 两个上下文同时进 flash。
 *  现在顺序改成"先复位、再建任务、最后才放行收包"。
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

#include <stddef.h>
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

/* ---- 共享状态 (回调与任务都会读写, 见文件头的所有权表) ---- */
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
/* 会话代数: 由 OTA_BEGIN 带下来, 之后每个 ACK 都回带。
 * 接收端据此丢弃"上一代会话的迟到 ACK"——块号每轮从 0 开始, 只比块号根本挡不住。*/
static volatile uint16_t s_gen;
/* "先 abort 再 begin": 新一代 BEGIN 到来时, 旧 handle 必须先由 ota_wr 任务释放,
 * 所以把这次 BEGIN 暂存在这里, abort 完成后立刻接着做。
 *
 * 注意（历史故障）: 这个暂存**只能由 ota_wr 任务的 abort 分支清掉**。
 * 之前 ota_reset_state() 会顺手把它清成 false，于是 finish_session() 里的
 * "校验期间用户取消" 分支一 reset 就把它吞掉了 → 新会话的 BEGIN 永远不会执行
 * → s_gen 不更新 → 接收端判 ACK stale → BEGIN 5 s × 3 全超时 → 第二次及
 * 后续升级必然失败。现在 reset 不动它。 */
static volatile bool s_rebegin_valid;
static vk_ota_begin_t s_rebegin;
static SemaphoreHandle_t s_sem;
static StaticSemaphore_t s_sem_buf;

static SemaphoreHandle_t s_lock;
static StaticSemaphore_t s_lock_buf;

static TaskHandle_t s_task;
/* 唯一被允许调用 flash API 的任务句柄（在 ota_task 入口设置）。 */
static volatile TaskHandle_t s_flash_ctx;
/* 短作用域 flash 守护: 防止重入。 */
static volatile bool s_flash_busy;
/* init 完成标志: init 之前收到的 OTA 包一律不处理（s_sem 可能已经建好但任务还没跑）。 */
static volatile bool s_inited;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* ---------------------------------------------------------- flash 作用域守护 */

static bool flash_enter(const char *what)
{
    if (s_flash_ctx == NULL || xTaskGetCurrentTaskHandle() != s_flash_ctx) {
        ESP_LOGE(TAG, "flash op '%s' outside ota_wr task — refused", what);
        return false;
    }
    if (s_flash_busy) {
        ESP_LOGE(TAG, "flash op '%s' re-entered — refused", what);
        return false;
    }
    s_flash_busy = true;
    return true;
}

static void flash_exit(void)
{
    s_flash_busy = false;
}

/* ------------------------------------------------------------------ ACK */

static void send_ack(uint16_t block, uint8_t status)
{
    vk_ota_ack_t_pkt ack = {
        .block = block,
        .status = status,
        .progress = ota_client_progress(),
        .gen = s_gen,
    };
    /*
     * ACK 走**异步通道**, 不能直接 radio_send:
     *   本函数的绝大多数调用点都在 ESP-NOW 接收回调里 (WiFi 任务上下文),
     *   而 radio_send 会等上一包的发送完成 —— 那个完成回调同样跑在 WiFi
     *   任务里, 正被我们自己挡着, 于是必然等满 30 ms 再失败, ACK 直接丢掉
     *   → 接收端超时 → 整块 18 包重传。
     * 异步通道里只做一次 memcpy + 队列投递（微秒级），真正发送交给 radio_tx。
     *
     * 通道语义（radio.h）: VK_PKT_OTA_ACK 落 OTA_ACK 独占队列, FIFO 且优先级
     * 高于 INFO/业务包 —— 同块与跨块的 ACK 顺序与块顺序严格一致, 后到的
     * INFO 抢不到它前面。入队失败会被计数 (radio_txq_stats) 并在串口可见,
     * 不再静默丢。
     */
    (void)radio_send_async_chan(RADIO_ASYNC_OTA_ACK, VK_PKT_OTA_ACK, &ack, sizeof(ack));
}

static void send_info(const vk_ota_info_t *info)
{
    /* INFO 是状态快照: 走合并通道, 旧的会被新的覆盖, 不可能挤掉块 ACK。 */
    (void)radio_send_async_chan(RADIO_ASYNC_INFO, VK_PKT_OTA_INFO, info, sizeof(*info));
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

/*
 * 复位写入状态。**只在 ota_wr 任务里调用**（init 期间例外, 那时 s_handle == 0,
 * 不会进 flash）。
 *
 * 刻意**不**清的两个字段:
 *   · s_abort_pending —— 它是"投递给任务的请求", 只能由任务的 abort 分支清;
 *     在这里清掉会让同一轮里刚到的新一代 BEGIN 请求一起消失。
 *   · s_rebegin_valid / s_rebegin —— 同上, 且丢失它会导致第二次升级 BEGIN 超时
 *     （见 s_rebegin 处的注释）。
 */
static void ota_reset_state(void)
{
    if (s_handle != 0) {
        const esp_ota_handle_t h = s_handle;
        s_handle = 0; /* 先摘句柄: 即使下面被拒绝, 也不会二次 abort */
        if (flash_enter("abort")) {
            esp_ota_abort(h);
            flash_exit();
        } else {
            ESP_LOGE(TAG, "ota_abort skipped (wrong context) — handle leaked");
        }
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
    /*
     * 必须一起清掉宽限窗口。
     * 不清的话, 升级中止后 ota_client_blocks_sleep() 还会继续返回 true 两分钟 ——
     * 表现为"升级失败之后设备死活不睡、屏幕常亮", 白白耗电。
     */
    s_guard_until = 0;
    memset(&s_begin, 0, sizeof(s_begin));
}

/* ---------------------------------------------------------------- 写任务 */

/*
 * 处理一个已经攒满的槽: 顺序守卫 → CRC16 → 写 flash → 回 ACK
 *
 * 【"槽交接后、写完成前"这个窗口的结论】
 *   s_ready_slot 在任务取走时立刻置 -1，所以在 esp_ota_write 执行期间
 *   (20~40 ms) 回调可以接收**同一块的重传**并把它放进另一个槽、再次交接。
 *   旧实现只用 `blk < s_cur_block` 判"已写过"，而 s_cur_block 是在写成功
 *   之后才 +1 的 —— 单看这条判定，第二份拷贝在被处理时 s_cur_block 已经
 *   变成 blk+1，所以**当场不会重复追加**（两者由同一个任务串行消费）。
 *   但这条判定有个真正的漏洞: 它容忍 `blk > s_cur_block`（例如上一代会话
 *   遗留的槽、块号更大的陈旧块），那种槽会被直接 esp_ota_write 到**错误
 *   的偏移**，整镜像错位且只有最后的 CRC32 才能发现。
 *
 *   现在把守卫收紧成"只允许写恰好等于 s_cur_block 的那一块":
 *     · blk == s_cur_block → 正常写, 写成功后 s_cur_block = blk + 1（同一函数内，
 *       中间没有让出 CPU 的点能让第二份拷贝插进来）;
 *     · blk <  s_cur_block → 已经写过, 只补 ACK, 绝不重写;
 *     · blk >  s_cur_block → 乱序/跨会话残留, 回 RETRY 让接收端从当前块重发,
 *       绝不允许它决定写入偏移。
 *   因此不变量成立: 同一会话内一个块最多被 esp_ota_write 一次。
 */
static void process_slot(int slot)
{
    const uint32_t len = s_slot_len[slot];
    const uint16_t blk = s_slot_block[slot];
    const uint16_t want_crc = s_slot_crc[slot];

    if (len == 0) {
        send_ack(blk, VK_OTA_ACK_RETRY);
        return;
    }

    if (blk != s_cur_block) {
        if (blk < s_cur_block) {
            /*
             * 已经写过的块：只补 ACK，绝不再写一次。
             *
             * 场景: 接收端超时重发了同一块（同一个 block 号），而这一块其实已经写进 flash 了,
             * 只是 ACK 丢了（或写 flash 期间那份重传落到了另一个槽）。此时再
             * esp_ota_write 一次就会把 4 KB 重复追加到镜像里 → 整个镜像错位 →
             * 只有最后 CRC32 才能发现，整次升级白传 (1.6 MB 白跑几分钟)。
             * esp_ota_write 是**顺序追加**语义, 重复写不会覆盖, 只会移位。
             */
            ESP_LOGW(TAG, "blk %u already written (%u) — reply OK without writing again", blk,
                     (unsigned)s_cur_block);
            send_ack(blk, VK_OTA_ACK_OK);
        } else {
            /* 跨会话残留 / 乱序: 不能让它决定写偏移。 */
            ESP_LOGW(TAG, "blk %u != expect %u — refuse write, ask retry", blk,
                     (unsigned)s_cur_block);
            send_ack(blk, VK_OTA_ACK_RETRY);
        }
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

    if (!flash_enter("write")) {
        send_ack(blk, VK_OTA_ACK_BUSY);
        return;
    }
    const esp_err_t err = esp_ota_write(h, s_slot[slot], len);
    flash_exit();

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

/* 收尾失败/中止的统一出口: 复位状态并回 FAIL(可选)。
 * 注意不清 s_abort_pending —— 交给 ota_task 的 abort 分支统一处理,
 * 那里会把暂存的新一代 BEGIN 继续执行下去。 */
static void finish_fail(const char *why)
{
    ESP_LOGW(TAG, "finish aborted: %s", why);
    ota_reset_state();
}

/* 收尾: esp_ota_end → 整包 CRC32 → set_boot → ACK → 重启 */
static void finish_session(void)
{
    if (s_handle == 0) {
        send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }
    /*
     * 写 [ready 槽] 与 [END] 的先后由 ota_task 保证: 只有在没有待处理槽
     * (s_ready_slot < 0) 时才允许进入本函数, 否则最后一块可能还没落盘
     * 就判 size mismatch。
     */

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
    s_handle = 0;
    if (!flash_enter("end")) {
        send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }
    const esp_err_t e = esp_ota_end(h);
    flash_exit();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "ota_end: %s", esp_err_to_name(e));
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
        finish_fail("abort during verify");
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
            if (!flash_enter("readback")) {
                send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
                ota_reset_state();
                return;
            }
            const esp_err_t rerr = esp_partition_read(s_part, off, s_slot[0], n);
            flash_exit();
            if (rerr != ESP_OK) {
                ESP_LOGE(TAG, "readback @%lu failed", (unsigned long)off);
                send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
                ota_reset_state();
                return;
            }
            crc = vk_crc32_update(crc, s_slot[0], n);
            off += (uint32_t)n;
            vTaskDelay(1); /* 让出 CPU, 别饿死 UI/WiFi */
            if (s_abort_pending) {
                finish_fail("abort during CRC32 readback");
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

    /* 最后一道取消检查: 决定切分区之前不许有未处理的 ABORT。
     * 否则"用户已经取消"和"设备切了分区并重启"会同时成立。 */
    if (s_abort_pending) {
        finish_fail("abort just before set_boot");
        return;
    }

    if (!flash_enter("set_boot")) {
        send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }
    const esp_err_t berr = esp_ota_set_boot_partition(s_part);
    flash_exit();
    if (berr != ESP_OK) {
        ESP_LOGE(TAG, "set_boot: %s", esp_err_to_name(berr));
        send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_FAIL);
        ota_reset_state();
        return;
    }

    s_state = OTA_DONE;
    s_active = true; /* 保持到 esp_restart(), 别在这 800 ms 里睡过去 */
    send_ack(VK_OTA_SEQ_END, VK_OTA_ACK_OK);
    ESP_LOGW(TAG, "OTA complete (%lu B) — rebooting", (unsigned long)s_received);
    radio_txq_log("ota-done");

    vTaskDelay(pdMS_TO_TICKS(800)); /* 让最后一帧 ACK 出去 */
    esp_restart();
}

static bool ota_begin(const vk_ota_begin_t *b);

static void ota_task(void *arg)
{
    (void)arg;
    /* flash 守护用的上下文: 在建任务之后、任何包被放行之前设置。 */
    s_flash_ctx = xTaskGetCurrentTaskHandle();

    for (;;) {
        if (xSemaphoreTake(s_sem, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        /*
         * 处理顺序（不可交换）:
         *   ① ABORT  —— 释放旧 handle（唯一会碰 flash 的取消路径）
         *   ② REBEGIN —— 上一代已释放, 立刻接着做新一代的 BEGIN
         *   ③ BEGIN  —— esp_ota_begin（擦分区, 数秒）
         *   ④ 一个待写槽
         *   ⑤ END    —— 且必须确认没有待写槽
         */
        if (s_abort_pending) {
            s_abort_pending = false;
            s_begin_pending = false; /* 擦除请求也一并作废 */
            ota_reset_state();
            ESP_LOGW(TAG, "aborted by peer");
            radio_txq_log("ota-abort");
        }

        /*
         * 暂存的新一代 BEGIN: 必须等旧 handle 真的释放了(s_handle == 0)才执行。
         * 用独立的支路处理, 而不是把它塞进 abort 分支里 —— abort 分支会因为
         * "没有 abort 请求"而不跑, 那样暂存的 BEGIN 就永远等不到执行者
         * (历史故障: 第二次升级 BEGIN 5 s × 3 全超时)。
         */
        if (s_rebegin_valid && s_handle == 0) {
            vk_ota_begin_t next = s_rebegin;
            /*
             * 必须在 ota_reset_state() **之前**快照：它会清 s_begin_pending，
             * 之后再判 `if (!s_begin_pending)` 就是恒真 —— 那条"更新的一次 BEGIN
             * 不要被暂存值覆盖"的守卫原本是死代码（独立审计发现）。
             * 真发生时后果不小: 回调可能已经投递了 gen=N+1 的 BEGIN，
             * 我们用 gen=N 去 ota_begin，之后每条 ACK 都带旧代数，
             * 接收端判 stale 丢弃 → BEGIN 5 s × 3 全超时。
             */
            const bool newer = s_begin_pending;
            const vk_ota_begin_t newer_req = s_begin_req;
            s_rebegin_valid = false;
            ota_reset_state(); /* 此时 s_handle == 0, 不会进 flash */
            if (newer) {
                /* 采用更新的那次（代数更大），暂存值作废 */
                s_begin_req = newer_req;
                s_begin_pending = true;
                ESP_LOGW(TAG, "pending BEGIN (gen %u) superseded by newer gen %u",
                         (unsigned)next.gen, (unsigned)newer_req.gen);
            } else {
                s_begin_req = next;
                s_begin_pending = true;
                ESP_LOGW(TAG, "continue with pending BEGIN (gen %u)", (unsigned)next.gen);
            }
        }

        if (s_begin_pending) {
            s_begin_pending = false;
            /*
             * 兜底: 执行 BEGIN 之前必须确认手上没有旧 handle。
             * 正常情况下 ABORT / REBEGIN 两条支路已经把它释放了, 但回调侧
             * 可能在极端交错下清掉 abort 请求(新会话语义上确实应该压过取消),
             * 那样这里会带着旧 handle 直接 esp_ota_begin —— 旧 handle 泄漏,
             * 而且两代会话会写进同一个分区。先释放, 再 begin。
             */
            if (s_handle != 0) {
                ESP_LOGW(TAG, "stale handle before BEGIN — releasing first");
                ota_reset_state();
            }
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

        /*
         * 收尾请求只在"没有待处理块"时执行。
         *
         * 只看 s_end_requested 是不够的: END 与最后一块往往前后脚到达,
         * 上面这次循环可能先读到 slot = -1(BUSY/交接还没发生), 于是刚收到
         * 的 END 抢在最后一块写入之前跑了 finish_session —— 现象是
         * "size mismatch: got N-4096 want N", 一次完美的传输被判失败。
         * 因此这里重新读一次 s_ready_slot, 有块就先让块落盘。
         *
         * 剩下的窗口（读完 s_ready_slot 与进入 finish_session 之间又有一次
         * 交接）为什么不需要更强的同步: 接收端只有在**拿到最后一块的 ACK**
         * 之后才会发 END, 所以 END 到达时仍处于 ready 状态的槽只可能是
         * 同一块的重传副本(它的 ACK 丢了)。这种副本即使被跳过也不会丢数据,
         * 而 process_slot 的 blk 守卫本来也会把它判成"已写过, 只补 ACK"。
         * 真正的遗漏只可能来自协议层(END 早于块 ACK), 那属于接收端问题。
         */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        const bool do_finish = s_end_requested && s_state == OTA_RECEIVING && s_ready_slot < 0;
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
    /*
     * 会话代数必须在这里落地，这是**唯一**能覆盖全部入口的位置。
     *
     * 回调里虽然也写了一次 s_gen（为了 BUSY/幂等回复能用新代数），
     * 但"先 abort 再 begin"那条支路是：回调只把 BEGIN 存进 s_rebegin 并置
     * s_abort_pending，ota_wr 任务先 abort 再走本函数 —— 回调那段赋值早就被
     * ota_reset_state() 之后的流程绕过了。漏了这一句的后果是：
     *   ACK 继续带上一代的 gen → 接收端 ota_relay.c 的 wait_ota_ack 判 stale
     *   丢弃 → BEGIN 5 s × 3 全超时 → 整次升级 FAIL，而且不会自愈
     *   （直到手持端自己重启才重新归零）。
     */
    s_gen = b->gen;
    if (b->block_size == 0 || b->block_size > VK_OTA_BLOCK_MAX) {
        ESP_LOGE(TAG, "bad block_size %u", b->block_size);
        return false;
    }
    if (b->total_size == 0) {
        ESP_LOGE(TAG, "bad total_size 0");
        return false;
    }

    /*
     * 写入目标必须是"另一个" app 分区:
     *   · esp_ota_get_next_update_partition(NULL) 保证是 ota_0/ota_1 里非当前运行的那个;
     *   · 再显式比一次 running —— 某些分区表(单 app 分区 + factory)下
     *     next_update 可能等于 running, 那样写下去就是把自己脚下挖空。
     */
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    if (next == NULL) {
        ESP_LOGE(TAG, "no update partition — partitions.csv 缺 ota_0/ota_1?");
        return false;
    }
    if (running != NULL && next == running) {
        ESP_LOGE(TAG, "next update partition == running (%s) — refuse", next->label);
        return false;
    }
    if (next->type != ESP_PARTITION_TYPE_APP) {
        ESP_LOGE(TAG, "update partition %s is not an app partition", next->label);
        return false;
    }
    s_part = next;
    if (b->total_size > s_part->size) {
        ESP_LOGE(TAG, "image %lu > partition %lu",
                 (unsigned long)b->total_size, (unsigned long)s_part->size);
        s_part = NULL;
        return false;
    }

    /* esp_ota_begin 要非 volatile 指针: 先落到局部, 成功后再给跨任务的 s_handle */
    esp_ota_handle_t h = 0;
    if (!flash_enter("begin")) {
        s_part = NULL;
        return false;
    }
    const esp_err_t err = esp_ota_begin(s_part, b->total_size, &h);
    flash_exit();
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
    radio_txq_log("ota-begin");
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
    if (s_ready_slot >= 0 || s_fill_slot == s_ready_slot) {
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
     * 顺序很关键: 先复位（此时 s_handle == 0, 不会进 flash, 也不用 flash_ctx），
     * 再建任务, 最后才置 s_inited 放行收包。
     * 反过来（建任务 → 复位）会给主任务和 ota_wr 任务留下一个**同时**碰
     * handle/flash 的窗口: 回调可能在两者之间投递 BEGIN 并已经让任务跑
     * esp_ota_begin, 主任务这边同时在 abort。那正是"ABORT 与 BEGIN 并发进
     * flash"的唯一真实路径, 现在被顺序 + flash_enter 双重挡住。
     */
    s_flash_ctx = NULL;
    s_flash_busy = false;
    s_abort_pending = false;
    s_rebegin_valid = false;
    ota_reset_state();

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
        return;
    }
    s_inited = true;
}

bool ota_client_on_packet(uint8_t type, const uint8_t *payload, uint8_t len)
{
    ota_touch_guard(); /* 收到任何 OTA 包 → 2 分钟内不许睡 */

    /* init 未完成 / 任务没建好时不能往下走:
     * ota_data 会 xSemaphoreGive(s_sem) 而 s_sem 可能是 NULL。 */
    if (s_sem == NULL || !s_inited) {
        ESP_LOGW(TAG, "OTA packet ignored: ota_wr task not ready");
        send_ack(VK_OTA_SEQ_BEGIN, VK_OTA_ACK_FAIL);
        return true;
    }

    switch (type) {
    case VK_PKT_OTA_BEGIN: {
        /*
         * 兼容旧固件: 旧结构的 32 B BEGIN（无 gen）也必须能收。
         * 判 sizeof(新结构)=34 会把旧固件直接判成非法 → 永远不回 ACK，
         * 这正好毁掉"混版本仍可升级"的兼容承诺（见 vk_protocol.h 的 gen 说明）。
         * gen 缺失时按 0 处理 = 不做代数校验。
         */
        const size_t k_begin_v1_size = offsetof(vk_ota_begin_t, gen);
        if (payload == NULL || len < k_begin_v1_size) {
            return true;
        }
        vk_ota_begin_t b_storage;
        memset(&b_storage, 0, sizeof(b_storage));
        memcpy(&b_storage, payload, len < sizeof(b_storage) ? (size_t)len : sizeof(b_storage));
        const vk_ota_begin_t *b = &b_storage;

        /*
         * 会话代数变了 = 接收端开了一代新会话。
         * 手上如果还抱着上一代的 handle (典型: 上一轮 END/ABORT 丢包),
         * 必须先 abort 再重新 begin —— 否则新会话只能一路 BUSY 到超时。
         * esp_ota_abort 会碰 flash, 只能在 ota_wr 任务里做, 所以这里只排队。
         */
        if (s_state != OTA_IDLE && b->gen != 0 && s_gen != 0 && b->gen != s_gen) {
            ESP_LOGW(TAG, "new session gen %u (was %u) — abort old handle first",
                     (unsigned)b->gen, (unsigned)s_gen);
            s_rebegin = *b;
            s_rebegin_valid = true;
            s_abort_pending = true;
            xSemaphoreGive(s_sem);
            return true;
        }

        /*
         * 幂等: 接收端没等到 ACK 会重发 BEGIN (最多 3 次)。
         * 参数完全相同就再回一次 OK, 而不是当成"又要重开一次" ——
         * 否则会连续擦除分区, 每次都静默数秒。
         */
        if (s_state != OTA_IDLE) {
            if (b->total_size == s_begin.total_size && b->crc32 == s_begin.crc32 &&
                b->block_size == s_begin.block_size && b->version == s_begin.version &&
                (b->gen == 0 || s_gen == 0 || b->gen == s_gen)) {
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
        s_gen = b->gen;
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
        /* 新会话开始时不存在"上一代暂存 BEGIN"; 清掉避免串代。
         * 同时也把这份参数写进 s_rebegin: 万一 ota_wr 任务此刻正读到
         * s_rebegin_valid == true 的旧值, 它拷到的是同一份最新参数,
         * 两个邮箱内容一致 → 任何交错都不会丢参数/串代。 */
        s_rebegin = *b;
        s_rebegin_valid = false;
        s_abort_pending = false;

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
        xSemaphoreGive(s_sem);
        return true;

    case VK_PKT_OTA_INFO: {
        vk_ota_info_t info = {
            .version = s_begin.version,
            .total_size = s_total,
            .state = (uint8_t)s_state,
            .progress = ota_client_progress(),
            .blocks_ok = (uint8_t)(s_cur_block & 0xFF),
            .gen = s_gen,
        };
        /* 同样在接收回调里, 走合并通道（不占用块 ACK 的队列） */
        send_info(&info);
        return true;
    }

    default:
        return false;
    }
}

void ota_client_tick(uint32_t t)
{
    static bool s_idle_reported;

    if (s_state != OTA_RECEIVING) {
        s_idle_reported = false;
        return;
    }
    if ((t - s_last_pkt_ms) > OTA_IDLE_TIMEOUT_MS) {
        if (!s_idle_reported) {
            /* 只在第一次报: tick 每 20 ms 跑一次, 到 ota_wr 真正复位状态之前
             * 这个条件会一直成立, 不做一次性抑制就会刷屏。 */
            s_idle_reported = true;
            ESP_LOGW(TAG, "no data for %u ms, abort", (unsigned)OTA_IDLE_TIMEOUT_MS);
            radio_txq_log("ota-idle-timeout");
        }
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
