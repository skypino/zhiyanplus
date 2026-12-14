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

#include "chip_temp_monitor.h" /* 契约 §2（接口冻结，实现由 A5 提供）：崩溃标记与 5 s 摘要用 */
#include "radio.h"
#include "status_led.h" /* 契约 §4.3(a)：OTA 期间 RGB 全灭（status_led_set_ota_mode） */
#include "vk_protocol.h"
#include "vk_usb.h"

#include "esp_err.h" /* esp_err_t / ESP_OK：rx_radio_ota_power_enter 的返回类型 */
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <stdio.h>
#include <string.h>

static const char *TAG = "ota";

/* ============================== 可调参数 ============================== */

/* ============================================================================
 * 超时预算 —— 唯一权威：绝对 deadline
 * ============================================================================
 *
 * 铁律（契约 §5.5）：任何一处等待，入口先算出一个**绝对** deadline
 * （esp_timer_get_time() 微秒基准），此后所有嵌套等待一律
 * 「min(本层名义超时, 剩余预算)」，没有例外；任何嵌套函数都不得自带比外层更长的超时。
 *
 * 为什么必须改成绝对 deadline（这是 2026-02 这轮修订的核心）：
 *   旧实现用「次数 × 超时」的加和推算块预算，乘积项里**漏掉了发送本身的时间**。
 *   一块 4096 B = 18 个 OTA_DATA 包，每包最多 3 次 rx_radio_send_prio(120 ms 等名额)
 *   加 NO_MEM 退避，最坏 18 × 3 × ~370 ms ≈ 20 s —— 而外层那道
 *   OTA_BLOCK_BUDGET_MS(6000) 只在**重传循环**入口检查，send_block() 内部完全不看表。
 *   结果：接收端还在往里发，web 的 8 s 定时器先响，发 ABORT 把活着的会话掐死。
 *   用户看到的是"随机失败"，日志里却找不到任何一处报错。
 *   所以：预算不能靠次数推算，必须是一条真正贯穿到每个分包的时间闸门。
 *
 * ---- 三端预算链（web/keymap/app.js 只读参考，本文件不能改它）----
 *   START : web 25000 ms
 *           ← BEGIN: 3 × 5000 + 50 × 100 = 20000 ms          （余 5 s）
 *   块    : web 8000 ms (OTA_ACK_TIMEOUT)
 *           ← 块预算 OTA_BLOCK_BUDGET_MS = 6000 ms           （余 2000 ms）
 *   FINISH: web 30000 ms
 *           ← END: 8000 + 2000(INFO) + 6000 = 16000 ms       （余 14 s）
 *
 * ---- 块预算 6000 ms 的推导（重新核算，不是沿用）----
 *   块大小 4096 B → ceil(4096 / 234) = 18 个 OTA_DATA 包（VK_OTA_DATA_MAX = 234）。
 *   单包一次提交的上界 = OTA_TX_WAIT_MS = 120 ms
 *     （等 TX 名额 + 等发送完成回调，两者都由 rx_radio_send_ota_sync() 的
 *      deadline 参数一并兜住；没有第二段独立等待）
 *   ⇒ 一遍 send_block 上界 = 18 × 120 = 2160 ms（每包都等满上限的极端情形）
 *   ⇒ 一遍「发 + 等块 ACK」上界 = 2160 + min(1500, 剩余) ≈ 3660 ms
 *   ⇒ 6000 容得下「一遍完整 + 第二遍的大部分」，第二遍被 deadline 截断
 *   ⇒ 实测上界 = 6000 + <1 ms（每个循环出口前都 re-check deadline）< 8000 ms
 *     ⇒ 余量 1999 ms ≥ 要求的 1000 ms，留给 CDC 发送、浏览器定时器抖动与调度
 *
 *   为什么不是 8000：那是 web 的等长值。两边同时到期时浏览器主线程的定时器
 *   会先跑（web 的 await 一返回就 otaSendAbort），我们刚算出来的 status 永远送不回去。
 *   "谁先超时"绝不能交给竞态 —— 余量必须由接收端主动留出。
 *   为什么不是 7000（= 8000 − 1000 的理论上限）：只多 1 s，却把余量压到 0；
 *   而它换来的只是第二遍重传多一点 headroom，健康路径
 *   （一块 ≈ 18 × 4 ms + 30 ms ≈ 100 ms）离 6000 和 7000 都远得很。
 *   故取 6000，留 2000 ms。
 *
 * ---- 块失败的可观测性 ----
 *   status 只有 0/1（web 把 1 当"重发这一块"），所以**原因**不进 status：
 *   · 串口日志：一条明确的 blk N failed: <原因> after X attempts；
 *   · STAT 的 +9 字节（= ota_blk_result_t：0 OK / 1 预算耗尽 / 2 无线提交失败
 *     / 3 ACK 超时 / 4 手持端 FAIL / 5 手持端 BUSY 卡死 / 6 手持端要求重传后耗尽
 *     / 7 BEGIN 未确认），
 *     +10 是 flags，+12 起是 CDC 统计、+32 起是无线统计 —— 见 uart_stat() 上方的
 *     唯一布局表（80 B）；
 *   · RTC 崩溃标记：stage=5 + block/index。
 *   到点必有一条明确结论，绝不出现"接收端还在跑、web 已经 ABORT"。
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
#define OTA_ACK_TIMEOUT_MS   1500u /* 单遍块 ACK 等待上界；实际取 min(它, 剩余预算) */
#define OTA_END_TIMEOUT_MS     8000u /* 手柄要算/读回整片 CRC32 再切分区 */
#define OTA_END_RETRY_TIMEOUT_MS 6000u
#define OTA_INFO_TIMEOUT_MS 2000u /* 收尾失败时用 INFO 复核手柄状态 */
#define OTA_MAX_ATTEMPT    3u     /* 一块最多发 3 轮（首发 + 2 轮重传），轮内还受 deadline 截断 */
/*
 * 单块的**总预算**：唯一权威的时间闸门，贯穿到每一个分包。
 * 推导见上方注释；数值 6000 = web 8 s 的 75%，余 2000 ms。
 */
#define OTA_BLOCK_BUDGET_MS 6000u
/*
 * 无线 FAULT 的等待预算（配合 radio 的 VK_TX_QUIET_MS=400 / 孤儿 1000 ms）。
 * 取 500 ms：足够跨过"静默 400 ms + 探针往返"，又能在 6 s 块预算里留出 2 次重试。
 * 这里是**等待**而不是重传：不消耗 OTA_MAX_ATTEMPT。
 */
#define OTA_TX_FAULT_RETRY_MS 500u
/* 提交下一包所需的最小剩余预算（见 send_block 里的闸门说明） */
#define OTA_PKT_MIN_BUDGET_MS 150u
/*
 * FAULT 最多等 4 拍 = 2000 ms：radio 的最坏恢复是"孤儿 1000 ms 放弃 + 静默 400 ms"，
 * 3 拍（1500 ms）刚好卡在边界上，遇到孤儿路径就会误判成"这块没救了"。
 * 4 × 500 = 2000 ms 仍在 6000 ms 块预算内，还能留 4 s 做真正的重传。
 */
#define OTA_TXFAULT_MAX_WAIT  4u
/*
 * 单包一次提交的时间切片（等 TX 名额 + 等发送完成回调）。
 * 交给 radio.c 的统一调度，绝不"快速无限重试"：正常一包 3~5 ms，
 * 120 ms 只是为了"队列被占用的短暂等待"。它是**切片**，不是块预算 —— 
 * 实际 deadline = min(块 deadline, now + 120 ms)，所以永远越不过外层。
 */
#define OTA_TX_WAIT_MS     120u
/*
 * 单个分包最多提交几次：1 次首发 + 1 次重投。
 * 不再保留原来的 3 次：单包在途的可靠性由 radio 层的「严格单包在途 + FAULT 恢复」
 * 保证，重投只是吃掉一次瞬时 NO_MEM。每一次提交的等待都裁到
 * min(块 deadline, now + OTA_TX_WAIT_MS)，所以 18 包 × 2 次也不会形成乘法爆量
 * （上界 18 × 120 = 2160 ms，与"每包一次"的发送遍同阶）。
 */
#define OTA_PKT_ATTEMPT    2u
/* 手持端报 BUSY 时的退避与上限: 写一块 20~40 ms, 100 ms 足够;
 * 上限 10 次 (1 s) 防止对方卡死时无限等。退避同样裁到剩余预算。 */
#define OTA_BUSY_WAIT_MS   100u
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
#define OTA_STAT_EVERY     16u       /* 每 16 块主动推一次 STAT（web 侧进度条用） */
/*
 * 块失败明细行（[OTA-ABN]）的每会话上限。
 * 连续失败时同一块会以同一原因反复失败，无限打只会把真正需要的一行冲掉；
 * "每块失败"本身仍由 blk N failed 那行逐次记录（那种行不带发送层全景）。
 * 3 条足够覆盖"第一次失败 — 重试后仍失败 — 彻底放弃"这三个转折点。
 */
#define OTA_ABN_LOG_MAX    3u
/*
 * 水位/统计摘要节奏：5 s 一条（替代原来的"每 50 块打一次"）。
 * 为什么按时间而不是按块：块耗时随空口质量变化一个数量级，
 * 按块计数在坏信道上要么刷屏要么断流，5 s 才是"可对照时间轴"的采样点。
 * 实现上由 ota_task 用 esp_timer 判断（见 ota_tick_diag），不占额外定时器。
 * 注意：摘要与处理是同一个任务，所以单块处理最长 OTA_BLOCK_BUDGET_MS 会把这
 * 一条推迟最多 6 s —— 节拍是"≤5 s + 一次阻塞上限"，不是硬实时。
 */
#define OTA_WM_PERIOD_MS   5000u
/* BEGIN / END 两个阶段各自的总预算（层层 clip 的天花板，不能超过） */
#define OTA_BEGIN_BUDGET_MS \
    (OTA_MAX_ATTEMPT * OTA_BEGIN_TIMEOUT_MS + OTA_BUSY_MAX * OTA_BUSY_WAIT_MS) /* 20000 */
#define OTA_END_BUDGET_MS \
    (OTA_END_TIMEOUT_MS + OTA_INFO_TIMEOUT_MS + OTA_END_RETRY_TIMEOUT_MS) /* 16000 */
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
    /*
     * ---- 第三轮（契约 §4）：片内温度取证 ----
     * 结构末尾追加，只允许追加：旧记录靠 schema 判定「尾段字段是否存在」。
     * 温度和"重新开始无限重试"没有因果关系，但和 brownout / 降频 / 无线发射
     * 占空比强相关 —— 崩溃现场没有再多的机会去复现，所以必须在崩前就留下。
     */
    uint32_t schema;      /* 结构版本，本次 = OTA_MARK_SCHEMA(0x4F544132 'OTA2') */
    int32_t  die_c_x100;  /* 最近一次有效片内温度 ×100 */
    int32_t  die_max_x100;/* 本次启动最高温度 ×100 */
    uint32_t die_valid;   /* 1 = 温度有效（读失败不得当 0 ℃ 写进来） */
    uint32_t die_age_ms;  /* 采样年龄（崩前多久采的，越大越不可信） */
} ota_crash_mark_t;

RTC_NOINIT_ATTR static ota_crash_mark_t s_mark;
#define OTA_MARK_MAGIC 0x4F54414Du /* 'OTAM' */
/*
 * schema 与 magic 分工：
 *   magic  —— 这一段 RTC 内存里到底有没有一份记录（随机值/清零都会失配）；
 *   schema —— 那份记录是**哪一版结构**写的（决定尾段字段能不能解析）。
 * 只校验 magic 的话，升级固件后的第一次启动会把上一版留下的随机尾段当成温度读出来，
 * 报一个 -273.15 ℃ 之类的假值 —— 那比不报更坏，所以 schema 不匹配就整段不解析。
 */
#define OTA_MARK_SCHEMA 0x4F544132u /* 'OTA2' */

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

/*
 * 一次"块处理"的结论。status 只有 0/1，所以原因必须在这一层就分清楚，
 * 再分别落到串口日志、STAT 扩展字节（+77 的 blk_result）与 RTC 崩溃标记里。
 * 顺序 = 排查优先级：先看是不是自己的预算/无线问题，再看是不是对方的问题。
 */
typedef enum {
    OTA_BLK_OK = 0,        /* 手持端确认 */
    OTA_BLK_BUDGET = 1,    /* 预算耗尽（本块总时间到期，主动放弃） */
    OTA_BLK_TXFAIL = 2,    /* 无线提交失败（radio 层名额/驱动/回调） */
    OTA_BLK_ACK_TIMEOUT = 3, /* 发出去了，手持端一直没回 ACK */
    OTA_BLK_HH_FAIL = 4,   /* 手持端明确 FAIL（分区/写入不可恢复） */
    OTA_BLK_BUSY_STUCK = 5,/* 手持端一直 BUSY（旧 handle 没释放 / flash 卡死） */
    OTA_BLK_RETRY = 6,     /* 手持端反复要求重传后次数耗尽 */
    OTA_BLK_BEGIN = 7,     /* BEGIN 阶段失败（擦除未确认/无应答/被拒）——
                            * 与"块预算耗尽"不是一回事，绝不能共用一个原因码：
                            * web 会把它显示成"接收端单块预算耗尽"，把现场往错误的
                            * 方向带（独立审计 P7）。 */
} ota_blk_result_t;

/* send_block 的结论：只有这三种，"预算耗尽"必须与"发不出去"分开 */
typedef enum {
    OTA_SEND_OK = 0,
    OTA_SEND_BUDGET = 1, /* 块 deadline 已到，剩下没发的包不再尝试 */
    OTA_SEND_TXFAIL = 2, /* 某一包在切片内确实提交不上去 */
} ota_send_result_t;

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
 *
 * 【这条退化的门槛在 2026-02 收紧】旧代码是 `got_gen != 0 && gen != 0 && got_gen != gen`
 * 才丢弃 —— 也就是"任一方为 0 就放行"。后果：手持端一旦有一次没回带 gen
 * （旧固件 / 短载荷 / 拼包），整代会话的代数校验就静默失效，跨会话误确认又回来了，
 * 而日志里看不出任何异常。
 * 现在改成**能力探测**：本会话只要收到过一条带 gen 的 ACK/INFO，就认定对端是新固件
 * （s_hh_gen_capable = true），此后**要求精确相等**，包括 got_gen == 0 也按不匹配丢弃；
 * 只有在整个会话里从未收到过 gen 时（确认是旧固件）才不校验，并且 legacy=true
 * 会进日志与 STAT。
 */
static volatile uint16_t s_ack_gen;
/* 本会话手持端是否声明过代数（由 BEGIN 的 ACK 回带 gen 判定；每个会话重新探测） */
static volatile bool s_hh_gen_capable;
/* legacy 只播报一次，避免每块刷屏 */
static bool s_legacy_logged;
/* 迟到包计数：内容为"第几代会话"/"几条 INFO"，供 STAT 与 5 s 摘要显示 */
static volatile uint32_t s_stale_ack;
static volatile uint32_t s_stale_info;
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

/* ---- 诊断（只由 ota_task 写；INFO 相关的计数由 wifi 任务写，各自单写、随时可读）---- */
static ota_blk_result_t s_last_fail;    /* 最近一次块失败原因（0 = 还没失败过） */
static uint32_t s_fail_streak;          /* 连续失败的块数（成功一块清零） */
static uint32_t s_wm_ms;                /* 上次打 5 s 摘要的时刻 */
static uint16_t s_diag_block;           /* 正在处理的块（摘要行用） */
static uint16_t s_diag_index;           /* 正在发的块内包号 */
static bool     s_fault_logged;         /* 已就"进入 TX FAULT"报过一次 */

/* INFO 复核（wifi 任务写，ota 任务读） */
static volatile uint8_t s_info_state;

/* ===================== 低功耗三件套（契约 §4.3(d)）=====================
 * 两个动作、两处时机：
 *   进入 = status_led_set_ota_mode(true)  + rx_radio_ota_power_enter()
 *   退出 = rx_radio_ota_power_exit()      + status_led_set_ota_mode(false)
 * 本文件只负责"在正确的时机各调一次"，实现分别在 status_led.c / radio.c。
 *
 * 【为什么需要 s_lp_entered】
 *   session_teardown() 会被六条路径调用（START 覆盖旧会话、ABORT、uart idle、
 *   BEGIN 未确认、手持端 FAIL、END 未确认），on_finish() 成功分支还要单独收一次口。
 *   没有幂等标志时一次会话可能恢复两遍功率：radio 侧"恢复只在真的保存过时执行一次"，
 *   第二遍会把已恢复的值当成新的原值再保存，档位就此漂移。标志语义 = "进入几次就退出几次"：
 *   进入置位、退出清位；所有调用点一律经 ota_lp_enter()/ota_lp_exit()，不直接调底层接口。
 *
 * 【6 条路径的进入/退出配对表】（改任何一处都必须重算这张表）
 *   路径                                 | 进入 | 退出点                            | 结果
 *   -------------------------------------|------|-----------------------------------|------------------------------
 *   ① on_start：BEGIN 未确认/预算耗尽/被拒 | 已进 | on_start 失败 → session_teardown() | 1:1，灯恢复、功率还原
 *   ② on_chunk：手持端回 FAIL（不可恢复）  | 已进 | on_chunk → session_teardown()      | 1:1
 *   ③ on_finish：END 未确认 / INFO 复核失败| 已进 | on_finish 失败 → session_teardown()| 1:1
 *   ③' on_finish：成功（s_st = DONE）      | 已进 | on_finish 成功分支（**唯一非 teardown 的出口**）| 1:1
 *   ④ on_abort：web 取消（含重复 ABORT）   | 已进 | on_abort → session_teardown()      | 1:1；第二个 ABORT 被 s_lp_entered 挡掉
 *   ⑤ uart idle：web 掉线（RECEIVING）     | 已进 | ota_task → session_teardown()      | 1:1
 *   ⑥ init 之后、首次 START 之前            | 未进 | 无需退出（s_lp_entered 初值 0）     | 不动作
 *   附：START 覆盖还活着的上一代（prev_live）：先 teardown（退出）再进 —— 仍是 1:1。
 *
 * 【调用上下文硬约束】只能在 ota_task 里调：status_led_set_ota_mode() 写 RMT，
 * 功率接口走 esp_wifi_set/get_max_tx_power —— 两者都不是回调安全的，
 * 绝不能挪进 ESP-NOW 回调（ota_relay_on_radio）或 USB 回调（ota_relay_cdc_feed）。
 * 本文件在 ota_relay_on_radio()（ESP-NOW 回调）与 ota_relay_cdc_feed()（USB 回调）里
 * 没有任何低功耗调用；全部调用点都在 ota_task 侧（ota_lp_enter/ota_lp_exit 的调用处）。
 */
static bool      s_lp_entered;   /* 1 = 本会话已进入（LED 全灭 + OTA 功率档已请求） */
static esp_err_t s_lp_pwr_err;   /* 本会话 rx_radio_ota_power_enter() 的返回值（非 0 也照走 OTA） */

/*
 * 块级统计（**按会话**，session_reset 时清零）。
 * 与 [RADIO] 那 7 段无线计数互补：无线计数回答"空口怎么样"，
 * 这 4 个回答"这一代里有多少块重试、多少块走了 ACK 超时、成功/失败各几块"。
 * 语义边界（不重叠，改的时候别把同一次失败记进两个计数里）：
 *   blk_ack_timeout : 块已整遍发出，等手持端 ACK 到期（原因码 ACK_TIMEOUT）
 *   blk_retry       : 除 ACK 超时之外的整块重发（无线提交失败后的重投 / 手持端要求重传）
 *   blk_fail        : 本块最终回给 web 的是 FAIL（含手持端明确 FAIL）
 *   blk_ok          : 手持端确认（ACK status = OK）
 */
static uint32_t s_blk_retry;
static uint32_t s_blk_ack_timeout;
static uint32_t s_blk_fail;
static uint32_t s_blk_ok;
/* 已打出的 [OTA-ABN] 明细行数（每会话上限 OTA_ABN_LOG_MAX） */
static uint32_t s_abn_lines;

/* ============================== 小工具 ============================== */

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ---- 绝对 deadline 的两个原语（本文件所有等待都只能经由它们定超时）---- */

/** 距 deadline 还剩多少毫秒；<= 0 表示已到期。 */
static int32_t remain_ms(int64_t deadline_us)
{
    const int64_t left_us = deadline_us - esp_timer_get_time();
    if (left_us <= 0) {
        return 0;
    }
    const int64_t ms = left_us / 1000;
    return (ms > 0x7FFFFFFF) ? 0x7FFFFFFF : (int32_t)ms;
}

/**
 * 把本层的名义超时裁到剩余预算之内。
 * 返回 0 = 预算已耗尽，调用方必须立刻放弃，不许再等。
 * 这是"嵌套等待不得自带比外层更长超时"的唯一实现点。
 */
static uint32_t clip_ms(uint32_t nominal_ms, int32_t left_ms)
{
    if (left_ms <= 0) {
        return 0;
    }
    return (nominal_ms > (uint32_t)left_ms) ? (uint32_t)left_ms : nominal_ms;
}

static int64_t deadline_in_ms(uint32_t ms)
{
    return esp_timer_get_time() + (int64_t)ms * 1000;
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

/*
 * 组一帧 rx→web 的二进制帧。
 *
 * 【通道】必须走 VK_CDC_CH_OTA（契约 §3）：文本通道可丢，而 OTA 的 ACK/STAT
 * 一旦静默丢掉，web 那边就只能等超时 —— 这是"ACK 死活不来"最常见的假象来源。
 * vk_usb_cdc_send_frame() 内部有硬上限（最多等 VK_CDC_OTA_WAIT_MS=20 ms），
 * 所以这里不会把 ota_task 卡在排队上；返回 false 就是明确丢弃，由 STAT 扩展字段
 * 里的 cdc.dropped 让 Web 看见。
 *
 * 缓冲 96 B：STAT 最长 79 B 载荷 + 7 B 帧头 = 86 B；OTA 通道单帧上限 128 B。
 */
#define OTA_CDC_FRAME_MAX 96u
#define OTA_CDC_WAIT_MS   10u /* < vk_usb 的 20 ms 硬上限，留一半余量 */

static void uart_send(uint8_t type, const uint8_t *payload, uint16_t len)
{
    uint8_t buf[OTA_CDC_FRAME_MAX];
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
    if (!vk_usb_cdc_send_frame(buf, (size_t)7u + len, OTA_CDC_WAIT_MS)) {
        ESP_LOGE(TAG, "cdc OTA frame type 0x%02x len %u dropped (queue full)", type,
                 (unsigned)len);
    }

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

/*
 * STAT 布局 —— **按长度兼容解析**（web/keymap/app.js 的 otaParseStat 与
 * web/keymap/README.md「STAT 帧与诊断字段」已冻结，A4 拥有那一侧，这里只填充）：
 *
 * （完整布局见本段上方的 uart_stat() 布局表；这里只强调兼容规则）
 *   +0..+8  与 9 B 老格式完全一致（sent/acked/state），旧 web 仍可直接读；
 *   +9..+11 诊断字节（blk_result / flags / reserved）；
 *   +12..   CDC 与无线统计，按长度探测，短包视为"缺失"。
 *
 * 前 9 B 是老格式（web 也仍然兼容），+9 起全是**末尾追加**。
 */
#define OTA_STAT_FLAG_LEGACY  (1u << 0)
#define OTA_STAT_FLAG_BLKFAIL (1u << 1)
#define OTA_STAT_FLAG_TXFAULT (1u << 2)
/*
 * STAT 载荷布局（**Lead 裁决的唯一版本**，Web 端 otaParseStat 必须逐字节对齐）：
 *   +0  u32 sent_bytes        +4  u32 acked_bytes
 *   +8  u8  state             +9  u8  blk_result
 *   +10 u8  flags             +11 u8  reserved
 *   +12 u32 cdc.queued        +16 u32 cdc.sent        +20 u32 cdc.dropped
 *   +24 u32 cdc.short_writes  +28 u32 cdc.lock_timeouts
 *   +32 u32 tx.submitted      +36 u32 tx.cb_ok        +40 u32 tx.cb_fail
 *   +44 u32 tx.nomem          +48 u32 tx.slot_timeout +52 u32 tx.cb_lost
 *   +56 u32 tx.dropped_lowprio +60 u32 tx.inflight    +64 u32 tx.peak_inflight
 *   +68 i32 tx.last_err       +72 u32 tx.max_wait_us  +76 u32 tx.mode_inflight
 *   = 80 B
 * 三端一致才是契约: 接收端按这个偏移写, web/keymap/app.js 的 otaParseStat 按同一张表读
 * （A2 初版把 cdc 放在 +9、Web 放在 +12，错位 3 字节，会读出垃圾统计 —— 已统一）。
 */
#define OTA_STAT_LEN          80u

static void uart_stat(void)
{
    uint8_t p[OTA_STAT_LEN];
    memset(p, 0, sizeof(p));
    put_u32(&p[0], s_sent_bytes);
    put_u32(&p[4], s_acked_bytes);
    p[8] = (uint8_t)s_st;

    vk_cdc_tx_stats_t cs;
    memset(&cs, 0, sizeof(cs));
    vk_usb_cdc_tx_stats(&cs); /* 契约 §3：dropped 必须能被 Web 通过 STAT 看到 */
    put_u32(&p[12], cs.queued);
    put_u32(&p[16], cs.sent);
    put_u32(&p[20], cs.dropped);
    put_u32(&p[24], cs.short_writes);
    put_u32(&p[28], cs.lock_timeouts);

    rx_tx_stats_t ts;
    memset(&ts, 0, sizeof(ts));
    rx_radio_tx_stats(&ts);
    put_u32(&p[32], ts.submitted);
    put_u32(&p[36], ts.cb_ok);
    put_u32(&p[40], ts.cb_fail);
    put_u32(&p[44], ts.nomem);
    put_u32(&p[48], ts.slot_timeout);
    put_u32(&p[52], ts.cb_lost);
    put_u32(&p[56], ts.dropped_lowprio);
    put_u32(&p[60], ts.inflight);
    put_u32(&p[64], ts.peak_inflight);
    put_u32(&p[68], (uint32_t)ts.last_err);
    put_u32(&p[72], ts.max_wait_us);
    put_u32(&p[76], ts.mode_inflight);

    p[9] = (uint8_t)s_last_fail;
    uint8_t flags = 0;
    if (!s_hh_gen_capable) {
        flags |= OTA_STAT_FLAG_LEGACY;
    }
    if (s_fail_streak >= 2u) {
        flags |= OTA_STAT_FLAG_BLKFAIL;
    }
    if (rx_radio_tx_state() == RX_TX_STATE_FAULT) {
        flags |= OTA_STAT_FLAG_TXFAULT;
    }
    p[10] = flags;
    p[11] = 0; /* reserved: 预留 4 字节对齐，Web 端忽略 */
    uart_send(OTA_UART_T_STAT, p, (uint16_t)sizeof(p));
}

/* ============================== 手持端 ACK ============================== */

static void ack_drain(void)
{
    while (xSemaphoreTake(s_ack_sem, 0) == pdTRUE) {
        /* 迟到的上一轮 ACK：真正要的块由 wait_ota_ack 比对，这里只是清门铃 */
    }
}

/*
 * 等手持端对某个块的 ACK，直到**绝对** deadline（不是超时时长 —— 这样上层算好
 * min(名义值, 剩余预算) 之后再进来，嵌套不可能超时）。
 * 返回 false = 到期。
 *
 * 代数（gen）判定在这里收紧，见 s_hh_gen_capable 的说明：
 *   · 收到过 gen != 0 的 ACK → 对端是新固件 → 之后**任一** ACK 必须 got_gen == gen，
 *     got_gen == 0 也算不匹配（丢弃并计数）；
 *   · 整个会话从未收到过 gen → 确认旧固件 → 不校验，legacy=true 进日志与 STAT。
 */
static bool wait_ota_ack_until(uint16_t block, uint16_t gen, uint8_t *status, int64_t deadline_us)
{
    for (;;) {
        const int64_t left_us = deadline_us - esp_timer_get_time();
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

        /* 能力探测先于比对：只要回带了代数，就证明对端会填这个字段 */
        if (got_gen != 0) {
            s_hh_gen_capable = true;
        }

        if (!s_hh_gen_capable) {
            /* 确认是旧固件（整个会话一条带 gen 的包都没收到）：只在此模式下不校验 */
            if (!s_legacy_logged) {
                s_legacy_logged = true;
                ESP_LOGW(TAG, "handheld never echoes gen — legacy peer, 代数校验降级 (legacy=true)");
            }
        } else if (got_gen != gen) {
            /* 跨会话迟到包，或对端没采用本次 BEGIN 的代数：绝不能用来确认本代块 */
            s_stale_ack++;
            if (block == VK_OTA_SEQ_BEGIN) {
                ESP_LOGW(TAG, "drop BEGIN ACK gen %u (mine %u) — 手持端未采用本次 BEGIN 的代数"
                              "（A3 的 ota_begin/rebegin 支路必须写 s_gen）或该包属于上一次会话来迟",
                         (unsigned)got_gen, (unsigned)gen);
            } else {
                ESP_LOGW(TAG, "drop stale ACK gen %u (mine %u) block %u", (unsigned)got_gen,
                         (unsigned)gen, (unsigned)got);
            }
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

/* 说明：没有"只给 ms 超时"的便捷包装了。故意如此 —— 唯一的等待入口是
 * wait_ota_ack_until(deadline_us)，逼着每个调用点先算清"外层还剩多少预算"，
 * 免得又冒出"这个函数自带一个更长的超时"的老毛病。 */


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
            /*
             * INFO 也要比对代数（2026-02 补）：它是"上一代会话残留状态"的最短路径 ——
             * 新的 START 刚把 s_gen 抬上去，上一代那包的 state=VERIFYING 恰好还飘在空中，
             * 收尾复核就会把它读成"手柄正在校验"，然后白等 6 s 再判失败。
             * len >= sizeof(vk_ota_info_t)(14) 才说明对端填了 gen。
             */
            const bool has_gen = (len >= (uint8_t)sizeof(vk_ota_info_t));
            if (has_gen && info.gen != 0) {
                s_hh_gen_capable = true; /* 回带了代数 → 对端不是旧固件 */
            }
            if (has_gen && s_hh_gen_capable && info.gen != s_gen) {
                s_stale_info++;
                ESP_LOGW(TAG, "drop stale INFO gen %u (mine %u) state %u progress %u%%",
                         (unsigned)info.gen, (unsigned)s_gen, (unsigned)info.state,
                         (unsigned)info.progress);
                return;
            }
            if (!has_gen && s_hh_gen_capable) {
                /* 对端明明会填 gen 却给了短载荷：按迟到/残缺丢弃，不能污染本次判定 */
                s_stale_info++;
                ESP_LOGW(TAG, "drop INFO without gen while peer declared gen (len %u)", (unsigned)len);
                return;
            }
            ESP_LOGI(TAG, "hh OTA info state=%u progress=%u%% gen=%u (mine %u, legacy=%d)",
                     (unsigned)info.state, (unsigned)info.progress, (unsigned)info.gen,
                     (unsigned)s_gen, s_hh_gen_capable ? 0 : 1);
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

/* 前置声明：都在文件后半段定义，send_block 里要用 */
static void report_watermark(const char *when);
static void mark_stage(uint32_t stage, uint32_t block, uint32_t index);
static void ota_check_tx_fault(void);

/* 把一块数据拆成多个 OTA_DATA 连续发出（不等包级 ACK）。
 *
 * 【2026-02 阻断项修复】deadline_us 是块的**绝对** deadline，由 on_chunk 算好传进来。
 * 之前这个函数完全没有时间概念：18 个包、每包 3 次 rx_radio_send_prio（每次最坏
 * 120 ms 等名额 + NO_MEM 退避），最坏能跑到 6 s 以上，而外层那道
 * OTA_BLOCK_BUDGET_MS 只在重传循环入口检查一次 —— 于是 web 的 8 s 先响，
 * 发 ABORT 把还在跑的会话掐死。现在：
 *   · 每个分包**发之前**先看剩余预算，<= 0 立即返回 OTA_SEND_BUDGET；
 *   · 每个分包只走一次 rx_radio_send_ota_sync(payload, len, deadline)，
 *     其 deadline = min(块 deadline, now + OTA_TX_WAIT_MS)，越不过外层；
 *   · 重投次数 OTA_PKT_ATTEMPT 的每一次等待同样受同一 deadline 约束。
 * 返回值的区别就是失败原因的区别（预算耗尽 vs 无线上发不出去）。 */
static ota_send_result_t send_block(uint16_t seq, const uint8_t *data, uint16_t len,
                                   int64_t deadline_us)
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
    const uint16_t total_pkts =
        (uint16_t)((len + VK_OTA_DATA_MAX - 1u) / VK_OTA_DATA_MAX);

    while (off < len) {
        /*
         * 每个分包之前的时间闸门 —— 这是本轮的阻断项修复点。
         *
         * 【P2】门槛不是 0 而是 OTA_PKT_MIN_BUDGET_MS(150 ms)：
         * 一包从提交到回调正常要 3~5 ms，但 radio 侧只有在"等满
         * VK_TX_CB_TIMEOUT_MS"之后才会判回调丢失。如果我们在预算只剩 1~4 ms 时
         * 提交，radio 必然等不到回调（它按调用方 deadline 返回 false），
         * 而"等不到"和"回调丢了"在那一层分不开 —— 一条假 FAULT 就这么产生了。
         * 与其赌，不如承认"预算不够发下一包"，直接按预算耗尽收场。
         */
        if (remain_ms(deadline_us) < OTA_PKT_MIN_BUDGET_MS) {
            ESP_LOGE(TAG, "blk %u pkt %u/%u: 块预算不足 %u ms，停止下发（已发 %u/%u B）",
                     (unsigned)seq, (unsigned)index, (unsigned)total_pkts,
                     (unsigned)OTA_PKT_MIN_BUDGET_MS, (unsigned)off, (unsigned)len);
            mark_stage(5, seq, index); /* 5 = 预算耗尽/发送失败（原因在日志） */
            return (remain_ms(deadline_us) <= 0) ? OTA_SEND_BUDGET : OTA_SEND_BUDGET;
        }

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

        s_diag_block = seq;
        s_diag_index = index;

        bool ok = false;
        for (uint8_t t = 0; t < OTA_PKT_ATTEMPT; t++) {
            /*
             * 单包切片：min(块 deadline, now + OTA_TX_WAIT_MS)。
             * 契约 §1 的语义是"成功返回 = 这一包的发送完成回调已经回来"，
             * 超过 deadline 一定是 false —— 所以这一次调用内部不会再有第二段等待，
             * 我们也不必在外面自己拼 3 次重试。
             */
            const int64_t slice = esp_timer_get_time() + (int64_t)OTA_TX_WAIT_MS * 1000;
            const int64_t pkt_deadline = (slice < deadline_us) ? slice : deadline_us;
            if (pkt_deadline <= esp_timer_get_time()) {
                break; /* 切片已被外层吃光 */
            }
            ok = rx_radio_send_ota_sync(&d, (uint8_t)sizeof(d), pkt_deadline);
            if (ok) {
                break;
            }
            ESP_LOGW(TAG, "esp-now sync submit failed: blk %u pkt %u try %u/%u (state %d err %d"
                          " inflight %u left %d ms)",
                     (unsigned)seq, (unsigned)index, (unsigned)(t + 1u), (unsigned)OTA_PKT_ATTEMPT,
                     (int)rx_radio_tx_state(), rx_radio_last_error(),
                     (unsigned)rx_radio_tx_inflight(), (int)remain_ms(deadline_us));
            /* 回调丢失会让 radio 进 FAULT：那是"必须立刻出声"的状态变化 */
            ota_check_tx_fault();
            if (remain_ms(deadline_us) <= 0) {
                break;
            }
        }
        if (!ok) {
            ESP_LOGE(TAG, "blk %u pkt %u/%u send failed (nomem %lu cb_lost %lu left %d ms)",
                     (unsigned)seq, (unsigned)index, (unsigned)total_pkts,
                     (unsigned long)rx_radio_tx_nomem(), (unsigned long)rx_radio_tx_cb_lost(),
                     (int)remain_ms(deadline_us));
            mark_stage(5, seq, index); /* 5 = 发送失败 */
            return (remain_ms(deadline_us) <= 0) ? OTA_SEND_BUDGET : OTA_SEND_TXFAIL;
        }

        mark_stage(2, seq, index); /* 2 = send_block */
        s_sent_bytes += n;
        off = (uint16_t)(off + n);
        index++;
    }
    return OTA_SEND_OK;
}

/* ============================== 会话控制 ============================== */

/* 当前 ota_task 正在处理的槽（-1 = 不在处理）。
 * 会话复位时绝不能把这个槽的忙标志清掉：清掉之后 CDC 侧会立刻复用它，
 * 而我们手上还握着指向它的 data 指针 —— 那就是教科书式的 use-after-free。 */
static int s_cur_slot = -1;

/*
 * 会话进入：ota 任务上下文、on_start() 全部校验通过且上一代收摊之后、发 OTA_BEGIN 之前。
 * 只在 ota_task 里被调用（见上面"调用上下文硬约束"）。
 */
static void ota_lp_enter(void)
{
    if (s_lp_entered) {
        /* 幂等：已进入就不再重复（重复 enter 会重新保存"原功率"，把上次的 OTA 档当成原值） */
        return;
    }
    s_lp_entered = true;

    /* LED 先灭：这一行之后、到会话收口之前，RGB 一律不写 RMT（契约 §4.3(a)） */
    status_led_set_ota_mode(true);

    /*
     * 功率档是"请求"不是前提（契约 §4.3(b)）：esp_wifi 未就绪会返回
     * ESP_ERR_INVALID_STATE 且不改任何状态；设置失败时原值保留。
     * 这里**只记录并继续 OTA** —— 功率影响丢包率，不影响块协议正确性。
     */
    s_lp_pwr_err = rx_radio_ota_power_enter();
    if (s_lp_pwr_err != ESP_OK) {
        ESP_LOGE(TAG, "[POWER] ota_tx_power_enter failed err=0x%x (tx_power now %d) — 继续 OTA："
                      "功率不是正确性前提", (unsigned)s_lp_pwr_err, (int)rx_radio_tx_power_get());
    }

    /* 进入时的三行固定输出（每会话一次，不逐包） */
    ESP_LOGI(TAG, "[POWER] OTA START gen=%u size=%lu", (unsigned)s_gen,
             (unsigned long)s_total_size);
    ESP_LOGI(TAG, "[POWER] ota_tx_power_requested=%d", (int)RECEIVER_OTA_TX_POWER_QDBM);
    rx_tx_stats_t ts;
    memset(&ts, 0, sizeof(ts));
    rx_radio_tx_stats(&ts);
    ESP_LOGI(TAG, "[POWER] espnow_inflight_limit=%d", (int)ts.mode_inflight);
}

/*
 * 会话退出：唯一两个调用点是 session_teardown() 与 on_finish() 成功分支。
 * s_lp_entered 保证"进入几次就退出几次"，重复调用是空操作。
 */
static void ota_lp_exit(void)
{
    if (!s_lp_entered) {
        /* 没进入过（或已退出）：绝不重复恢复原功率 / 重复点亮状态灯 */
        return;
    }
    ESP_LOGI(TAG, "[POWER] OTA FINISH gen=%u acked=%u/%u", (unsigned)s_gen,
             (unsigned)s_acked_blocks, (unsigned)s_blocks);
    /*
     * radio.c 会在这行之后打印 [POWER] FINISH + [POWER] restoring_tx_power=…（读回
     * esp_wifi_get_max_tx_power 的实际值）。注意那是"驱动配置档位"，不是射频实测功率。
     */
    const esp_err_t xerr = rx_radio_ota_power_exit();
    if (xerr != ESP_OK) {
        ESP_LOGE(TAG, "[POWER] ota_tx_power_exit failed err=0x%x (tx_power now %d)",
                 (unsigned)xerr, (int)rx_radio_tx_power_get());
    }
    if (s_lp_pwr_err != ESP_OK) {
        /* 进入时没设上：这里补一句，免得事后对着 [POWER] OTA START 猜"到底生效没" */
        ESP_LOGW(TAG, "[POWER] gen=%u 本轮 enter 未生效 err=0x%x（档位保持原值，属预期）",
                 (unsigned)s_gen, (unsigned)s_lp_pwr_err);
    }
    status_led_set_ota_mode(false);
    s_lp_entered = false;
    s_lp_pwr_err = ESP_OK;
}

/*
 * [RADIO] 两行：无线统计（契约 §1 的 12 个计数，radio.c 自带 5 s 限流）
 * + 本文件的块级统计。只在 5 s 节拍与会话收口调用，**绝不逐包**。
 */
static void ota_log_stats(const char *why)
{
    rx_radio_log_ota_stats(why);
    ESP_LOGI(TAG, "[RADIO] blk_retry=%lu ack_timeout=%lu blk_fail=%lu blk_ok=%lu gen=%u",
             (unsigned long)s_blk_retry, (unsigned long)s_blk_ack_timeout,
             (unsigned long)s_blk_fail, (unsigned long)s_blk_ok, (unsigned)s_gen);
}

/*
 * 整块重发计数的唯一入口：只有"确实还会再发一遍"时才记。
 * 门槛取 OTA_PKT_MIN_BUDGET_MS 而不是 0：余额不足 150 ms 时 send_block() 会在
 * 自己的闸门处直接退出、一个包都不发，那种 attempt++ 不属于重传 ——
 * 记进去会让 blk_retry 看起来比真实多一轮（两个数字必须能对上同一批日志）。
 */
static void blk_retry_note(int64_t deadline_us)
{
    if (remain_ms(deadline_us) >= (int32_t)OTA_PKT_MIN_BUDGET_MS) {
        s_blk_retry++;
    }
}

/*
 * USB 组帧队列里还剩几帧没处理（"队列剩余"）。
 * 读不到就返回 -1，绝不用 0 冒充"空"—— 假数据会把排查带偏。
 * 说明：radio 侧的 TX 名额/队列深度未对外暴露（契约 §1 只给了 inflight/mode_inflight
 * 等计数），所以这里报的是 CDC 帧队列；宿主测试桩没有 uxQueueMessagesWaiting。
 */
static int32_t ota_usb_queue_depth(void)
{
#if defined(ESP_PLATFORM)
    return s_q ? (int32_t)uxQueueMessagesWaiting(s_q) : -1;
#else
    return -1;
#endif
}

/*
 * 块失败明细行：把"发送层状态 + 队列 + 当前功率档 + 最近 ACK"钉在同一时刻，
 * 一条日志回答"是发不出去 / 对端不回 / 还是预算被谁吃掉"。
 * 每会话最多 OTA_ABN_LOG_MAX 条（不进回调，纯 ota_task 打印）。
 */
static void blk_fail_detail(const char *when, uint16_t seq, uint16_t index, const char *reason)
{
    if (s_abn_lines >= OTA_ABN_LOG_MAX) {
        return;
    }
    s_abn_lines++;

    rx_tx_stats_t ts;
    memset(&ts, 0, sizeof(ts));
    rx_radio_tx_stats(&ts);
    /* 最近一次 ACK 与 on_radio 的写入配对：同一临界区读，避免 block/status 撕裂 */
    portENTER_CRITICAL(&s_ack_mux);
    const uint32_t ack_blk = s_ack_seen_block;
    const uint32_t ack_st = s_ack_seen_status;
    portEXIT_CRITICAL(&s_ack_mux);

    ESP_LOGE(TAG,
             "[OTA-ABN] blk=%u idx=%u when=%s reason=%s tx_state=%d inflight=%u/%u usbq=%ld "
             "tx_power=%d last_ack=blk%lu/st%lu gen=%u",
             (unsigned)seq, (unsigned)index, when, reason, (int)rx_radio_tx_state(),
             (unsigned)ts.inflight, (unsigned)ts.mode_inflight, (long)ota_usb_queue_depth(),
             (int)rx_radio_tx_power_get(), (unsigned long)ack_blk, (unsigned long)ack_st,
             (unsigned)s_gen);
}

/*
 * 会话清理清单（逐条核对过，缺一条就是一类现场故障；改这里必须同步改这张表）：
 *
 *   [x] 会话状态 s_st             → IDLE。否则 ota_relay_active() 一直为真，
 *                                   音频/NVS 门禁不放开。
 *   [x] 计数与镜像元数据           → total/crc32/version/block/blocks/acked/sent。
 *                                   不清的话 STAT 会把上一代的字节数报给 web。
 *   [x] 去重 s_last_ok_valid/seq   → 清。否则新一代的 0 号块会被当成"已确认过"，
 *                                   直接回 OK 而根本没发给手柄 —— 整次升级静默错位。
 *   [x] ACK 记账 block/status/gen  → 清。gen 不清会让新一代第一条 ACK 通过旧代比对。
 *   [x] ACK 快照（取证用）         → 清。否则"这一代崩了"会报出上一代的块号。
 *   [x] ACK 信号量 s_ack_sem        → ack_drain() 排空。残留门铃会让第一次
 *                                   wait_ota_ack 立刻返回上一代的记录。
 *   [x] INFO 信号量 s_info_sem      → 排空 + s_info_state 归零。残留会让收尾复核
 *                                   读到上一代的 state。
 *   [x] CDC 帧队列 s_q             → 排空，并释放槽忙标志（**跳过 s_cur_slot**）。
 *                                   不排空 → 会话已复位却还在给 web 回 ACK。
 *   [x] 待处理槽 s_slot_busy[]      → 随队列一起释放，但当前处理槽绝不动。
 *   [x] 当前处理槽 s_cur_slot       → 保持原值（调用方 handle_frame 结束时才清）。
 *                                   它就是"当前任务仍引用这个槽"的唯一凭据，
 *                                   清了就是 use-after-free（CDC 侧立刻复用该缓冲）。
 *   [x] 最后确认块                  → 见 s_last_ok_*。
 *   [x] 代数 s_gen                  → **不复位**。它在 on_start 里单调自增；
 *                                   复位成 0 会让新旧两代的迟到包重新可混。
 *   [x] NVS 暂停                   → 放开（rx_radio_set_nvs_paused(false)），
 *                                   推迟的 peer/授时写由 app 任务 flush。
 *   [x] RTC 崩溃标记               → 由 session_teardown() 清 magic（受控收摊）；
 *                                   session_reset 单独被调用时（新 START 覆盖旧会话）
 *                                   紧接着 mark_stage(1) 会重写，不必在这里清。
 *   [x] 手持端代数能力探测         → s_hh_gen_capable 复位，每个会话重新探测。
 *                                   不复位的话，手持端刷成旧固件后仍会被要求精确比对，
 *                                   整代 BEGIN 全部被判 stale。
 *   [x] 诊断计数                   → 失败原因/连续失败清零，迟到计数保留（跨会话可观测）。
 */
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
    s_info_state = 0xFF; /* 0xFF = 没有可信的 INFO（不是 IDLE，不能被误读成"手柄空闲"） */

    /* 代数能力每个会话重新探测（见上面清单最后两项） */
    s_hh_gen_capable = false;
    s_legacy_logged = false;

    /* 诊断：失败原因清空，迟到计数保留（跨会话观察"上一轮还在飘"是有用的信号） */
    s_last_fail = OTA_BLK_OK;
    s_fail_streak = 0;
    s_diag_block = 0;
    s_diag_index = 0;
    s_fault_logged = false;
    /* 块级统计与异常明细计数都是**按会话**的：与 gen 同一条时间轴 */
    s_blk_retry = 0;
    s_blk_ack_timeout = 0;
    s_blk_fail = 0;
    s_blk_ok = 0;
    s_abn_lines = 0;
    /*
     * s_lp_entered **不在这里动**：它只在 ota_lp_enter/ota_lp_exit 里翻转。
     * 在这里清掉却又不恢复功率，就会留下"灯亮着 / 功率还在 OTA 档"的孤儿状态；
     * 而本函数的两个调用点（on_start 的 else 分支、session_teardown 里退出之后）
     * 到达时该标志本来就已是 0。
     */
    s_wm_ms = now_ms(); /* 新会话第一条约 5 s 后打，避免和 START 那条挨着 */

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
    /*
     * 低功耗三件套的退出：**唯一两处出口之一**（另一处是 on_finish 成功分支）。
     * 放在 notify_peer 之前还是之后都不改变配对数，但放在最前面更好：
     * 给对端发 ABORT 那一步里有 30 ms 的 vTaskDelay，LED/功率先恢复，
     * 用户看到的"灯亮回来"不会因为等对端而延后。
     * 幂等由 s_lp_entered 保证 —— 本函数会被六条路径调用。
     */
    ota_lp_exit();
    /* 会话收口处的 [RADIO] 两行：先打，再 session_reset() 清掉按会话的块级计数 */
    ota_log_stats("ota");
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

/*
 * ===== 会话代数（gen）审计：写点 / 判定点逐条 =====
 *
 * 为什么值得单独写一段：第二次及后续升级失败最常见的一条根因就是 gen 用错 ——
 * 块号每轮都从 0 重开，只有 gen 能把"上一轮还在天上的 ACK"和"这一轮的 ACK"分开。
 *
 * 写点（全文件只有这几处，以后新增必须列进来）：
 *   1. on_start：s_gen++（0 保留给"旧固件/无代数"，uint16 回绕时置 1）。
 *      —— 正常 BEGIN、ABORT 后重新 BEGIN、手持端旧 handle 释放后新 BEGIN、
 *         Web 重连后重来、BEGIN 失败后用户重试，走的都是这一条。
 *      BEGIN 同一代内的**重传**不自增：重传用的是同一个 begin 结构体、同一个 gen，
 *      自增会把第一次的 ACK 判成 stale。
 *   2. on_start：begin.gen = s_gen 随 BEGIN 下发（手持端 ota_begin 支路必须写进
 *      自己的 s_gen —— A3 负责，漏了就会命中下面"判定点 A"的 stale 分支）。
 *   3. ota_relay_on_radio：s_ack_gen = ack.gen（len >= 6 才有该字段）——
 *      "对端回带了代数"的唯一证据，同时用于能力探测。
 *   4. session_reset：清 s_ack_gen = 0（不清会让新一代第一条 ACK 通过旧代比对）。
 *      注意 s_gen **不在** reset 里复位：只有 on_start 能改它。
 *   5. mark_stage：写进 RTC 崩溃标记（要知道死在哪个会话）。
 *   6. s_gen 只在 RAM：接收端复位后必然回到 1，见"判定点 A"的残余风险。
 *
 * 判定点：
 *   A. wait_ota_ack_until（唯一 ACK 判定点，BEGIN / 块 / END 共用）：
 *      对端回带过 gen ⇒ 要求 got_gen == s_gen，不相等（**含 got_gen == 0**）丢弃并计数；
 *      整个会话从未回带 gen ⇒ 确认旧固件，不校验，legacy=true 进日志与 STAT。
 *      旧实现是"任一方为 0 就放行"，等于一次短载荷就能把整代隔离静默拆掉。
 *   B. ota_relay_on_radio 的 INFO 分支：len >= 14（对端填了 gen）时要求 == s_gen，
 *      不匹配就丢弃 + s_stale_info++（迟到的旧 INFO 不许影响新会话判定）。
 *   C. handle_frame / on_chunk 不看 gen：那些帧来自本机 USB，不存在跨会话漂移。
 *
 * 残余风险（本文件修不了，报告里有专项）：
 *   接收端在一次升级中途复位 → s_gen 从 1 重开，而手持端还抱着上一代的 gen（如 5），
 *   它的 BEGIN ACK 会被判定点 A 判成 stale，连撞 3 次后 BEGIN 超时。
 *   **不能**用"采用对端 gen"绕过：那等于拆掉跨会话隔离（旧会话的
 *   ACK(block=0, gen=5) 会冒充新会话块 0 的确认）。正确修法在 A3：
 *   手持端收到 BEGIN 必须无条件把载荷里的 gen 写进 s_gen 并原样回带。
 *   本文件的职责是把这件事**立刻暴露**（明确 WARN + s_stale_ack 计数）。
 */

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

    /*
     * 低功耗三件套的**进入点，全文件只有这一处**：所有校验已通过、上一代
     * （如果还活着）已在上面 session_teardown()、且还没发出 OTA_BEGIN。
     * 之后任何一条异常路径都以 session_teardown()/on_finish 收口（见 ota_lp_enter
     * 上方的 6 行配对表）。此时 s_gen / s_total_size 已就位，[POWER] 三行里的
     * gen 与 size 才是本代的值。
     */
    ota_lp_enter();

    /* OTA_DESIGN §6 的时序：START → OTA_BEGIN → 手柄 esp_ota_begin → ACK(0,OK)
     * → 才回 web ACK(0)。手柄的 ota_client 收到 BEGIN 回 VK_OTA_SEQ_BEGIN 的 ACK。
     * 只清一次门铃：重传期间不再排空，否则会把"刚刚到手的本块 ACK"当垃圾丢掉。 */
    ack_drain();
    mark_stage(1, 0, 0); /* 1 = begin */
    /*
     * BEGIN 阶段也必须是**绝对 deadline**：3 次 × 5000 ms 只是名义上界，
     * 加上 BUSY 退避与 TX 名额等待，实际可能更长。这里给整段一个 20000 ms 的
     * 天花板（= 3×5000 + 50×100），下面每一次发送/等待都用
     * min(名义值, 剩余) —— 与 web 的 25000 ms START 预算之间始终留 5 s。
     */
    const int64_t begin_deadline = deadline_in_ms(OTA_BEGIN_BUDGET_MS);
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
        const int32_t left = remain_ms(begin_deadline);
        if (left <= 0) {
            ESP_LOGE(TAG, "BEGIN: %u ms 预算耗尽 (%u/%u 次尝试)", (unsigned)OTA_BEGIN_BUDGET_MS,
                     (unsigned)attempt, OTA_MAX_ATTEMPT);
            mark_stage(5, 0, 0);
            break;
        }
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
            (void)rx_radio_send_prio(VK_PKT_OTA_ABORT, NULL, 0, RX_TX_PRIO_OTA,
                                     clip_ms(OTA_TX_WAIT_MS, remain_ms(begin_deadline)));
            const uint32_t gap = clip_ms(80u, remain_ms(begin_deadline));
            if (gap) {
                vTaskDelay(pdMS_TO_TICKS(gap));
            }
            ack_drain();
        }
        const uint32_t tx_ms = clip_ms(OTA_TX_WAIT_MS, remain_ms(begin_deadline));
        if (tx_ms == 0) {
            break;
        }
        if (!rx_radio_send_prio(VK_PKT_OTA_BEGIN, &begin, (uint8_t)sizeof(begin), RX_TX_PRIO_OTA,
                                tx_ms)) {
            ESP_LOGE(TAG, "OTA_BEGIN send failed (%u/%u)", (unsigned)attempt + 1u, OTA_MAX_ATTEMPT);
            ota_check_tx_fault();
            attempt++;
            continue;
        }
        const uint32_t ack_ms = clip_ms(OTA_BEGIN_TIMEOUT_MS, remain_ms(begin_deadline));
        if (ack_ms == 0) {
            break;
        }
        uint8_t status = 0;
        if (!wait_ota_ack_until(VK_OTA_SEQ_BEGIN, s_gen, &status,
                                deadline_in_ms(ack_ms))) {
            ESP_LOGW(TAG, "OTA_BEGIN ack timeout %u ms (%u/%u)", (unsigned)ack_ms,
                     (unsigned)attempt + 1u, OTA_MAX_ATTEMPT);
            attempt++;
            continue;
        }
        if (status == VK_OTA_ACK_OK) {
            ok = true;
            break;
        }
        if (status == VK_OTA_ACK_BUSY) {
            busy++;
            const uint32_t wait = clip_ms(OTA_BUSY_WAIT_MS, remain_ms(begin_deadline));
            if (wait) {
                vTaskDelay(pdMS_TO_TICKS(wait));
            }
            continue; /* 不消耗 attempt */
        }
        ESP_LOGE(TAG, "handheld refused BEGIN (status %u)", (unsigned)status);
        break; /* FAIL 才是不可恢复: 分区不够 / 写不进去 */
    }

    if (!ok) {
        ESP_LOGE(TAG, "OTA_BEGIN failed — abort session");
        s_last_fail = OTA_BLK_BEGIN;
        uart_ack(0, OTA_UART_ST_FAIL);
        session_teardown("begin not acknowledged", true);
        return;
    }

    /* 关键状态变化立即出声（不等 5 s 摘要）：BEGIN 成功是"会话真正建立"的唯一时刻 */
    ESP_LOGW(TAG, "BEGIN ok: gen=%u blocks=%u block_size=%u peer_gen=%s",
             (unsigned)s_gen, (unsigned)s_blocks, (unsigned)s_block_size,
             s_hh_gen_capable ? "echoed" : "legacy(未回带 gen)");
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
    uint8_t fault_wait = 0; /* 无线 FAULT 的等待次数（与重传次数分开记账） */
    /*
     * ★ 本轮唯一权威时间基准 ★
     * 从这里往后，本块内**所有**等待（分包发送、块 ACK、BUSY 退避）都只拿
     * min(名义值, 剩余) 去等，任何嵌套都不许自带更长的超时。
     * 推导与数值见文件头"块预算 6000 ms 的推导"。
     */
    const int64_t blk_deadline = deadline_in_ms(OTA_BLOCK_BUDGET_MS);
    s_diag_block = seq;
    s_diag_index = 0;
    ota_blk_result_t why = OTA_BLK_BUDGET;

    while (attempt < OTA_MAX_ATTEMPT) {
        const int32_t left = remain_ms(blk_deadline);
        if (left <= 0) {
            why = OTA_BLK_BUDGET;
            /* 见 OTA_BLOCK_BUDGET_MS 的说明: 先给出结论，绝不让 web 先超时 */
            ESP_LOGE(TAG, "blk %u: %u ms budget exhausted (%u/%u attempts, %u B sent)",
                     (unsigned)seq, (unsigned)OTA_BLOCK_BUDGET_MS, (unsigned)attempt,
                     OTA_MAX_ATTEMPT, (unsigned)s_sent_bytes);
            mark_stage(5, seq, s_diag_index);
            break;
        }
        if (busy >= OTA_BUSY_MAX_BLOCK) {
            ESP_LOGE(TAG, "blk %u: handheld busy too long, give up", (unsigned)seq);
            why = OTA_BLK_BUSY_STUCK;
            mark_stage(5, seq, s_diag_index);
            break;
        }

        const ota_send_result_t sr = send_block(seq, data, n, blk_deadline);
        if (sr != OTA_SEND_OK) {
            why = (sr == OTA_SEND_BUDGET) ? OTA_BLK_BUDGET : OTA_BLK_TXFAIL;
            ESP_LOGW(TAG, "blk %u send %s (%u/%u, %d ms left)", (unsigned)seq,
                     (sr == OTA_SEND_BUDGET) ? "预算耗尽" : "无线提交失败", (unsigned)attempt + 1u,
                     OTA_MAX_ATTEMPT, (int)remain_ms(blk_deadline));
            /*
             * 【跨端预算修复 P1】无线 FAULT 不等于"这块没救了"。
             *
             * radio 的恢复流程要求"进入 FAULT 后静默 ≥400 ms（孤儿路径 ≥1400 ms）"才允许
             * 探针重发；而 web 侧的块重试只给 80+160 ms 退避，3 次就 ABORT。原实现把
             * TXFAIL 当成普通失败 `attempt++` 立刻重试 —— 几百微秒内 3 次烧完，随后回
             * FAIL，web 再重试两次也就 ~250 ms，**全部落在 radio 的静默窗口之内**：
             * 一次回调丢失 = 整次升级被 ABORT。
             * 所以这里单独计数：TXFAIL 不消耗重传次数，按 radio 的静默窗口等一拍再试，
             * 并且等待本身也 clip 到块预算（绝不越过外层 deadline）。
             */
            if (sr == OTA_SEND_TXFAIL) {
                /*
                 * 先判"已经等满了没有"，再计数 —— 原来的 `++fault_wait >= MAX` 是
                 * off-by-one：MAX=4 时只等了 3 拍（1500 ms），而 radio 的最坏恢复是
                 * "孤儿 1000 ms 放弃 + 静默 400 ms"，1500 ms 刚好卡在边界上，
                 * 一次 tick/日志抖动就退化成无谓的"本块 FAIL"。
                 * 现在等价于"等满 4 拍 = 2000 ms"（独立审计 A3 #2）。
                 */
                if (fault_wait >= OTA_TXFAULT_MAX_WAIT) {
                    ESP_LOGE(TAG, "blk %u: 无线 FAULT 等满 %u 拍(%u ms)未恢复，放弃本块",
                             (unsigned)seq, (unsigned)fault_wait,
                             (unsigned)(fault_wait * OTA_TX_FAULT_RETRY_MS));
                    break;
                }
                fault_wait++;
                const uint32_t quiet = clip_ms(OTA_TX_FAULT_RETRY_MS, remain_ms(blk_deadline));
                if (quiet == 0) {
                    break; /* 预算不够等恢复：外层会给出预算耗尽的结论 */
                }
                ESP_LOGW(TAG, "blk %u: 等无线 FAULT 恢复 %u ms 后重试（不计入重传次数）",
                         (unsigned)seq, (unsigned)quiet);
                vTaskDelay(pdMS_TO_TICKS(quiet));
                /* 等完确实会把整块再发一遍 → 计入 blk_retry（但不消耗 attempt） */
                blk_retry_note(blk_deadline);
                continue; /* 不 attempt++ */
            }
            attempt++;
            blk_retry_note(blk_deadline);
            continue; /* 预算耗尽时下一轮入口会立刻 break */
        }

        mark_stage(3, seq, 0); /* 3 = 等块 ACK */
        /* ACK 等待上界 = min(OTA_ACK_TIMEOUT_MS, 剩余预算) —— 这是"不许比外层更长"的关键 */
        const uint32_t ack_ms = clip_ms(OTA_ACK_TIMEOUT_MS, remain_ms(blk_deadline));
        if (ack_ms == 0) {
            why = OTA_BLK_BUDGET;
            mark_stage(5, seq, 0);
            break;
        }
        uint8_t status = 0;
        if (!wait_ota_ack_until(seq, s_gen, &status, deadline_in_ms(ack_ms))) {
            why = OTA_BLK_ACK_TIMEOUT;
            s_blk_ack_timeout++;
            ESP_LOGW(TAG, "blk %u ack timeout %u ms (%u/%u, %d ms left)", (unsigned)seq,
                     (unsigned)ack_ms, (unsigned)attempt + 1u, OTA_MAX_ATTEMPT,
                     (int)remain_ms(blk_deadline));
            attempt++;
            continue; /* 超时按 RETRY 处理：整块重发 */
        }

        if (status == VK_OTA_ACK_OK) {
            s_blk_ok++;
            s_acked_blocks++;
            s_acked_bytes += n;
            s_last_ok_valid = true;
            s_last_ok_seq = seq;
            s_last_fail = OTA_BLK_OK; /* 成功一块就把失败原因清掉 */
            if (s_fail_streak) {
                ESP_LOGW(TAG, "blk %u ok again (连续失败 %u 块后恢复)", (unsigned)seq,
                         (unsigned)s_fail_streak);
                s_fail_streak = 0;
            }
            uart_ack(seq, OTA_UART_ST_OK);
            ESP_LOGD(TAG, "blk %u ok (%u/%u)", (unsigned)seq, (unsigned)s_acked_blocks,
                     (unsigned)s_blocks);
            if ((s_acked_blocks % OTA_STAT_EVERY) == 0u) {
                uart_stat();
            }
            /* 水位摘要改由 ota_task 的 5 s 节拍负责（原先是每 50 块打一次） */
            return;
        }
        if (status == VK_OTA_ACK_FAIL) {
            ESP_LOGE(TAG, "blk %u handheld reports FAIL — abort", (unsigned)seq);
            s_last_fail = OTA_BLK_HH_FAIL;
            s_fail_streak++;
            s_blk_fail++;
            /* 手持端明确 FAIL 也要留一条明细：发送层可能是好的、对端分区/写入坏了 */
            blk_fail_detail("hh-fail", seq, s_diag_index, "手持端 FAIL");
            uart_ack(seq, OTA_UART_ST_FAIL);
            session_teardown("handheld FAIL", true);
            return;
        }
        /*
         * RETRY / BUSY：整块重发。
         *
         * BUSY 要额外等一下: 手持端回 BUSY 的意思正是"我上一块还在写 flash"。
         * 立即重发会再次撞上同一个 BUSY, 3 次尝试白白耗尽。
         * 写一块约 20~40 ms, 给 100 ms 让出余量（但仍裁到剩余预算之内）。
         */
        if (status == VK_OTA_ACK_BUSY) {
            busy++;
            const uint32_t wait = clip_ms(OTA_BUSY_WAIT_MS, remain_ms(blk_deadline));
            if (wait) {
                vTaskDelay(pdMS_TO_TICKS(wait));
            }
            continue;
        }
        attempt++;
        why = OTA_BLK_RETRY;
        blk_retry_note(blk_deadline);
        ESP_LOGW(TAG, "blk %u status %u (%u/%u) — resend", (unsigned)seq, (unsigned)status,
                 (unsigned)attempt, OTA_MAX_ATTEMPT);
    }

    /* 自己重传耗尽只回 FAIL，不擅自掐会话：web 把 status=1 当"重发该块"，
     * 它还会再试 OTA_MAX_RETRY 次；真要放弃时 web 会发 ABORT 帧，由那边收场。
     * （手柄明确报 FAIL 才说明这条路走不通，那才是该中止的地方。）
     *
     * 失败**原因**不进 status（只有 0/1），但必须能被看到：
     *   · 这条日志带原因与剩余预算；
     *   · s_last_fail 进 STAT 的 +9 字节（blk_result）；
     *   · 连续失败 ≥ 2 块时立即补一条水位摘要（不等 5 s 节拍）。 */
    s_last_fail = why;
    s_fail_streak++;
    s_blk_fail++;
    static const char *const why_name[] = {
        "ok", "预算耗尽", "无线提交失败", "ACK 超时", "手持端 FAIL", "手持端 BUSY 卡死",
        "手持端要求重传", "BEGIN 未确认",
    };
    const size_t why_i = ((size_t)why < (sizeof(why_name) / sizeof(why_name[0]))) ? (size_t)why : 0u;
    ESP_LOGE(TAG, "blk %u failed: %s after %u attempts (连续失败 %u 块, %d ms left, sent %lu acked %lu)",
             (unsigned)seq, why_name[why_i], (unsigned)OTA_MAX_ATTEMPT, (unsigned)s_fail_streak,
             (int)remain_ms(blk_deadline), (unsigned long)s_sent_bytes,
             (unsigned long)s_acked_bytes);
    /* 失败原因这一行只有"哪一层"；发送层/队列/功率/最近 ACK 的全景在这一行（每会话至多 3 条） */
    blk_fail_detail("blk-fail", seq, s_diag_index, why_name[why_i]);
    if (s_fail_streak >= 2u) {
        /* 块连续失败是"这次升级要黄"的最早信号，立即出声 */
        report_watermark("blk-fail");
    }
    uart_ack(seq, OTA_UART_ST_FAIL);
}

/* 问手柄当前 OTA 状态（VK_PKT_OTA_INFO 查询，手柄回 info 包）。
 * deadline_us 是**绝对**值：发送名额与等 INFO 两段都裁在它之内，
 * 所以整个调用的上界就是调用方给的预算。 */
static bool query_hh_state(uint8_t *state, int64_t deadline_us)
{
    if (!rx_radio_has_peer()) {
        return false;
    }
    if (s_info_sem) {
        while (xSemaphoreTake(s_info_sem, 0) == pdTRUE) {
            /* 清掉更早的 info */
        }
    }
    const uint32_t tx_ms = clip_ms(OTA_TX_WAIT_MS, remain_ms(deadline_us));
    if (tx_ms == 0) {
        return false;
    }
    if (!rx_radio_send_prio(VK_PKT_OTA_INFO, NULL, 0, RX_TX_PRIO_OTA, tx_ms)) {
        ota_check_tx_fault();
        return false;
    }
    const int32_t left = remain_ms(deadline_us);
    if (s_info_sem == NULL || left <= 0) {
        return false;
    }
    if (xSemaphoreTake(s_info_sem, pdMS_TO_TICKS((uint32_t)left) + 1u) != pdTRUE) {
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

    /*
     * 收尾整段也给一个绝对天花板（END 8000 + INFO 2000 + 重试 6000 = 16000 ms），
     * 每一段都用 min(名义值, 剩余) —— 与 web 的 30000 ms FINISH 预算之间留 14 s。
     */
    const int64_t end_deadline = deadline_in_ms(OTA_END_BUDGET_MS);
    ack_drain();
    if (!rx_radio_send_prio(VK_PKT_OTA_END, NULL, 0, RX_TX_PRIO_OTA,
                            clip_ms(OTA_TX_WAIT_MS, remain_ms(end_deadline)))) {
        ESP_LOGE(TAG, "OTA_END send failed");
        ota_check_tx_fault();
    }

    mark_stage(4, (uint32_t)s_blocks, 0); /* 4 = 收尾 */
    bool ok = false;
    uint8_t status = 0xFF;
    {
        const uint32_t end_ms = clip_ms(OTA_END_TIMEOUT_MS, remain_ms(end_deadline));
        if (end_ms != 0 &&
            wait_ota_ack_until(VK_OTA_SEQ_END, s_gen, &status, deadline_in_ms(end_ms)) &&
            status == VK_OTA_ACK_OK) {
            ok = true;
        } else {
            /* 收尾 ACK 丢了，但镜像可能已经写好了：用 INFO 复核，别误报失败。
             * 预算：8 s 等待 + 2 s INFO + 6 s 重发 = 16 s < web 的 30 s。 */
            uint8_t st = 0xFF;
            ESP_LOGW(TAG, "OTA_END ack %s — ask handheld state",
                     (status == 0xFF) ? "timeout" : "refused");
            const uint32_t info_ms = clip_ms(OTA_INFO_TIMEOUT_MS, remain_ms(end_deadline));
            if (info_ms != 0 && query_hh_state(&st, deadline_in_ms(info_ms))) {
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
                    const uint32_t retry_ms = clip_ms(OTA_END_RETRY_TIMEOUT_MS,
                                                      remain_ms(end_deadline));
                    if (retry_ms != 0 &&
                        wait_ota_ack_until(VK_OTA_SEQ_END, s_gen, &status,
                                           deadline_in_ms(retry_ms)) &&
                        status == VK_OTA_ACK_OK) {
                        ok = true;
                    }
                } else if (st == (uint8_t)OTA_ST_RECEIVING) {
                    const uint32_t retry_ms = clip_ms(OTA_END_RETRY_TIMEOUT_MS,
                                                      remain_ms(end_deadline));
                    if (retry_ms != 0 &&
                        rx_radio_send_prio(VK_PKT_OTA_END, NULL, 0, RX_TX_PRIO_OTA,
                                           clip_ms(OTA_TX_WAIT_MS, remain_ms(end_deadline))) &&
                        wait_ota_ack_until(VK_OTA_SEQ_END, s_gen, &status,
                                           deadline_in_ms(retry_ms)) &&
                        status == VK_OTA_ACK_OK) {
                        ok = true;
                    } else {
                        ESP_LOGE(TAG, "OTA_END retry gave up");
                    }
                }
            } else {
                ESP_LOGW(TAG, "no OTA_INFO reply from handheld (%d ms left)",
                         (int)remain_ms(end_deadline));
            }
        }
    }

    if (ok) {
        s_st = OTA_ST_DONE;
        ESP_LOGW(TAG, "OTA done — handheld verifies and reboots");
        /*
         * 低功耗三件套的**第二个、也是唯一不在 session_teardown 里的退出口**：
         * DONE 之后 s_st != IDLE 而 web 不会再发帧，只有这里能把灯/功率收回去。
         * 放在给 web 回 ACK 之前：先恢复硬件状态，再报成功 —— 这样 web 收到 OK
         * 时"灯已亮回、功率已还原"，不会出现"报成功了但设备还在 OTA 模式"。
         */
        ota_lp_exit();
        ota_log_stats("ota");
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
/*
 * 片内温度快照 → 崩溃标记字段（契约 §4）。
 *
 * 为什么崩前要存温度：升级期间芯片同时跑 WiFi 发射（峰值电流）+ flash 写，
 * 温度上升会先触发降频、再拉低余量；真崩了现场只剩这一次取证机会。
 * 温度接口由 A5 实现且已冻结（chip_temp_monitor.h）：
 *   · chip_temp_monitor_get_snapshot() 线程安全、不阻塞、任意任务可调；
 *   · 读失败必须显式记 die_valid = 0，**绝不能把失败当 0 ℃**（那是最容易骗人的假数据）。
 * 采样年龄 die_age_ms 用同一个 xTaskGetTickCount 基准算，年龄越大越不可信。
 */
static void mark_stage_temp(void)
{
    /*
     * 限频 25 Hz。mark_stage() 是**逐包**调用的（一块 18 次），而温度在 OTA 期
     * 也只是 1 s 一个采样点 —— 每包都去抓快照，等于每包都进一次
     * taskENTER_CRITICAL 掩中断，换不到任何新信息。
     * 跳过时字段保持上一次的值（那是"崩前最后一个已知温度"），
     * die_age_ms 量的是**采样**的新鲜度，所以照旧真实。
     */
    static int64_t s_last_temp_us;
    const int64_t now_us = esp_timer_get_time();
    if (s_last_temp_us != 0 && (now_us - s_last_temp_us) < 40000) {
        return;
    }
    s_last_temp_us = now_us;

    chip_temp_snapshot_t ts;
    memset(&ts, 0, sizeof(ts));
    if (chip_temp_monitor_get_snapshot(&ts) && ts.valid) {
        s_mark.die_c_x100 = (int32_t)(ts.die_c * 100.0f);
        s_mark.die_max_x100 = (int32_t)(ts.max_die_c * 100.0f);
        s_mark.die_valid = 1u;
        /*
         * 采样年龄。时间基准必须和**写入方**一致：chip_temp_monitor.c 的
         * chip_temp_log_ota_diag() 用 esp_timer 毫秒算 age，app_main 传给
         * chip_temp_monitor_tick() 的也是 esp_timer 毫秒（main/app_main.c:40 的 now_ms）。
         * 头文件注释写的是 xTaskGetTickCount 基准 —— 那只影响这里"差多少毫秒"的精度，
         * 而两套基准都从启动开始计时，实际读数一致；用 esp_timer 是为了和实现对齐。
         * （这条不一致已经在回报里提给 Lead/A5，由 A5 统一头文件口径。）
         */
        const uint32_t now_esp_ms = (uint32_t)(esp_timer_get_time() / 1000);
        s_mark.die_age_ms = (uint32_t)(now_esp_ms - ts.sample_time_ms); /* 无符号差，环形安全 */
    } else {
        s_mark.die_c_x100 = 0;
        s_mark.die_max_x100 = 0;
        s_mark.die_valid = 0u;
        s_mark.die_age_ms = 0;
    }
}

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
    mark_stage_temp();          /* 契约 §4：温度字段（读失败写 die_valid = 0） */
    s_mark.schema = OTA_MARK_SCHEMA; /* 尾段字段有效性凭据，必须写在 magic 之前 */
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
#ifdef ESP_RST_USB
    case ESP_RST_USB:       return "USB (USB 外设复位)";
#endif
#ifdef ESP_RST_JTAG
    case ESP_RST_JTAG:      return "JTAG";
#endif
#ifdef ESP_RST_EFUSE
    case ESP_RST_EFUSE:     return "EFUSE (eFuse 错误)";
#endif
#ifdef ESP_RST_PWR_GLITCH
    case ESP_RST_PWR_GLITCH: return "PWR_GLITCH (电源毛刺! 疑似供电)";
#endif
#ifdef ESP_RST_CPU_LOCKUP
    case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP (双核锁死)";
#endif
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
        "ABORT/TX_FAIL/预算耗尽", "USB",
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
    /*
     * 温度字段（契约 §4）只在 schema 匹配时解析。
     * schema 不匹配 = 这份记录是上一版固件写的，尾段那 16 B 根本不是温度，
     * 读出来会是 -273.15 ℃ 之类的东西 —— 那种"假证据"比没有证据更坏，
     * 所以这里**不做解释**，只明确说一句"旧记录，跳过"。
     * 串口同步输出是主证据：RTC 内存断电即失，日志先落地才算真的留下了。
     */
    if (s_mark.schema == OTA_MARK_SCHEMA) {
        if (s_mark.die_valid) {
            ESP_LOGW(TAG, "  die: %.2f C (max %.2f C)  age=%lu ms",
                     (double)s_mark.die_c_x100 / 100.0, (double)s_mark.die_max_x100 / 100.0,
                     (unsigned long)s_mark.die_age_ms);
            if (s_mark.die_max_x100 >= 8500) {
                ESP_LOGE(TAG, "  >>> 崩前片内温度 ≥ 85 C — WiFi 发射 + flash 写叠加发热，重点核供电与散热");
            }
        } else {
            ESP_LOGW(TAG, "  die: 无有效读数（温度传感器未就绪或读失败）");
        }
    } else {
        ESP_LOGW(TAG, "  die: 旧记录 schema=0x%08lx（本版 = 0x%08lx），温度字段不存在，跳过不解析",
                 (unsigned long)s_mark.schema, (unsigned long)OTA_MARK_SCHEMA);
    }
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

/*
 * 水位/统计摘要（5 s 节拍 + 关键状态变化共用这一条出口）。
 *
 * 【一行，不重复拼字段】温度、无线统计、堆、栈由 chip_temp_log_ota_diag()
 * 统一输出（契约 §2 的接口，A5 实现；前缀会被原样打在 "[OTA-THERM]" 之后）。
 * 本函数只把"温度模块拿不到的会话上下文"塞进前缀：哪一代、哪一块、第几包、
 * 确认到哪、连续失败几次、几个迟到包、是否降级成 legacy。
 * 这样一条日志就能同时回答"谁在发热 / 空口怎么样 / 堆栈还够不够 / 卡在哪一块"，
 * 不需要在时间轴上对齐两种格式的行。
 * 原先是"每 50 块打一次"并自己拼 heap/stack/tx 一堆字段 —— 那种打法和
 * "什么时候出的问题"对不上：块耗时在坏信道上会差一个数量级。
 */
static void report_watermark(const char *when)
{
    s_wm_ms = now_ms();
    char ctx[160]; /* 最坏情况（全字段拉满）= 约 110 字符，留足余量不截断 */
    (void)snprintf(ctx, sizeof(ctx),
                   "%s gen=%u blk=%u/%u idx=%u ack=%u/%u fail=%u/%lu stale=%lu+%lu legacy=%d",
                   (when && when[0]) ? when : "wm", (unsigned)s_gen, (unsigned)s_diag_block,
                   (unsigned)s_blocks, (unsigned)s_diag_index, (unsigned)s_acked_blocks,
                   (unsigned)s_blocks, (unsigned)s_last_fail, (unsigned long)s_fail_streak,
                   (unsigned long)s_stale_ack, (unsigned long)s_stale_info,
                   s_hh_gen_capable ? 0 : 1);
    chip_temp_log_ota_diag(ctx);
}

/*
 * 无线的 FAULT 是"必须立刻出声"的状态（契约 §1：回调丢失后不得只归还名额继续发）。
 * 这里只负责观测与播报；恢复动作（静默窗口 → 逐包试探）在 radio.c 里，
 * ota_relay 能做的是**别在下发时撞上去**：send_block 每次失败后都会调这里，
 * 一旦 FAULT，后续提交会直接被 radio 层拒绝，我们按 TXFAIL/预算耗尽收场。
 */
static void ota_check_tx_fault(void)
{
    if (rx_radio_tx_state() == RX_TX_STATE_FAULT) {
        if (!s_fault_logged) {
            s_fault_logged = true;
            ESP_LOGE(TAG, "*** radio TX FAULT: 发送完成回调丢失，暂停提交等静默窗口 ***");
            report_watermark("tx-fault");
        }
    } else if (s_fault_logged) {
        s_fault_logged = false;
        ESP_LOGW(TAG, "radio TX state back to OK");
    }
}

/*
 * 5 s 节拍（用 esp_timer 判时间，不加额外定时器）。
 *
 * 只在会话进行中输出：空闲时每 5 s 刷一条只会把真正有用的日志冲掉。
 * 精度说明：摘要与帧处理是同一个任务，所以单块处理最长 6 s 会把这一条推迟
 * 最多一个块预算 —— 节拍是"≤5 s + 一次阻塞上限"，不是硬实时。
 */
static void ota_tick_diag(void)
{
    const uint32_t now = now_ms();
    if ((uint32_t)(now - s_wm_ms) < OTA_WM_PERIOD_MS) {
        return;
    }
    if (s_st == OTA_ST_IDLE) {
        s_wm_ms = now; /* 空闲就只推进时间戳，不打日志 */
        return;
    }
    report_watermark("5s");
    /*
     * [RADIO] 两行：无线统计（radio 侧自带 5 s 限流）+ 块级统计。
     * 节奏与上面那条摘要完全一致 —— 每条日志都是"一个时间点上的全景"，
     * 不逐包、不逐块，坏信道上也不会刷屏。
     */
    ota_log_stats("ota");
    ota_check_tx_fault();
}

static void ota_task(void *arg)
{
    (void)arg;
    uint8_t slot;

    /* 开机就报一次, 建立基线 */
    report_watermark("boot");
    s_wm_ms = now_ms();

    while (true) {
        /*
         * 250 ms 唤醒：既让帧处理及时（web 是发一块等一块，不能攒），
         * 也让 5 s 摘要节拍、web 掉线检测、TX FAULT 观测都有一个 ≤250 ms 的
         * 响应上界。没有额外的定时器，时间判断全用 esp_timer。
         */
        if (xQueueReceive(s_q, &slot, pdMS_TO_TICKS(250)) == pdTRUE) {
            if (slot < OTA_SLOT_COUNT) {
                handle_frame(slot); /* 内部最长 OTA_BLOCK_BUDGET_MS(6 s) */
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

        /* 5 s 水位/统计摘要（会话中）；同时也顺手观测 TX FAULT */
        ota_tick_diag();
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
    /*
     * 把"OTA 是否进行中"注入无线调度（radio.h 的 rx_radio_set_ota_active_fn）。
     * 只装函数指针、不改变常量，安全顺序问题也顺手解决了：本函数由 app_main
     * 在 rx_radio_init() **之前**调用，而 rx_radio_init 不清这个指针。
     * 装与不装的区别：不装的话 OTA 期间心跳/配对的 BEAT 包不会被放弃，
     * 它们照样抢驱动 TX 名额 —— 块发送的每包等待就会变长（预算没变，只是更难成功）。
     * 判据只此一处：ota_relay_active()，避免两处状态各说各话。
     */
    rx_radio_set_ota_active_fn(ota_relay_active);
    /* 诊断/代数探测状态显式初始化：静态区已经是 0，这里写出来是为了让
     * "5 s 摘要里 legacy 标志/迟到计数从哪来"在代码里一眼可查。 */
    s_last_fail = OTA_BLK_OK;
    s_fail_streak = 0;
    s_stale_ack = 0;
    s_stale_info = 0;
    s_hh_gen_capable = false;
    s_legacy_logged = false;
    s_fault_logged = false;
    s_wm_ms = now_ms();
    s_info_state = 0xFF; /* 0xFF = 还没有可信 INFO */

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
