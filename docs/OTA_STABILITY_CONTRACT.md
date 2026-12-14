# OTA 稳定性 / 热诊断 接口契约（Lead 冻结）

> 本文件由主 Agent（Agent 0）维护。子代理只实现，不修改本文件的签名。
> 任何签名变更必须由主 Agent 统一改，避免三端漂移。

## 0. 文件所有权（一个文件同一时间只能由一个 Agent 写）

| Agent | 拥有文件（可写） | 只读参考 |
|---|---|---|
| A0 主架构师 | `docs/OTA_STABILITY_CONTRACT.md`、`firmware/receiver-V6.0.1/main/chip_temp_monitor.h`、接口声明块 | 全部 |
| A1 接收端无线 | `receiver/main/radio.c`、`receiver/main/radio.h`（可增，不可改冻结签名） | `ota_relay.c`、`esp_now.h` |
| A2 接收端 OTA 中继 | `receiver/main/ota_relay.c`、`ota_relay.h` | `radio.h`（冻结签名）、`chip_temp_monitor.h` |
| A3 手持端 | `handheld/main/radio.c`、`radio.h`、`backend/ota_client.c`、`ota_client.h` | `app_core.c`（只读） |
| A4 USB/Web | `receiver/main/usb/vk_usb.c`、`usb/vk_usb.h`、`web/keymap/app.js`、`web/keymap/README.md` | `ota_relay.h` |
| A5 温度 | `receiver/main/chip_temp_monitor.c`（新建）、`receiver/main/app_main.c`、`receiver/main/CMakeLists.txt` | `chip_temp_monitor.h`（冻结） |
| A6 电源/复位 | `docs/THERMAL_POWER_DIAGNOSIS.md`（新建） | 全部只读 |
| A7 独立审计 | 无写权限，只读 + 报告 | 全部 |

## 1. 接收端无线：OTA 单包在途同步发送（A1 实现，A2 调用）

在 `receiver/main/radio.h` 冻结以下声明（A1 可以把它们写在合适位置，但签名一字不改）：

```c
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
```

要求：
* OTA 数据包**必须**走 `rx_radio_send_ota_sync()`，在途上限 1（`VK_TX_OTA_INFLIGHT=1`）。
* 心跳/CTRL 仍可异步，但同样受 deadline 约束；OTA 进行中允许它们被丢弃。
* 回调丢失的恢复：**不得**只归还名额就继续发。必须进入 `RX_TX_STATE_FAULT`，
  停止提交，等待"静默窗口"（≥ `VK_TX_QUIET_MS`）没有新回调后再逐包恢复试探。
* 统计结构里的每个计数每次事件只加一次，避免重复计数。

## 2. 温度模块（A0 定义接口，A5 实现）

见 `firmware/receiver-V6.0.1/main/chip_temp_monitor.h`（已冻结）。

## 3. USB CDC 出站队列（A4 实现）

在 `usb/vk_usb.h` 冻结：

```c
typedef enum {
    VK_CDC_CH_TEXT = 0, /* 普通日志：可丢 */
    VK_CDC_CH_OTA  = 1, /* OTA 二进制帧（ACK/STAT）：不可静默丢 */
} vk_cdc_chan_t;

/* 二进制帧入队（不阻塞，最多等 timeout_ms 拿队列名额）；返回 false = 明确丢弃 */
bool vk_usb_cdc_send_frame(const void *data, size_t len, uint32_t timeout_ms);
/* 出站统计：dropped 必须能被 Web 通过 STAT 看到（A2 负责塞进 STAT 扩展字段） */
typedef struct {
    uint32_t queued;
    uint32_t sent;
    uint32_t dropped;
    uint32_t short_writes;
    uint32_t lock_timeouts;
} vk_cdc_tx_stats_t;
void vk_usb_cdc_tx_stats(vk_cdc_tx_stats_t *out);
```

要求：单一 TX 任务按 FIFO 发送；文本与二进制绝不交错；半帧禁止；
`vk_usb_cdc_write()` 保留给纯文本日志，内部改为入 `VK_CDC_CH_TEXT`。

## 4. OTA 崩溃标记的温度字段（A2 实现，A5 提供数据）

`ota_relay.c` 的 `ota_crash_mark_t` 必须追加（结构末尾）：

```c
uint32_t schema;        /* 结构版本，本次 = 0x4F544132 ('OTA2')，不匹配则不解析旧数据 */
int32_t  die_c_x100;    /* 最近一次有效片内温度 ×100 */
int32_t  die_max_x100;  /* 本次启动最高温度 ×100 */
uint32_t die_valid;     /* 1 = 温度有效 */
uint32_t die_age_ms;    /* 采样年龄 */
```

## 4.1 跨端不变式（独立审计 A7 补，改任何一侧都必须重算）

| 不变式 | 当前取值 | 违反后果 |
|---|---|---|
| 单包切片 `OTA_TX_WAIT_MS` < 块预算 | 120 ms < 6000 ms | 一包拖死整块 |
| 提交下一包所需最小剩余预算 `OTA_PKT_MIN_BUDGET_MS` | 150 ms | 尾部提交必然等不到回调 → 假 FAULT |
| radio 判"回调丢失"的门限 `VK_TX_CB_TIMEOUT_MS` > 调用方切片 | 300 ms > 120 ms | 预算用完被误判成丢回调 |
| 无线 FAULT 等待 `OTA_TXFAULT_MAX_WAIT × OTA_TX_FAULT_RETRY_MS` > radio 最坏恢复 | 4 × 500 = 2000 ms > 1400 ms | FAULT 期间块被判死 |
| 接收端块预算 + 余量 ≤ web 单块等待 | 6000 + 2000 ≤ 8000 ms | web 先 ABORT，把还在跑的会话掐死 |
| 接收端块预算里能容纳 FAULT 等待 | 2000 ms 等待 + 2 次全量重发（≈2×2.2 s） | 恢复期把预算吃光 |

## 4.2 legacy（旧固件）降级语义

`s_hh_gen_capable == false`（整代会话从未收到带回 gen 的 ACK）时，接收端**只按块号**
匹配 ACK，即**本会话没有代数隔离**。这是"混版本仍能升级"的必要让步，已通过
STAT `+10` 的 bit0 与日志里的 `legacy` 标记暴露。升级手持端固件后自动收紧为精确比对。
不要把这个降级当成"没修好"。

## 4.3 低功耗三件套（本轮新增，接口冻结）

### (a) RGB：OTA 期间全灭（A1 实现，A4 调用）

`receiver/main/status_led.h` 冻结：

```c
/* OTA 期间强制全灭（含停止闪烁/动画）。幂等，可从任务上下文调用。 */
void status_led_set_ota_mode(bool on);
bool status_led_ota_mode(void);
```

约束：
* 用 `led_strip_clear()`（WS2812 全 0）实现"真的灭"，不能只停更新；
* OTA 模式下 `status_led_tick()` 必须**提前返回且不写 RMT**；
* 恢复时强制重刷一次（清 `s_have_color`），避免残留旧色；
* 内部用互斥量保护"标志 + 驱动写"，`tick` 侧不得阻塞（take 超时即跳过本拍）；
* 预留 `STATUS_LED_OTA_DIM_PERCENT`（0 = 全灭，默认 0），将来可做 3~5% 单色低频闪烁，本轮不启用。

### (b) ESP-NOW OTA 发射功率（A2 实现，A4 调用）

`receiver/main/radio.h` 冻结：

```c
/* 请求档位（0.25 dBm 单位）：56 = 14 dBm。实测不稳才往上调 60/64。 */
#define RECEIVER_OTA_TX_POWER_QDBM 56

/* 进入/退出 OTA 功率档。保存原值→设目标→读回实际；退出恢复原值。
 * 均幂等（重复调用不重复保存/恢复），返回最后一次操作的错误码。 */
esp_err_t rx_radio_ota_power_enter(void);
esp_err_t rx_radio_ota_power_exit(void);
/* 当前驱动配置档位（esp_wifi_get_max_tx_power），-1 = 尚不可读 */
int rx_radio_tx_power_get(void);
```

约束：
* 必须在 `esp_wifi_init/esp_now_init` 之后调用；未就绪时返回 `ESP_ERR_INVALID_STATE` 且**不改**任何状态；
* 设置失败时保留原值并打 `ESP_LOGE`，`rx_radio_ota_power_enter()` 返回错误，上层记录但**不中止 OTA**（功率不是正确性前提）；
* 读回值一律以 `esp_wifi_get_max_tx_power()` 为准并写日志，注释里明确"驱动配置档位 ≠ 射频实测功率"；
* 恢复只在真的保存过时执行一次。

### (c) 单包在途发送调度（已实现，A3 只读复核）

`rx_radio_send_ota_sync()` 已经是"提交 → 等这一包的回调 → 再提交下一包"，且
`tx_wait_timeout_verdict()` 保证"调用方预算用完"不会被误判成"回调丢失"。
本轮要求 A3 逐条核对：单包、迟到回调隔离、超时不释放 inflight、FAULT 恢复、
所有子等待服从上层块 deadline；**只报告，不改文件**。

### (d) OTA 状态整合（A4）

`ota_relay.c` 在会话进入/退出各调用一次 `status_led_set_ota_mode()` 与
`rx_radio_ota_power_enter/exit()`，并输出 `[POWER]` / `[RADIO]` 日志（5 s 节拍，不逐包）。

## 5. 全局硬约束

1. ESP-NOW 单包 ≤ 250 B；`vk_ota_data_t` 保持 242 B。
2. 三端 packed 结构体只允许"末尾追加 + 按 len 兼容解析"，不得改字段顺序。
3. 不得关闭/放宽 WDT、Brownout；不得删 CRC16/CRC32；不得动分区表与 sdkconfig。
4. 不得破坏 HID/CDC/UAC、按键、LVGL UI、配对、ECO 恢复。
5. 所有等待必须有绝对 deadline（`esp_timer_get_time()` 基准），嵌套等待不得自带更长的超时。
6. 每个 Agent 只改自己拥有的文件；不做 `git commit/push/checkout`；不跑整项目构建（由 A0 统一构建）。
7. 报告格式：改动文件清单 / 每处改动的故障对应 / 未解决项 / 需要真机验证项。
