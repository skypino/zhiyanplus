# 通过接收端给手持端做 OTA 升级

> 目标：浏览器 → 接收端（USB CDC）→ ESP-NOW → 手持端，全程无线升级手持固件。
> 涉及三处代码：`firmware/handheld`、`firmware/receiver-V6.0.1`、`web/keymap`。

---

## 0. 三个硬约束（先看这个，方案是被它们决定的）

| 约束 | 数值 | 影响 |
|---|---|---|
| ESP-NOW 单包上限 | 250 B（扣 8 B 协议头 → 242 B 载荷） | 数据包载荷 235 B，需要分包 |
| 接收端 flash | 4 MB，**无 PSRAM**，app 占 779 KB | 存不下 1.6 MB 手持固件 → **必须流式转发，不落盘** |
| 手持端分区 | 当前**只有 factory**，无 ota_0/ota_1 | **必须改分区表，且首次得用串口烧录一次** |

第一条尤其重要：**OTA 不能从"只有 factory 分区"的固件开始**。必须先串口烧一版带
`ota_0/ota_1` 分区表的固件，之后才能走 OTA。这是一次性动作，不是每次升级都要。

---

## 1. 整体链路

```
┌──────────┐   USB CDC (Web Serial)   ┌────────────┐   ESP-NOW ch1   ┌──────────┐
│  浏览器   │ ── 二进制帧 0xA5 0x5A ──▶│   接收端    │ ── OTA_DATA ──▶│  手持端   │
│ app.js   │ ◀── ACK / 进度 ────────── │ ota_relay  │ ◀── OTA_ACK ── │ota_client│
└──────────┘                          └────────────┘                 └──────────┘
                                          │                              │
                                     块级重传 + CRC16              写 flash
                                          │                         CRC32 校验
                                          适配两端速率              切换分区 + 重启
```

为什么要**接收端中转**：手持端在 ESP-NOW 上，浏览器碰不到它；接收端是唯一同时
接触 USB 和 ESP-NOW 的节点，天然是网关。

---

## 2. 分区表改造（手持端，一次性）

`firmware/handheld/partitions.csv`：

```csv
# Name,   Type, SubType, Offset,   Size,     Flags
nvs,      data, nvs,     0x9000,   0x6000,
otadata,  data, ota,     0xf000,   0x2000,
phy_init, data, phy,     0x11000,  0x1000,
ota_0,    app,  ota_0,   0x20000,  0x300000,
ota_1,    app,  ota_1,   0x320000, 0x300000,
```

* 8 MB flash，用到 `0x620000`，还剩约 1.9 MB。
* 手持固件当前 `0x19f8b0`（≈1.6 MB），3 MB 分区余量充足。
* `sdkconfig.defaults` 需加：
  ```
  CONFIG_PARTITION_TABLE_CUSTOM=y
  CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"
  CONFIG_APP_ROLLBACK_ENABLE=y      # 新固件起不来能自动回滚到旧分区
  ```
* **改完第一次必须**：`idf.py -p COMx flash` —— 之后才能走无线 OTA。

---

## 3. ESP-NOW 协议（`components/common/include/vk_protocol.h`）

```c
VK_PKT_OTA_BEGIN = 11,  // rx→hh: total_size / crc32 / version / block_size / blocks
VK_PKT_OTA_DATA  = 12,  // rx→hh: block / index / len / last / data[234]
VK_PKT_OTA_END   = 13,  // rx→hh: 请求校验并切换分区
VK_PKT_OTA_ACK   = 14,  // hh→rx: block / status(OK|RETRY|FAIL|BUSY) / progress / gen
VK_PKT_OTA_INFO  = 15,  // hh→rx: 状态查询响应 (+gen)
VK_PKT_OTA_ABORT = 16,  // 双向: 中止
```

`OTA_BEGIN` 末尾追加 `uint16 gen`（见下节）。`vk_ota_begin_t` 因此从 32 B 变成 34 B。

### 会话代数 `gen`（第二次及后续升级的关键）

`OTA_BEGIN` 带一个 `uint16 gen`，手持端把它原样回带在每条 `OTA_ACK` 里。
接收端只认 `gen` 与自己当前会话一致的 ACK，其余一律丢弃并计数。

为什么必须要有：

* 块号在每一代会话里都从 0 重新开始，**只看 block 号无法区分不同会话**；
* 接收端虽然有 `ack_drain()`，但"上一代的重传 ACK 在发送窗口内到达"在时间上
  无法彻底排除 —— 一旦命中，这一块还没写就被判成功，直到最后 CRC32 才发现，
  整次升级作废；
* 第二次升级天然更容易撞上：第一次会话的迟到包仍在空中，或还在手持端的补 ACK 路径里。

兼容性：`gen` 是**追加字段**。旧固件（32 B 结构）收到 34 B 载荷时只用前 32 B；
新接收端收到 4 B 旧式 ACK 时按 `gen = 0` 处理（退化为不校验代数）。
混版本仍可配对升级，只少了这层保护，因此不需要改 `VK_PROTO_VER`。

### 接收端统一发送调度（`radio.c: rx_radio_send_prio()`）

| 优先级 | 用途 | 名额紧张时 |
|---|---|---|
| `RX_TX_PRIO_OTA` | OTA 数据 / BEGIN / END / ABORT | 等 ≤120 ms |
| `RX_TX_PRIO_CTRL` | 配对应答 / 授时 / 背光等 | 等 ≤60 ms |
| `RX_TX_PRIO_BEAT` | 心跳 | **直接放弃本次** |

* 在途包上限 4 个，名额由 `esp_now_register_send_cb()` 的完成回调归还；
* 回调丢失按 300 ms 兜底回收（计入 `tx cb lost`），不会永久卡死；
* `ESP_ERR_ESPNOW_NO_MEM` 只做 1→2 ms 有限退避、最多 3 次尝试，然后明确失败，
  绝不在驱动队列上快速空转；
* 组帧缓冲改为模块内 static + 互斥量，调用方不再各自在栈上开 250 B。

### 手持端 ACK 必须异步发

手持端的 ESP-NOW 接收回调与发送完成回调跑在**同一个 WiFi 任务**里，
在回调里 `xSemaphoreTake(s_tx_sem, 30 ms)` 等发送完成 = 自己等自己，
必然满 30 ms 超时 → ACK 丢失 → 接收端整块重传（18 包）。
所以块 ACK / INFO 回复走 `radio_send_async()`：回调里只 memcpy + 入队，
真正的发送在 `radio_tx` 任务里做。

`vk_ota_data_t` = `2+2+1+1+2+234 = 242` 字节，**正好用满 ESP-NOW 载荷**，不要再加字段。

其中 `block_crc` 只在 `last` 包有效，承载**整块**的 CRC16 —— 这是块级校验能成立的前提。

### 可靠性模型

```
一块 (默认 4096 B)
  ├─ 拆成 ceil(4096/235) = 18 个 OTA_DATA 包，连续发送（不等 ACK）
  ├─ 手持端收齐后算块 CRC16
  │    ├─ 匹配 → OTA_ACK(OK)      → 接收端发下一块
  │    └─ 不匹配/缺包 → OTA_ACK(RETRY) → 接收端重发整块（最多 3 次）
  └─ 3 次仍失败 → 中止，回滚
最后一块收完后：
  └─ OTA_END → 手持端校验全文件 CRC32 → esp_ota_end() → set_boot_partition() → 重启
```

### 块重传的恢复条件（容易被忽略）

手持端收块时必须支持"**块内重新开始**"：

```c
if (d->index == 0) {          /* 新块 或 重传 */
    s_block_filled = 0;
    s_cur_index = 0;
}
```

少了这一步，块内丢任何一个包（比如 index=7），`s_cur_index` 就会永久停在 7，
而重传是从 index=0 开始的 —— 后续包全被当成"乱序"丢弃，3 次重试必然全部失败。
这是"首次丢包即整次升级失败"的直接原因。

已用模拟验证：丢 index = 0 / 5 / 12 / 17，整块重传后均能完整恢复。

**为什么是块级而不是包级 ACK**：包级 ACK 会让吞吐掉一半以上。ESP-NOW 单包丢失率
在固定信道下通常 < 2%，块级（18 包）整块丢失概率约 30%，重传一次即可，平均开销
远小于逐包确认。

---

## 4. 串口二进制帧（接收端 ↔ 浏览器）

现有 CDC 是**单字符文本命令 + `\n` 结尾**（`B`/`I`/`E`/`O`/`K`/`T`/`P`/`S`/`A`），
`line[64]` 缓冲。传固件不能走文本，所以新增一条**并行**的二进制通道：

```
+------+------+------+--------+-------------+--------+
| 0xA5 | 0x5A | type | len LE |  payload    | crc16  |
+------+------+------+--------+-------------+--------+
   1      1      1       2        len          2
```

`crc16` 覆盖 `type + len + payload`。接收端在 `tud_cdc_rx_cb` 里先看前两字节，
命中 `0xA5 0x5A` 走二进制分支，否则回落到原来的文本行逻辑 —— **旧命令完全不受影响**。

| type | 方向 | payload |
|---|---|---|
| `0x01` START | web→rx | `total_size u32, crc32 u32, version u32, block_size u16` |
| `0x02` CHUNK | web→rx | `seq u16, data[]`（≤ 4096） |
| `0x03` FINISH | web→rx | 空 |
| `0x04` ABORT | web→rx | 空 |
| `0x81` ACK | rx→web | `seq u16, status u8`（0=OK 继续，1=FAIL 中止） |
| `0x82` STAT | rx→web | `sent u32, acked u32, state u8` |

`seq` 是块号，与 ESP-NOW 的 `block` 一致。

---

## 5. 三端职责

### 5.1 手持端 `main/backend/ota_client.c`（新增）

| 项 | 说明 |
|---|---|
| 状态机 | `IDLE → RECEIVING → VERIFYING → DONE`，异常回 `IDLE` |
| 收包 | 按 `block/index` 落 4 KB RAM 缓冲；**乱序/重复包直接丢**（不做重组表，省 RAM） |
| 写 flash | 一块收齐 → CRC16 校验 → `esp_ota_write()` → 回 ACK |
| 为什么先缓冲再写 | 写 flash 时 cache 会被禁用，WiFi 中断可能丢包。攒够 4 KB 一次写完，写的过程中接收端在等 ACK，不会继续发 |
| 超时 | 30 s 无新包 → `esp_ota_abort()`，回 IDLE |
| 结束 | `esp_ota_end()` 校验通过才 `set_boot_partition()` + `esp_restart()` |
| 失败 | `esp_ota_abort()`，保留当前分区，回 IDLE |

**必须同时改的防护**：
* `sleep_manager.c`：OTA 进行中**禁止进入 deep sleep**（否则升级被腰斩）
* `app_core.c`：OTA 期间强制关 eco、RF 常开、暂停音频（音频会抢 ESP-NOW 带宽）
* UI：`VK_UI_OSD` 显示 `OTA 42%`

### 5.2 接收端 `main/ota_relay.c`（新增）

| 项 | 说明 |
|---|---|
| 串口解析 | 在 `tud_cdc_rx_cb` 增加二进制分支 |
| 转发 | CHUNK → 拆成 18 个 `OTA_DATA` 连续发出 |
| 等 ACK | 收 `OTA_ACK`，OK 则回串口 `ACK(seq,0)`，RETRY 则重发该块 |
| 背压 | **收到串口 ACK 才允许 web 发下一块** —— 这条是流控的核心，也是接收端不需要大缓冲的原因 |
| 进度 | `STAT` 回报已确认块数 |

RAM 占用：一块 4 KB + 若干状态，接收端无 PSRAM 也够。

### 5.3 Web `web/keymap/app.js`（新增 OTA 区块）

| 项 | 说明 |
|---|---|
| 文件选择 | `<input type="file" accept=".bin">` |
| 分块 | `File.slice(off, off+4096).arrayBuffer()` |
| 发送 | 组 `0xA5 0x5A` 帧 → `writer.write()` |
| 流控 | 等 `ACK(seq)` 再发下一块（与接收端约定一致） |
| 展示 | 进度条、速度 KB/s、剩余时间、失败块重试 |
| 前置检查 | 文件大小 ≤ 分区容量；CRC32 在浏览器算好一起发 START |

---

## 6. 时序（正常路径）

```
Web                      接收端                      手持端
 │ START(size,crc32,blk) │                            │
 │──────────────────────▶│ OTA_BEGIN                  │
 │                       │───────────────────────────▶│ esp_ota_begin
 │                       │◀──────────── OTA_ACK(0,OK) │
 │◀──────── ACK(0) ──────│                            │
 │ CHUNK(0,4096B)        │                            │
 │──────────────────────▶│ OTA_DATA ×18               │
 │                       │───────────────────────────▶│ 攒 4KB → CRC16
 │                       │◀──────────── OTA_ACK(0,OK) │ 写 flash
 │◀──────── ACK(0) ──────│                            │
 │        ⋮              │        ⋮                   │
 │ FINISH                │                            │
 │──────────────────────▶│ OTA_END                    │
 │                       │───────────────────────────▶│ CRC32 校验
 │                       │                           │ set_boot + restart
 │◀──────── ACK(fin) ────│                            │
```

1.6 MB / 4 KB = 400 块。按 ESP-NOW 实测 10–20 KB/s 估算，**约 2–4 分钟**。

---

## 7. 失败与恢复

| 场景 | 处理 |
|---|---|
| 某块 3 次重传失败 | 接收端回 web `FAIL(seq)` 但**不掐会话**；web 重发该块，仍失败才由 web 发 ABORT |
| 手持端还抱着旧 handle（连回 BUSY） | 接收端补发一次 `OTA_ABORT` 再重试 BEGIN，只补一次 |
| 会话中又来 START | 先 `OTA_ABORT` 收干净上一代，再开新一代（gen+1） |
| DONE 之后重复 FINISH | 幂等回 OK（不再重发 `OTA_END`） |
| OTA 期间 NVS 写（peer / 授时） | 推迟到会话结束，由 app 任务落盘（擦页禁中断 → INT_WDT 风险） |
| 块内单比特翻转 | 块 CRC16 不匹配 → 回 RETRY → 整块重传。已模拟验证 4 个位置均被检出，**不会写入 flash** |
| USB 拔掉 | 接收端 5 s 无串口数据 → 中止转发，通知手持端 ABORT |
| 手持端断电/重启 | 未 `esp_ota_end()` 的分区不算数，下次启动仍是旧固件 |
| 新固件起不来 | `CONFIG_APP_ROLLBACK_ENABLE=y` + 首次启动 `esp_ota_mark_app_valid_cancel_rollback()` 之前会回滚 |
| 版本回退保护 | `ota_begin_t.version` 与当前比较，默认允许降级（调试友好），需要时加开关 |

---

## 8. 实施顺序

1. **协议 + CRC**（已完成）：`vk_protocol.h` 新增 6 个包型与 CRC 函数，已用标准向量验证
   （CRC32 `0xCBF43926`、CRC16 `0x29B1`）
2. 手持端：分区表 + `ota_client.c` + 深睡/eco 防护
3. 接收端：串口二进制帧 + `ota_relay.c`
4. Web：OTA 区块 + 分块上传
5. 联调：先小文件（如 64 KB 测试镜像）验证链路，再传完整固件

---

## 9. 必须上机验证

| 项 | 方法 |
|---|---|
| 分区表生效 | 串口烧录后 `esptool.py read_flash` 或启动日志打印分区表 |
| 单块往返 | 传 64 KB 测试镜像，看 16 块是否全部 ACK |
| 丢包重传 | 人为拔远/遮挡，观察 RETRY 触发与恢复 |
| 完整升级 | 1.6 MB 全程，记录耗时 |
| 回滚 | 故意烧一个坏镜像，确认能自动回滚 |
| 深睡不打断 | 升级中等待 > 20 s，确认没有进入 deep sleep |
| 音频不抢带宽 | 升级期间按 Voice，确认不会导致大量重传 |
