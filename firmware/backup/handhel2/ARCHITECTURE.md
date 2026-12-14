# 知言 handheld 固件 — 整体运行逻辑与功能实现

> 目标工程：`firmware/handheld`（`project(vibe_handheld)`，ESP32-S3-N8R2）
> 代码规模：4167 行（`main/` 8 个 .c + `components/common` 6 个 .c）
> 分析方式：源码逐文件通读 + 三省六部（工/兵/户/礼/刑/吏）分表复核
> 本文所有时间、引脚、频率均取自源码，未做推测；推测处标注「估算」。

> ⚠️ **本文描述的是 2026-12 改造前的单任务版本。**
> 屏显已迁移到 LVGL 9.6, 并拆成前端 (Core1) / 后台 (Core0) / 服务三层:
> 见 [`LVGL_PORT.md`](LVGL_PORT.md)。下文的外设引脚、协议、NVS 键位仍然有效,
> 但任务模型、UI 渲染 (`vk_ui_render`) 与 `lcd_show()` 的描述已过时。

---

## 0. 一句话概括

一块 160×80 的小屏手持遥控器：**三个物理键**（Voice / Yes / No）经**去抖与组合键解析**变成**事件**，
事件被**单任务状态机**翻译成 ESP-NOW 的 **KEY 包**；按住 Voice 时**麦克风采集 16 kHz PCM**，
切成 120 采样/包的 AUDIO 帧直发接收端（充当电脑的语音输入）；接收端**回推心跳与时间**，
心跳丢失即进入 AWAY；屏幕上的时钟、宠物、电量、连接点、OSD 文字全部由**一个纯函数式 UI 模型**渲染，
只有模型变化才重绘（memcmp 脏检查）。开机按住 Yes 1.5 s 可切换到另一条完全独立的 **BLE HID 媒体遥控**通道。

---

## 1. 系统分层

| 层 | 内容 | 关键文件 |
|---|---|---|
| 入口/编排 | 初始化顺序、单任务循环、链路状态机、NVS 配置、UI 模型合成 | `app_main.c` (582) |
| 通道 | ESP-NOW（主通道，含配网/心跳/eco 省电） / BLE HID（备用媒体通道） | `radio.c` (308)、`ble_media.c` (222)、`esp_hid_gap.c` (1141) |
| 外设驱动 | LCD+背光、麦克风、电量、按键 | `lcd.c` (211)、`mic.c` (185)、`battery_hw.c` (125)、`buttons.c` (63) |
| 纯逻辑库 | 协议编解码、去抖、熄屏计时、UI 绘制、HID 映射、电量换算 | `components/common/*`（合计 859 行） |

---

## 2. 外设与驱动（工部）

| 外设 | 引脚 / 总线 | 关键参数 | 初始化顺序 | 失败表现 / 兜底 |
|---|---|---|---|---|
| ST7735 LCD | SPI2_HOST + DMA；SCLK 42 / MOSI 41 / CS 38 / DC 39 / RST 40 / PWR_EN 1（低有效） | 26 MHz mode 0，RGB565，MADCTL 0x68，160×80，`max_transfer_sz` = 25608 | `lcd_init()`：PWR_EN 拉低 → RST 0/20 ms/1/120 ms → 总线 → 设备 → ST7735 初始化命令序列 | 花屏/发白切 `LCD_PANEL_VARIANT`（gap 1/26+反色 或 0/24 不反色） |
| 背光 | LEDC LOW_SPEED TIMER0 / CH0 → GPIO2 | 8 bit，5 kHz，默认 duty 64（≈25%），NVS `vk/bl` | `lcd_init()` 末段建 timer+channel，`app_main` 再用 NVS 覆写 | `ledc_*` 返回值未校验（不致命）；熄屏只改 duty，不关屏 |
| I2S 麦克风 | I2S_NUM_AUTO，MASTER RX；BCLK 12 / WS 14 / SD 13 / PWR_EN 11（低有效） | 16 kHz，32 bit Philips 立体声槽取左声道 `raw>>16`；增益 2；HPF Q15=31232；噪声门 480 开 / 160 关；限幅 18000 | `mic_init()` 建通道 + `mic_task`(4096, prio 6) | 仅 PTT 时上电，延时 80 ms 并丢 4 帧；读超时/短读直接 `continue`，不重启不崩 |
| 电量 | ADC oneshot GPIO3（strapping，先 `gpio_reset_pin` + `GPIO_MODE_DISABLE` + 悬空）＋ CHG_STAT_N 47 / CHG_DONE_N 48 | 12 dB atten，8 次平均；分压 1 M / 330 k（×1330/330）；3300–4150 mV → 0–100% | `battery_hw_init()` 在 LCD 之前；`app_main` 立即采一次 | ADC < 2500 mV 判不可信 → 用充电引脚兜底 100/80/0；`done` 时百分比不低于 95 |
| 按键 | GPIO0 Voice / GPIO10 Yes / GPIO9 No，上拉输入，低有效 | 无中断，20 ms 轮询；boot 手势窗口 = hold + 300 ms | `vk_keys_init()` + `buttons_init()` 最先 | 250 ms 内无按下即判失败；boot 按住 Yes 1.5 s → `ble_media_run()` 不返回 |
| ESP-NOW / WiFi | STA，固定 channel 1，`WIFI_STORAGE_RAM` | 载荷上限 250 B；默认 `WIFI_PS_NONE`；eco = `MIN_MODEM` + 唤醒间隔 400 ms + 窗口 160 ms | `radio_init()`：netif → event loop → wifi init/start → set_channel → esp_now_init → 注册回调 → 加广播 peer → 载入 peer | 发送失败回滚信号量并返回 false；30 ms 拿不到锁即丢包；PTT 时 `force_wakeup_acquire` + 窗口 65535 强唤醒 |

> ⚠️ **两套 NVS namespace**：应用配置在 `"vk"`（`unix` / `bl` / `idle` / `eco`）；对端 MAC 在 `radio.c` 的 `"vibe"/"peer"`。不是同一个。

**最易忽略的细节**：GPIO3 是 ESP32-S3 的 strapping 脚，`battery_hw_init()` 特意先 `gpio_reset_pin` + `GPIO_MODE_DISABLE` + `GPIO_FLOATING`，否则残留上拉会把分压电路读偏。

---

## 3. 任务与并发（兵部）

固件**只自建 2 个任务**，同步原语只有**一个**二值信号量。

| 任务 / 上下文 | 栈与优先级 | 周期或触发 | 共享资源与同步 | 阻塞点与超时 |
|---|---|---|---|---|
| `app_task` | 6144 B / prio 5 | 20 ms 轮询；熄屏后 100 ms；心跳 400 ms（eco 900 ms）；PAIR_REQ 800 ms（eco 1500 ms）；电量 2 s | `s_tx_sem`、`s_tx_busy`、`s_link`、`s_last_rx_ms`、`s_talking` | `radio_send` 取锁 30 ms；KEY UP 8 次×4 ms；VOICE_UP 先等 tx 空闲 15×2 ms + 8 ms，再连发 3 次 |
| `mic_task` | 4096 B / prio 6 | `s_want` 为真时持续采集，否则 10 ms 空转 | I2S 通道；`s_cb` 直接回调 `radio_send_audio`（无队列） | 上电 80 ms + 丢 4 帧；每次 `i2s_channel_read` 超时 100 ms（丢弃帧 50 ms） |
| `ble_media_run` | 复用 `app_main` 上下文（**不返回**） | 20 ms 循环；电量 2 s | `vk_keys`、`s_bat`、`s_hid` | 无锁；`esp_hid_gap_init` / `esp_hidd_dev_init` 无超时保护 |
| ESP-NOW TX/RX 回调 | WiFi 任务上下文 | 收包即触发；发送完成触发 | TX 回调 `xSemaphoreGive`；RX 回调 → `on_radio` | 回调内再发 ACK 需重新抢 30 ms 锁，可能阻塞 WiFi 任务 |
| Bluedroid / esp_hid | IDF 内部任务 | 事件驱动 | `s_hid`、gatts 回调 | 无自定义逻辑 |

**最易忽略的细节**：`radio_send` **成功路径不释放信号量**，要等 `on_send` 回调触发才 `Give`。回调若一直不来，`s_tx_busy` 长期为真，后续音频帧最多等 8 ms 就丢——现象是「偶发丢一小段语音」，不报错。

---

## 4. 协议与数据流（户部）

协议头 8 B：`magic 0x4B56('VK') / ver 1 / type / seq(uint16) / len / flags`；**无 CRC、无 ACK、无去重**。

| 包型 | 方向 | 载荷结构 | 发送时机 / 频率 | 可靠性机制 |
|---|---|---|---|---|
| PAIR_REQ (1) | 手持 → 广播 FF:FF… | `mac[6]+ver+pad` = 8 B | 未连接时 800 ms（eco 1500 ms） | 取锁 30 ms；失败等下一周期 |
| PAIR_ACK (2) | 接收端 → 手持 | `mac[6]+ver+pad+unix` = 12 B | 收到 REQ 立即回 | 只发一次，靠 REQ 周期兜底 |
| KEY (3) | 手持 → 接收端 | `key+action` = 2 B | 按键跳变时 | UP 重发 8 次@4 ms，DOWN 3 次 |
| AUDIO (4) | 手持 → 接收端 | 120×int16 = 240 B（7.5 ms 音频） | 每采集帧一包 | 等锁 8 ms，忙则丢帧 |
| STATUS (5) | — | `battery+flags` = 2 B | **未启用**（只有枚举定义，无收发实现） | — |
| HEARTBEAT (6) | 双向 | `bat+flags+pad+unix` = 8 B | 手持→接收端 400 ms（eco 900 ms）；接收端→手持推时间 | 1600 ms（eco 2800 ms）无包即判 AWAY |
| BACKLIGHT (7) | 接收端 → 手持 | `duty` = 1 B | USB 侧指令触发 | 无 |
| OSD (8) | 接收端 → 手持 | `color+flags+len+text[8]` = 12 B | 同上 | `vk_osd_sanitize` 过滤非法字符、截断 8 字 |
| IDLE_BLANK (9) | 接收端 → 手持 | `enabled+pad+timeout_sec` = 4 B | 同上 | eco 下强制 blank（用户偏好仅记 NVS） |
| ECO (10) | 接收端 → 手持 | `enabled+pad` = 2 B | 同上 | wake 400 ms / window 160 ms |

**最易忽略的细节**：`AUDIO` 分支先等锁 8 ms 再重入 `radio_send`（又要抢 30 ms），单帧最坏可阻塞约 38 ms —— 相当于丢掉约 5 个音频帧。

---

## 5. UI 状态机（礼部）

`make_ui()` 的**优先级决定画面**：TALK > 按住 Yes/No > PAIR > AWAY > OSD > IDLE。链路状态机只提供输入。

| UI 模式 | 进入条件 | 显示要素 | 退出 / 回退 | 背光与熄屏 |
|---|---|---|---|---|
| PAIR | `s_link == APP_PAIRING` 且无 peer | 居中 “pair”（3×，琥珀）、pip 琥珀、底栏 120×2 | 收到 PAIR_ACK / 心跳 → LINKED；Yes+No 同按 2500 ms → UNPAIR | 配对中每轮刷新活动时间 → 不熄屏 |
| IDLE | LINKED 且无 talk/按住/OSD | 有时钟→3×5 大数字时钟；无时钟→5 帧宠物动画（500 ms/帧）；pip、4 段电量+百分比+闪电、底栏 120×2 | VOICE→TALK；按住→YES/NO；OSD 包→OSD；1600 ms（eco 2800 ms）无包→AWAY | 20 s 无活动（eco 10 s）→ duty 0 且**跳过 lcd_show**；仅跳变时恢复 |
| TALK | `VK_EV_VOICE_DOWN` | 居中 “talk”（3×）、48×3 灰底 + 40 px 暖色进度条 | VOICE_UP：停 mic → 等 tx → 重发 KEY UP×3 → IDLE | 说话期间持续刷新活动时间 → 不熄屏 |
| YES / NO | 按住 Yes / No | 居中 “yes”绿 / “no”红（3×） | 松手 → IDLE | 按住期间不熄屏 |
| AWAY | LINKED 后心跳超时 | 时钟 + “away”（1×，灰）；无时钟→宠物动画；pip 灰 | 收到任意包 → LINKED | 同 IDLE |
| OSD | `VK_PKT_OSD` 且清洗后非空（≤8 字） | 彩色单词居中（≤5 字 3×，>5 字 2×）+ 同色条 + 灰条 | `VK_OSD_FLAG_CLEAR` 或空文本 → IDLE | **每轮刷新活动时间 → 永不息屏** |
| MEDIA | 开机按住 Yes ≥1.5 s | “bt”（3×，已连绿/未连琥珀）+ “phone”/“Zhiyan” | 无软退出，只能断电/复位 | 无 idle 逻辑，duty 恒定 |

**最易忽略的细节**：MEDIA 模式**完全绕过** `app_main` 的状态机（`ble_media_run()` 自己建 `vk_ui_model_t`、自己跑 20 ms 循环）；而主路径的 `blink` 只在充电时翻转，否则脏检查不会触发重绘——省电，但也意味着「不充电时屏幕永远静止」。

---

## 6. 异常与风险（刑部）

| 异常场景 | 检测手段 | 处理动作 | 残留风险 / 建议 |
|---|---|---|---|
| 接收端离线 / 丢包 | 心跳超时 1600 ms（eco 2800 ms） | 转 AWAY、屏显 away，继续 800/1500 ms 探活 | 无重连退避，长期离线仍在持续广播；建议指数退避 |
| KEY UP 丢包 → 主机修饰键卡死 | 无 ACK，只能重发 | UP 重发 8 次；松手后再连发 3 次 | 8 次全丢仍会卡键；建议加轻量 ACK 或用 seq 去重 |
| 音频包丢失 | 无 | 忙则丢帧（等锁 8 ms） | 语音断续，无 jitter buffer / PLC；建议环形缓冲 + 丢帧统计 |
| 发送信号量未回收 | `s_tx_busy` | 等 `on_send` 回调释放 | 回调不来即长锁 → 偶发丢音频；建议加超时自愈（>100 ms 强制复位） |
| ADC 不可信（strapping 脚 / 分压异常） | `vbat < 2500 mV` | 用充电引脚兜底 100% / 80% / 0% | 无电压曲线，百分比可能跳变；建议加滑动窗口 |
| 充电状态引脚抖动 | STAT / DONE 电平 | `done` 时百分比不低于 95 | 无去抖，边界处可能闪烁 |
| I2S 读超时 / 短读 | 返回值 | `continue` 丢帧 | 麦克风接触不良时静默丢音，无告警 |
| NVS 读写失败 | 返回值 | 忽略并用默认值继续 | 配置丢失无提示；建议 LOGW 一次性告警 |
| 时钟未同步 | `vk_unix_is_valid`（≥2020-01-01） | 显示宠物动画代替时钟 | 断电后不恢复 NVS 时间（有意为之，避免显示停摆的假时钟） |
| OSD 长时间显示 | 无超时 | 每轮刷新活动时间 | 永不熄屏 → 耗电；建议加 30 s 自动清除 |
| BLE 媒体模式无回退 | 无 | `ble_media_run()` 不返回 | 只能断电重启；无配对白名单/加密要求 |
| 未启用任务看门狗 | 无 WDT 配置 | 无 | 任务卡死无法自恢复；建议给 `app_task` 喂 TWDT |
| 无 CRC / 无加密 | 无 | 无 | 同信道干扰或被伪造包可直接驱动按键注入、改背光、弹 OSD |
| Yes+No 长按 2.5 s 解绑 | 去抖后计时 | 清 peer → 回 PAIRING | 误触即解绑，屏上无二次确认 |

---

## 7. 模块与依赖（吏部）

| 文件 | 职责 | 依赖 IDF 组件 | 行数 | 被谁调用 |
|---|---|---|---|---|
| `main/app_main.c` | 初始化编排、状态机、UI 模型合成、NVS 配置读写 | esp_timer, nvs_flash, freertos | 582 | 入口 `app_main()` |
| `main/radio.c` | ESP-NOW 收发、配网、peer 持久化、eco 省电 | esp_wifi, esp_now, nvs_flash | 308 | `app_main`、mic 回调 |
| `main/mic.c` | I2S 采集 + 增益/门限/高通/限幅 | esp_driver_i2s | 185 | `app_main` 初始化，自建 `mic_task` |
| `main/lcd.c` | ST7735 驱动、SPI 刷新、LEDC 背光 | esp_driver_spi, esp_driver_gpio, esp_driver_ledc | 211 | `app_main`、`ble_media` |
| `main/battery_hw.c` | ADC 采样 + 充电引脚 + 兜底换算 | esp_adc, esp_driver_gpio | 125 | `app_main`（2 s）、`ble_media`（2 s） |
| `main/buttons.c` | 三键读取、boot 手势窗口 | esp_driver_gpio | 63 | `app_task`、`ble_media_boot_hold_yes` |
| `main/ble_media.c` | BLE HID 设备 + 媒体遥控主循环 | bt, esp_hid | 222 | `app_main`（boot 手势后不返回） |
| `main/esp_hid_gap.c` | ESP-HID 官方 GAP/GATTS 样板（GAP 注册、安全参数、广播） | bt, esp_hid | 1141 | `ble_media` |
| `common/vk_protocol.c` | 组包/解包、时间换算、RGB565、OSD 清洗 | 无（纯 C） | 111 | `radio`、`app_main` |
| `common/vk_keys.c` | 3 采样去抖 + Yes+No 2.5 s 组合键 | 无 | 70 | `app_task`、`ble_media` |
| `common/vk_idle.c` | 熄屏计时状态机 | 无 | 61 | `app_main` |
| `common/vk_ui.c` | 160×80 手绘 UI（时钟/宠物/电量/pip/OSD） | 无 | 521 | `lcd_show` |
| `common/vk_hid.c` | 按键 → HID 报告映射（默认 RCtrl+RGUI / Enter / Backspace） | 无 | 73 | 本工程**未调用**（备用给 USB/接收端路径） |
| `common/vk_battery.c` | 分压还原 + 电压 → 百分比 | 无 | 23 | `battery_hw` |

**最易忽略的细节**：`esp_hid_gap.c` 有 1141 行，但本工程只用到其中「BLE HID device 的 GAP/GATTS 初始化」一条路径，其余是官方样板里的冗余分支——读代码时不要被它的体量吓到。

---

## 8. 端到端主链路时序（说话一次）

| 时刻 | 事件 | 代码位置 |
|---|---|---|
| t=0 | 按下 Voice（GPIO0 拉低） | `buttons_raw_mask()` |
| +40–60 ms | 3 次一致性采样通过，产出 `VK_EV_VOICE_DOWN` | `vk_keys_feed()` |
| +60 ms | `s_talking=true`；eco 下强制唤醒 RF；麦克风上电；发 KEY DOWN（3 次重试） | `handle_events()` → `radio_modem_boost()` / `mic_set_streaming()` / `send_key()` |
| +140 ms 起 | 麦克风 80 ms 稳定 + 丢 4 帧后开始出音频，每 7.5 ms 一包 AUDIO(240 B) | `mic_task` → `on_mic_frame` → `radio_send_audio` |
| 全程 | 心跳每 400 ms（eco 900 ms）照发，flags 带 `VK_STAT_TALKING` | `app_task` 循环 |
| 松手 | `VK_EV_VOICE_UP`：关麦克风 → 等 TX 空闲（≤30 ms）→ 8 ms → 连发 3 次 KEY UP | `handle_events()` |
| 松手 +~60 ms | 状态回 IDLE，屏显时钟/宠物；接收端靠 KEY UP 或心跳 flags 清掉语音态 | `make_ui()` |
| 全程每 20 ms | `make_ui()` → `lcd_show()`，`memcmp` 判定无变化即不刷屏 | `app_main` / `lcd_show()` |

> LCD 全帧 160×80×2 = 25 600 B，@26 MHz SPI ≈ **7.9 ms（估算）**，因此脏检查是这块屏的关键省电手段。

---

## 9. 设计取舍与可改进点

| 观察 | 说明 |
|---|---|
| 单任务驱动一切 | 无锁、逻辑集中、易读；代价是 20 ms 粒度与所有 IO 顺序耦合 |
| 用重发对抗丢包 | 简单有效（KEY UP 8 次 + 3 次），但没有 ACK/seq 去重，极端情况下仍会卡修饰键 |
| 音频直通无缓冲 | 延迟最低；抖动/丢包直接体现为断续，无 PLC |
| 时间只在接收到时更新 | 刻意不信任 NVS 里的旧时间，避免断电后显示假时钟——但没时间时只有宠物动画，无「未同步」提示 |
| eco 模式很实在 | connectionless wake 400/160 ms + PTT 强唤醒，把空闲 RX 占空比压到 ~40% |
| 缺看门狗 | 建议给 `app_task` 加 TWDT，避免 WiFi/蓝牙栈卡死后整机假死 |
| 协议无加密 | 同信道可注入；若产品化建议至少加 seq 校验 + 轻量 MAC |

---

*本文由源码通读 + 三省六部（工部/兵部/户部/礼部/刑部/吏部）分表复核产出；六部原表已合并去重，两处事实（NVS 双 namespace、STATUS 包未启用）已按源码纠正。*
