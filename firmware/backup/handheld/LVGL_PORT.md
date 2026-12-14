# LVGL 移植 + 闪屏/黑屏/自动息屏 修复报告

> 目标工程: `firmware/handheld` (`vibe_handheld`, ESP32-S3-N8R2: 8MB flash / 2MB PSRAM 硬件、当前 `CONFIG_SPIRAM` 关闭, 双核 240MHz)
> LVGL 来源: `E:/myproject/Zcode/ESP32_MO/lib/lvgl-9.6` (LVGL 9.6.0, 同一份源码树)
> 构建基线: ESP-IDF v6.0.1, `idf.py -B build-linux build` 通过, 0 warning

---

## 1. 结论先行

| 问题 | 根因 | 修复 |
|---|---|---|
| 屏幕乱闪 | 每次模型变化都整屏重绘 (80 次 SPI 事务), 且充电 blink 400ms / 宠物动画 500ms 持续触发全帧刷新; 刷屏与控制循环同任务 | LVGL 局部刷新 + 双缓冲; 视图按字段 diff 只失效脏区域 |
| 间歇黑屏 | 息屏只关背光, 但 duty 与 blank 共用一个变量, 主机下发 duty=0 后"唤醒"恢复成 0; 超时值被绕过 API 直接改写且不持久化 | `backlight.c` 把 duty / blank 分开; `idle_monitor` 统一管理超时与 eco 覆盖, 超时持久化到 NVS |
| 息屏后唤醒闪一下 | 先开背光再整屏重绘 | UI 任务: 息屏先灭灯再停渲染; 唤醒先 `lv_refr_now()` 再开灯 |
| 自动息屏不按设定 | `s_idle.timeout_ms` 在 `apply_eco_radio()` 和主机包里被直接赋值, 重启回 20s; 主机 OSD/心跳不算活动 | 独立的息屏任务 + 明确的 `idle_set_*` 接口 + NVS 持久化; 主机指令与 OSD 计为活动 |

---

## 2. LVGL 移植

### 2.1 拷了什么

```
handheld/components/lvgl/
├── include/           # LVGL 公共头 (原样)
├── src/               # LVGL 9.6 源码 (原样, 400+ .c)
├── lvgl.h lvgl_private.h lv_version.h LICENCE.txt lv_conf_template.h
├── lv_conf.h          # 本工程配置 (由模板最小改动而来)
└── CMakeLists.txt     # 新增: 把 vendored LVGL 编成 IDF 组件
```

`lib/lvgl-9.6` 里只有旧的 `lvgl.mk`, IDF 6 的 CMake 看不见它, 所以 `CMakeLists.txt` 是新写的
(`file(GLOB_RECURSE src/*.c)` + `LV_CONF_INCLUDE_SIMPLE`)。

### 2.2 `lv_conf.h` 相对模板的**全部**改动

1. `#if 0` → `#if 1` (启用配置)
2. `LV_USE_STDLIB_MALLOC`: `LV_STDLIB_BUILTIN` → `LV_STDLIB_CLIB` (用 IDF 堆, 不占固定 64KB 池)
3. `LV_DEF_REFR_PERIOD`: 33 → 16
4. 打开 `LV_FONT_MONTSERRAT_12/20/24/32` (默认已有 14)
5. 颜色格式保持模板默认 `LV_COLOR_FORMAT_RGB565` (ST7735 原生)

### 2.3 与 ESP32_MO 的差异 (为什么没有照搬)

| 项 | ESP32_MO | 本工程 | 原因 |
|---|---|---|---|
| 内存后端 | `LV_STDLIB_CUSTOM` + PSRAM/内部 RAM 分流 | `LV_STDLIB_CLIB` | 本板 `CONFIG_SPIRAM` 未启用, 无 PSRAM 可用; UI 对象很少 |
| 字体 | FreeType 运行时渲染 OT-Font | 内置 Montserrat | UI 全是 ASCII, 没必要背 FreeType |
| 显示 | 400x300 三色墨水屏, 10 行条带 | 160x80 ST7735, 20 行双缓冲 | 屏与驱动完全不同 |
| LVGL 任务 | 显示任务 Core1 prio1 | UI 任务 Core1 prio3 | 与后台控制任务 (Core0 prio5) 解耦 |

---

## 3. 新架构: 前端 / 后台 / 服务

```
                    ┌──────────────── Core 0 ────────────────┐
按键 ─┐             │  app_core (prio 5)                     │
电量 ─┼─ 驱动 ─────▶ │   · 去抖/组合键 → ESP-NOW KEY            │
麦克风┘             │   · 心跳 / 配对 / 链路状态机             │
                    │   · RX 队列 (WiFi 回调只入队)           │
                    └───────┬───────────────────┬────────────┘
                            │ ui_task_post_model│ idle_note_activity / idle_set_*
                            ▼ (覆盖式邮箱)       ▼
                    ┌──────────────── Core 1 ─────────────────┐
                    │  ui_task (prio 3)      idle_task (prio 2)│
                    │   LVGL 定时器            vk_idle 判定   │
                    │   ui_view 控件树         超时/eco/唤醒   │
                    │   lcd flush (SPI)  ◀── backlight (LEDC)  │
                    └────────────────────────────────────────┘
```

* **后台** (`main/backend/`): `app_core.c` 状态机 + `app_settings.c` NVS。
  不 include 任何 LVGL/LCD 头文件。
* **前台** (`main/frontend/`): `ui_task.c` 是唯一调用 LVGL 的任务;
  `ui_view.c` 是模型→控件的纯映射。
* **服务** (`main/services/`): `backlight.c` (唯一的 LEDC 使用者)、
  `idle_monitor.c` (独立的息屏任务, 复用 `components/common` 的 `vk_idle` 纯逻辑)。

### 3.1 跨层契约

* 后台 → 前台: `vk_ui_model_t` 覆盖式邮箱 (`ui_task_post_model`), 前台只保留最新一帧。
* 息屏 → 前台: `ui_task_set_blanked(bool)`, 只改状态位并发任务通知。
* 前台 → 硬件: `lcd.c` 的 flush 回调 (唯一 SPI 写屏者) + `backlight.c`。
* **LVGL 不做线程安全包装** (`LV_OS_NONE`), 因为只有 `ui_task` 一个任务碰它。

### 3.2 双核分配

| 任务 | 核 | 优先级 | 栈 |
|---|---|---|---|
| `app` (后台状态机) | 0 | 5 | 6144 |
| `mic` (音频采集) | 不绑定 (IDF 默认) | 6 | 4096 |
| `ui` (LVGL + SPI) | 1 | 3 | 8192 |
| `idle` (息屏监控) | 1 | 2 | 3072 |

WiFi/Bluedroid 协议栈在 Core 0, 所以把调用 `esp_now_send` 的后台任务也放在 Core 0,
避免跨核争用; 显示与息屏放 Core 1, 互不抢占。

---

## 4. 闪屏 / 黑屏 / 息屏的具体修复

### 4.1 显示路径 (`lcd.c`)

* 旧: `lcd_flush()` 每次都 `lcd_window(0,0,159,79)` + 80 次逐行 `spi_device_polling_transmit`,
  在 20ms 控制循环里同步执行 (约 9–15ms), 期间按键/心跳/音频都被拖住;
  面板在扫描的同时被整屏改写 → 撕裂/闪。
* 新: LVGL `LV_DISPLAY_RENDER_MODE_PARTIAL` + 两块 160×20 缓冲,
  flush 只发脏矩形 (单次事务 ≤6.4KB ≈2ms), 且只在 UI 任务里执行。
* 字节序仍在 flush 里做 (LVGL 小端 RGB565 → ST7735 MSB first), 不依赖 LVGL 私有 API。

### 4.2 视图路径 (`ui_view.c`)

* 旧: `memcmp` 整个模型 → 任何字段变化都全屏重绘; `blink` 每 400ms、`anim` 每 500ms 必变。
* 新: 分字段 diff (`battery` / `link` / `time` / `center`), 只有对应控件被改;
  文字用 `strcmp` 先比较, 隐藏/显示也先查标志位再调用 setter。

### 4.3 息屏 (`idle_monitor.c`)

* 独立任务 (50ms tick, 也可被活动事件立即唤醒), 判定逻辑用 `portMUX` 保护,
  可从按键任务和 WiFi 回调安全调用 `idle_note_activity()`。
* 用户设定 (`enabled` / `timeout_ms`) 与 eco 覆盖分开:
  eco 打开时强制 10s, 关闭后恢复用户值, 不再互相覆盖。
* 超时持久化到 NVS (`vk/idlet`), 重启后仍按设定执行。
* 主机 `IDLE_BLANK` / `BACKLIGHT` / `OSD` 指令都算活动。
* 息屏时 UI 任务停止渲染 (不写 SPI), 唤醒时先重绘再开背光。

### 4.4 背光 (`backlight.c`)

`duty` (用户亮度) 与 `blank` (息屏) 分离, 有效亮度 = `blank ? 0 : duty`。
这样"息屏 → 主机改亮度 → 唤醒"任意交错都不会把屏幕永久留在黑屏。

### 4.5 后台回调治理 (`app_core.c`)

ESP-NOW 接收回调 (WiFi 任务上下文) 不再做重活:
* 时间类 (心跳): 只写 `volatile` 时间戳 + 序号, 由后台任务成对读取后应用;
* 控制类 (配对/背光/息屏/eco/OSD): 打包进 8 深队列, 后台任务串行处理。

旧实现直接在回调里 `nvs_commit`、改背光、改息屏状态、调 `esp_wifi_set_ps` /
`esp_now_add_peer`, 既有阻塞协议栈的风险, 也有多任务竞态。

---

## 5. 文件清单

| 文件 | 状态 | 说明 |
|---|---|---|
| `components/lvgl/**` | 新增 | 移植的 LVGL 9.6 + 本工程 `lv_conf.h` + `CMakeLists.txt` |
| `main/app_main.c` | 重写 | 只做装配 (140 行 → 60 行) |
| `main/lcd.c/.h` | 重写 | 面板驱动 + LVGL flush, 去掉帧缓冲/背光 |
| `main/backend/app_core.c/.h` | 新增 | 后台状态机 (原 app_main 的业务逻辑) |
| `main/backend/app_settings.c/.h` | 新增 | NVS 读写 |
| `main/frontend/ui_task.c/.h` | 新增 | LVGL 任务 |
| `main/frontend/ui_view.c/.h` | 新增 | 控件树 |
| `main/frontend/vk_pup_sprite.inc` | 新增 | 宠物精灵 (与 common 同源的数据副本) |
| `main/services/backlight.c/.h` | 新增 | 背光服务 |
| `main/services/idle_monitor.c/.h` | 新增 | 息屏任务 |
| `main/ble_media.c` | 修改 | `lcd_show` → `ui_task_post_model`, 按键算活动 |
| `main/CMakeLists.txt` | 修改 | 新增源文件与 include 路径, 依赖 `lvgl` |
| `tools/ui_host/build.sh` + `main.c` | 新增 | 主机侧渲染台 (无需硬件) |

`components/common` **没有改动** (接收端工程仍在用)。

---

## 6. 验证

### 6.1 已做

* `idf.py -B build-linux build` → 成功, 0 warning; 固件 `0x198e80` 字节,
  分区 3MB, 余量 47%。
* 主机渲染台: 把同一份 LVGL + `lv_conf.h` + `ui_view.c` 编成 PC 程序,
  渲染 14 个场景 (`build-ui-host/out/*.png`, 拼版 `contact_sheet.png`)。
  像素分析: 所有场景内容包围盒均在屏内 (x 8–156, y 4–75), 无越界/裁切。

### 6.2 未做 (必须有硬件)

* ST7735 实屏的颜色/偏移/反色 (`LCD_PANEL_VARIANT` 仍是 1);
* SPI 时序、背光 PWM 的实际观感;
* 息屏/唤醒的真机时序与功耗;
* 按键、ESP-NOW、音频链路的回归。

> 闪烁的"根治"在架构上成立 (不再整屏重绘、不再与控制循环同任务),
> 但最终是否肉眼可见改善, 必须上机确认。

---

## 7. 构建 / 回滚

```bash
# 固件
idf.py -B build-linux build
# 主机 UI 渲染台
bash tools/ui_host/build.sh
```

回滚: 旧实现仍完整保存在 `firmware/backup/handheld/`; 或 `git checkout -- main components`
并删除 `components/lvgl`, 即可回到提交前状态。

---

## 8. 三省六部审查与整改

审查结论: 2 阻断 / 6 高 / 9 中 / 多项低。已整改如下:

| 级别 | 问题 | 处理 |
|---|---|---|
| 阻断 | UI 任务没有给 LVGL 接 tick 源 → `lv_tick_get()` 恒 0, 定时器永不到期, 首帧后冻结/黑屏 | `ui_task.c`: `lv_tick_set_cb(xTaskGetTickCount)` + `lv_delay_set_cb(vTaskDelay)`; 并加 `#if configTICK_RATE_HZ != 1000 #error` 编译期断言 |
| 阻断 | 背光先于面板初始化 → 开机白屏约 400ms | `app_main.c`: `backlight_init()` 移到 `lcd_init()` 之后 |
| 高 | `lv_display_create` / `xTaskCreate` 未判返回值 | display 失败 `abort()`; UI 任务失败 `abort()`; 息屏任务失败记日志并继续 |
| 高 | `radio.c`: `s_seq++` 在 `s_tx_sem` 之外 (两任务可能同号); `s_peer` 读无保护 | 序号自增移入锁内; `s_peer/s_have_peer` 用 `portMUX` 快照 (`peer_copy`) |
| 高 | 解配对后未清 `s_last_rx_ms`, "最近收包 ⇒ LINKED" 立刻把状态推回已连接 | 解配对时清零 |
| 中 | 主机重复下发相同配置仍每包写 NVS | 缓存已持久化值, 变化才写 |
| 中 | RX 队列满时丢最新包 (可能丢配对 ACK / OSD 清屏) | 丢最旧、保最新 |
| 中 | mic 任务未绑核 | 绑到 Core1 (媒体核) |
| 中 | 息屏任务 `else-if` 可能丢状态翻转 | 改为两个独立 `if` |
| 中 | eco 直接覆盖用户超时为 10s (用户设 5s 反而变长) | 取 `min(用户值, 10s)` |
| 中 | 底栏颜色永不更新、充电闪电图标丢失 | 底栏与状态点同色; 用 `LV_SYMBOL_CHARGE` 补回 |
| 中 | `ble_media.c` 的 `s_connected` 跨任务可见性 | 改 `volatile bool` |
| 低 | 背光服务未查 LEDC 返回值、getter 无锁 | 加错误日志与互斥 |
| 低 | `lcd.c` 注释称 DMA 而实现是 polling | 注释改为"同步发送, 驱动内部对 DMA 缓冲走 DMA" |
| 低 | `app_settings.c` 魔法数 | 改用 `backlight.h` / `idle_monitor.h` 的默认值宏 |
| 低 | `ARCHITECTURE.md` 已过时 | 文首加"历史版本"提示并指向本文 |

### 明确未改 (附理由)

* **`board.h` 的 `LCD_PANEL_VARIANT = 1`**: 与注释"0=现用正常屏"矛盾, 但它是本次改造前就存在的
  工作区改动, 属于实际屏幕批次问题, 不能靠猜改回。
* **BLE 媒体模式现在也会自动息屏**: 有意为之 (省电), 按键即唤醒。若要保留旧行为,
  在 `ble_media_run()` 里调用 `idle_set_enabled(false)` 即可。
* **链路超时不清 `s_talking`**: 通话状态跟随按键, 松手走正常收尾; 超时强行清会让 UI 与 mic 不一致。
* **UI 任务栈 8192**: 静态信息无法证明余量, 需上机看 `uxTaskGetStackHighWaterMark`。
* **宠物精灵在 common 与 handheld 各有一份**: 仅磁盘重复; 链接期只保留被引用的一份。
* **ESP-NOW 控制包无来源校验/认证**: 协议本身如此 (无加密、无签名), 属既有设计, 不属本次显示修复。

---

## 9. 第二轮复审与整改

复审结论: 9 项整改中 6 项确证修对、2 项只做一半、1 项"文档写了但代码没做"。
另由复审新查出 3 个高等级问题。已全部处理:

| 级别 | 问题 | 处理 |
|---|---|---|
| 高 | `lcd.c` 的 `lv_display_create` 未判空, NULL 直接解引用 (§8 声称已 abort, 实际没做) | `if (s_disp == NULL) { ESP_LOGE; abort(); }` |
| 高 | `on_radio` 对**任意源 MAC** 刷新 `s_last_rx_ms`; 解配对后同信道它机广播仍把状态推回 LINKED (界面假在线、不再重连) | 新增 `from_peer_or_pairing()`: 只接受已配 peer 的包; `PAIR_ACK` 例外 (配对握手本身) |
| 高 | `s_tx_busy` 无超时自愈: 发送完成回调丢失后信号量永不再归还, 之后所有发送 30ms 超时 — 表现为"遥控器突然全无响应" | 新增 `tx_busy_heal()` + `VK_TX_BUSY_TIMEOUT_MS=200`, `radio_tx_ready()` 同步放宽 |
| 高 | `mic.c` i2s 失败无退避 → 失败紧循环占满 Core1, 触发 Task WDT | 建链失败 500ms 退避; 读错误 (`!=ESP_OK && !=ESP_ERR_TIMEOUT`) 停流 + 退避重建 |
| 中 | `radio_set_peer` 先发布 `s_peer` 再 `add_peer`, 窗口期发送拿到未注册 MAC → `ESPNOW_NOT_FOUND` 静默丢包 | 改为先 `add_peer` 再发布 |
| 中 | `app_core.c` / `mic.c` 的 `xTaskCreatePinnedToCore` 未判返回值 (4 处只补了 2 处) | 全部补判; 后台任务/UI 任务失败 abort, mic/息屏失败降级并记日志 |
| 中 | 开机背光先亮、首帧未画 → 白屏/雪花一闪 | `backlight_init()` 改为以"熄"启动; UI 任务首帧 `lv_refr_now()` 完成后再 `backlight_blank(false)` (`s_lit` 标志) |
| 低 | `s_seq` 在失败路径也被消耗, 无回滚 | 保留 (跳号无影响), 在代码里注明"协议不做 seq 连续性校验" |
| 低 | `app_main.c` 头注释仍写"背光→LCD" | 已更新, 并说明背光以熄启动的理由 |

### 复审确认无问题 (不再改动)

* `lv_tick_set_cb` 回调签名与 `LVGL 9.6 lv_tick.h` 一致; `CONFIG_FREERTOS_HZ=1000` 使 1 tick = 1ms;
  `lv_delay_set_cb` 是必要的 (LVGL 默认实现是纯自旋忙等, 会烧满 CPU)。
* 息屏期间丢弃 dirty 不会导致唤醒闪屏: 唤醒由 `blank_changed` 兜底 apply 最新模型。
  首帧点亮原先不判 `s_has_model`, 会先点亮一屏默认控件值, 已在第三轮改为
  `need_first_light = !s_lit && !blanked && has_model`。
* `peer_copy()` 返回 6 字节副本, `esp_now_del_peer()` 之后不存在悬空解引用。
* LVGL 单任务约束成立: `main/` 内 `lv_*` 仅出现在 `lcd.c` 回调与 `frontend/`。
* `portMUX` 临界区内只有 ≤32 字节 memcpy, 相对 INT_WDT (300ms) 安全。
* `tools/ui_host/main.c` 单缓冲不换字节序是**正确**的: 它把像素收进 `uint16_t` 帧缓冲直接出 PPM,
  与固件"交换后发 SPI"是两条不同路径, 不需要交换。

### 仍需上机确认

* `uxTaskGetStackHighWaterMark` 实测 UI 任务 (8192) 余量;
* 息屏/唤醒的真机观感与首帧点亮时序;
* 面板 `LCD_PANEL_VARIANT` 实际批次 (board.h 里 1 与注释"0=现用正常屏"仍矛盾, 属既有改动, 未擅自改回)。

---

## 10. 第三轮终审与整改

终审结论: 无阻断项; 布局与文档一致性基本通过; 仍有 1 中高 / 2 中 / 1 低。

| 级别 | 问题 | 处理 |
|---|---|---|
| 中高 | `from_peer_or_pairing()` 对 `PAIR_ACK` 无条件放行: 已配对后陌生设备一条 ACK 就能覆盖 peer (被重新配对) | 已配对时必须 `radio_peer_matches(mac)` |
| 中 | 未配对时放行一切包 → 陌生包刷新 `s_last_rx_ms` → 状态机误判 LINKED 并停止 `pair_req` 探测 | 未配对只认 `PAIR_ACK` |
| 中 | `need_first_light` 未判 `has_model`: UI 任务先启动、开机模型后投递, 会先点亮一屏默认控件值数百毫秒 | 加 `&& has_model` |
| 低 | `mic.c` i2s enable 失败后未显式 disable, 下次 enable 可能长期 `ESP_ERR_INVALID_STATE` | 失败路径补 `i2s_channel_disable()` |

### 可接受风险 (明确记录, 不再改)

* **`tx_busy_heal` 与迟到的 `on_send` 回调可叠加出两个并发发送方**。
  ESP-NOW 的完成回调不带事务标识, 没有代数 (epoch) 能真正区分"迟到回调"与"新事务回调";
  二值信号量封顶, 最坏结果是 `ESP_ERR_ESPNOW_NO_MEM` 丢一包, 无死锁、无内存安全问题
  (`esp_now_send` 同步拷贝缓冲区)。触发还要求回调迟到 >200ms。
* **Core1 上 mic(6) / ui(3) / idle(2)**: `CONFIG_TASK_WDT_PANIC` 未开启, TWDT 只打日志不重启;
  说话期间 UI 最坏被抢占约 200ms (4×50ms 丢弃帧)。
* **副标题下伸笔画** ("away" 的 y、"phone" 的 p) 最低到 y=73, 与状态条 y=74 之间为 0 空白行,
  贴边但不重叠。
