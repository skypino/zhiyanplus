# 深度睡眠 + ULP-RISC-V 电池监测

> 目标工程: `firmware/handheld` (`vibe_handheld`, ESP32-S3-N8R2: 8MB flash / 无 PSRAM, 双核 240MHz)
> 依据: `main/power/sleep_manager.c/.h`、`main/power/power_state.c/.h`、`main/ulp/main.c`、
> `main/battery_hw.c`、`main/app_main.c`、`main/CMakeLists.txt`、`sdkconfig.defaults`、
> `main/board.h`、`main/services/idle_monitor.c/.h`
> 本文只描述**代码里已经存在的行为**。必须上机才能确认的结论一律标注「待上机确认」。
> 文中的电流数值来自 `sleep_manager.h` / `ulp/main.c` 的设计估算, 不是实测值。

---

## 1. 为什么做: 功耗阶梯

| 档位 | 状态 | 电流量级 | 谁在耗电 | 相对位次 |
|---|---|---|---|---|
| L1 | 正常工作 | ~80–120 mA | WiFi/ESP-NOW 常开 + 屏幕 + 背光 + mic | 基线 |
| L2 | 息屏 | ~40–60 mA | 背光关、屏幕不刷, **RF 仍在** | 只降约 2× |
| L3 | eco 省电 | ~20–30 mA | RF 占空比唤醒 (`CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE`) | 约 L1 的 1/4 |
| L4 | 深度睡眠 | ~20–40 uA | 只剩 ULP-RISC-V + RTC 域 | 约 L1 的 1/2000–1/5000 |

* L1→L2→L3 都是**同一量级内的微调** (mA 到 mA); 只有 L4 把消耗压到 **uA 级**, 与 L3 相差约 500–1500×。
* 所以本模块的收益在「息屏之后真的睡下去」, 不在「息屏」。之前缺的就是这一步。
* 代价 (必须付): 睡下后主核断电 —— `static`、堆、LVGL 控件树全部消失, 唤醒等于重启 (见 §7); 且电池若没人监测, 用户拿起设备看到的是睡前旧电量、低电量报警失效 → 需要 ULP 继续采 (见 §3)。

---

## 2. 状态机

### 2.1 时序流程图

```
  用户操作 (按键 / 主机包 / OSD) → idle_note_activity() 清零计时
       │
       ▼ 无动作 ≥ 有效超时 (用户设定, 默认 IDLE_TIMEOUT_MS_DEFAULT=20s;
       │                    eco 下取 min(用户值, IDLE_TIMEOUT_MS_ECO=10s))
  阶段1  正常工作   L1 ~80–120mA   idle 任务 50ms tick 判 blanked
       │
       ▼ 连续 blanked ≥ SLEEP_AFTER_BLANK_MS (15s)
       │ power_task 每 POWER_POLL_MS (500ms) 轮询一次
  阶段2  息屏       L2 ~40–60mA    UI 停渲染 + backlight_blank(true)
       │
       ▼
  阶段3  深度睡眠   L4 ~20–40uA    主核断电; ULP 每 ULP_SAMPLE_PERIOD_US
       │                          (60s) 采一次电池; ext1 挂按键掩码
       ├──── ext1: 任一唤醒键被拉到低电平 ────┐
       └──── ULP : battery_mv < 3400mV ───────┤
                                              ▼
  阶段4  唤醒 == 冷启动 + 三件额外的事 (§7)
       │
       ▼
  阶段5  重新连上   ESP-NOW: app_core 重新配对/心跳
                    BLE    : ble_media_run() 重新广播等重连
```

阶段2 → 阶段1 由任意活动触发, 走 `idle_monitor` 的 `s_wake_pending` 通路;
阶段3 之后**没有**回阶段1 的边 —— 唤醒永远从阶段4 重新开始。

### 2.2 可配时间参数

| 宏 | 默认值 | 定义位置 | 作用 | 调大的后果 |
|---|---|---|---|---|
| `SLEEP_AFTER_BLANK_MS` | `15000u` (15s) | `power/sleep_manager.h` | 息屏后**再等多久**才睡 | 唤醒更快, 但空耗 mA 级电流 |
| `ULP_SAMPLE_PERIOD_US` | `60 * 1000 * 1000` (60s) | `power/sleep_manager.h` | ULP 采样周期 (`ulp_set_wakeup_period`) | 更省电, 低电量发现更迟 |
| `POWER_POLL_MS` | `500` | `sleep_manager.c` 内部 | `power_task` 轮询间隔 | 入睡判定变粗, 最大滞后 ≈ 该值 |
| `IDLE_TIMEOUT_MS_DEFAULT` / `IDLE_TIMEOUT_MS_ECO` | `20000u` / `10000u` | `services/idle_monitor.h` | 息屏超时默认值 (实际取 `settings_load_idle_timeout_ms()`) / eco 下的超时上限 (不覆盖更短的用户值) | — |

* 「最后一次操作」到「睡着」≈ 有效 idle 超时 + `SLEEP_AFTER_BLANK_MS` + 最多 500ms, 默认约 **35s**。
* `SLEEP_AFTER_BLANK_MS` 不能为 0: 息屏即睡会让用户来不及看清屏幕就重启。关键宏用 `#ifndef` 包裹, 可 `-D` 编译期覆盖。

---

## 3. ULP-RISC-V 为什么能监测电池

### 3.1 深睡时谁还有电

| 域 | 深睡状态 | 说明 |
|---|---|---|
| 主核 (CPU) + WiFi/BLE 基带 | **断电** | 代码、堆、LVGL 全丢; 唤醒后 RF 需重新初始化并重连 |
| ULP-RISC-V 协处理器 | 供电 | 独立小核, 程序放 RTC_SLOW_MEM |
| RTC 域 (RTC timer / RTC_SLOW_MEM / RTC IO) | 供电 | 采样节拍与共享变量靠它 |

合计约 **20uA** (`ulp/main.c`、`sdkconfig.defaults` 注释的设计值, 待上机确认)。注意 `sleep_manager.c` 显式保持 RTC_PERIPH 常供电 (否则 SAR ADC 配置丢失), 实测深睡电流会高于这个纯估算值。

### 3.2 ULP 每轮做什么

1. RTC timer 按 `ULP_SAMPLE_PERIOD_US` (60s) 唤醒 ULP —— ULP 自己**不维护**定时器。
2. 读一次 ADC: `ulp_riscv_adc_read_channel(1, 2)` → **ADC1 通道 2 = GPIO3 = `PIN_BAT_SENSE`**。
3. 把结果写进 RTC_SLOW_MEM 共享变量。
4. `battery_mv < ULP_VBAT_LOW_MV` (3400mV) 且此前未报警 → `ulp_riscv_wakeup_main_processor()` 叫醒主核 (只叫一次)。
5. 直接 `return 0` —— **不自己调** `ulp_riscv_halt()`: 启动代码 (`ulp_core/start.S`) 在 `main` 返回后收尾; ADC 读取失败时同样只 `last_status=1` + `return 0`。下一轮的周期唤醒由主核配的 `ulp_set_wakeup_period` 维持。

### 3.3 共享变量 (RTC_SLOW_MEM)

ULP 侧声明, 主核通过生成的 `ulp_main.h` 访问; `esp32ulp_mapgen.py` **自动加 `ulp_` 前缀**
(见 `main/CMakeLists.txt` 注释), 所以 `battery_mv` → `ulp_battery_mv`。只能放简单整型 —— 不要放指针 / 结构体 / 浮点。

| ULP 侧 | 主核侧 | 含义 |
|---|---|---|
| `battery_raw` | `ulp_battery_raw` | 最近一次 ADC 原始值 0..4095 |
| `battery_mv` | `ulp_battery_mv` | 还原后的电池电压 (mV) |
| `sample_count` | `ulp_sample_count` | 累计采样次数; `==0` 表示 ULP 从未跑过 |
| `low_batt` | `ulp_low_batt` | 1 = 电压低于 3400mV |
| `last_status` | `ulp_last_status` | 0 正常, 1 ADC 读取失败 |

### 3.4 换算与溢出

```
sense_mv   = raw * 3100 / 4095                // ADC_ATTEN_DB_12 满量程 ~3100mV, 12bit
battery_mv = sense_mv * 1330 / 330            // 分压 1M / 330k → (1000+330)/330
```

不能写成 `raw * 3100 * 1330 / 4095`: `4095 × 3100 × 1330 ≈ 1.7e10` 溢出 `uint32`。
ULP 侧先除再乘, 中间值 `3100 × 1330 = 4.1e6`, 安全。ULP 侧**不跑** `adc_cali` 曲线拟合
(主核 `battery_hw.c` 才有), 两边读数存在系统偏差, 一致性待上机确认。

---

## 4. ADC 交接

ADC 同一时刻只能有一个持有者。主核的 `oneshot` 单元不销毁, `ulp_adc_init()` 就拿不到 ADC,
ULP 采样会一直失败 (`last_status = 1`)。所以是**抢占式交接**:

```
                    入睡前                                    唤醒后
 ── battery_hw_ulp_prepare() ─────────      ── battery_hw_ulp_reclaim() ──────────
 1. 运行期校验通道号 (不一致→ESP_ERR_INVALID_STATE)    1. ulp_adc_deinit()  ← 只释放
 2. adc_oneshot_del_unit(s_adc)                        2. 重建由调用方做 (app_main 紧随
 3. adc_cali_delete_scheme_curve_fitting()                battery_hw_init()), reclaim 不重建
 4. ulp_adc_init(ADC_ULP_MODE_RISCV); 失败 → 内部 battery_hw_init() 回滚 + 返回 err
之后 sleep_manager 依次: esp_sleep_enable_ulp_wakeup()
 → esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON)
 → ulp_riscv_load_binary(ulp_main_bin_start, bin_len)    ← 必须自己 load
 → ulp_set_wakeup_period(0, ULP_SAMPLE_PERIOD_US) → ulp_riscv_run() → esp_deep_sleep_start()
```

* **交接失败不阻塞睡眠**: `battery_hw_ulp_prepare()` 返回非 `ESP_OK` 时 `sleep_manager.c` 打
  `ULP ADC unavailable — sleep without battery monitoring` 后**仍然睡**, 只是这觉没电池监测, 唤醒源只剩按键。
* **通道一致性是运行期校验, 不是编译期**: `battery_hw.c` 用 `ULP_BAT_CHANNEL_EXPECTED=2` / `ULP_BAT_UNIT_EXPECTED=1`
  与 `adc_oneshot_io_to_channel()` 结果比对, 不一致直接报错并打印两边通道号 (`ulp/main.c` 注释说的「编译期断言」就是它)。
* **RTC_PERIPH 必须保持供电**: SAR ADC 的配置寄存器在 RTC_PERIPH 域, 睡时掉电则 ULP 读到全 0; 代价是深睡电流略高于纯估算值。
* **`ulp_riscv_run()` 不会加载二进制** (它只是 `ulp_riscv_config_and_run()` 的包装), 少 `load_binary` 这一步 ULP 会跑一段空内存, 永远不出结果。
* 改 `board.h` 的 `PIN_BAT_SENSE` 或 `ulp/main.c` 的 `ULP_BAT_ADC_CHANNEL` 任一处必须同步改另一处; `s_unit` 是 `adc_unit_t` 枚举 (ADC1 = 0), 日志/校验里的「ADC 编号」都写成 `s_unit + 1`。

---

## 5. 唤醒源

| 唤醒源 | 配置 | 触发条件 | 位图位 |
|---|---|---|---|
| 按键 (ext1) | `esp_sleep_enable_ext1_wakeup_io(mask, ESP_EXT1_WAKEUP_ANY_LOW)` | 任一被列入的键**低电平** | `BIT(ESP_SLEEP_WAKEUP_EXT1)` |
| 低电量 | `esp_sleep_enable_ulp_wakeup()` + ULP 内 `ulp_riscv_wakeup_main_processor()` | `battery_mv < 3400mV` 且 `low_batt == 0` | `BIT(ESP_SLEEP_WAKEUP_ULP)` |
| 上电 / 复位 / 烧录 | — | — | `causes == 0` |

* 用 **ext1** 而不是 `gpio_wakeup_*`: 后者只对 light sleep 有效, 深睡不生效。
* IDF 6 的 `esp_sleep_get_wakeup_causes()` 返回**位图**, 多源同时触发不互相覆盖; `power_wake_causes()` 首次读取即缓存
  (`capture_cause_once()`), `power_woke_from_sleep()` 判 `!= 0`, `power_woke_on_low_battery()` 判 `& BIT(ULP)`; 取原因必须最早, 之后别的组件碰 sleep API 可能重置它。

### 5.1 ⚠️ GPIO0 是 strapping 脚

| 项 | 值 |
|---|---|
| `PIN_BTN_VOICE` / `PIN_BTN_YES` / `PIN_BTN_NO` | `GPIO_NUM_0` (语音) / `GPIO_NUM_10` (Yes) / `GPIO_NUM_9` (No) |
| `SLEEP_WAKE_ON_VOICE_KEY` | `0` (**默认关闭, Voice 不作唤醒源**) |
| 实际唤醒掩码 | `BIT(9) \| BIT(10)` (仅 Yes / No) |

**问题**: GPIO0 是 ESP32-S3 的 strapping 脚。深睡唤醒时若它仍被按住 (低电平), ROM 会在我们的代码
跑起来之前把它采样成「进入下载模式」, 表现为**按 Voice 键唤醒后设备不启动 / 看起来死机**。
这个采样发生在 ROM 里, 软件无法补救。

**结论: 默认关闭 (`SLEEP_WAKE_ON_VOICE_KEY=0`)**。

* 深睡唤醒只认 **Yes(GPIO10) / No(GPIO9)** 两个键。
* Voice(GPIO0) **不会**把设备从深睡叫醒 —— 这是有意的, 不是 bug。
* Voice 键在**运行状态**下功能完全不受影响: 语音对讲、BLE 媒体遥控都照旧,
  它的 GPIO `GPIO_PULLUP_ENABLE` 与按键轮询 (`vk_keys_feed`) 也没有改动。
* 用户按下 Voice 发现没反应时, 按一下 Yes 或 No 即可唤醒。

**如需改成三键唤醒**: 在 `sleep_manager.h` 里把 `SLEEP_WAKE_ON_VOICE_KEY` 改成 `1`,
或在 `main/CMakeLists.txt` 里加
`target_compile_definitions(${COMPONENT_LIB} PRIVATE SLEEP_WAKE_ON_VOICE_KEY=1)`。
前提是板上有 GPIO0 外部上拉, 且约定「点按」唤醒。

**另一个坑 (低电平唤醒的上拉)**: 一旦入睡前把 `RTC_PERIPH` 保持供电 (ULP ADC 需要),
ext1 会把唤醒脚切到 RTC 功能, 而 `buttons.c` 配的 `GPIO_PULLUP_ENABLE` 属于**数字域**, 切换后失效。
所以 `power_enter_deep_sleep()` 在睡前显式对三个键调用
`rtc_gpio_pullup_en()` + `rtc_gpio_pulldown_dis()`。
即便如此, IDF 仍建议低电平唤醒加**外部上拉**; 内部 RTC 上拉约 45kΩ±40%, 若上机发现
「自己醒来」或「按键唤不醒」, 硬件上给三个键各加 100k 上拉到 3V3。

### 5.2 低电量唤醒的完整闭环

| 环节 | 代码位置 | 行为 |
|---|---|---|
| ULP 决定叫醒主核 | `ulp/main.c` | `battery_mv < 3400` **且** `low_batt == 0` 时才 `ulp_riscv_wakeup_main_processor()` |
| 主核判断是不是低电唤醒 | `app_main.c` | 读 `battery_hw_ulp_last(..., &low)`, **用 ULP 自己的 `low_batt` 位**, 不拿 mV 重比阈值 |
| 报警 | `app_main.c` | OSD 模式显示 `LOW BAT`, 同时 `low_wake_count++` (上限 8 次/周期) |
| **故意不清标记** | `app_main.c` | 不清 `ulp_low_batt` —— 这就是天然冷却: 报过一次后 ULP 不再叫醒, 避免唤醒风暴 |
| 重新武装 | `app_core.c` | 每 2s 采样, 电压 `>= 3450mV` 时 `battery_hw_ulp_clear_low()` 并把 `low_wake_count` 归零 |

即: **一次低电量事件只唤醒一次**, 电量恢复后自动重新武装。

---

---

## 6. 状态保存

### 6.1 为什么用 `RTC_DATA_ATTR` 而不是 NVS

| 维度 | `RTC_DATA_ATTR` (RTC_SLOW_MEM) | NVS (flash) |
|---|---|---|
| 写入 / 访问 | 普通 RAM 写, 零成本, 直接读写结构体指针 | 擦整页, 数十 ms, 需 key/blob API |
| 寿命 | 无磨损 | 有擦写次数上限; 每小时进出睡眠几十次会放大磨损 |
| 深睡保持 | 是 (RTC 域持续供电) | 是 (但需 flash 供电与驱动) |
| 掉电 (换电池) | **丢** | 不丢 |

状态量小、变化频繁、丢了只是回默认 → 选 RTC_SLOW_MEM; `power_state.c` 把它集中成一个变量, 避免各处散落 `RTC_DATA_ATTR` 之后没人说得清谁在改。

代价用 magic 兜底: `POWER_RTC_MAGIC = 0x564B5053` (`'VKPS'`)。换电池 / 长按复位 → 随机值或零 → magic 不匹配 →
`power_state()` 逐字段重建干净状态并打印 `cold state init`; `power_state_valid()` 暴露同一判断 (目前无调用者)。

### 6.2 `power_rtc_state_t` 字段

| 字段 | 类型 | 含义 | 谁写 |
|---|---|---|---|
| `magic` | `uint32_t` | `== POWER_RTC_MAGIC` 才认为内容有效 | `power_state()` 初始化 |
| `mode` | `uint8_t` | `POWER_MODE_ESPNOW`(0) / `POWER_MODE_BLE`(1) | `power_state_set_mode()` (开机 Yes 长按 1.5s 进 BLE) |
| `low_warned` | `uint8_t` | 「本次电量周期内已提示过低电量」 | **只在初始化置 0, 无读写方 (预留未接线)** |
| `battery_pct` | `uint16_t` | 睡前最后一次可信电量, `vk_battery_percent(ulp_battery_mv)` 换算 | `power_enter_deep_sleep()`; 仅当 `ulp_sample_count>0 && ulp_battery_mv>=2500` |
| `sleep_count` | `uint32_t` | 累计睡眠次数 (调试) | `power_enter_deep_sleep()` 入口 `++` |
| `wake_count` | `uint32_t` | 累计唤醒次数 (调试) | `app_main.c` 的 `woke` 分支 `++` |

* 只有 RTC_SLOW_MEM 里的东西活得过深睡; 普通 `static`、堆对象、LVGL 控件树**全部消失**。
* `battery_pct` 的 `>= 2500` 下限与 `battery_hw.c` 的 `VBAT_PLAUSIBLE_MIN_MV` 同源: 分压脚悬空读数约 50mV, 不能当真值。
* 给结构体加字段要注意: 老固件留下的 RTC 内容 magic 仍匹配, 但布局已变 → 升级后建议断电或长按复位一次, 或改 magic 值。

---

## 7. 唤醒后恢复

从深睡唤醒 ≈ **一次重新启动**, 所以唤醒路径 = 冷启动路径 + 三件额外的事:

| # | 额外的事 | 代码位置 | 不做会怎样 |
|---|---|---|---|
| ① | 收回 ADC | `battery_hw_ulp_reclaim()` | `battery_hw_read()` 全读 0, 电量显示为空 |
| ② | 恢复上次通道 | `power_state_get_mode()==POWER_MODE_BLE` → `ble_media_run()` | 上次在 BLE 模式的用户唤醒后掉回 ESP-NOW, 找不到设备 |
| ③ | 低电量先弹告警 | `vk_ui_model_t` + `VK_UI_OSD` + `"LOW BAT"` + clay 红 `0xE86C5C` | 用户不知道为什么设备自己亮了 |

### 7.1 启动顺序 (app_main)

```
nvs_flash_init
  → power_woke_from_sleep() / power_wake_causes()     ← 必须尽早 (位图)
  → [woke] rtc->wake_count++, battery_hw_ulp_reclaim(), 读 ulp_battery_mv 判 low
  → buttons_init → battery_hw_init   (GPIO3 是 strapping, 必须在 LCD 之前; 也是 ADC 重建点)
  → lcd_init → backlight_init(以"熄"启动) → ui_task_start → idle_monitor_start
  → [woke && low] post OSD "LOW BAT"
  → 算 want_ble: [!woke] Yes 长按 1.5s  |  [woke] mode==POWER_MODE_BLE  → set_mode(BLE)
  → power_service_start()          ← 必须在 ble_media_run() 之前, 否则 BLE 通道永不入睡
  → [want_ble] ble_media_run() (不返回); 否则 app_core_start()
```

* **唤醒后不判开机手势** (`ble_media_boot_hold_yes(1500)`): 唤醒本身就是按键触发, 再要求长按 1.5s 会让每次唤醒多按一下。低电量唤醒时也**不清** `ulp_low_batt`, 由电压本身决定 (副作用见 §5.2)。
* **ADC 分工**: `battery_hw_ulp_reclaim()` 只释放 (不重建), 紧随其后的 `battery_hw_init()` 负责重建 —— 刻意分开,
  否则「reclaim + init」会变成 `adc_oneshot_new_unit` 连建两次 (泄漏, 且可能返回 `ESP_ERR_INVALID_STATE`)。
* **通道判决顺序不能反**: `want_ble` 统一算出后先 `power_service_start()`, 再 `ble_media_run()`。反之 BLE 通道
  永远进不了深睡 (`ble_media_run()` 不返回); `power_state_set_mode(POWER_MODE_BLE)` 也在入睡前写进 RTC。
* BLE 模式唤醒后是「重新广播等手机重连」, 不是恢复原连接 —— 手机侧重连时序待上机确认。

---

## 7.5 深睡期间的时间保持

深睡时主核断电, `esp_timer` 和 `settimeofday()` 设的系统时间**全部丢失** ——
唤醒后 `time(NULL)` 回到 1970。这是深睡架构绕不开的代价, 不是 bug。

### 7.5.1 为什么不能简单"把时间存起来"

只存 `unix_at_sleep` 是不够的: 醒来时你不知道自己睡了 10 秒还是 10 小时。
必须有第二个量 —— **睡眠时长** —— 而它只能来自深睡期间仍在运行的时钟。

### 7.5.2 用的是 RTC 计数器

| 项 | 说明 |
|---|---|
| API | `esp_rtc_get_time_us()` (`components/esp_hw_support/include/esp_rtc_time.h`) |
| 时钟源 | RTC_SLOW_CLK, 深睡期间由 RTC 域供电, **不停** |
| 跨深睡连续性 | IDF 用 retained memory (`s_rtc_timer_retain_mem`) 维护, 源码注释: *"Cal is keeping valid after reboot and deepsleep"* (`esp_clk.c`) |
| 量程 | 48 位计数器, 换算成微秒, 不会短期溢出 |

### 7.5.3 完整时序

```
睡前 (power_enter_deep_sleep, 断电前最后时刻)
    unix_at_sleep    = time(NULL)              ← 必须 > 2023-11 才算有效
    rtc_us_at_sleep  = esp_rtc_get_time_us()   ← 与上一行尽量同刻采样
    time_valid_at_sleep = 1
        │
        ▼  深睡 (RTC 时钟继续跑)
        │
唤醒 (app_main, 早于 UI 首帧)
    now_us  = esp_rtc_get_time_us()
    slept   = now_us - rtc_us_at_sleep
    估算时间 = unix_at_sleep + slept/1e6
    settimeofday(估算时间)
        │
        ▼
app_core_start: 检测 time(NULL) > 2023-11 → s_time_ok = true, s_time_approx = true
        │
        ▼
收到接收端 PAIR_ACK / HEARTBEAT 的 unix
apply_unix(): settimeofday(真实时间), s_time_approx = false
             并打印 "time corrected from estimate: drift ±N s"   ← 这个 N 就是 RTC 漂移
```

### 7.5.4 精度与选型

| RTC_SLOW_CLK | 典型精度 | 睡 1 小时 | 睡 8 小时 |
|---|---|---|---|
| 内部 RC (`CONFIG_RTC_CLK_SRC_INT_RC`, **当前配置**) | ±5% 量级, 随温度 | 可差 ±3 分钟 | 可差 ±25 分钟 |
| 外部 32.768kHz 晶振 (`CONFIG_RTC_CLK_SRC_EXT_CRYS`) | ±20 ppm | < 0.1 秒 | < 1 秒 |

当前 `sdkconfig` 用的是内部 RC, 所以**估算时间只适合"让屏幕有个合理时间"**,
不适合当作计时依据。要精确保持必须板上有 32.768kHz 晶振并改这个 Kconfig
(属硬件确认项, 未擅自改动)。

### 7.5.5 两个必须知道的限制

1. **估算值一定会被覆盖**: ESP-NOW 模式下唤醒几百毫秒内就会收到接收端 unix,
   屏幕上的时间随即变准。`s_time_approx` 就是用来标记"当前显示的是估算值"。
2. **BLE 模式没有校正源**: `ble_media` 不走接收端协议通道, 拿不到 unix 推送。
   好在 BLE 模式的 UI 本来就不显示时钟 (`time_valid = 0`), 所以不影响;
   但将来若要在 BLE 模式显示时间, 这个估算值就是唯一来源, 误差会随每次睡眠累积。

### 7.5.6 基线失效的兜底

`power_time_restore()` 在三种情况下返回 false, 让 UI 显示 `--:--` 而不是错的时间:

| 情况 | 判据 |
|---|---|
| 睡前从未同步过时间 | `time_valid_at_sleep == 0` |
| RTC 计数器被重置 (OTA 改了结构体 / 掉电) | `now_us <= rtc_us_at_sleep` |
| 睡眠时长不合理 | `slept_us > 30 天` |

---

## 8. 实测 / 待验证清单

| # | 项目 | 为什么代码证明不了 | 建议方法 |
|---|---|---|---|
| 1 | 深睡实际电流 / ULP+RTC 的 ~20uA | 20–40uA 是估算; 板上还有分压电阻常态漏流 (1M/330k ≈ 3.3uA)、LDO 静态电流、GPIO 漏电 | 串 uA 表; 分别测「有 ULP」「交接失败无 ULP」两态 |
| 2 | 唤醒延迟 | 唤醒 = 冷启动 + NVS + LCD 初始化 + 重连, 代码里无计时 | 示波器测按键边沿到背光点亮, 或打时间戳 |
| 3 | 按键唤醒成功率 | ext1 依赖按键外部上拉与消抖, 长按/抖动可能漏唤醒 | 每键各 200 次点按+长按统计 |
| 3b | **深睡 8 小时后时间误差** | 取决于 RTC_SLOW_CLK, 静态无法估算 | 睡前看日志 `deep sleep #N`, 醒来看 `time restored: slept Ns` 与 `drift ±N s` |
| 3c | RTC 计数器跨深睡是否真连续 | IDF 注释声明连续, 但需实测确认 | 短睡 (1 min) 与长睡 (1 h) 各测一次, 比较 `slept` 与真实时长 |
| 4 | 启用 GPIO0 后是否进下载模式 | strapping 采样时机与按住时长强相关 | 打开 `SLEEP_WAKE_ON_VOICE_KEY=1`, 按住 Voice 唤醒, 看串口是否停在 download mode |
| 5 | ULP 采样精度 | ULP 侧无 `adc_cali` 曲线拟合, 与主核口径不同 (§3.4) | 同电压点对比 `ulp_battery_mv` 与 `battery_hw_read().vbat_mv`; 取 3.2/3.4/3.7/4.0V |
| 6 | 低电量阈值行为 | 3400mV 是空载判定, 带载压降可能误报; `ulp_low_batt` 无人清 (§5.2) | 可调电源从 3.6V 缓降, 记录首次唤醒点; 再入睡看是否重复唤醒 |
| 7 | 低电量是否只叫一次 | 每次入睡前 `ulp_riscv_load_binary()` 是否清零共享变量未知 | 低电量下连续睡 3 轮, 看 `ulp_sample_count` / `ulp_low_batt` |
| 8 | BLE 重连行为 | 唤醒后 `ble_media_run()` 重新广播, 手机侧自动重连还是需手动未知 | iOS / Android 各测一次, 记录重连耗时 |
| 9 | ESP-NOW 重连行为 | `app_core` 重新走配对/心跳, 主机是否接受重配对未知 | 唤醒后观察主机端 LINKED 恢复时间 |
| 10 | `battery_pct` 跨睡显示 | 用的是睡前最后一份 ULP 读数, 可能已过期 | 醒后立刻对比 OSD/底栏电量与实际电压 |
| 11 | 「35s 到睡」的实际值 | 有效 idle 超时取自 NVS 用户设定, 不是常量 | 改不同超时各测一次, 串口看 `blanked for %ums` 日志 |

---

## 9. 三省六部审查后的修正 (2026-12-12)

本文初稿基于 15:11 的代码快照。之后审查发现 3 个 P1 / 3 个 P2, 已全部修正,
下面是与初稿**行为不同**的地方 —— 阅读旧版结论时请以本节为准。

| 编号 | 问题 | 修正后的行为 |
|---|---|---|
| P1-1 | 冷初始化漏清 `ulp_started`, RTC RAM 随机值会被当成"ULP 跑过" | `power_state.c` 显式清零 `ulp_started` / `low_wake_count` |
| P1-2 | 低电量唤醒风暴: 清掉标记后 ULP 每 60s 再唤醒一次 | **不再主动清标记**。ULP 只在 0→1 跳变时唤醒, "不清"本身就是冷却; 电压回到 ≥3450mV 时由 `app_core` 清标记并复位计数 |
| P1-3 | 清除判据用 mV 阈值, 与 ULP 判据不一致 → 永久不再报警 | 一律用 ULP 自己的 `low_batt` 位做判据 (`battery_hw_ulp_last(..., &low)`) |
| P2-1 | 睡前 50ms 窗口不复检, 用户按键点屏后仍被断电 | `power_enter_deep_sleep()` 改为返回 `bool`; 复检 `idle_is_blanked()` 失败则恢复背光并放弃入睡 |
| P2-2 | Core1 销毁 ADC 句柄时 Core0 正在读 → 心跳上报 0mV | `battery_hw.c` 加 `portMUX` + `s_adc_handed_to_ulp` 标志; 不可用时 `read_sense_mv()` 返回 -1 (而不是 0) |
| P2-3 | 断电前不停 WiFi/I2S | 入睡前 `esp_wifi_stop()` + `mic_set_streaming(false)` + 20ms 收尾 |
| P3-1 | ext1 电平触发, 按键卡住会睡-醒死循环 | 入睡前若 `buttons_raw_mask() != 0` 直接放弃入睡 |
| P3-2 | 只 `timer_stop` 未 `halt`, 正在执行的那轮仍可能抢 ADC | `ulp_riscv_timer_stop()` + `ulp_riscv_halt()` 两步 |
| 需求③ | GPIO0 被排除 | **最终决定: 维持排除** (`SLEEP_WAKE_ON_VOICE_KEY=0`)。GPIO0 是 strapping 脚, 按住唤醒会让 ROM 进下载模式且软件无法补救; 声音键在运行态功能不受影响。见 §5.1 |

### 仍然存在的已知限制 (不改, 但要知道)

| 位置 | 现象 | 为什么不改 |
|---|---|---|
| `ulp/main.c` 换算 | ULP 用线性 `3100/4095`, 主核用 `adc_cali` curve_fitting → 两边读数在 3.4V 附近可能差几十 mV | ULP 里跑不了校准曲线; 3.4V 是粗阈值, 精度够用 |
| `power_state.h` 的 `low_warned` | 无读写方 | 已被 `low_wake_count` 取代, 留字段是为了 RTC 结构体布局稳定 |
| `power_state_valid()` / `power_woke_on_low_battery()` | 无调用者 | 公开接口, 供后续调试/扩展用 |
| NVS 写一半被断电 | 极端情况下 `app_main` 会整片擦除 NVS, 设置丢失 | 入睡前有 15s 静默期, 撞上的概率低; 真要根治得给 NVS 写入加"睡眠禁止"闸门 |
| 分压电阻常开 | 约 3.2µA 常驻 (4.2V / 1.33MΩ) | 硬件问题, 需要在分压下臂加 NMOS 由 ULP 采样前打开 |

---

## 10. 文件清单

| 文件 | 角色 |
|---|---|
| `main/power/power_state.c/.h` | `RTC_DATA_ATTR` 状态契约 + magic 校验 + 通道枚举 |
| `main/power/sleep_manager.c/.h` | 入睡序列 (背光/延时/ext1/ADC 交接/ULP 启动)、唤醒原因缓存、`power_task` 轮询 (500ms) |
| `main/ulp/main.c` | ULP 采样程序: 每 60s 读 ADC1_CH2, 写 RTC_SLOW_MEM, <3.4V 唤醒主核 |
| `main/battery_hw.c` | 主核 ADC 驱动 + `battery_hw_ulp_prepare` / `_reclaim` / `_last` |
| `main/app_main.c` | 唤醒分派 + 冷启动装配 + LOW BAT OSD + 通道恢复 |
| `main/CMakeLists.txt` | `ulp_embed_binary(ulp_main "ulp/main.c" "battery_hw.c" "power/sleep_manager.c")`, 受 `CONFIG_ULP_COPROC_ENABLED` 控制 |
| `sdkconfig.defaults` | `CONFIG_ULP_COPROC_ENABLED=y` / `..._TYPE_RISCV=y` / `..._RESERVE_MEM=2048` (注: `CONFIG_RTC_TIMER_V2_SUPPORTED` 是只读 soc cap, 写进 defaults 会被忽略, 已删) |
| `main/board.h` | `PIN_BTN_VOICE=GPIO0` / `PIN_BTN_YES=GPIO10` / `PIN_BTN_NO=GPIO9` / `PIN_BAT_SENSE=GPIO3` |

`CONFIG_ULP_COPROC_RESERVE_MEM=2048` 是从 RTC_SLOW_MEM 划给 ULP 的字节数: 太小装不下程序, 太大会挤占主核的 `RTC_DATA_ATTR` (两者同一块内存)。
