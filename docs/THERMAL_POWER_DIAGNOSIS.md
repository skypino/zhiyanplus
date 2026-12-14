# 接收端（ESP32-S3）高温启动、电源完整性与复位原因诊断方案

> 归属：A6（电源/复位）。本文件为**方案与判据**，不含任何已完成的真机测量数据（见 §6）。
> 只读依据：`firmware/receiver-V6.0.1/**`、`docs/OTA_STABILITY_CONTRACT.md`、ESP-IDF 6.0.1（`/root/esp/esp-idf`）。
> 本文件不给出任何代码改动结论；代码侧结论由 A1/A2/A4/A5/A0 各自出具（见 §5）。

## 0 结论分级口径

| 等级 | 判据 | 本文件中的用法 |
|---|---|---|
| **已确认** | 可由 sdkconfig 取值、工程源码或 IDF 源码逐行核对，不依赖现场 | 可直接作为联调前提 |
| **高度怀疑** | 机制成立且有明确代码路径，但缺少现场证据闭环 | 必须由 §4 流程或仪器证实/证伪 |
| **需硬件验证** | 只能靠示波器/万用表/热像仪/真机对比试验区分 | 软件侧无法替代 |

平台事实（已确认）：目标 `ESP32-S3`，Flash 4 MB、**无 PSRAM**，双核（`CONFIG_FREERTOS_UNICORE` 未设），
CPU 固定 240 MHz（`CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ=240`、`CONFIG_ESP32S3_DEFAULT_CPU_FREQ_MHZ=240`），
**未启用动态调频/自动 light sleep**（`CONFIG_PM_ENABLE` 未设）→ 稳态功耗即最坏工况功耗，
热设计没有"降频兜底"这条退路。

---

## 1 复位原因分流矩阵

### 1.1 先收窄取值集合：S3 端口实际能产出哪些值

`components/esp_system/include/esp_system.h` 定义了 15 个 `esp_reset_reason_t`，
但 S3 的端口映射函数 `get_reset_reason()`（`components/esp_system/port/soc/esp32s3/reset_reason.c`）
只有以下分支，其余全部落到 `ESP_RST_UNKNOWN`：

| 硬件原因（`soc_reset_reason_t`） | 映射结果 |
|---|---|
| `RESET_REASON_CHIP_POWER_ON` | `ESP_RST_POWERON` |
| `RESET_REASON_CPU0_SW` / `CORE_SW` | 有 hint 且 hint ∈ {PANIC, BROWNOUT, TASK_WDT, INT_WDT} → 该 hint；否则 `ESP_RST_SW` |
| `RESET_REASON_CORE_DEEP_SLEEP` | `ESP_RST_DEEPSLEEP` |
| `RESET_REASON_CORE_MWDT0` | `ESP_RST_TASK_WDT` |
| `RESET_REASON_CORE_MWDT1` | `ESP_RST_INT_WDT` |
| `CORE_RTC_WDT` / `SYS_RTC_WDT` / `SYS_SUPER_WDT` / `CPU0_RTC_WDT` / `CPU0_MWDT0` / `CPU0_MWDT1` | `ESP_RST_WDT` |
| `RESET_REASON_SYS_BROWN_OUT` | `ESP_RST_BROWNOUT` |
| `CORE_USB_UART` / `CORE_USB_JTAG` | `ESP_RST_USB` |
| 其它 | `ESP_RST_UNKNOWN` |

推论（**已确认**）：

- `ESP_RST_EXT`、`ESP_RST_SDIO`、`ESP_RST_JTAG`、`ESP_RST_EFUSE`、`ESP_RST_PWR_GLITCH`、`ESP_RST_CPU_LOCKUP`
  在 S3 上**没有可达映射**。串口里看到这 6 个值，等于该次复位原因不可信（或固件打错字符串），
  不能作为证据使用。
- `INT_WDT` / `TASK_WDT` / `PANIC` / `BROWNOUT` 有时是**软件写入的 hint**
  （`esp_reset_reason_set_hint()` 写 `RTC_RESET_CAUSE_REG`），而非独立硬件位。
  因此"hint 寄存器在复位瞬间被供电塌陷破坏"会退化成 `ESP_RST_SW` ——
  见 §1.2 的 `ESP_RST_SW` 行与 §1.3 陷阱 (c)。

### 1.2 分流矩阵（本工程口径）

触发路径一栏指向当前分支的**函数名**（`ota_relay.c` 正由 A2 并行修改，不引行号）。

| 取值 | 含义 | 本工程最可能的触发路径 | 需要的证据 | 能否只靠软件区分 |
|---|---|---|---|---|
| `ESP_RST_PANIC` | 异常/断言/栈溢出，panic handler 打印 backtrace 后重启（`CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT=y`，`CONFIG_ESP_SYSTEM_PANIC_REBOOT_DELAY_SECONDS=0`） | ① `ota_relay.c` 的 OTA 任务栈耗尽（`OTA_TASK_STACK=8192`）或在临界区内分配失败；② `radio.c` 发送路径断言（`ESP_ERROR_CHECK` 系列在 `wifi_init_sta()`/`rx_radio_init()` 只在启动期）；③ NVS 满/版本冲突走到 `ESP_ERROR_CHECK`；④ 内部 RAM 碎片导致 `heap_caps_malloc` 返回 NULL 后未判空 | 串口 **panic 段落全文**：`Guru Meditation Error` / `assert failed:` 行 + `Backtrace:` 地址序列；配合 `addr2line` 解析到函数；RTC 标记里的 `stage/block/index` + `stack_left` + `largest` | **可以**（backtrace 是硬证据）。需注意 `CONFIG_ESP_SYSTEM_PANIC_PRINT_REBOOT=y` 会立即重启，UART0 必须已落盘 |
| `ESP_RST_INT_WDT` | 中断看门狗：某段代码关中断超过 `CONFIG_ESP_INT_WDT_TIMEOUT_MS=300` ms（`CONFIG_ESP_INT_WDT=y`，`CONFIG_ESP_INT_WDT_CHECK_CPU1=y`） | ① NVS 擦页（`nvs_commit` → 扇区擦除，cache/中断被禁用）：接收端剩余路径为 `radio.c` 的 `peer_save_locked()` / `rx_radio_set_peer()`、`usb/vk_usb.c` 的 `vk_usb_nvs_flush()`（bl/idle/eco/keymap/unix 各 `nvs_commit`）；② 大块 flash 读（OTA 期间读分区/校验）；③ 长临界区（`portENTER_CRITICAL` 内做 memcpy/字符串格式化） | 串口 `Interrupt wdt timeout on CPU0/CPU1` + 该 CPU 的 `Backtrace`/`PC`；RTC 标记的 `stage` 与 `heap_*`；**能否复现取决于是否有 NVS 写**：需要串口里出问题的前一条 `deferred ... save` / `save_peer` 日志 | **可以**（有专门打印与 hint）。但要注意 §5 的门禁已把多数 NVS 写挡在 OTA 之外，若仍出现需看 `stage` 与 `ack` 时序 |
| `ESP_RST_TASK_WDT` | 任务看门狗。**本工程不会由软件 TWDT 产生复位**：`CONFIG_ESP_TASK_WDT_PANIC` **未设**（`CONFIG_ESP_TASK_WDT_EN=y`、`CONFIG_ESP_TASK_WDT_INIT=y`、`CONFIG_ESP_TASK_WDT_TIMEOUT_S=5`、`CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0/CPU1=y`）——超时只打印告警与各任务状态，**不重启** | 若真出现该值：只能来自硬件 `CORE_MWDT0`（如 bootloader 阶段/看门狗喂狗异常），属于"应用尚未起来"的复位 | 串口 `Task watchdog got triggered` 段落（只有告警，不会重启）；以及重启位置：是 `app_main` 之前还是之后 | **部分可以**：能确认"不是软件 TWDT 重启"（配置级已确认），但定位到具体硬件 MWDT 触发源需结合启动日志时序 |
| `ESP_RST_WDT` | 其它看门狗：RTC WDT / MWDT1 等 | 最可能是 **bootloader WDT**：`CONFIG_BOOTLOADER_WDT_ENABLE=y`、`CONFIG_BOOTLOADER_WDT_TIME_MS=9000`。冷/热启动时镜像校验（`CONFIG_BOOTLOADER_SKIP_VALIDATE_ON_POWER_ON` 未设 → **每次上电都做完整校验**）超过 9 s 即复位 | 串口 bootloader 段（`boot:` 行到 `app_main` 的时间差）+ flash 被反复读取时的读错误；示波器看 3.3 V 在该窗口的跌落 | **部分可以**：可从日志判断"死在 bootloader"（`app_main` 无任何输出、`reset reason` 由上一版固件打不出来），但**为什么慢**（flash 读取裕量/供电跌落）需硬件验证 |
| `ESP_RST_BROWNOUT` | 硬件欠压复位。`CONFIG_ESP_BROWNOUT_DET=y`、`CONFIG_ESP_BROWNOUT_DET_LVL_SEL_7=y`（`CONFIG_ESP_BROWNOUT_DET_LVL=7`，Kconfig 标注 **2.44 V**）、`CONFIG_ESP_BROWNOUT_USE_INTR=y`、`CONFIG_SPI_FLASH_BROWNOUT_RESET=y`（含 `_XMC`） | ① ESP-NOW 连发瞬间 3.3 V 跌落（TX 峰值电流 + LDO 压差 + 线缆/接头阻抗）；② USB 5 V 侧跌落（主机限流/线缆压降/复合设备 bMaxPower 只申报 200 mA，见 §3）；③ LDO 过温后限流/保护；④ flash 写（NVS 擦页）与射频发射叠加 | 复位瞬间串口是否出现 `Brownout detector was triggered`（由 `components/esp_hw_support/power_supply/brownout.c` 以 `ESP_DRAM_LOGE` 从 DRAM 打印，不走 flash）；**示波器**在 3.3 V（芯片 VDD 引脚处）捕获跌落波形；万用表记录静态压降 | **不完全**：能读到该复位原因（软件侧可确认"触发过 BOD"），但**在哪一相位跌落、跌到多少**只能靠示波器。且 `LVL_7=2.44 V` 是**最低档阈值**，跌到 2.6~2.9 V 的"半塌陷"不会触发 BOD（见 §1.3 陷阱 c） |
| `ESP_RST_SW` | 软件主动 `esp_restart()` | ① 本工程显式重启路径（排查 `app_main` 之外是否有 `esp_restart`）；② **hint 丢失后的降级结果**：本应报 PANIC/INT_WDT/BROWNOUT，但 `RTC_RESET_CAUSE_REG` 未保住 → 落回 `ESP_RST_SW` | 与上一版固件的 `reset reason` 交叉；若"SW" 出现在没有任何主动重启代码的板子上，按供电塌陷处理 | **不能**完全区分：`SW` 是"真软复位"与"hint 丢失"的共同出口，必须靠 §4 三组对比或示波器 |
| `ESP_RST_POWERON` | 上电复位 | ① 真实插拔；② **硬掉电塌陷**：VDD 跌破 POR/RTC 域保持电压，复位原因位随之丢失 → 下一次启动读到的就是 `POWERON`。USB 热插拔/接触不良/线缆抖动的表现与此完全一致 | 供电是否连续（示波器长时间捕获 + 触发式抓取断电沿）；外壳/接头是否受应力；对比"不碰线缆时的 POWERON 计数" | **不能**：软件无法区分"人拔了线"与"电源塌了"。这是本工程最需要在硬件侧闭环的一项 |
| `ESP_RST_EXT` | 外部复位引脚 | 本板未引外部复位按键/看门狗芯片（`main/board.h` 只定义 WS2812 在 `GPIO21`）；且 S3 端口映射无该分支 | 若串口真打出 `EXT`，说明字符串来源可疑（见 §1.3 陷阱 a） | **不需要区分**：正常工况下不应出现 |
| `ESP_RST_DEEPSLEEP` | 深睡唤醒 | 本工程无 deep sleep 代码路径，也未配置唤醒源 | 出现该值说明 RTC 域状态位残留/被误判，应视为"本次复位原因不可信"的强信号 | **不能**（需硬件验证 RTC 域在该次复位中是否保住了状态） |
| `ESP_RST_SDIO` | SDIO 触发复位 | 本工程无 SDIO；S3 端口映射无该分支 | 仅作排除项 | **不需要区分** |

### 1.3 四个证据陷阱（读日志时必须先排除）

**(a) `reset_reason_str()` 只覆盖 10 个旧枚举。**
`ota_relay.c` 的 `reset_reason_str()` 的 `case` 只到 `ESP_RST_SDIO`，其余走 `default: "UNKNOWN"`。
IDF 6.0.1 新增的 `ESP_RST_USB` / `ESP_RST_JTAG` / `ESP_RST_EFUSE` / `ESP_RST_PWR_GLITCH` / `ESP_RST_CPU_LOCKUP`
在串口里都会显示成 `UNKNOWN`。其中 `ESP_RST_USB` 在 S3 上是**可达**的（USB 拔插/USB 复位会走
`CORE_USB_UART`/`CORE_USB_JTAG`），所以"串口报 UNKNOWN"≠"复位原因未知"，
也可能是"USB 口被主机复位了"。判定方法：看同一条日志里的**数字** `reset reason: %d`
（`ESP_RST_USB` 的枚举值是 11），不要只看中文字符串。**已确认**（代码事实）。

**(b) 看不到崩溃记录 ≠ 没崩。**
`ota_relay_report_last_crash()` 先无条件打印 `reset reason`，随后
`if (s_mark.magic != OTA_MARK_MAGIC) return;` —— magic 不匹配就静默返回：
`crash #N` 不自增，`stage/die/...` 一律不打印。而 magic 位于 `RTC_NOINIT_ATTR` 段，
该段在下列情况会整段失效：首次上电（随机值）、深睡复位被 bootloader 重载、**供电跌破 RTC 域保持电压**。
所以：

- 若某次复位前后都**没有任何** `=== last run ended inside OTA ===`，且当时确实在跑 OTA，
  第一嫌疑是"这次复位伴随了 RTC 域掉电"（即供电类问题），而不是"RUN 正常结束"。
- `crash #N` 每次从 1 重新开始，不能当累计崩溃次数用。

**已确认**（代码事实：`ota_relay.c` 的 `s_mark` 定义 + `ota_relay_report_last_crash()`）。

**(c) BROWNOUT 阈值只有 2.44 V，中间地带没有看门狗。**
`CONFIG_ESP_BROWNOUT_DET_LVL_SEL_7` 对应 Kconfig 标注 2.44 V（且 Kconfig 原文自述
"电压值是估计值"，逐片有差异）。含义：

| 3.3 V 轨实际最低点 | 表现 |
|---|---|
| > 3.0 V | 软件视角"一切正常"，可能只体现为 flash 读校验偶尔失败/无线丢包 |
| 2.8 ~ 3.0 V | **灰色区**：可能 PANIC（数据/指令错）、可能 `UNKNOWN`，也可能正常 |
| 2.44 V 附近 | `ESP_RST_BROWNOUT` + `Brownout detector was triggered` |
| < RTC 域保持电压 | 复位原因位丢失 → 报 `POWERON`；RTC_NOINIT 崩溃标记一并丢失 |

**高度怀疑**（机制与配置已确认，落到本板的具体电压需实测）。这条决定了本工程不能只靠
"有没有 BROWNOUT"来判定供电是否够 —— 必须有示波器证据。

**(d) `INT_WDT` 的 hint 与"300 ms"是硬上限，不是"软一点也没事"。**
`CONFIG_ESP_INT_WDT_TIMEOUT_MS=300` 且 `CONFIG_ESP_INT_WDT_CHECK_CPU1=y`：双核任一核关中断
超 300 ms 即复位。高温只改变器件裕量与执行时间，**不会**放宽这个上限——所以"温度高 → 时序变慢 →
擦页超过 300 ms"是可用日志证伪/证实的因果链（`stage` 落在 BEGIN(擦分区)/NVS 写附近即为支持证据）。

**(e) flash 访问参数必须在启动日志里核实，不能只看 sdkconfig。**
`sdkconfig` 同时存在 `CONFIG_ESPTOOLPY_FLASHMODE_QIO=y` 与 `CONFIG_ESPTOOLPY_FLASHMODE="dio"`，
且 `CONFIG_ESPTOOLPY_FLASH_MODE_AUTO_DETECT=y`（`components/esptool_py/Kconfig.projbuild` 说明：
Quad flash 在特定选择下会被自动改成 DIO）。也就是说**实际生效的读模式由 bootloader 探测决定**，
`sdkconfig` 的文字值不是证据。这里的意义在于：热态下 flash 读取裕量下降会先表现为读取变慢/校验失败，
而不是立即报错，因此 G1/G2/G3 三组必须逐次比对 bootloader 打印的 flash mode/freq 与
"上电→首次日志"的时长（`CONFIG_ESPTOOLPY_FLASHFREQ="80m"`，`CONFIG_BOOTLOADER_WDT_TIME_MS=9000`）。

---

## 2 片内 die 温度 ≠ 稳压器温度 ≠ 环境温度

### 2.1 die 读数的真实精度边界

采样接口见 `main/chip_temp_monitor.h`（A0 冻结、A5 实现），量程 `[20, 100] °C`。

| 项 | 事实 | 等级 |
|---|---|---|
| 量程选择 | 必须整体落在 IDF 预定义 5 段之一（`components/esp_hal_ana_conv/esp32s3/temperature_sensor_periph.c`：`{50,125,±3}`、`{20,100,±2}`、`{-10,80,±1}`、`{-30,50,±2}`、`{-40,20,±3}`）；工程取第 2 段 | 已确认 |
| ±2 °C 的出处 | 是**该量程段在规格表中的误差字段**（periph 表第 5 列），不是逐板标定值 | 已确认 |
| 逐片校准 | 驱动只在初始化时读 eFuse 校准参数（`temperature_sensor.c` → `temperature_sensor_ll_load_calib_param()`）；读不到时打印 `No calibration param in eFuse` 并退回默认偏移。**启动日志里出现该行 ⇒ 本板所有 die 读数误差可能显著大于 ±2 °C** | 已确认（代码路径） |
| 量程外行为 | 超过 LL 判据（[-40,125]）返回 `ESP_FAIL`；`chip_temp_monitor.c` 记 `fail_count`/`last_error`，`valid=false`，**不写 0 °C** | 已确认 |
| 物理含义 | die 传感器测的是芯片内部 PN 结区温度，热时间常数**秒级**，随 CPU/射频瞬时功耗快速变化；它**不**代表板上其它器件温度 | 已确认（器件常识 + 采样节奏 1 s/4 s 可实现秒级跟随） |

### 2.2 三个温度点的位置与典型偏差

| 测温对象 | 位置 | 与本工程的关系 | 典型偏差方向 |
|---|---|---|---|
| **die（片内）** | S3 芯片内部 | 反映 CPU + Wi-Fi PA + flash 控制器的瞬时发热；OTA 期间射频占空比升高 → die 温度是最灵敏的"负载表" | 高负载时显著高于环境；空闲时接近板温 |
| **稳压器温度** | LDO/Buck 器件本体（具体型号以实物丝印/原理图为准，本文件未做器件确认） | 决定"高温启动失败"的另一条独立路径：LDO 过温保护/限流 → 3.3 V 输出能力下降 → 冷启动瞬间（浪涌最大）直接塌陷 | 与 die 温度**无固定比例**：LDO 发热 = (Vin−Vout)×Iout，USB 5 V 输入时压差大，LDO 自身发热可能高于 die |
| **环境温度** | 机壳内空气/被测设备外部 | 决定散热边界条件；封闭外壳内环境温度可比外部高 10 °C 以上 | 最低，且变化最慢 |

### 2.3 误判风险

| 误判情形 | 会得出的错误结论 | 识破方法 |
|---|---|---|
| 只看 die 温度就断言"过热导致重启" | "85 °C 保护动作了" | 本工程**没有任何温度保护动作**（`chip_temp_monitor.c` 明确只采样/统计/预警，不重启、不降频、不停 flash 写）。温度只能通过"器件裕量下降"间接致因，不能直接致因 |
| die 温度不高 → 断言"不是温度问题" | 忽略 LDO/线缆接头在 die 冷时已经过温/接触电阻变大 | 必须同时测 LDO 本体温度与 3.3 V 压降 |
| 环境温度正常 → 断言"散热没问题" | 忽略壳内局部热点（LDO、WS2812） | 热像仪/点温计扫描板面热点分布 |
| 用 die 温度估算结温余量并与 125 °C 比较 | 得出"余量很大"的乐观结论 | ±2 °C 只是规格误差；真正决定复位的是**供电**与**flash 读取裕量**，而不是 PN 结是否超温 |
| `die_age_ms` 很大时仍用该读数解释崩溃 | 把几十秒前（低负载）的温度当成崩溃瞬间温度 | 崩溃标记里必须同时看 `die_age_ms`；> 2×采样周期（OTA 期 > 2000 ms）即视为"崩溃瞬间温度未知" |

### 2.4 交叉验证方法（三通道 + 时间对齐）

1. **die 通道**：`[THERM]` / `[OTA-THERM]` 日志行，OTA 期 1 s 一点、空闲 4 s 一点；
   同时记录 `max`、`rise60`（60 s 内增量，≥ `CHIP_TEMP_RISE_WARN_C=5 °C` 判 `RISE`）。
2. **外部通道 A（LDO/板面）**：热电偶或点温计贴 LDO 本体与 3.3 V 走线；热像仪扫全板热点。
3. **外部通道 B（电学）**：示波器（DC 耦合、≥100 kSa/s、单次触发）挂在**芯片 VDD 引脚最近处**的 3.3 V
   与 USB 5 V；万用表记录静态值。
4. **时间对齐**：以复位瞬间的 UART 输出（或示波器触发点）为公共 t0，把 die 曲线、板温曲线、3.3 V 波形
   对齐到同一 t0。**判据**：只有当 3.3 V/5 V 跌落与 die/板温上升**同在 t0**、且跌落幅度可解释复位类型时，
   才能下"温度导致"的结论（见 §4.3）。
5. **误差声明**：任何用 die 读数做的因果论证，必须写明 ±2 °C（且 eFuse 无校准参数时误差更大），
   不得把 0.1 °C 分辨率的打印值当作 0.1 °C 精度的证据。

---

## 3 电源完整性检查清单

> 本工程功耗特征（已确认）：CPU 恒 240 MHz 无 DFS（`CONFIG_PM_ENABLE` 未设）、
> 射频不省电（`radio.c` 的 `wifi_init_sta()` 内 `esp_wifi_set_ps(WIFI_PS_NONE)`，
> 覆盖了 `CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE=y` 的省电意图）、
> 最大发射功率 20 dBm（`CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=20`、`CONFIG_ESP_PHY_REDUCE_TX_POWER` 未设）、
> USB 复合设备（HID + CDC + UAC2 麦克风，`main/usb/tusb_config.h`）。

### 3.1 USB 5 V 与申报电流

| 检查项 | 方法/量具 | 判据 | 当前已知 |
|---|---|---|---|
| 设备申报的取流上限 | 读描述符 | `main/usb/usb_descriptors.c` 的 `TUD_CONFIG_DESCRIPTOR(..., 0x00, 100)` → `bMaxPower` 100 单位 × 2 mA = **200 mA** | **已确认**。而 ESP32-S3 数据手册 5.6.1（3.3 V/25 °C/100% 占空比）Wi-Fi 发射峰值量级为 **0.3 A 级**，第三方摘要引为 ≤340 mA 并建议电源留 ≥500 mA 余量（[数据手册](https://documentation.espressif.com/esp32-s3_datasheet_en.pdf)、[摘要](https://esp32labs.com/datasheet/blocks/wifi)）→ 申报值与实际峰值**可能不匹配**，属于"合规但不匹配"的风险点 |
| 主机/集线器供电能力 | 换 USB 口、换有源 Hub 对比 | 同一固件、同一工况下复位率是否随端口变化 | 需硬件验证 |
| 5 V 在负载下的最低点 | 示波器，探头接 USB 座 5 V 与 GND（弹簧地环） | 跌落 < 4.75 V 即进入 USB 规范下界；跌落与复位是否同 t0 | 需硬件验证 |
| 线缆压降 | 万用表两端法；或 5 V 端与板端同时测 | ΔU = I×R，长/细线在 0.5 A 下可达数百 mV | 需硬件验证；**换线是最便宜的排除实验** |
| 反灌/浪涌 | 插拔瞬间示波器单次触发 | 插拔浪涌是否触发 BOD 或 `POWERON` | 需硬件验证 |

### 3.2 3.3 V 轨

| 检查项 | 方法/量具 | 判据 | 当前已知 |
|---|---|---|---|
| 静态电压 | 万用表，芯片 VDD 引脚处 | 3.3 V ±3%（3.20~3.40 V） | 需硬件验证 |
| **动态最低点（关键）** | 示波器 DC 耦合、单次触发、带宽 ≥20 MHz，探头就近接地 | 目标：不低于 3.0 V；**2.44 V 以下才会被 BOD 抓到**，2.6~3.0 V 属"静默劣化区"（§1.3(c)） | 需硬件验证 |
| 与复位事件的同 t0 关系 | 触发源用 RESET 引脚/串口下降沿 | 跌落是否先于复位 | 需硬件验证 |
| 去耦有效性 | 目视 + 阻抗法检查 VDD 附近 100 nF/10 µF 是否齐全、焊点是否开裂 | 缺容/虚焊会放大 ESP-NOW 峰值跌落 | 需硬件验证 |
| 地回路 | 万用表测 GND 两点压差（大电流路径） | 地弹 > 50 mV 时先修地 | 需硬件验证 |

### 3.3 LDO / Buck 温升与限流

| 检查项 | 方法 | 判据 | 当前已知 |
|---|---|---|---|
| 器件型号与额定 | 读丝印、查 datasheet（本文件**未做**器件确认，不得假设型号） | 额定输出电流是否覆盖 0.5 A 峰值 + 余量 | 需硬件验证 |
| 本体温度 | 热电偶/热像仪，负载稳态与 OTA 期间各测一次 | 与 datasheet 的 θja/过温保护点比较；接近保护点即"高温启动失败"的直接候选 | 需硬件验证 |
| 压差（dropout） | 同时测 Vin 与 Vout | Vin−Vout 接近 dropout 值时，输出能力随温度快速下降 → **热机启动浪涌直接塌陷**，是"冷启动成功、热启动失败"的经典机制 | 需硬件验证（**高度怀疑**本工程的首要候选） |
| 过温/限流保护行为 | 加热到目标温度后冷启动，观察 3.3 V 建立过程 | 输出是否出现"爬升-塌陷-再爬升"的锯齿 | 需硬件验证 |
| 限流点 | 电子负载/电流探头 | 限流点是否低于 ESP-NOW 峰值 + 启动浪涌 | 需硬件验证 |

### 3.4 线缆、接头与机械

| 检查项 | 方法 | 判据 |
|---|---|---|
| USB 座焊点/插拔力 | 目视 + 轻触法（在跑 OTA 时轻拨线缆） | 轻拨即复位 ⇒ 机械/接触问题，优先于温度假设 |
| 排针/杜邦线（若使用） | 逐段替换为焊接线 | 杜邦线在 0.5 A 峰值下的压降常被低估 |
| 板对板/端子温升 | 热像仪看接头 | 接头局部温升高于线缆本体 ⇒ 接触电阻偏大 |
| 应力与走线 | 目视 | 线缆被外壳挤压/张紧会让"热胀冷缩"变成复位触发器 |

### 3.5 动态负载分解（ESP-NOW 连发 + USB 复合设备）

| 负载源 | 量级依据 | 需要实测的量 |
|---|---|---|
| CPU 双核 240 MHz 常开（无 DFS） | 由 `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ=240` + `CONFIG_PM_ENABLE` 未设确定（数量级：几十 mA 级，具体值须查数据手册 active 电流表并实测） | 静态电流 |
| ESP-NOW 连发 | 一块 = `VK_OTA_BLOCK_DEFAULT=4096` B，每包载荷 `VK_OTA_DATA_MAX=234` B → **18 包/块**；块预算 `OTA_BLOCK_BUDGET_MS=6000`、单遍 ACK 等待上界 `OTA_ACK_TIMEOUT_MS=1500`、在途上限 `VK_TX_OTA_INFLIGHT=1`（`radio.h`）。空口占空比因此是"短促满功率突发 + 长等待"的形态（上述超时类常量取当前分支快照，A2 正在收敛三阶段超时预算，最终以代码为准） | **峰值电流（示波器 + 电流探头）与占空比**——本项目未测，不得引用任何具体 mA 数字作为结论 |
| UAC2 麦克风（16 kHz/16 bit/单声道，`CFG_TUD_AUDIO_FUNC_1_SAMPLE_RATE=16000`） | 数据率 32 kB/s，对供电的直接贡献可忽略；但它把 **USB 控制器 + DMA + 每 1 ms 一拍（`tud_task_ext(1, false)`）的 `usb_task` 唤醒**变成常驻负载，并使设备无法进入 USB 挂起 | USB 是否长期处于非挂起；主机是否对该配置额外限流 |
| CDC 文本日志（`CONFIG_LOG_DEFAULT_LEVEL_INFO`，UART0 115200 同时输出） | 日志突发会带来短时 CPU/外设活动；`ota_relay` 的 5 s 水位日志 + `[OTA-THERM]` 行属周期性突发 | 日志量与复位时刻是否相关（关日志对照实验） |
| WS2812 状态灯（`main/board.h`：`GPIO21`） | LED 全亮电流与刷新时序有关；`status_led_tick()` 在 `app_task` 内周期调用 | 关灯对照（`-DPIN_STATUS_LED` 改到未接脚）是否影响复位率 |
| NVS 擦页 | 接收端 OTA 期间的 NVS 写已被门禁挡住（`vk_usb.c` 的 `vk_usb_nvs_flush()` 首行即 `if (ota_relay_active()) return;`；`radio.c` 的 `s_nvs_paused` 同理），剩余写发生在 OTA 之外 | 若复位只发生在**非 OTA**时段，NVS 路径需重新纳入嫌疑 |

**综合判据（高度怀疑 → 需硬件验证）**：本工程的电流形态是"低平均 + 高峰值 + 峰值与射频突发强相关"，
因此**平均电流达标不代表供电合格**；判定必须用示波器看峰值时刻的最低电压，而不是万用表读数。

---

## 4 热态启动取证流程

### 4.1 三组对比试验

同一固件、同一台机、同一 USB 口与线缆；每组 ≥ 10 次；组间只改一项（温度或负载历史）。

| 组别 | 前置条件 | 操作 | 目的 |
|---|---|---|---|
| **G1 冷启动** | 断电 ≥ 10 min，环境温度记录在案（板温=室温） | 上电，不配对手持端，静置 60 s | 基线：确认固件本身能正常启动、复位原因为 `POWERON`、die 温度曲线形态 |
| **G2 温热启动** | 先用 OTA 或长时 ESP-NOW 发射把 die 温度抬到目标区间（如 60~70 °C，用 `[THERM]` 的 `max` 判定），断电后 ≤ 30 s 内重新上电（保持板温） | 上电即观察启动是否完整、是否复位 | 分离"温度"这一单一变量：板热但负载为零 |
| **G3 高负载后重启** | 跑完整一轮 OTA（或连续 ESP-NOW 发射 ≥ 5 min），在负载刚结束（板最热、LDO 最热）时立即断电重启 | 上电后立刻恢复负载 | 复现"热 + 浪涌 + 射频峰值"三因素叠加，最接近现场失败 |

每组必须记录的表（一次一行，共 ≥30 行）：

| 字段 | 来源（日志前缀/量具） | 为什么需要 |
|---|---|---|
| 环境温度、LDO 本体温度、板面热点 | 点温计/热像仪 | 区分三个温度（§2） |
| die 温度曲线 `die/max/min/rise60/status` | `[THERM]`（空闲 4 s）/`[OTA-THERM]`（OTA 1 s） | 负载-温度对应关系 |
| 上电到首次日志的时长 | 串口时间戳（`CONFIG_BOOTLOADER_LOG_TIMESTAMP_SOURCE_CPU_TICKS=y`） | 判断是否逼近 bootloader WDT 9 s |
| bootloader 段输出（flash mode/freq、镜像校验结果） | `boot:` 行 | 热态下 flash 读取裕量是否下降 |
| `reset reason: %d — %s`（数字与字符串**都记**） | `ota_relay_report_last_crash()` | §1.3(a)：字符串可能被映射成 UNKNOWN |
| 是否出现 `Brownout detector was triggered` | 串口（DRAM 打印） | BOD 直接证据 |
| `=== last run ended inside OTA ===` 及 `stage/gen/block/index` | 同上 | 崩溃点在哪个阶段 |
| `stack_left / heap_free / heap_min / largest`、`crash #N` | 同上 | 排除软件资源耗尽 |
| `radio: last_err / inflight / nomem / timeout / cb_lost`、`last ack: block/status/boot_reset` | 同上 | 排除无线发送失败类归因 |
| `die: x C (max y C) age=.. ms` | 同上 | 崩溃瞬间温度（`age` 过大即不可用） |
| `[OTA-THERM]` 的 `tx_state/sub/ok/fail/nomem/slot_to/cb_lost/max_wait/heap_internal/heap_largest/stack_left` | 5 s 水位日志 | 复位前最后一次负载快照 |
| 复位瞬间 3.3 V / 5 V 波形（截图 + 最低值） | 示波器单次触发 | §2.4 的时间对齐证据 |

记录规范：**UART0（115200）全程落盘**（`CONFIG_ESP_CONSOLE_UART_DEFAULT=y`、
`CONFIG_ESP_CONSOLE_SECONDARY_NONE=y`、`USJ_ENABLE_USB_SERIAL_JTAG=n` —— 控制台不在 USB 口上，
所以 USB 拔插不影响串口采集）。串口文件按"组别-序号-日期"命名，原始文件不裁剪。

### 4.2 因果判定表

| 证据组合 | 结论 | 等级 |
|---|---|---|
| 3.3 V 最低点 < 2.44 V **且** 复位原因 `BROWNOUT` **且** 跌落波形的 t0 与 die/板温峰值同时出现（G2/G3 复现、G1 不复现） | **温度 → 供电能力下降 → 欠压复位**，成立 | 需硬件验证（实测后升级为已确认） |
| 3.3 V 最低点 < 2.44 V **但** die/板温不高（G1 也复现） | **供电本身不足**，与温度无关（器件/线缆/限流/去耦） | 需硬件验证 |
| 3.3 V 最低点在 2.6~3.0 V（灰区），复位原因为 `PANIC`/`UNKNOWN`/`SW` | **供电劣化导致的数据/时序错误**，温度只是加速项 | 高度怀疑 → 需硬件验证 |
| 3.3 V 与 5 V 全程平稳（> 3.1 V），复位原因明确为 `INT_WDT` 或 `PANIC`，且 `stage` 指向 NVS 写/发送同步等待 | **软件/时序问题**，供电与温度均为伴随现象 | 已确认（可与软件侧结论合并） |
| die 温度高（≥ 85 °C，日志有 `>>> 崩前片内温度 ≥ 85 C`）**但** 3.3 V 平稳、复位为 `PANIC` 且 backtrace 指向确定函数 | **温度不是复位原因**，85 °C 只是工况记录；不得据此改硬件 | 已确认（前提：backtrace 可解析） |
| 复位为 `POWERON` 且无 `=== last run ended inside OTA ===`、RTC 标记 magic 失配 | 嫌疑：**硬掉电塌陷**（RTC 域一起丢失）。需示波器长时间捕获 + 拔插对照 | 高度怀疑 → 需硬件验证 |
| 复位为 `POWERON`，示波器无跌落，且人为可控（只在插拔/拨线时出现） | **接触/线缆/插拔**，与温度无关 | 需硬件验证 |
| G2（热但空载）通过、G3（热 + 满负载）失败，且失败点 3.3 V 跌落 | **峰值电流 × 热态裕量** 组合致因 | 需硬件验证 |
| G2 失败（热、空载即失败） | 与射频负载无关：指向 LDO 过温保护、flash 热态读取失败或焊接热应力 | 需硬件验证 |
| 三组全部通过、且仅在 OTA 特定 `stage` 出现 `INT_WDT` | 与温度/供电无关，回到软件侧时序问题 | 已确认（软件可自证） |

### 4.3 采样与判定纪律

1. **单一变量**：G1/G2/G3 之间只允许一个条件变化，否则证据不可用。
2. **成对记录**：每个复位事件必须有"日志 + 波形"两件套；只有日志的复位最多判到"高度怀疑"。
3. **温度不越权**：本工程没有温度保护动作，任何"温度导致"的结论都必须落到**具体的电学量**
   （3.3 V 最低点、LDO 温度、flash 读取错误）上，不能停在温度数字本身。
4. **RTC 标记的有效性前置判断**：先看 `magic` 是否命中（有无 `=== last run ended inside OTA ===`），
   再看 `die_age_ms` 是否在 2 个采样周期内，最后才用温度字段。

---

## 5 与软件侧的分工（不替其它 Agent 下代码结论）

### 5.1 已可由现有软件日志排除/确认的项

| 结论 | 依据（软件可自证） |
|---|---|
| "TASK_WDT 复位"不是软件 TWDT 造成的 | `CONFIG_ESP_TASK_WDT_PANIC` 未设 → 软件 TWDT 只告警不重启（配置级） |
| 复位是否发生在 OTA 会话内、在哪个 stage | `ota_relay_report_last_crash()` 的 `stage/gen/block/index` |
| 是否栈/内部 RAM 耗尽 | `stack_left`、`heap_free`、`heap_min`、`largest`、`[OTA-THERM]` 的 `heap_internal/heap_largest` |
| 是否无线发送失败类（NO_MEM/超时/回调丢失） | `radio:` 行 + `[OTA-THERM]` 的 `nomem/slot_to/cb_lost/max_wait/tx_state` |
| 是否发生过 BOD 触发 | 串口 `Brownout detector was triggered` + `reset reason` 数字 |
| 温度-负载对应关系 | `[THERM]` / `[OTA-THERM]` 曲线 |
| NVS 写是否在 OTA 期间被门禁 | `vk_usb.c` 的 `vk_usb_nvs_flush()`、`radio.c` 的 `s_nvs_paused` 与 `deferred ... save` 日志 |

### 5.2 必须真机/仪器验证、软件无法替代的项

| 项 | 为什么软件不行 |
|---|---|
| 3.3 V/5 V 跌落幅度与相位 | 芯片只能报"是否触发 2.44 V 阈值"，报不出实际电压曲线 |
| LDO 器件温度与压差余量 | die 传感器测不到器件本体（§2.2） |
| `POWERON` 是"真上电"还是"供电塌陷" | 复位原因位随 RTC 域一起丢失（§1.3(c)） |
| 线缆/接头接触电阻 | 无板载检测手段 |
| 峰值电流绝对值（ESP-NOW 连发、启动浪涌） | 需电流探头 |
| 热态下 flash 读取裕量 | 只能从 bootloader 阶段耗时/校验失败间接推断，需反复真机对比 |

### 5.3 边界声明

- 本文件**不**提议修改 `sdkconfig`、分区表、WDT/BOD 阈值。`docs/OTA_STABILITY_CONTRACT.md` §5.3
  已冻结"不得关闭/放宽 WDT、Brownout"。若 §4 证明 BOD 阈值（`LVL_7=2.44 V`）过低导致漏检，
  该结论只作为**报告项**提交给 A0 决策，不由本文件自行改配置。
- 本文件**不**对 `ota_relay.c` / `radio.c` / `vk_usb.c` / `chip_temp_monitor.c` 的实现下结论；
  仅指出"取证字段是否足以支撑电源归因"这一观察（§1.3、§4.1）。
- 需要 A0/软件侧知悉的一条事实（不属于代码结论，属于取证完整性）：当前 `reset_reason_str()`
  未覆盖 IDF 6.0.1 新增的 5 个枚举（含实际可达的 `ESP_RST_USB`），串口会显示 `UNKNOWN`；
  串口判读应以数字为准（§1.3(a)）。

---

## 6 声明

**本文件不包含任何已完成的真机测量。** 全部内容为判据、方法与分流方案；
其中标注"已确认"的条目均可由 sdkconfig 取值、工程源码或 ESP-IDF 6.0.1 源码复核，
标注"高度怀疑""需硬件验证"的条目必须在真机上按 §3/§4 完成测量后才能升级为结论。
