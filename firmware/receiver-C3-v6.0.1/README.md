# 知言 接收端 — ESP32-C3（receiver-C3）

`../receiver`（ESP32-**S3**，USB OTG + TinyUSB 复合设备）的 **ESP32-C3FN4** 移植版。
**原工程一个字都没动**：`receiver/`、`handheld/`、`components/` 保持原样，本目录是并列的新工程。

- 目标板：ESP32-C3 Super Mini（ESP32C3FN4，RISC-V 单核 160 MHz，400 KB SRAM，4 MB flash，22.52 × 18 mm）
- 编译环境：**与 `../handheld` 完全一致** —— 原生 ESP-IDF **v6.0.1** + `idf.py`，不需要 PlatformIO，不需要装任何新东西
- 产物：`build/vibe_receiver_c3.bin`（project 名 `vibe_receiver_c3`）

---

## 0. 硬约束：C3 没有 USB OTG（先看这段，不然会白折腾）

ESP32-C3 只有 **USB-Serial/JTAG**（固定功能 CDC-ACM，VID `0x303A` / PID `0x1001`），
**没有** USB OTG 外设（`soc_caps.h` 里只有 `SOC_USB_SERIAL_JTAG_SUPPORTED`，没有 `SOC_USB_OTG_SUPPORTED`）。
S3 版接收端靠 TinyUSB 一次性枚举出 **键盘 + 麦克风 + 串口** 三个接口，这套在 C3 上整体不可用。

| 原 S3 功能 | S3 实现 | C3 处置 |
|---|---|---|
| USB HID 键盘 | TinyUSB `tud_hid_*` | **替代**：BLE HID 键盘（`main/ble_hid.c`，Bluedroid + `esp_hid`） |
| USB 串口命令通道 `K?/T?/S?/…` | TinyUSB CDC | **替代**：片内 USB-Serial/JTAG CDC（`main/host_link.c`），命令与回复**逐字节保持原样** |
| UAC 麦克风（按住 Voice 出麦） | TinyUSB Audio | **删除**：C3 无 OTG、无 PSRAM，也没有 BLE Audio。音频包在射频回调里直接丢弃（只留时间戳给抬键看门狗） |
| WS2812 状态灯 @GPIO48 | `led_strip` + RMT | **替代**：板载单色蓝灯 @GPIO8，用闪法区分状态（`main/status_led.c`） |
| ESP-NOW 链路 / 配对 / 授时 / 键位策略 | `radio.c` + `components/common` | **原样保留**（`vk_protocol`、`vk_hid` 未改一行） |

> 所以：**手持端固件不用改，键位网页 `web/keymap/` 也不用改。**
> 握手协议、绑定关系、`K/B/I/E/T/S/P/O` 命令语义全部一致。

---

## 1. 引脚（ESP32-C3 Super Mini）

| 用途 | GPIO | 说明 |
|---|---|---|
| 板载蓝色 LED | **8** | 3V3 → 电阻 → LED → GPIO8，**低电平点亮**；同时是 **strapping 脚**（复位时必须为高） |
| USB D− / D+ | 18 / 19 | USB-Serial/JTAG 固定占用，不可挪用 |
| UART0 RX / TX（日志） | 20 / 21 | 控制台 115200（`idf.py monitor` 也能看） |
| BOOT 键 | 9 | strapping，低电平进下载模式 |
| 空闲可用 | 0–7、10 | 以后要加按键/传感器从这里挑 |

**板上只有一个单色灯**，所以 S3 的「蓝闪/绿/琥珀」三色语义改成了闪法语义：

| 现象 | 含义 |
|---|---|
| 慢闪（450 ms 亮灭） | 手持未配对 / 收不到心跳 |
| 双闪（亮-灭-亮-长灭） | 手持在线，但**没有 BLE 主机连着**（电脑/手机没连上键盘） |
| 常亮 | 手持在线 + 主机已连 → 可直接打字 |
| 快闪（100 ms） | 正按住 Voice（修饰键处于按下状态） |

如果你的板子灯是反相（有些批次接法不同），改 `main/board.h` 的 `BOARD_LED_ACTIVE_LOW` 0/1 即可。

---

## 2. 编译 / 烧录（和 handheld 一模一样）

Windows（本机既有环境，IDF 6.0.1）：

```powershell
. C:\Espressif\tools\Microsoft.v6.0.1.PowerShell_profile.ps1
cd E:\myproject\ESP32\zhiyan\zhiyan\firmware\receiver-C3
idf.py set-target esp32c3      # 仅首次；本目录已配好，可跳过
idf.py build
idf.py -p COMx flash monitor   # Ctrl+] 退出 monitor
```

macOS / Linux / WSL（同一个 IDF 版本）：

```bash
. ~/esp/esp-idf/export.sh
cd firmware/receiver-C3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

- 烧录口就是 **板载 USB-C（USB-Serial/JTAG）**，不需要 USB-UART 模块、不需要按 BOOT 也能进下载（芯片支持自动进下载；进不去时：按住 BOOT(GPIO9) → 点 RESET → 松 BOOT）
- 日志口是 **UART0 @115200（GPIO21/20）**，和 S3 版接收端的设计一致；USB 口上只有命令通道与握手行（`Zhiyan Receiver ... ready`、`key 0 down`、`K=...` 这些）
- 分区表沿用 `partitions.csv`：nvs 24 KB / phy 4 KB / factory **3 MB**（4 MB flash 够用）
- 实测产物：`vibe_receiver_c3.bin` ≈ **1.24 MB**（`0x13d2b0`），分区余量 59%；静态 DRAM 占用 43%，其余留给 Bluedroid + WiFi 堆

### 关键 sdkconfig 项（与 S3 版正好相反的那几项）

| 配置项 | 本工程 | S3 `receiver/` | 原因 |
|---|---|---|---|
| `CONFIG_USJ_ENABLE_USB_SERIAL_JTAG` | **y** | n（原工程特意注释掉） | C3 没有 TinyUSB 抢 PHY，USJ 就是我们唯一的 USB 通道 |
| `CONFIG_ESP_CONSOLE_UART_DEFAULT` | y（UART0 115200） | y | 一致：日志走 UART0 |
| `CONFIG_ESP_CONSOLE_SECONDARY_NONE` | y | y | 一致：别让二级 USJ 控制台抢走 CDC |
| `CONFIG_BT_ENABLED` / `BT_BLUEDROID_ENABLED` / `BT_BLE_ENABLED` | y | — | BLE HID 键盘 |
| `CONFIG_BT_BLE_42_FEATURES_SUPPORTED` | **y** | — | C3 上默认是 n，`esp_hid` 需要 BLE 4.2 特性集，**必须显式打开** |
| `CONFIG_ESP_COEX_SW_COEXIST_ENABLE` | y | — | 单核单天线，WiFi(ESP-NOW) 与 BLE 分时共存 |
| `CONFIG_IDF_TARGET` / `FLASHSIZE` | `esp32c3` / 4 MB | `esp32s3` / 4 MB | — |

---

## 3. 使用流程

1. USB-C 插电脑（或充电头）：枚举出串口 `USB JTAG/serial debug unit`（`303A:1001`）
2. **配 BLE 键盘**：电脑/手机蓝牙里搜 **`Zhiyan Receiver`** → 配对（Win10/11、macOS、Linux、Android、iOS 均可）。配对成功后系统里多一个键盘设备
3. **配手持**：手持开机，正常配对流程不变（ESP-NOW 信道 1）
4. **授时**：向串口写 `T<unix秒>`，或直接开键位网页（`web/keymap/`，它连接时会自动发 `T`）
5. 按住 Voice / 点 Yes / No → 电脑上就是对应的键（默认 Voice = 右⌘+右Ctrl，Yes = Enter，No = Backspace，网页可改）

**注意**：因为键走 BLE，会话必须有主机连接才生效；没连主机时按键只镜像到串口（`key 0 down`），不会丢配置。

---

## 4. 串口命令（与 S3 版一致，新增 `H?`）

```text
K?                        # 查键位
K mm:cc,mm:cc,mm:cc       # 设键位（Voice,Yes,No；十六进制 修饰键:键码）
K!                        # 恢复默

B?  /  B <0-255>          # 手持背光 PWM
I?  /  I 0|1              # 闲置息屏（约 20s）
E?  /  E 0|1              # 射频省电（ESP-NOW connectionless）
T?  /  T<unix>            # 授时（并立刻推到手持）
S?                        # S=linked,bat,flags,unix
P?  /  P!                 # 绑定手持查询 / 清绑定重配
O #RRGGBB WORD  /  O!     # OSD 推词 / 清除（WORD ≤ 8）
H?                        # 【C3 新增】BLE 状态：H=host:1,bonds:1,adv:on
```

回复字符串与 S3 版**逐字节相同**（`B ok`/`B=64`/`K ok`/`S=1,87,01,1710000000` …），所以网页端解析逻辑不用动。
BLE 配对记录的删除在主机侧做（Windows：设置 → 蓝牙 → 删除设备），芯片侧不提供 `H!`。

---

## 5. 文件对照（S3 → C3）

| 原 `receiver/` | 本工程 | 说明 |
|---|---|---|
| `main/app_main.c` | `main/app_main.c` | 状态机原样：配对 ACK、peer 过滤、Voice 解锁规则、心跳、link-up 推送。改动见下 |
| `main/radio.c/.h` | `main/radio.c/.h` | **原样复制**（`esp_now_recv_info_t` 在 v6.0.1 签名未变） |
| `main/usb/vk_usb.c` | `main/host_link.c` | CDC 命令解析/NVS/授时/遥测全部保留，输出改 `usb_serial_jtag_*`，HID 改 BLE |
| `main/usb/tusb_config.h`、`usb_descriptors.c/.h` | — | 删除：C3 无 OTG |
| `main/status_led.c` | `main/status_led.c` | 重写：`led_strip`+RMT → GPIO8 单色闪法 |
| `main/audio_ring.c/.h` | — | 删除：没有音频出口（麦克风功能在 C3 上不存在） |
| `main/idf_component.yml`（tinyusb / led_strip） | — | 删除：不再需要这两个托管组件 |
| `main/board.h` | `main/board.h` | GPIO48 → GPIO8 + 极性宏 + 不可用脚清单 |
| — | `main/ble_hid.c/.h` | **新增**：BLE HID 键盘（报告格式与手持端 BLE 媒体模式一致，Report ID 1） |
| — | `main/esp_hid_gap.c/.h` | **取自 `../handheld/main/`**（该文件已在本仓库验证过 BLE HID 通路） |
| `platformio.ini` / `sdkconfig.esp32s3` / `disable_usj.py` | — | 删除：环境统一为 `idf.py`（与 handheld 一致），USJ 不再需要打补丁 |

### `app_main.c` 的三处行为改动（都是为了 C3 的资源与无音频出口）

1. **音频包不入队**：`VK_PKT_AUDIO` 在射频回调里直接返回，只更新 `s_last_voice_audio_ms`。
   好处：抬键看门狗（静默 250 ms 强制抬键）不会因队列拥塞误判，也不再需要 200 ms 环形缓冲（省 6.4 KB RAM）。
2. **队列变浅**：`s_q` 24→8、`s_q_key` 16→12（每条约 264 B，400 KB SRAM 要和 Bluedroid + WiFi 分）。
3. **LED 多一个入参**：`status_led_tick(t, 手持在线, Voice, BLE主机在线)`，灯语见 §1。

其余逻辑（含「按下时若全零报告还没送到就只解锁」「心跳说不在讲话就强制抬键」）与 S3 完全一致。

---

## 6. 已知限制（务必须知）

1. **没有麦克风**。C3 没有 USB OTG 做 UAC，也没有 BLE Audio；按住 Voice 只是把修饰键按下（对语音输入类软件等于「快捷键按住」而没有音频流）。原因见 §6.1。
2. **也不是原生 USB HID 键盘**。C3 的 USB-Serial/JTAG 端点与描述符固在 ROM 里，无法枚举成键盘（同 §6.1 的硬件原因，与 Flash/SRAM 无关）。本工程按取舍**只走 BLE HID**；要「插上就是键盘、BIOS 可用」只能外挂 CH9329 之类 UART→HID 芯片或换带 OTG 的芯片，相关测试代码与脚本未包含在本工程内。
3. **HID 时延比 USB 大**：USB 中断 1 ms，BLE 通知受连接间隔影响，典型 7.5–30 ms。按键手感略「钝」，长按/多击不受影响。
4. **BLE 键盘需要主机先配对一次**；配对信息存在主机蓝牙里，换主机要重新配。
5. **内存**：Bluedroid(BLE) + WiFi/ESP-NOW 共存后堆余量未上板实测。上板先看启动日志里的 `heap_caps_get_free_size`，若余量 < 30 KB，优先降队列深度与非必要日志。
6. **单核共存**：WiFi 与 BLE 分时共用射频，已开 `CONFIG_ESP_COEX_SW_COEXIST_ENABLE=y`。极端情况下（BLE 连接事件密集 + 语音推流）会有偶发丢包——丢的是音频（本来就没出口），按键走独立队列，不做退避。

### 6.1 为什么 C3 做不了 UAC / 原生 USB HID（硬件原因，不是资源原因）

| 事实 | 依据 |
|---|---|
| C3 无 USB OTG 外设 | `soc_caps.h` 只有 `SOC_USB_SERIAL_JTAG_SUPPORTED`，没有 `SOC_USB_OTG_SUPPORTED`（带 OTG 的只有 S2 / S3 / P4） |
| USJ 不是可编程 USB 控制器 | 寄存器里只有一个双向 **EP1** FIFO（`ep1` / `ep1_conf.serial_in_ep_data_free` / `serial_out_ep_data_avail`，见 `hal/usb_serial_jtag_ll.h`），没有任何端点/描述符配置寄存器；VID `0x303A` / PID `0x1001`、CDC-ACM 类由 ROM 写死 → HID/UAC 都无法枚举 |
| UAC 还需要同步（isochronous）端点 | USB 音频靠每 1 ms 一个 ISO 包保证等时带宽；USJ 只有 bulk/interrupt |
| 资源其实绰绰有余（所以不是「不够」） | S3 版 UAC 实际开销：`CFG_TUD_AUDIO_EP_SZ_IN=34` B/帧（16 kHz×16 bit 单声道 = **32 B/ms**）、软缓冲 136 B、环形缓冲 6.4 KB、TinyUSB 约 50 KB；本工程 3 MB 分区余 59%，静态 DRAM 占 43% |
| BLE 也绕不过去 | `soc_caps.h` 无 ISO 能力，IDF 的 C3 控制器没有 LE Audio / Isochronous Channels |

**若以后要恢复音频（未实现，仅备选）**：

| 路线 | 做法 | 代价 / 体验 |
|---|---|---|
| A. CDC 传 PCM + PC 侧虚拟声卡 | USJ bulk 推 32 kB/s PCM + 电脑端程序写进 VB-Cable 之类的虚拟录音设备 | 纯软件；**需电脑常驻程序**，不是「插上就是麦克风」 |
| B. 外挂 USB 音频桥 | C3 用 I2S 输出 16 kHz PCM → CM108AH / PCM2912A 之类 USB Audio 桥 → 电脑识别为标准麦克风 | 要改板，BOM +3~8 元；**体验最接近原版** |
| C. 换带 OTG 的芯片 | S3（原方案，TinyUSB UAC 代码可直接复用）或 P4（OTG 2.0 HS） | 换料/改板；注意 **C6 / H2 / C5 同样没有 OTG** |

---

## 7. 上板自检清单

1. `idf.py -p COMx flash monitor` → UART0 出现 `receiver ready - Zhiyan Receiver (ESP32-C3)`
2. 串口（USB 口，非 UART）能收到 `Zhiyan Receiver (ESP32-C3) ready. ...`；发 `S?` 有 `S=0,0,00,0`
3. 手机/电脑蓝牙能搜到 `Zhiyan Receiver`，配对后系统出现键盘，`H?` 回 `H=host:1,...`
4. 手持配对成功后 `S?` 的 linked 变 1，灯从慢闪变常亮
5. 点 Yes → 电脑收到 Enter；按住 Voice → 修饰键按下，松开立即释放（灯快闪跟随）
6. 授时 `T<unix>` 后手持空闲屏显示时钟

---

## 8. 与原工程的边界

- 本目录**只读**引用了 `../components/common`（`EXTRA_COMPONENT_DIRS ../components`），未修改其中任何文件
- `../receiver`、`../handheld` 未改动任何文件（含 sdkconfig、CMakeLists、源码）
- 构建产物在 `build/`，可随时 `idf.py fullclean` 清掉
