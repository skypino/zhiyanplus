# vibe_receiver — ESP32-S3 接收端（原生 ESP-IDF **v6.0.1**）

USB 键盘 + CDC 命令通道 + UAC 麦克风 + ESP-NOW 接收端。  
本工程与 `../handheld`、`../receiver-C3` 使用**同一套构建环境**：原生 ESP-IDF v6.0.1、`idf.py`、
`sdkconfig.defaults` + `partitions.csv`，不依赖 PlatformIO。

原工程 `../receiver`（PlatformIO + `framework-espidf 5.5.5`）**保持原样、未做任何修改**，
本目录是它的 v6.0.1 移植副本，两者可并行存在、随时对照或回滚。

---

## 1. 快速开始

```powershell
. C:\Espressif\tools\Microsoft.v6.0.1.PowerShell_profile.ps1   # 与 handheld 同一套环境
cd E:\myproject\ESP32\zhiyan\zhiyan\firmware\receiver-V6.0.1
idf.py build
idf.py -p COM<N> flash monitor
```

详见 [`WINDOWS_BUILD.md`](WINDOWS_BUILD.md)（环境表、烧录、注意事项、回滚）。

目标芯片 `esp32s3`（**Waveshare ESP32-S3-Zero**，4 MB flash；模组另带 2 MB PSRAM，本工程沿用
原接收端的「不启用 PSRAM」配置，功能不受影响），控制台 **UART0 @115200**，
USB-OTG 口专供 TinyUSB（HID / CDC / UAC），因此 USB-Serial-JTAG 必须关闭。

---

## 2. 板型差异（S3-Zero vs 原 SuperMini）

| 项 | 原 SuperMini | 现 S3-Zero | 处理 |
|---|---|---|---|
| 板载 WS2812 状态灯 | GPIO48 | **GPIO21** | `main/board.h`：`PIN_STATUS_LED` = `GPIO_NUM_21`（可用 `-DPIN_STATUS_LED=GPIO_NUM_48` 覆盖） |
| flash | 4 MB | 4 MB | 无需改动（`sdkconfig.defaults` 已是 4 MB / QIO / 80 MHz） |
| PSRAM | 无 | 模组带 2 MB | 保持不启用（固件不依赖），需要时再开 `CONFIG_SPIRAM` |
| USB / 控制台 | OTG + UART0 | OTG + UART0 | 不变（GPIO19/20 走 USB，GPIO43/44 走 UART0，与 GPIO21 不冲突） |

状态灯行为（未配对蓝闪 / 已连接绿 / 说话琥珀 / 点亮即 `led_strip_refresh`）与灯序 `GRB` 均未变，
只换了引脚号；`status_led.c` 启动日志会打印 `WS2812 on GPIO21`，可用来确认。

## 3. 目录

```text
receiver-V6.0.1/
  CMakeLists.txt          # EXTRA_COMPONENT_DIRS ../components（共用 common 组件）
  sdkconfig.defaults      # 芯片 / flash / 分区 / 控制台 / WiFi（纯 ASCII）
  partitions.csv          # nvs + phy_init + 3 MB factory（与原版 1 MB 单 app 不同）
  main/
    app_main.c            # 队列调度、语音键状态机、心跳
    radio.c               # ESP-NOW STA + 配对（NVS 持久化）
    audio_ring.c          # StreamBuffer 音频环形缓冲
    status_led.c          # WS2812 状态灯（led_strip v3 API）
    usb/
      tusb_config.h       # 设备栈配置：CDC + HID + UAC1 麦克风
      usb_descriptors.c   # 设备/配置/字符串/报告描述符
      vk_usb.c            # HID 上报、CDC 命令行、UAC 音频喂数
  managed_components/     # 由 idf.py 解析生成（仓库根目录 .gitignore 已忽略）
```

---

## 4. 从 5.5.5 / PlatformIO 到 6.0.1 的迁移清单

| # | 位置 | 5.5.5（PlatformIO） | v6.0.1（本工程） |
|---|---|---|---|
| 1 | 构建入口 | `platformio.ini` + `disable_usj.py` + `sdkconfig.esp32s3` | 删除，改 `CMakeLists.txt` + `sdkconfig.defaults` + `idf.py`（与 handheld 同构） |
| 2 | `main/idf_component.yml` | `idf>=5.1`、`espressif/tinyusb ~0.17.0`、`led_strip ^2.5.0` | `idf>=6.0`、`espressif/tinyusb ^0.21.0`、`led_strip ^3.1.1` |
| 3 | `main/CMakeLists.txt` | `REQUIRES common driver esp_wifi nvs_flash esp_timer usb led_strip` | `driver`/`usb` 已从 IDF 移除：改 `PRIV_REQUIRES esp_driver_gpio esp_driver_rmt esp_hw_support espressif__tinyusb espressif__led_strip` |
| 4 | `usb_phy.h` | 核心 `usb` 组件 | 移入 `esp_hw_support/include/esp_private/usb_phy.h`（`usb_new_phy()` 签名未变，仍由应用初始化 PHY） |
| 5 | TinyUSB | IDF 5.x 内置 `tinyusb` 组件 | IDF 6 **不再内置**，直接依赖 `espressif/tinyusb` 0.21.0~6；**未**改用 `esp_tinyusb` v2：它会把自带的 `include/tusb_config.h` 强加到 tinyusb 目标上，冲突发生在 `CFG_TUD_*` 配置层（类集合/缓冲区尺寸），而不是描述符回调层 |
| 6 | `tusb_config.h` 注入 | `target_include_directories(${tusb_lib} PUBLIC usb)` | 改为 `BEFORE PUBLIC`，保证本工程配置优先于组件自带默认值 |
| 7 | WS2812 | `led_strip` 2.x：`led_pixel_format = LED_PIXEL_FORMAT_GRB` | `led_strip` 3.x：`color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB`（2.x 依赖的 legacy RMT 驱动已从 `esp_driver_rmt` 删除） |
| 8 | UAC 描述符 | `TUD_AUDIO_MIC_ONE_CH_DESC_LEN` / `_DESCRIPTOR(...)`（0.17 里其实就是 UAC2 + IAD） | `TUD_AUDIO20_MIC_ONE_CH_DESC_LEN` / `TUD_AUDIO20_MIC_ONE_CH_DESCRIPTOR(...)`。**必须用 AUDIO20**：0.21 拆出的 AUDIO10(UAC1) 模板没有 IAD，本设备是 `MISC/COMMON/IAD` 复合设备，音频功能(if3+if4)缺 IAD 时 Windows 不建音频功能节点 → 麦克风列表里根本没有设备 |
| 9 | 音频回调 | `tud_audio_tx_done_pre_load_cb()` 里填包 | 0.19+ 删除该钩子：`audio_pump()` 在 `usb_task` 内按 1 ms 节奏 `tud_audio_write()`；`tud_audio_set_itf_cb()` 跟踪 alt 0/1（未开流不灌 FIFO，开流先清 FIFO），积压时按 `tu_fifo_remaining()` 补帧、短写不丢节奏；`tud_audio_tx_done_isr()` 留空实现（ISR 不碰 StreamBuffer） |
| 10 | 音频控制请求 | `audio_desc_channel_cluster_t`，且时钟源 SET 一律 `return false` | 结构体改名 `audio20_desc_channel_cluster_t`；时钟源（实体 4）的 SET_CUR 采样率改为接受（部分主机会无视描述符里的只读位硬发，stall 会让它放弃开流）；UAC2 的 TX 包长由驱动根据我们对时钟 GET_CUR 的应答推导 |
| 11 | flash / 分区 | 4 MB，默认单 app（1 MB） | `CONFIG_ESPTOOLPY_FLASHSIZE="4MB"` + QIO/80 MHz + `partitions.csv`（3 MB factory），否则约 760 KB 镜像加 TinyUSB 后余量过紧 |
| 12 | 控制台 | `CONFIG_ESP_CONSOLE_UART_NUM_0`（6.0 已无此符号） | 只留 `CONFIG_ESP_CONSOLE_UART_DEFAULT` + `SECONDARY_NONE` + `USJ_ENABLE_USB_SERIAL_JTAG=n` |
| 13 | 链接 | — | `main/CMakeLists.txt` 增加链接锚点 `-Wl,-u,tud_descriptor_device_cb`：链接行里 `libespressif__tinyusb.a` 出现多次而 `libmain.a` 只扫一次，`usbd.o` 是由后一次出现的 tinyusb 归档引入的，那时 `libmain.a` 已扫过 → 不锚定就报 `undefined reference to tud_descriptor_device_cb` |
| 14 | 描述符自检 | — | `usb_descriptors.c` 增加 4 条 `_Static_assert`：配置描述符总长 == 数组长度（232 B）、单声道、16 bit 子帧、等时 IN 端点能装下 1 ms PCM；宏与配置不一致时编译期报错，而不是上板后不枚举或变哑音 |

`radio.c` / `app_main.c` / `audio_ring.c` 的 ESP-NOW、NVS、esp_timer、FreeRTOS 接口在 v6.0.1 下无需改动。

---

## 5. 验证情况

本工程已在 **ESP-IDF v6.0.1（xtensa-esp-elf 15.2.0_20251204）** 下从零编译通过：

```text
vibe_receiver.bin  binary size 0xbe3c0 bytes (779,200 B)
smallest app partition 0x300000 bytes → 0x241c40 bytes (75%) free
构建期间本工程源码无 warning（IDF 默认 -Werror 语义下通过）
4 条描述符 _Static_assert 全部通过（wTotalLength == 数组长度 == 232 字节）
配置描述符反解确认：CDC IAD(if0-1) + HID(if2) + 音频 IAD(if3-4, class 0x01, proto 0x20)
+ UAC2 CS_AC(bcdADC 0x0200) + Clock Source 实体 4 + 等时 IN 端点 0x84 / 34 B / 1 ms
```

**尚未做硬件在环验证**（本机无板可插）：USB 枚举、HID 打字、CDC 命令、UAC 录音、
WS2812 颜色、ESP-NOW 配对与授时都需要上板确认。首板验证建议顺序见
`WINDOWS_BUILD.md` §6。

---

## 6. 主机侧故障对照

| 现象 | 最可能原因 | 确认方法 |
|---|---|---|
| 设备管理器里连"Zhiyan Receiver"复合设备都没有 | USB 没枚举：USJ 抢占 PHY / 数据线只供电 / `tusb_init` 失败 | 换数据线；`sdkconfig` 里确认 `CONFIG_USJ_ENABLE_USB_SERIAL_JTAG=n`；看 UART0 日志有没有 `Zhiyan Receiver USB up` |
| 有键盘、有 CDC，但"声音"里没有麦克风 | **音频功能缺 IAD**（本轮已修）或用了 UAC1 模板 | 反解描述符：音频 if3 前必须有 `0B` 类型 IAD（firstIf=3, nIf=2, class=0x01）；Linux 上 `lsusb -v -d 303a:1003` 能看到 `Interface Association Function` 段 |
| 麦克风出现了但录音全 0 | 主机没开流（alt 0）、或发送端没配对（`radio_send_audio` 未配对直接返回 false） | 接收端 CDC `S?` 看 `linked=1`；按住 Voice 时看接收端日志 `key 0 down` |
| 录音里是"滋滋"底噪 | 供电噪声 / 增益过高 | 与 UAC 无关，调 `handheld/main/mic.c` 的 `MIC_GAIN`、`LIM_THRESH` |
| 麦克风在、录音**全 0** | ①UAC FIFO 欠载 → 类驱动发 0 字节包（本轮已修：预灌 3 帧 + `tud_task_ext(1ms)`）②手持没发音频 ③手持发出的是静音 PCM | 按住 Voice 3 s 后，在 CDC 里敲 `A?`，按 §7 的表判断 |

Windows 上 UAC2 需要 **Windows 10 1703 及以上**（更早版本只有 UAC1 驱动）。

## 7. 音频链路诊断（CDC `A?`）

按住 Voice 约 3 秒（正常音量近讲），然后在接收端 CDC（USB 那个串口）敲 `A?`：

```text
A=pkts=398 smp=47760 peak=5123 opeak=5123 drop=0 uac=95520 fill=112 alt=1
   │      │      │         │         │        │       │      └ 主机是否选中 AS alt 1
   │      │      │         │         │        │       └ UAC FIFO 当前字节（满 136）
   │      │      │         │         │        └ 本次查询区间内写进 UAC 的字节数
   │      │      │         │         └ 被 live 门直接丢弃的音频包数
   │      │      │         └ 真正写进 UAC 的 PCM 峰值（出口侧，未补零）
   │      │      └ 收到的 PCM 峰值（入口侧）
   │      └ 收到的样本总数（3 秒 @16 kHz ≈ 48000）
   └ 收到的音频包数（120 样本/包 = 7.5 ms → ≈133 包/秒）
```

`pkts/smp/drop/uac` 是**距上次查询的增量**；`peak/opeak` 是区间峰值，**每次查询后清零**（连敲两次第二次必然接近 0，别当成静音）。

判读表：

| 读数 | 含义 | 下一步 |
|---|---|---|
| `pkts≈400`、`smp≈48000` | 包率/采样率都对 | 看 `peak` |
| `pkts=0`、`drop=0` | 手持根本没发音频 | 查发送端：`handheld/main/mic.c` 的 I2S/供电/声道（左声道取值） |
| `pkts=0`、`drop>0` | 音频到了但被 `audio_ring_is_live()` 挡住 | 接收端没认为 Voice 按住（KEY DOWN 丢包），查按键包重试 |
| `pkts>0`、`peak=0` | 收到的是静音 PCM | 手持麦克风/门限：`MIC_GAIN=2`、`GATE_OPEN=480`；近讲仍 0 查 I2S 左声道与供电 |
| `pkts>0`、`peak>0`、`opeak=0` | 有声音但没进 UAC | `alt=0` → 主机没开流；否则是 pump 没跑（看 `fill`） |
| `pkts>0`、`peak>0`、`opeak>0`、`uac>0` | 设备侧全链路正常 | 主机侧：录错设备 / 隐私设置 / 设备被禁用 |
| `fill` 长期 < 64 或贴着 136 | 喂数与消费不匹配 | 贴 0/低位=欠载（类驱动会发 0 字节包），贴满=主机没在取 |

`uac` 只在主机选中 alt 1 时累加（`alt=0` 时写进去的静音不计），所以 `uac>0` 代表"确实有为宿主排队的数据"。

## 8. CDC 命令面（与原版完全一致）

```text
K? / K mm:cc,... / K!     # 快捷键查询 / 设置 / 恢复默认
B? / B <0-255>            # 手持背光 PWM
I? / I 0|1                # 闲置息屏
E? / E 0|1                # 射频省电（ESP-NOW connectionless）
T? / T<unix>              # 授时（并推给手持）; T? 回复 T=北京时间
S?                        # S=linked,bat,flags,北京时间(UTC+8)
P? / P!                   # 绑定查询 / 清绑定重配
O #RRGGBB WORD / O!       # OSD 推词 / 清除
```

手持侧行为（Yes+No 长按清配对、开机 45 s 配对窗口、未授时跑小狗）不受本次迁移影响：
协议与 `components/common` 共用代码一字未改。
