# Windows 侧构建与烧录（原生 ESP-IDF v6.0.1）

> 本工程由 `../receiver` 移植而来：原工程使用 PlatformIO（pioarduino `espressif32` +
> `framework-espidf 5.5.5`），本工程改为与 `../handheld`、`../receiver-C3` **完全同构**的
> 原生 ESP-IDF 工程：CMakeLists + `sdkconfig.defaults` + `partitions.csv` + `idf.py`，不再依赖 PIO。
> 原工程 `../receiver` 未做任何改动，可继续用 PIO 构建，互不影响。

---

## 1. 环境（与 handheld 完全一致）

| 项 | 值 |
|---|---|
| IDF 版本 | **6.0.1** |
| `IDF_PATH` | `D:\ProgramFiles\ESP\v6.0.1\esp-idf` |
| `IDF_TOOLS_PATH` | `C:\Espressif\tools` |
| 工具链 | `xtensa-esp-elf 15.2.0_20251204` |
| Python | `C:\Espressif\tools\python\v6.0.1\venv` |
| 目标芯片 | `esp32s3`（Waveshare **ESP32-S3-Zero**，4 MB flash；板载 WS2812 在 **GPIO21**） |

## 2. 激活环境

**方式 A（推荐）**：PowerShell 里 source 安装器生成的 profile

```powershell
. C:\Espressif\tools\Microsoft.v6.0.1.PowerShell_profile.ps1
```

**方式 B**：cmd 里用 export 脚本

```cmd
call D:\ProgramFiles\ESP\v6.0.1\esp-idf\export.bat
```

**方式 C**：VS Code 里直接用 ESP-IDF 扩展（指向同一个 IDF）。

自检：

```powershell
idf.py --version      # ESP-IDF v6.0.1
$env:IDF_PATH         # D:\ProgramFiles\ESP\v6.0.1\esp-idf
```

## 3. 构建

```powershell
cd E:\myproject\ESP32\zhiyan\zhiyan\firmware\receiver-V6.0.1
idf.py build
```

首次构建会由组件管理器联网解析两个托管组件（约 19 MB，解析结果已在本目录的
`managed_components/` + `dependencies.lock` 里，联网后不必重新下载）：

```text
espressif/tinyusb   0.21.0~6
espressif/led_strip 3.1.1
```

若想强制重新解析（换了网络或想升级）：

```powershell
Remove-Item -Recurse -Force build, managed_components, dependencies.lock, sdkconfig
idf.py set-target esp32s3
idf.py build
```

产物：`build\vibe_receiver.bin`（app，必须 < 0x300000 = 3 MB）、
`build\bootloader\bootloader.bin`、`build\partition_table\partition-table.bin`。

实测尺寸：**779,200 B**（0xbe3c0），分区剩余 **75%**。

## 4. 烧录与监视

```powershell
idf.py -p COM<N> flash monitor      # Ctrl+] 退出 monitor
```

注意：控制台在 **UART0 @115200**（板载 USB 转串口），**不是** OTG 口；
OTG 口枚举后是 HID 键盘 + CDC + 麦克风三合一设备。

## 5. 配置来源与注意事项

- **flash 4 MB / QIO / 80 MHz**：写在 `sdkconfig.defaults`；`partitions.csv` 需要 3.1 MB，
  默认的「单 app 1 MB」分区表放不下（原 PIO 工程正是踩在 1 MB 边上）。
- **`sdkconfig.defaults` 必须保持纯 ASCII**：中文 Windows 上 `idf.py` 用系统 ANSI 代码页解
  子进程输出，非 ASCII 会让它抛 `UnicodeEncodeError`，看起来像工具链坏了。
- **板型 = Waveshare ESP32-S3-Zero，状态灯在 GPIO21**：`main/board.h` 的
  `PIN_STATUS_LED` 已从原 SuperMini 的 GPIO48 改成 `GPIO_NUM_21`（该宏带 `#ifndef` 保护）。
  换脚两种方式：① 直接改 `board.h`；② 不动源码，在 `main/CMakeLists.txt` 末尾加一行
  `target_compile_definitions(${COMPONENT_LIB} PRIVATE PIN_STATUS_LED=GPIO_NUM_48)`。
  上电看 UART0 日志 `WS2812 on GPIO21` 即可确认编译进去的是哪个脚。
- **控制台 = UART0，USJ 必须关闭**：`CONFIG_ESP_CONSOLE_SECONDARY_NONE=y` +
  `CONFIG_USJ_ENABLE_USB_SERIAL_JTAG=n`。USB-Serial-JTAG 会占用与 TinyUSB 共享的 PHY，
  开着就会出现「CDC/HID 永远不枚举」。
- **组件名**：v6 里 `driver` 伞组件被裁剪（只剩 i2c / touch_sensor / twai，gpio、rmt
  不再经它透传）、`usb` 组件与内置 `tinyusb` 组件已移出 IDF
  （`usb_phy.h` → `esp_hw_support`；TinyUSB → 托管组件）。
  `main/CMakeLists.txt` 里已按新名字写好，改动前先看文件里的注释。
- **没有 TinyUSB 的 Kconfig**：`CONFIG_TINYUSB_*` 属于 `espressif/esp_tinyusb` 那一套，
  本工程不采用它（理由见下），设备栈的全部类配置在 `main/usb/tusb_config.h`。
- **链接锚点**：`main/CMakeLists.txt` 的 `-Wl,-u,tud_descriptor_device_cb` 不要删。
  没有它就会报 `undefined reference to tud_descriptor_device_cb`：链接行里
  `libespressif__tinyusb.a` 出现多次、`libmain.a` 只扫一次，`usbd.o` 由后出现的那次
  tinyusb 归档引入，此时 `libmain.a` 已经扫过。
- **为什么不用 `espressif/esp_tinyusb` v2**：它会把自带的 `include/tusb_config.h`
  强加到 tinyusb 目标上（冲突在 `CFG_TUD_*` 配置层：类集合、缓冲区尺寸），还接管了
  描述符装配与 USB 任务；本工程沿用原版「裸 `tusb_init()` + 应用自管 `tusb_config.h` +
  应用自建 `tud_task()` 任务 + 应用自管 PHY」的架构，改动面最小。
- **UAC 喂数与 UAC 版本**：TinyUSB 0.19+ 删除了 `tud_audio_tx_done_pre_load_cb()`，
  音频改由 `vk_usb.c` 的 `audio_pump()` 在 `usb_task()` 里按 1 ms 节奏
  `tud_audio_write()`；`tud_audio_set_itf_cb()` 跟踪主机是否选中 AS alt 1（未开流不灌 FIFO，
  开流前先清 FIFO，避免把空闲期的陈旧 PCM 吐给主机），落后时按 FIFO 余量补帧。
  麦克风是 **UAC2**（`TUD_AUDIO20_*` 描述符，与原工程 0.17 模板同构）：
  **不要换成 `TUD_AUDIO10_*`（UAC1）**——那套模板没有 IAD，本设备 `bDeviceClass=EF/02/01`
  是 IAD 复合设备，音频功能(if3+if4)缺 IAD 时 Windows 只会枚举出键盘和串口，
  麦克风列表里什么都没有（诊断方法见 README §6）。UAC2 需要 Windows 10 1703+。
- **描述符自检**：`usb_descriptors.c` 有 4 条 `_Static_assert`——配置描述符总长 ==
  数组长度（232 B）、UAC2 模板恒为单声道、16 bit 子帧、等时 IN 端点装得下 1 ms PCM。
  升级 TinyUSB 后若某个 UAC1 子描述符尺寸或端点容量对不上，编译期就报错，
  而不是上板后「设备不出现」或「麦克风是哑的」。

## 6. 首次上板验证顺序（建议）

1. `idf.py -p COM<N> monitor`：看到 `receiver ready — Zhiyan Receiver`（UART0）。
2. 插 OTG 口到电脑：设备管理器出现「Zhiyan Receiver」复合设备，麦克风列表多出「Zhiyan Mic」。
3. 电脑串口里敲 `K?`、`S?`、`P?`，确认 CDC 命令通道应答（`K=..,..,..` / `S=0,..` / `P=none open=1`）。
4. 手持开机靠近：45 s 配对窗口内自动配对，日志 `paired xx:xx:... time=...`；
   WS2812 由蓝色慢闪转绿。
5. 按住 Yes 说话：状态灯转琥珀色，电脑端录音应用应收到 16 kHz 单声道 PCM。
   若录到全 0，先别怀疑麦克风——在接收端 CDC 敲 `A?`（按住 Voice 3 秒后再敲）：
   `pkts≈400 / smp≈48000 / peak>0 / opeak>0 / uac>0 / fill≈112` 才说明设备侧链路正常，
   否则按 README §7 的判读表定位（包率为 0 是发送端，peak=0 是静音 PCM，uac=0 是 UAC 侧）。
6. 电脑发 `T<unix>` 授时：手持空闲屏从跑动小狗切换为时钟。

## 7. 回滚 / 对照

原工程 `../receiver` 一行未改，随时可用：

```cmd
cd E:\myproject\ESP32\zhiyan\zhiyan\firmware\receiver
pio run -e esp32s3 -t upload
```

两个工程不要同时占用同一个 COM 口；烧录哪个就断开另一个。
