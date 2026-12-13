# 决策记录：蓝牙模式下不做音频

> 状态：**已决策，不实现**
> 结论：语音走 ESP-NOW → USB 接收棒（电脑识别为 USB 麦克风）。
> BLE 媒体模式只做 HID 键盘（↑ / Space / ↓）。

---

## 1. 问题

需求是「蓝牙模式下也要能把麦克风音频传出去」。
更进一步的目标是：手机把设备识别为**蓝牙麦克风**（像蓝牙耳机那样，
系统录音机、通话、微信语音都能选它作输入源）。

## 2. 为什么在 ESP32-S3 上做不到

`components/soc/esp32s3/include/soc/soc_caps.h` 里与蓝牙相关的能力只有：

```c
#define SOC_BT_SUPPORTED      1
#define SOC_BLE_SUPPORTED     1
#define SOC_BLE_50_SUPPORTED  1
```

**没有 `SOC_BT_CLASSIC_SUPPORTED`，也没有 ISO 同步通道能力。**

而「系统级蓝牙麦克风」只有两条实现路径，两条 S3 都缺硬件：

| 路径 | 需要的硬件 | S3 |
|---|---|---|
| HFP / HSP（蓝牙耳机那种麦克风） | 经典蓝牙 BR/EDR + SCO 音频通道 | ❌ |
| LE Audio（LC3） | BLE ISO 同步通道 | ❌ |

对照其他芯片：

```c
// esp32（原版）
#define SOC_BT_CLASSIC_SUPPORTED  (1)   /* 有经典蓝牙 */

// esp32s3
#define SOC_BLE_50_SUPPORTED      (1)   /* 只有 BLE 5.0, 无经典蓝牙 */
```

IDF 自身是支持 HFP 的（`esp_hf_client_api.h` / `esp_hf_ag_api.h`），
但 S3 编译时这些 profile 根本不参与——硬件上不存在那条链路。

## 3. 试过并放弃的方案：BLE 自定义 GATT 音频流

曾实现过一版：自定义 GATT 服务 `0xA100` + 特征 `0xA101`（NOTIFY），
把 16 kHz / 16-bit / 单声道 PCM 推给手机，2M PHY + MTU 517。

**放弃原因**：手机系统不会把自定义 GATT 特征注册为音频输入设备。
它只是普通数据特征，必须配套自研 App 才能收到。
达不到「检测到蓝牙麦克风」的目标，留着是死代码，已删除。

## 4. 当前方案：ESP-NOW → USB 接收棒

```
手持机 (ESP32-S3)               接收棒 (ESP32-S3/C3)
  mic 16kHz  ──ESP-NOW AUDIO──▶  USB Audio Class
                                          │
                                          ▼
                                    电脑 / 树莓派
                                 识别为标准 USB 麦克风
```

| 项 | 值 |
|---|---|
| 音频帧 | 120 samples × int16 = 240 B / 包，7.5 ms 一帧 |
| 协议 | `VK_PKT_AUDIO (4)` |
| 电脑侧 | 标准 USB 麦克风，系统原生支持，无需 App |

这是本项目的**主通道**，与 BLE 媒体模式互斥：
开机不按键 → ESP-NOW；开机按住 Yes 1.5 s → BLE HID 键盘。

## 5. 如果将来确实需要「手机识别为蓝牙麦克风」

S3 单芯片无解，只有两条路：

| 方案 | 做法 | 代价 |
|---|---|---|
| **加经典蓝牙音频模块** | S3 用 I2S 把 PCM 送给 BM83 / CSR8645 之类模组，模组做 HFP HF 对接手机 | 加一颗模组 + PCB 改动，S3 固件只需把音频出口从 ESP-NOW 换成 I2S |
| **换主控为 ESP32 原版** | 用 IDF 现成的 `esp_hf_client_*` | 改 PCB，失去 S3 的 USB-OTG / JTAG，RAM 从 512KB 起 |

外挂模块方案的固件改动最小：`mic.c` 的采样回调目标从 `radio_send_audio()`
换成 I2S 写入即可，上层状态机、按键、UI、低功耗全部不动。

## 6. 相关的其他约束（记录备查）

- BLE 模式下 `mic_init()` 不会被调用：`app_core_start()` 只在 ESP-NOW 通道执行，
  而 BLE 通道走 `ble_media_run()` 那条不返回的路径。这是有意的——该通道不采集音频。
- 深度睡眠唤醒后按 RTC 里记录的通道恢复（见 `POWER.md` §7）。
