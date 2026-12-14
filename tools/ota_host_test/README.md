# ota_relay 宿主仿真测试

把**真实的** `firmware/receiver-V6.0.1/main/ota_relay.c` 编进一个 x86-64 程序，
用桩替换 FreeRTOS / ESP-IDF / USB CDC / ESP-NOW，再配一个"手持端模拟器"
（行为对齐 `firmware/handheld/main/backend/ota_client.c`）和一个独立的
web 侧编解码器，在没有硬件的情况下跑完整 OTA 会话。

```bash
./tools/ota_host_test/run.sh              # 编译 + 跑全部用例
OTA_TEST_VERBOSE=1 ./tools/ota_host_test/run.sh   # 同时打印 ota_relay 的日志
```

依赖：`cc`（gcc/clang）、`pthread`。不需要 ESP-IDF，也不需要板子。

## 覆盖什么

| 用例 | 内容 |
|---|---|
| T1 | 文本命令与 `0xA5 0x5A` 二进制帧的分类；假帧头 → RESYNC，残行被抑制 |
| T2 | 一次完整升级（CRC32 + 3 块 + FINISH），USB 字节按 1..7 B 随机分片到达 |
| T9 | **连续 3 代会话**都成功，gen 单调递增（对应现场"第二次升级崩"的形态） |
| T10 | 上一代会话的迟到 ACK **不得**确认这一代的块（会话代数 gen 校验） |
| T12 | 会话还在 RECEIVING 时又来 START：先给手持端 `OTA_ABORT`，再开新代 |
| T11 | ABORT 幂等：两帧 ABORT 只产生一次 `OTA_ABORT` |
| T13 | FINISH 幂等：DONE 之后重复 FINISH 回 OK，且不重发 `OTA_END` |
| T14 | 注入 `ESP_ERR_ESPNOW_NO_MEM`：本块回 FAIL 但会话保留，队列恢复后重发即成功 |
| **T17** | BEGIN 连回 BUSY、块连回 3 次 BUSY：BUSY 不吃重传次数，预算不退让 |
| **T18** | 手持端回 RETRY → 整块重发（≥2 轮 18 包）后成功 |
| **T19** | 手持端回 FAIL → 接收端回 FAIL + `OTA_ABORT`，且**立刻能重新升级** |
| **T20** | 已确认块被 web 重发 → 秒回 OK 且**不重复占用空口**（同块去重） |
| **T21** | 64 块 / 256 KB 长跑（STAT 每 16 块、水位、多块账本） |
| T4 | USB 帧 CRC16 坏 → 回 FAIL（否则 web 干等到 8 s 超时） |
| T6 | `block_size > 4096` 在 START 阶段被拒 |
| T7 | 非接收态收到 CHUNK → FAIL（不会误写 flash） |
| T16 | 空闲态 START 不会白发 `OTA_ABORT`（否则手持端丢弃随后的 BEGIN，白等 5 s） |
| T5 | 接收端发出的每一帧 CRC16 都正确（web 侧独立实现解码） |
| T15 | `ota_relay_report_last_crash()` 冒烟——**信息项，不计入断言**（原来写成恒真断言，复核后改掉） |

| **T23** | 慢空口（400 ms/包）：不拖到 7.2 s，按预算收场并回 FAIL（**上界**断言） |
| **T24** | 无线 FAULT 1.2 s：不烧重传次数，等恢复后本块仍成功 |

| **T25** | OTA 期间 LED 全灭 + 发射功率进入/退出严格配对（含中途取消、功率设置失败注入） |

合计 **24 条断言**（T15 为信息项）。

> **已知覆盖缺口（独立审计 A7 指出）**：`send_block()` 里"剩余预算 < `OTA_PKT_MIN_BUDGET_MS`(150 ms)
> 就不再提交下一包"这道闸门，以及"radio 判回调丢失 300 ms > 调用方切片 120 ms"这一条，
> 目前只有代码级验证，没有断言守护 —— 宿主桩的"提交"是零耗时，构造不出"预算只剩 1 ms
> 时提交"的场景。T23 只守住了上界（不会越跑到 7.2 s）。要补这一条，需要让桩模拟
> 真实回调延迟分布（可注入 0~350 ms），属于后续工作。

手持端模拟器现在会按 `firmware/handheld/main/backend/ota_client.c` 的行为回
OK / BUSY / RETRY / FAIL，并在 BEGIN 阶段模拟"分区还在擦 → BUSY"；
块的 CRC16 不匹配用 RETRY 注入，`esp_ota_write` 失败用 FAIL 注入。

`T10` 与 `T12` 是**有牙齿**的：把 gen 校验/teardown 去掉再编译，这两条会失败
（见下文的"变异测试"）。

## 不覆盖什么（必须真机验证）

* 真实 ESP-NOW 空口：丢包率、TX buffer 池耗尽、发送完成回调时序、信道干扰。
* 真实 Flash：`esp_ota_begin` 擦除耗时、`esp_ota_write` 的 20~40 ms 写块、
  `esp_ota_end` 的镜像校验、`esp_ota_set_boot_partition` 与回滚状态机。
* 真实 USB：TinyUSB CDC 流控、`tud_cdc_write` 短写、UAC 与 CDC 并发。
* 复位原因取证：`ESP_RST_PANIC / INT_WDT / TASK_WDT / BROWNOUT` 的区分
  需要真机日志（本仓已把字段写进 `RTC_NOINIT`，见 `ota_relay_report_last_crash()`）。
* 手持端 `ota_client.c` 的 flash 侧行为（本测试用模拟器替代，未编译该文件）。

## 变异测试（验证用例有效性）

```bash
# 去掉会话代数校验 + 会话中 START 的 teardown，T10 / T12 必须变红
sed -e 's/if (got_gen != 0 \&\& gen != 0 \&\& got_gen != gen) {/if (0) {/' \
    -e 's/session_teardown("new START", true);/session_reset();/' \
    firmware/receiver-V6.0.1/main/ota_relay.c > /tmp/ota_relay_mut.c
cc -std=gnu11 -O1 -w -Itools/ota_host_test/stubs \
   -Ifirmware/components/common/include -Ifirmware/receiver-V6.0.1/main \
   -o /tmp/mut_test tools/ota_host_test/test_main.c /tmp/ota_relay_mut.c \
   firmware/components/common/src/vk_protocol.c -lpthread
/tmp/mut_test
```

实测三组变异，各自都被抓住：

| 变异 | 变红的用例 |
|---|---|
| 去掉 `gen` 校验 + 会话中 START 的 teardown | T10、T12 |
| 去掉"已确认块去重" | T20、T21 |
| 去掉 `OTA_TXFAULT_MAX_WAIT`（TXFAIL 立刻烧完次数） | T24 |
| RETRY 不再整块重发 | T18 |

原版 **20 条断言全绿**。
