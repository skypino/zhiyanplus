# OTA 传输逻辑模拟验证

纯 Python，不需要硬件。验证两件事：

1. **块内丢包后整块重传能恢复**（对应 `ota_client.c` 的 `index==0` 重开块逻辑）
2. **单比特翻转被块 CRC16 检出且不写入 flash**

```bash
python3 tools/ota_sim/sim.py
```

## 这个脚本能证明什么

- 状态机分支自洽：在"整块从 index 0 无损重传"的假设下，丢任意位置的包都能恢复
- CRC16 计算与 C 实现同源（多项式 0x1021、初值 0xFFFF）

## 不能证明什么

- **不是跑真代码**：`Handheld.feed()` 是按 `ota_client.c` 语义重写的，不含真实的
  `s_filled`/`s_cur_index` 状态，也不经过编译器优化
- 不覆盖并发（`ota_wr` 任务 vs WiFi 回调）、`esp_ota_*` 语义、超时与 ACK 丢失
- 硬编码 `DATA_MAX=234`，不解析 `vk_ota_data_t` 的实际布局与字节序

真机验证清单见 `docs/OTA_DESIGN.md` §9。
