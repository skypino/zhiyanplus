#pragma once

#include <stdbool.h>
#include <stdint.h>

/*
 * 手持端 OTA 接收器。
 *
 * 从 ESP-NOW 收固件并写入"另一个"app 分区, 收齐校验后切换启动分区并重启。
 *
 * 【为什么先缓冲整块再写 flash】
 *   写 flash 期间 cache 会被禁用, WiFi 中断可能丢失 —— 边收边写会大量丢包。
 *   所以按"块"收: 攒满一块 (默认 4 KB) 到 RAM, 校验通过才一次性
 *   esp_ota_write()。写的过程中接收端在等块 ACK, 不会继续发, 天然没有丢包窗口。
 *
 * 【为什么不做包重组表】
 *   乱序包直接丢弃, 靠接收端整块重传来补。手持端 RAM 紧张 (无 PSRAM),
 *   维护位图/链表不值得 —— 块只有 18 个包, 整块重传的代价很小。
 *
 * 【升级期间必须做的防护】(由调用方保证, 见 ota_client_blocks_sleep 等)
 *   · 禁止进入 deep sleep —— 否则升级被腰斩
 *   · 关闭 eco 省电、RF 常开 —— 否则丢包率高到无法完成
 *   · 暂停音频上行 —— 音频会抢 ESP-NOW 带宽
 */

/**
 * 初始化 OTA 写任务。必须在 radio 起来之后、可能收到 OTA 包之前调用。
 * 只有它建好，OTA_DATA 才有地方落盘。
 */
void ota_client_init(void);

/** 处理一个 OTA 相关包。返回 true 表示这个包被 OTA 模块消费了。 */
bool ota_client_on_packet(uint8_t type, const uint8_t *payload, uint8_t len);

/** 是否正在升级中 (用于关 eco / 停音频 / UI 进度)。 */
bool ota_client_is_active(void);

/**
 * 是否应该阻止进入 deep sleep。
 *
 * 比 is_active() 更宽松: 除了"正在升级", 还包括收到 OTA 包后的 2 分钟宽限窗口。
 * 深睡/息屏判断必须用这个而不是 is_active() ——
 * 否则"用户点了开始、web 还在算 CRC32"那段空窗里设备会睡过去。
 */
bool ota_client_blocks_sleep(void);

/** 当前进度 0..100, 非升级状态返回 0。 */
uint8_t ota_client_progress(void);

/** 周期性调用 (app 主循环里), 处理超时。 */
void ota_client_tick(uint32_t now_ms);

/**
 * 开机自检: 如果本次是从 OTA 新分区启动的, 标记为有效以取消回滚。
 * 必须在 app_main 早期调用 —— 否则一次意外复位就会回滚掉刚升上去的固件。
 */
void ota_client_confirm_boot(void);
