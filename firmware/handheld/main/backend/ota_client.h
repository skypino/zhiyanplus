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
 * 【ACK 为什么不能在本任务/回调里直接发】
 *   ESP-NOW 的接收回调与发送完成回调都跑在同一个 WiFi 任务里。在接收回调里
 *   调用 radio_send() 会等上一包的发送完成 —— 而给"完成"的回调正被自己
 *   挡在后面, 于是必然超时、ACK 丢失, 接收端只能整块 (18 包) 重传。
 *   所以块 ACK / INFO 一律走 radio_send_async_chan()（radio_tx 任务真正发送）：
 *     · VK_PKT_OTA_ACK → RADIO_ASYNC_OTA_ACK：独占队列、FIFO、优先级最高，
 *       顺序与本会话的块顺序严格一致，后到的 INFO/业务包抢不到它前面；
 *       队列满时挤掉最旧的一条 ACK 而不是阻塞或静默丢，丢弃会计数
 *       (radio_txq_stats：queued/dropped/evicted/peak)，串口日志可见。
 *     · VK_PKT_OTA_INFO → RADIO_ASYNC_INFO：单槽合并，只保留最新状态快照，
 *       永远不会占用块 ACK 的队列名额。
 *
 * 【会话代数 gen】
 *   OTA_BEGIN 里带的 gen 会记录在 s_gen 并回带进每条 ACK。接收端用它丢弃
 *   上一代会话的迟到 ACK；手持端用它在"新代 BEGIN 到达"时先释放旧 handle
 *   再重新 begin（先 abort 后 begin，都由 ota_wr 任务串行执行）。
 *
 * 【升级期间必须做的防护】(由调用方保证, 见 ota_client_blocks_sleep 等)
 *   · 禁止进入 deep sleep —— 否则升级被腰斩
 *   · 关闭 eco 省电、RF 常开 —— 否则丢包率高到无法完成
 *   · 暂停音频上行 —— 音频会抢 ESP-NOW 带宽
 *
 * 【写入串行化】(本文件内部保证)
 *   esp_ota_begin / write / end / abort、esp_partition_read(回读校验)、
 *   esp_ota_set_boot_partition 全部只在 ota_wr 任务里执行, 并由 flash_enter()/
 *   flash_exit() 守护: 非本任务上下文或重入会被拒绝并打 ERROR。
 *   ABORT 与 FINISH 因此不可能并发进入 flash API —— 两者都是同一任务里的
 *   两个阶段, ABORT 请求在回调/tick 侧只登记标志位。
 */

/**
 * 初始化 OTA 写任务。必须在 radio 起来之后、可能收到 OTA 包之前调用。
 * 只有它建好，OTA_DATA 才有地方落盘。
 */
void ota_client_init(void);

/** 处理一个 OTA 相关包。返回 true 表示这个包被 OTA 模块消费了。 */
bool ota_client_on_packet(uint8_t type, const uint8_t *payload, uint8_t len);

/** 是否正在升级中 (用于关 eco / 停音频 / UI 进度 / 阻止息屏与深睡)。 */
bool ota_client_is_active(void);

/**
 * 是否应该阻止息屏与进入 deep sleep。
 *
 * 与 ota_client_is_active() 语义严格一致: 仅当 OTA 真正处于活动状态时返回 true
 * (从合法 OTA_BEGIN 入队起覆盖分区擦除、收包写 Flash、校验及重启前准备;
 * 普通连接、心跳、收到迟到包或升级中止/失败/超时清理后均返回 false)。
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
