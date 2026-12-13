#pragma once

#include <stdbool.h>
#include <stdint.h>

/** 无动作自动息屏的默认超时。 */
#define IDLE_TIMEOUT_MS_DEFAULT 20000u
/** eco 省电模式下的强制超时 (不覆盖用户设定)。 */
#define IDLE_TIMEOUT_MS_ECO 10000u
/** 用户可设定的超时范围 (主机下发单位是秒)。 */
#define IDLE_TIMEOUT_MS_MIN 5000u
#define IDLE_TIMEOUT_MS_MAX 600000u

/**
 * 息屏监控 —— 独立的低优先级任务, 不画屏、不碰 LVGL。
 *
 * 职责:
 *   1. 维护"最后一次活动"时间和超时/开关状态 (vk_idle 纯逻辑, 由 portMUX 保护);
 *   2. 状态翻转时只发一条通知: ui_task_set_blanked()。
 *      背光的真正开关由 UI 任务在"安全时刻"执行 (见 ui_task.c),
 *      避免出现 先亮背光→再整屏重绘 的闪屏。
 *   3. eco 模式的 10s 强制息屏只是临时覆盖, 关闭 eco 后恢复用户设定。
 *
 * 线程安全: idle_note_activity() 可以从按键任务、WiFi 回调等任意任务上下文调用。
 */
void idle_monitor_start(bool enabled, uint32_t timeout_ms);

/** 记录一次用户/主机活动: 清零计时器, 若已息屏则请求唤醒。 */
void idle_note_activity(void);

void idle_set_enabled(bool enabled);
bool idle_get_enabled(void);

void idle_set_timeout_ms(uint32_t timeout_ms);
uint32_t idle_get_timeout_ms(void);

/** eco 模式: 临时强制息屏 + 使用 IDLE_TIMEOUT_MS_ECO, 不动用户设定。 */
void idle_set_eco(bool eco);
bool idle_get_eco(void);

bool idle_is_blanked(void);
