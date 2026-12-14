#pragma once

#include "vk_ui.h"

#include <stdbool.h>

/*
 * 前台 (UI 任务) 的对外接口 —— 后台只依赖这个头, 不依赖 LVGL。
 *
 * 数据流:
 *   后台 (app_core)  ──ui_task_post_model()──▶  [覆盖式邮箱]  ──▶ UI 任务 (LVGL)
 *   息屏监控 (idle)  ──ui_task_set_blanked()─▶  [状态位 + 通知]
 *
 * 线程安全: 两个函数都可以从任意任务上下文调用; 它们不触碰 LVGL 对象,
 * 只写受 portMUX 保护的邮箱/标志并给 UI 任务发通知。所有 LVGL 调用
 * (以及 SPI 刷屏) 都只发生在 UI 任务里, 因此不需要 LVGL 锁。
 */
void ui_task_start(void);

/** 发布一帧 UI 模型 (只保留最新一帧, 旧的直接覆盖)。 */
void ui_task_post_model(const vk_ui_model_t *m);

/**
 * 请求息屏 / 唤醒。
 * 息屏: UI 任务先灭背光, 再停止渲染 (不写 SPI)。
 * 唤醒: UI 任务先整屏重绘一帧, 再开背光 —— 顺序反过来就会闪。
 */
void ui_task_set_blanked(bool blanked);

bool ui_task_is_blanked(void);
