#pragma once

#include "vk_ui.h"

/*
 * LVGL 控件树 —— 只在 UI 任务里使用 (无锁)。
 * 后台通过 ui_task_post_model() 送 vk_ui_model_t 过来, 这里负责把模型
 * 映射成控件属性, 并保证"只失效变化的区域"。
 */
void ui_view_init(void);
void ui_view_apply(const vk_ui_model_t *m);
