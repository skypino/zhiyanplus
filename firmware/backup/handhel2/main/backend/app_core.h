#pragma once

/*
 * 后台 (Core 0) 的启动入口: 按键/协议/心跳/音频/NVS/链路状态机。
 *
 * 与前台的关系:
 *   app_core ──ui_task_post_model()──▶ ui_task (LVGL, Core 1)
 *   app_core ──idle_note_activity()──▶ idle_monitor (息屏判定, Core 1)
 * app_core 不 include 任何 LVGL / LCD 头文件。
 */
void app_core_start(void);
