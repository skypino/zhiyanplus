#pragma once

/*
 * chip_temp_monitor.h —— ESP32-S3 片内温度监测（诊断用，不做保护动作）
 *
 * 接口由主 Agent 冻结（见 docs/OTA_STABILITY_CONTRACT.md §2），实现见 chip_temp_monitor.c。
 *
 * 设计要点（实现必须遵守）：
 *   · 传感器**只安装/使能一次**，整个运行周期复用句柄；不得每次采样重装。
 *   · 所有读操作只允许在唯一一个任务里做；Wi-Fi / ESP-NOW / ISR 上下文禁止调用。
 *   · 范围必须是 IDF 6.0.1 预定义区间之一（ESP32-S3 只有 5 段，见下方注释），
 *     不允许"看起来合理"的自定义区间。
 *   · 读数失败要显式记录错误码，**不得把失败当 0 °C**。
 *   · 只做采样/统计/预警，不做自动重启、不降频、不中断 flash 写（第二阶段另议）。
 */

#include "esp_err.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * ESP-IDF 6.0.1 中 ESP32-S3 的预定义测温区间
 * （components/esp_hal_ana_conv/esp32s3/temperature_sensor_periph.c）：
 *   [ 50, 125] ±3 °C
 *   [ 20, 100] ±2 °C      ← 诊断默认选它（覆盖常见工况）
 *   [-10,  80] ±1 °C
 *   [-30,  50] ±2 °C
 *   [-40,  20] ±3 °C
 * 传入其它区间会在 temperature_sensor_install() 里返回 ESP_ERR_INVALID_ARG
 * （日志 "Out of testing range"）。想观察 >100 °C 只能换 [50,125]（±3）。
 */
#define CHIP_TEMP_RANGE_MIN 20
#define CHIP_TEMP_RANGE_MAX 100

/* 采样节奏 */
#define CHIP_TEMP_PERIOD_IDLE_MS 4000u /* 空闲 4 s（要求 3~5 s） */
#define CHIP_TEMP_PERIOD_OTA_MS  1000u /* OTA 中 1 s */
#define CHIP_TEMP_LOG_PERIOD_MS  5000u /* 日志最多 5 s 一条（关键变化例外） */
#define CHIP_TEMP_RETRY_GAP_MS   2000u /* 读失败后的退避 */
#define CHIP_TEMP_RISE_WARN_C   5.0f   /* 60 s 内上升超过它就预警（只预警） */

typedef struct {
    bool     valid;          /* 最近一次采样是否成功 */
    float    die_c;          /* 当前片内温度 */
    float    max_die_c;      /* 本次启动最高 */
    float    min_die_c;      /* 本次启动最低 */
    uint32_t sample_time_ms; /* 最近一次有效采样时刻，esp_timer 毫秒（与 app_main 的 now_ms 同基准） */
    uint32_t sample_count;   /* 有效采样次数 */
    uint32_t fail_count;     /* 失败次数 */
    esp_err_t last_error;    /* 最近一次失败的错误码（ESP_OK = 没失败过） */
    float    rise_60s_c;     /* 与 60 s 前的采样相比的增量（不足 60 s 用首采样） */
} chip_temp_snapshot_t;

/** 安装并使能传感器（只做一次）。失败返回错误码，不影响其它功能启动。 */
esp_err_t chip_temp_monitor_init(void);

/** 复制一份快照（线程安全、不阻塞、可被任意任务调用）。 */
bool chip_temp_monitor_get_snapshot(chip_temp_snapshot_t *out);

/**
 * 采样一步。只能由温度任务/主循环调用（单一上下文）。
 * ota_active 决定采样节奏与日志频率。
 */
void chip_temp_monitor_tick(uint32_t now_ms, bool ota_active);

/** 打印一条温度日志（普通 / OTA 上下文两种格式，见头文件说明与实现）。 */
void chip_temp_monitor_log(const char *tag_extra);

/**
 * 附加的 OTA 诊断行：一行打印温度 + 无线统计 + 堆 + 栈。
 * 由 ota_relay 在每 5 s 的水位日志里调用，避免两处各打一行。
 */
void chip_temp_log_ota_diag(const char *prefix);
