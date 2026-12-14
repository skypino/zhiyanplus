#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    uint8_t percent;
    uint8_t charging;
    uint8_t done;
    int vbat_mv;
} battery_sample_t;

void battery_hw_init(void);
battery_sample_t battery_hw_read(void);

/*
 * 深度睡眠前的 ADC 交接。
 *
 * 睡眠期间 ADC1 由 ULP-RISC-V 接管, 主核的 oneshot 驱动必须销毁,
 * 否则 ULP 拿不到 ADC (esp_adc 会拒绝双重占用)。
 */
esp_err_t battery_hw_ulp_prepare(void);

/**
 * 唤醒后把 ADC 从 ULP 手里释放出来 (只释放, 不重建驱动)。
 * 调用顺序: battery_hw_ulp_reclaim() → battery_hw_init() → battery_hw_read()。
 * 漏了 init 的话读到的全是 0。
 */
void battery_hw_ulp_reclaim(void);

/**
 * 读 ULP 在睡眠期间采到的最后一份电池数据 (来自 RTC_SLOW_MEM)。
 * 返回 false 表示 ULP 从未运行过 (冷启动 / 睡眠前没成功交接)。
 */
bool battery_hw_ulp_last(uint32_t *mv, uint32_t *raw, uint32_t *count, bool *low);

/**
 * 清掉 ULP 的低电量报警标记。
 *
 * ULP 只在"未报警 → 报警"的那一次叫醒主核 (见 ulp/main.c), 所以主核处理完
 * 必须把这个标记清掉, 否则之后电量继续掉也不会再唤醒 —— 低电量保护变成
 * "一辈子只响一次"。
 */
void battery_hw_ulp_clear_low(void);
