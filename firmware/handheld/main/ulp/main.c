/*
 * ulp/main.c —— ULP-RISC-V 电池监测协处理器（ESP32-S3）
 *
 * 为什么放在 ULP 而不是主核:
 *   深度睡眠时主核完全断电, 只有 ULP-RISC-V 和 RTC 外设还活着 (约 20uA)。
 *   电池电压必须在这段时间继续被监测 —— 否则睡一夜之后用户拿起设备,
 *   屏幕上还是睡眠前的旧电量, 低电量报警也会彻底失效。
 *
 * 运行机制 (三件事必须同时成立):
 *   ① 主核在进入 deep sleep 之前调用一次 ulp_adc_init(ADC_ULP_MODE_RISCV),
 *      把 ADC1 交给 ULP 接管;
 *   ② 主核调用 ulp_set_wakeup_period(0, ULP_SAMPLE_PERIOD_US) +
 *      ulp_riscv_run() 把本程序载入 RTC_SLOW_MEM 并启动;
 *   ③ 本程序每被 RTC 定时器唤醒一轮, 读一次 ADC, 写共享变量, 然后 halt。
 *      下一轮由 RTC 定时器再次唤醒 ULP —— ULP 自己不需要维护定时器。
 *
 * 与主核的数据交换: 本文件顶部的全局变量落在 RTC_SLOW_MEM。ulp_embed_binary()
 * 会用 esp32ulp_mapgen.py 把符号导出成 ulp_main.h, **并自动加 `ulp_` 前缀**
 * (见 esp32ulp_mapgen.py:90 `var_name = var_prefix + sym_name`)。
 * 所以这里声明 `battery_mv`, 主核侧就是 `ulp_battery_mv`。
 * 只写简单整型 —— 不要放指针 / 结构体 / 浮点。
 *
 * 低电量唤醒: 电压低于阈值时调 ulp_riscv_wakeup_main_processor() 叫醒主核。
 * 只在"未报警"状态下叫一次, 主核处理完把 low_batt 清零, 避免睡着被反复唤醒。
 */
#include <stdint.h>

#include "ulp_riscv_adc_ulp_core.h"
#include "ulp_riscv_utils.h"

/*
 * ADC 配置 —— 必须与 board.h / battery_hw.c 保持一致:
 *   PIN_BAT_SENSE = GPIO3 = ADC1 通道 2
 *   ADC_ATTEN_DB_12 (约 0..3100mV) / 12 bit (0..4095)
 * 主核 battery_hw_ulp_prepare() 里有运行期一致性检查: 两边不一致会打印
 * ESP_LOGE 并放弃把 ADC 交给 ULP (此时睡眠不做电池监测, 但不会静默读错脚)。
 */
/* 注意 adc_unit_t 是 0 基枚举: ADC_UNIT_1 == 0, ADC_UNIT_2 == 1。
 * 这里必须写 0 —— 写 1 会去读 ADC2, 而主核交接的是 ADC1, 结果就是
 * "ULP 一直在跑, 但电压永远是 0"的静默失效。 */
#define ULP_BAT_ADC_UNIT    0 /* == ADC_UNIT_1 */
#define ULP_BAT_ADC_CHANNEL 2 /* == ADC_CHANNEL_2 (GPIO3) */

/* 分压电阻 1M / 330k → 还原系数 = (1000+330)/330 */
#define ULP_DIV_NUM 1330u
#define ULP_DIV_DEN 330u

/* 12dB 衰减满量程约 3100mV, 12bit */
#define ULP_ADC_FULL_MV  3100u
#define ULP_ADC_FULL_RAW 4095u

/* 单节锂电 3.4V 以下视为低电量 */
#define ULP_VBAT_LOW_MV 3400u

/* ---- 主核可读的共享变量 (RTC_SLOW_MEM), 导出后带 ulp_ 前缀 ---- */
uint32_t battery_raw;   /* 最近一次 ADC 原始值 0..4095 */
uint32_t battery_mv;    /* 还原后的电池电压 mV */
uint32_t sample_count;  /* 累计采样次数 (主核可判断 ULP 是否在跑) */
uint32_t low_batt;      /* 1 = 电压低于 ULP_VBAT_LOW_MV */
uint32_t last_status;   /* 0 正常, 1 ADC 读取失败 */

int main(void)
{
    last_status = 0;

    int32_t raw = ulp_riscv_adc_read_channel(ULP_BAT_ADC_UNIT, ULP_BAT_ADC_CHANNEL);
    if (raw < 0) {
        /* 转换失败 (ADC 没交给 ULP / 通道配错): 保留上一次电压值, 只记状态。
         * 直接 return —— 不要自己调 ulp_riscv_halt():
         * 启动代码在 main 返回后会调它 (ulp_core/start.S:25-26), 这里再调一次
         * 既多余, 又容易让人误以为 halt 能"提前结束但保留周期唤醒"。 */
        last_status = 1;
        return 0;
    }

    uint32_t r = (uint32_t)raw;
    battery_raw = r;
    /* 先乘后除, 注意量级: 4095 * 3100 * 1330 ≈ 1.7e10 → 会溢出 uint32!
     * 先算 sense 电压再乘分压比, 中间值 3100*1330 = 4.1e6, 安全。 */
    uint32_t sense_mv = (r * ULP_ADC_FULL_MV) / ULP_ADC_FULL_RAW;
    battery_mv = (sense_mv * ULP_DIV_NUM) / ULP_DIV_DEN;
    sample_count++;

    if (battery_mv < ULP_VBAT_LOW_MV && low_batt == 0) {
        low_batt = 1;
        ulp_riscv_wakeup_main_processor();
    }

    /* 官方例程 (examples/system/ulp/ulp_riscv/adc) 同样是直接 return,
     * 由 start.S 收尾。周期唤醒由主核配置的 ulp_set_wakeup_period 维持。 */
    return 0;
}
