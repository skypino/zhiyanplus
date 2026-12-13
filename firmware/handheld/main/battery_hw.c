#include "battery_hw.h"

#include "board.h"
#include "vk_battery.h"

#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

/* ULP 相关头只在启用协处理器时存在 (ulp_main.h 由 ulp_embed_binary 生成)。 */
#if CONFIG_ULP_COPROC_ENABLED
#include "ulp_adc.h"
#include "ulp_riscv.h"
#include "ulp_main.h" /* 生成文件: ULP 侧导出的 ulp_battery_mv 等 */
#endif

static const char *TAG = "bat";

/* LiPo under load while the board is alive should never look like <2.5 V. */
#define VBAT_PLAUSIBLE_MIN_MV 2500

static adc_oneshot_unit_handle_t s_adc;
/* s_adc 在 Core1 的睡眠路径 (ulp_prepare) 里被销毁, 却在 Core0 的 app_core
 * 每 2s 读一次。没有这把锁时 adc_oneshot_read(NULL) 会返回 INVALID_ARG,
 * 心跳包就上报 0mV。 */
static portMUX_TYPE s_adc_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_adc_handed_to_ulp;
static adc_cali_handle_t s_cali;
static bool s_cali_ok;
static adc_channel_t s_chan;
static adc_unit_t s_unit;

void battery_hw_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_CHG_DONE_N) | (1ULL << PIN_CHG_STAT_N),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    /* GPIO3 is an S3 strapping pin — reset so leftover pulls don't load the divider. */
    gpio_reset_pin(PIN_BAT_SENSE);
    gpio_set_direction(PIN_BAT_SENSE, GPIO_MODE_DISABLE);
    gpio_set_pull_mode(PIN_BAT_SENSE, GPIO_FLOATING);

    ESP_ERROR_CHECK(adc_oneshot_io_to_channel(PIN_BAT_SENSE, &s_unit, &s_chan));

    adc_oneshot_unit_init_cfg_t unit = {
        .unit_id = s_unit,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &s_adc));

    adc_oneshot_chan_cfg_t ch = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN_DB_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, s_chan, &ch));

    adc_cali_curve_fitting_config_t cali = {
        .unit_id = s_unit,
        .chan = s_chan,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali, &s_cali) == ESP_OK) {
        s_cali_ok = true;
    } else {
        ESP_LOGW(TAG, "ADC calibration unavailable");
    }
    portENTER_CRITICAL(&s_adc_mux);
    s_adc_handed_to_ulp = false;
    portEXIT_CRITICAL(&s_adc_mux);
    ESP_LOGI(TAG, "sense GPIO%d ADC%d CH%d", (int)PIN_BAT_SENSE, (int)s_unit + 1, (int)s_chan);
}

static int read_sense_mv(int *raw_out)
{
    int sum = 0;
    int raw = 0;
    int hits = 0;

    /* 短临界区: 只在判断句柄是否可用 + 单次 adc_oneshot_read 时持锁,
     * 8 次平均放在锁外会让采样窗口被拆散, 但不影响正确性。
     * 注意不能用长临界区包住整个 8 次循环: adc_oneshot_read 内部有等待。 */
    for (int i = 0; i < 8; i++) {
        int r = 0;
        portENTER_CRITICAL(&s_adc_mux);
        bool ok = s_adc != NULL && !s_adc_handed_to_ulp;
        adc_oneshot_unit_handle_t h = s_adc;
        portEXIT_CRITICAL(&s_adc_mux);
        if (!ok) {
            continue;
        }
        if (adc_oneshot_read(h, s_chan, &r) == ESP_OK) {
            sum += r;
            raw = r;
            hits++;
        }
    }
    if (hits == 0) {
        /* ADC 已交给 ULP 或还没初始化: 返回 -1 让调用方走"不可信"分支,
         * 不要返回 0 —— 0 会被当成"电池 0mV"。 */
        if (raw_out) {
            *raw_out = 0;
        }
        return -1;
    }
    sum /= hits;
    if (raw_out) {
        *raw_out = raw;
    }
    int vsense_mv = (raw * 3100) / 4095;
    if (s_cali_ok) {
        adc_cali_raw_to_voltage(s_cali, raw, &vsense_mv);
    }
    return vsense_mv;
}

battery_sample_t battery_hw_read(void)
{
    battery_sample_t out = {0};
    int raw = 0;
    int vsense_mv = read_sense_mv(&raw);
    /* vsense_mv < 0 = ADC 不可用 (已交给 ULP / 未初始化), 不能拿去换算,
     * 否则 vk_battery_from_sense_mv(-1) 会算出负数/垃圾值。 */
    out.vbat_mv = (vsense_mv < 0) ? 0 : vk_battery_from_sense_mv(vsense_mv);
    out.charging = !gpio_get_level(PIN_CHG_STAT_N);
    out.done = !gpio_get_level(PIN_CHG_DONE_N);

    bool adc_ok = out.vbat_mv >= VBAT_PLAUSIBLE_MIN_MV;
    if (adc_ok) {
        out.percent = vk_battery_percent(out.vbat_mv);
    } else {
        /* Divider/GPIO3 reads ~50 mV on this board — trust charger status pins. */
        if (out.done && !out.charging) {
            out.percent = 100;
            out.vbat_mv = 4200; /* display-only stand-in */
        } else if (out.charging) {
            out.percent = 80; /* charging, level unknown */
            out.vbat_mv = 4000;
        } else {
            out.percent = 0;
        }
    }

    /* If charger says full, never show a low percentage. */
    if (out.done && !out.charging && out.percent < 95) {
        out.percent = 100;
    }

    static int s_log_n;
    if (s_log_n < 5 || (s_log_n % 30) == 0) {
        ESP_LOGI(TAG, "vbat=%dmV %u%% chg=%d done=%d raw=%d sense=%dmV adc_ok=%d",
                 out.vbat_mv, out.percent, out.charging, out.done, raw, vsense_mv, (int)adc_ok);
    }
    s_log_n++;
    return out;
}

/* ------------------------------------------------------------------ ULP 交接 */

/* ULP 源里硬编码的单元/通道 (main/ulp/main.c: ULP_BAT_ADC_UNIT / _CHANNEL)。
 * 两边必须一致, 否则 ULP 会去读一个没接电池的引脚。
 * ⚠️ adc_unit_t / adc_channel_t 都是 0 基枚举, 这里直接用枚举值比较,
 * 不要写成 "s_unit + 1" —— 那样 ADC_UNIT_1(0)+1==1 会让错误配置蒙混过关。 */
#define ULP_BAT_UNIT_EXPECTED    ADC_UNIT_1
#define ULP_BAT_CHANNEL_EXPECTED ADC_CHANNEL_2

esp_err_t battery_hw_ulp_prepare(void)
{
#if !CONFIG_ULP_COPROC_ENABLED
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (s_unit != ULP_BAT_UNIT_EXPECTED || s_chan != ULP_BAT_CHANNEL_EXPECTED) {
        ESP_LOGE(TAG, "ADC mismatch: board=unit%d_ch%d ulp=unit%d_ch%d (fix main/ulp/main.c)",
                 (int)s_unit, (int)s_chan, (int)ULP_BAT_UNIT_EXPECTED,
                 (int)ULP_BAT_CHANNEL_EXPECTED);
        return ESP_ERR_INVALID_STATE;
    }

    /* 必须先释放主核的 oneshot 单元: ADC 同一时刻只能有一个持有者。 */
    portENTER_CRITICAL(&s_adc_mux);
    s_adc_handed_to_ulp = true; /* 先立标志, 让 Core0 的读者立即停手 */
    adc_oneshot_unit_handle_t victim = s_adc;
    s_adc = NULL;
    portEXIT_CRITICAL(&s_adc_mux);
    if (victim) {
        adc_oneshot_del_unit(victim);
    }
    if (s_cali) {
        adc_cali_delete_scheme_curve_fitting(s_cali);
        s_cali = NULL;
        s_cali_ok = false;
    }

    ulp_adc_cfg_t cfg = {
        .adc_n = s_unit,
        .channel = s_chan,
        .atten = ADC_ATTEN_DB_12,
        .width = ADC_BITWIDTH_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_RISCV,
    };
    esp_err_t err = ulp_adc_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ulp_adc_init: %s", esp_err_to_name(err));
        /* 交接失败: 把主核驱动建回来, 否则这个函数返回后电池读数全是 0。 */
        battery_hw_init();
        return err;
    }
    ESP_LOGI(TAG, "ADC handed to ULP-RISC-V");
    return ESP_OK;
#endif /* CONFIG_ULP_COPROC_ENABLED */
}

void battery_hw_ulp_reclaim(void)
{
#if !CONFIG_ULP_COPROC_ENABLED
    return;
#else
    /* 先彻底停掉 ULP: 唤醒后 IDF 不会复位协处理器, 它仍会按周期跑并在读 ADC
     * 时 disable_all_unit, 与主核的 oneshot 抢同一颗 ADC → 主核读数间歇性为 0。
     * 必须 timer_stop + halt 两步: timer_stop 只是不再按周期唤醒, 正在执行的
     * 那一轮仍可能正好走到读 ADC, 与后面的 deinit 竞争。 */
    ulp_riscv_timer_stop();
    ulp_riscv_halt();
    portENTER_CRITICAL(&s_adc_mux);
    s_adc_handed_to_ulp = false; /* 交给主核前先放开标志, init 会重建句柄 */
    portEXIT_CRITICAL(&s_adc_mux);

    /* 契约: reclaim 只"释放", 不"获取"。
     * 重新建 oneshot 由调用方显式调 battery_hw_init() —— 否则
     * app_main 里 "reclaim + init" 会变成 init 两次 (adc_oneshot_new_unit
     * 重复建单元), 既泄漏又可能返回 ESP_ERR_INVALID_STATE。 */
    esp_err_t err = ulp_adc_deinit();
    /* 未初始化过时返回 ESP_ERR_INVALID_ARG (不是 INVALID_STATE),
     * 这是"本来就没交接"的正常情况, 不该每次都打告警。 */
    if (err != ESP_OK && err != ESP_ERR_INVALID_ARG) {
        ESP_LOGW(TAG, "ulp_adc_deinit: %s", esp_err_to_name(err));
    }
    ESP_LOGI(TAG, "ADC released from ULP");
#endif /* CONFIG_ULP_COPROC_ENABLED */
}

void battery_hw_ulp_clear_low(void)
{
#if CONFIG_ULP_COPROC_ENABLED
    *(volatile uint32_t *)&ulp_low_batt = 0;
#endif
}

bool battery_hw_ulp_last(uint32_t *mv, uint32_t *raw, uint32_t *count, bool *low)
{
#if !CONFIG_ULP_COPROC_ENABLED
    (void)mv;
    (void)raw;
    (void)count;
    (void)low;
    return false;
#else
    /* 共享变量由另一个处理器写, 必须 volatile 读。 */
    const volatile uint32_t *p_cnt = &ulp_sample_count;
    if (*p_cnt == 0) {
        return false;
    }
    if (mv) {
        *mv = *(const volatile uint32_t *)&ulp_battery_mv;
    }
    if (raw) {
        *raw = *(const volatile uint32_t *)&ulp_battery_raw;
    }
    if (count) {
        *count = *p_cnt;
    }
    if (low) {
        *low = *(const volatile uint32_t *)&ulp_low_batt != 0;
    }
    return true;
#endif /* CONFIG_ULP_COPROC_ENABLED */
}
