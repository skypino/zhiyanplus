/*
 * mic_ns.c —— 麦克风降噪实现
 *
 * 算法说明见 mic_ns.h。这里记录实现层面的关键取舍。
 *
 * 【为什么用 256 点】
 *   16 kHz 下 256 点 = 16 ms 窗、128 点 hop = 8 ms 帧移。
 *   更短的窗分辨不出语音谐波结构, 降噪会把浊音一起削掉;
 *   更长的窗延迟超过 30 ms, 对讲开始有"回声感"。256 是这个采样率下的折中。
 *
 * 【为什么噪声估计不用显式 VAD】
 *   可靠 VAD 需要先知道噪声底, 而噪声底又依赖 VAD —— 鸡生蛋。
 *   这里用**非对称指数平滑**: 下降 2%/帧 (τ≈0.4 s), 上升 0.3%/帧 (τ≈2.7 s)。
 *   两个方向都"慢", 但慢的程度差 7 倍, 稳态解偏向噪声的低分位,
 *   用 NOISE_BIAS 补偿。人声不会被"教"进噪声底, 因为它的上升足够慢。
 *
 * 【OLA 归一化】
 *   这里只加**分析窗**, 没有合成窗。Hann 在 50% 重叠下满足 COLA:
 *   w[n] + w[n+N/2] = 1, 所以重叠相加本身就是原信号, 归一化因子取 1.0。
 *   (只有分析窗与合成窗各加一次时, 窗平方和才近似 1.5。)
 *
 * 【AGC 放在 OLA 之后、限幅之前】
 *   先得到干净的时域帧, 再用它的 RMS 调增益; 调完才限幅,
 *   这样突发的近距离喷麦不会先把 AGC 打偏。
 */
#include "mic_ns.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------ 参数 */

#define NS_N 256 /* FFT 长度 = 窗长 */
#define NS_HOP 128 /* 帧移 = N/2, 50% 重叠 */
#define NS_BINS (NS_N / 2 + 1) /* 0..128 共 129 个非冗余 bin */

/* 二阶 Butterworth 高通 80 Hz @16 kHz (双线性变换, Q=1/√2) */
#define HPF_B0 0.978030479f
#define HPF_B1 (-1.956060958f)
#define HPF_B2 0.978030479f
#define HPF_A1 (-1.955578240f)
#define HPF_A2 0.956543677f

/*
 * 噪声底更新: "瞬时下降 + 极慢上升"的最小值跟踪。
 *
 * 之前用对称平滑 (psd < noise*2 时 4% 跟随), 人声的弱 bin 会把噪声底
 * 一点点抬上去 —— 语音段大部分 bin 本来就接近噪声, 结果噪声底被"教"
 * 到接近信号电平, 增益被压到 1/10, 听起来又闷又小声。
 * 改成: 下降立即跟随 (噪声变小要马上反映), 上升极慢 (人声不会污染)。
 */
/*
 * 非对称指数平滑: 下降慢 (2%/帧, τ≈0.4s), 上升极慢 (0.05%/帧, τ≈16s)。
 *
 * 为什么下降不能快: 纯噪声段的 psd 逐帧起伏很大 (指数分布), 下降越快,
 * 噪声底越会贴着逐帧波谷走。实测 25%/帧 会让噪声底在 1 秒内从 0.19
 * 塌到 0.05 (近 4 倍), 于是 post 虚高、80% 的 bin 被误判成语音,
 * 降噪等于失效 —— 语音和噪声被等量抑制, SNR 一点没变。
 *
 * 非对称的稳态解偏向噪声的低分位 (约 20-30 分位), 所以用 BIAS 补偿回来。
 */
#define NOISE_FALL 0.02f
/* 上升要给足: τ=16s 时噪声若真变大, 噪声底要很久才跟上, 期间会被当成语音。
 * 0.003 → τ≈2.7s, 兼顾"不被语音污染"与"跟得上环境变化"。 */
#define NOISE_RISE 0.003f
/* 非对称平滑的稳态解落在噪声的低分位, 实测偏低约 3.8 dB, 用 4.7 补偿 */
#define NOISE_BIAS 4.7f

/* 判决引导平滑系数: 越大越依赖上一帧, 音乐噪声越少但跟踪越慢 */
#define DD_ALPHA 0.96f

#define GAIN_SMOOTH 0.5f
/* 噪声段的谱底限 (-16.5 dB)。再低会出现"水声/鸟叫"这类音乐噪声伪影。 */
#define GAIN_FLOOR 0.15f
/*
 * 语音段的谱底限要宽松得多。
 *
 * 如果全帧统一用 0.15: 语音里的非共振峰 bin (音节边缘、辅音、尾音)
 * 本来就没比噪声高多少, 会被一起压掉 —— 结果是语音 rms 掉到原来的 1/2.5,
 * 然后 AGC 必须放大 2.5 倍才能听见, 而 AGC 是全程增益, 噪声也跟着被放大 2.5 倍,
 * 降噪收益被自己抵消 (实测噪声只降 5.8 dB)。
 *
 * 所以让下限随语音存在概率在 [GAIN_FLOOR, GAIN_SOFT_FLOOR] 之间插值:
 * 判定有语音时少压 (保结构), 判定纯噪声时才压到底。
 */
/*
 * 语音段的谱底限。取值是"保语音"与"别放大 1/f 噪声"之间的折中:
 *   · 太低 (0.15): 语音弱音被压, rms 掉到 1/2.5, AGC 不得不放大 2.5 倍,
 *     噪声跟着放大, 降噪收益被抵消;
 *   · 太高 (0.62): 一旦 1/f 噪声被误判成语音, 声道几乎不衰减, 噪声照旧。
 * 0.45 (≈ -7 dB) 让正常语音基本无损, 同时把"误判时的最坏情况"限制在
 * 仍衰减 7 dB —— 抑制变弱, 但绝不会变成放大。
 */
#define GAIN_SOFT_FLOOR 0.45f

/* AGC */
#define AGC_TARGET_RMS 0.10f /* ≈ -20 dBFS */
#define AGC_MIN_GAIN 0.30f
/* 上限必须与 GAIN_SOFT_FLOOR 挂钩:
 * 最坏情况放大 = GAIN_SOFT_FLOOR × AGC_MAX。要保证"绝不放大"就要求
 * 这个乘积 ≤ 1, 所以 AGC_MAX ≤ 1/0.45 ≈ 2.2。取 2.2。 */
#define AGC_MAX_GAIN 2.2f
#define AGC_STEP_DB 0.5f /* 每帧最多调 0.5 dB, 避免抽吸感 */
#define AGC_SILENCE_RMS 0.0008f /* 低于此视为静音, 不更新增益 */
/* AGC 只在"整体能量明显高于噪声底"时动作, 防止 VAD 偶发误判把噪声抬起来 */
#define AGC_BAND_SNR_MIN 3.0f

/*
 * 软 VAD 用"谱平坦度"而不是"高于噪声底的 bin 占比"。
 *
 * 后者实测不可靠: 纯噪声的 psd 服从指数分布, 逐帧起伏很大,
 * 即便噪声底估得准, 也总有 30-40% 的 bin 偶然超过噪声底的 2 倍,
 * 于是静音段被误判成语音, 下限被放宽, 噪声全漏出去。
 *
 * 谱平坦度 = 几何均值 / 算术均值:
 *   白噪/风扇/空调这类稳态噪声 → 接近 1 (频谱平坦)
 *   浊音 (谐波堆) + 共振峰   → 0.1~0.3 (频谱有峰谷)
 * 这个判据不依赖噪声底, 对增益估计的误差免疫。
 */
/* 实测 (tools/ns_host): 静音段 flat 0.47~0.58, 浊音段 flat 0.04~0.13。
 * 阈值卡在两者中间, 留足余量; 真实环境的白噪比合成噪声更平坦, 区分度只会更大。 */
/*
 * 阈值取窄: 只有"频谱有明显峰谷"(清晰谐波结构)才算语音。
 * 1/f 噪声 (风扇/空调) 的平坦度通常在 0.2~0.35, 落在 QUIET 一侧被判噪声;
 * 浊音实测 0.04~0.13, 稳稳落在 LOUD 一侧。中间留 0.14~0.32 的过渡带。
 */
#define VAD_FLAT_LOUD 0.14f /* 平坦度低于此 → 可能是语音 */
#define VAD_FLAT_QUIET 0.32f /* 平坦度高于此 → 判为纯噪声 */

/*
 * 关于 1/f 有色噪声 (风扇/空调/电机) 的处理说明 —— 这是一个已知的局限。
 *
 * 实测: 粉噪与浊音的谱平坦度完全重叠 (0.09 对 0.04~0.13), 单靠平坦度
 * 分不开。试过两种正交判据都不成立:
 *   · 自相关峰值比: 6 dB SNR 下浊音只有 0.10~0.15, 与噪声重叠
 *     (Hann 窗 + 多谐波相位把峰削弱得太狠);
 *   · 谐波峰计数: 1/f 噪声的随机起伏本身就会产生大量"突出于邻域"的假峰。
 *
 * 所以这里不做"识别", 而是做"限制危害": 见 GAIN_SOFT_FLOOR。
 * 即便 1/f 噪声被误判成语音, 增益下限也只能抬到 GAIN_SOFT_FLOOR,
 * 抑制变弱 (约 9~13 dB) 但绝不会把噪声放大。
 * 要真正解决需要谐波间距规律性检测或双麦, 属后续工作。
 */
#define VAD_HANGOVER 15 /* 15 帧 = 120 ms */

#define NS_LIMIT 0.94f

/*
 * 预增益 = 1.0 (不做)。
 *
 * 原来是 int16 域乘 2, 那会把超过 -6 dBFS 的信号硬削顶, 削顶谐波正是
 * "嘈杂"的来源之一。削顶去掉之后增益本身也就不需要固定乘法了:
 * 弱信号由 AGC 在语音段补足 (最大 4 倍), 强信号由软限幅折弯。
 * 固定预增益只会让噪声底跟着一起抬, 不改善信噪比。
 */
#define NS_PREGAIN 1.0f

/* ------------------------------------------------------------------ 状态 */

static float s_tw_re[NS_N / 2];
static float s_tw_im[NS_N / 2];
static float s_hann[NS_N];
static int s_tables_ready;

static float s_hp_y1, s_hp_y2;

static float s_win[NS_N];
static size_t s_fill;
static float s_ola[NS_N];

static float s_noise[NS_BINS];
static float s_prev_clean[NS_BINS];
static float s_prev_gain[NS_BINS];
static int s_primed;

#define OUT_RING 2048
static float s_out[OUT_RING];
static size_t s_out_rd, s_out_wr, s_out_cnt;

static int s_hang;
static int s_frames_done; /* 已处理的 STFT 帧数 (首帧不输出) */
static float s_vad_p;
static float s_agc = 1.0f;

static float s_re[NS_N];
static float s_im[NS_N];
static float s_psd[NS_BINS];

/* ------------------------------------------------------------------ FFT */

static void fft_tables_init(void)
{
    for (int i = 0; i < NS_N / 2; i++) {
        const double a = -2.0 * M_PI * (double)i / (double)NS_N;
        s_tw_re[i] = (float)cos(a);
        s_tw_im[i] = (float)sin(a);
    }
    for (int i = 0; i < NS_N; i++) {
        s_hann[i] = 0.5f - 0.5f * (float)cos(2.0 * M_PI * (double)i / (double)NS_N);
    }
    s_tables_ready = 1;
}

/* 原地 radix-2 复数 FFT。sign=-1 正变换, +1 逆变换(含 1/N)。 */
static void fft_run(float *re, float *im, int sign)
{
    for (int i = 1, j = 0; i < NS_N; i++) {
        int bit = NS_N >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            float tr = re[i];
            re[i] = re[j];
            re[j] = tr;
            float ti = im[i];
            im[i] = im[j];
            im[j] = ti;
        }
    }

    for (int len = 2; len <= NS_N; len <<= 1) {
        const int half = len >> 1;
        const int step = NS_N / len;
        for (int base = 0; base < NS_N; base += len) {
            for (int k = 0; k < half; k++) {
                const int ti = k * step;
                const float wr = s_tw_re[ti];
                const float wi = (sign < 0) ? s_tw_im[ti] : -s_tw_im[ti];
                const int a = base + k;
                const int b = a + half;
                const float xr = re[b] * wr - im[b] * wi;
                const float xi = re[b] * wi + im[b] * wr;
                re[b] = re[a] - xr;
                im[b] = im[a] - xi;
                re[a] += xr;
                im[a] += xi;
            }
        }
    }

    if (sign > 0) {
        for (int i = 0; i < NS_N; i++) {
            re[i] /= (float)NS_N;
            im[i] /= (float)NS_N;
        }
    }
}

/* ------------------------------------------------------------------ 高通 */

static float hpf(float x)
{
    /* 直接 II 型转置双二阶 */
    const float y = HPF_B0 * x + s_hp_y1;
    s_hp_y1 = HPF_B1 * x - HPF_A1 * y + s_hp_y2;
    s_hp_y2 = HPF_B2 * x - HPF_A2 * y;
    return y;
}

/* ------------------------------------------------------------------ 输出环 */

static void out_push(const float *src, int n)
{
    for (int i = 0; i < n; i++) {
        if (s_out_cnt >= OUT_RING) {
            /* 消费端跟不上: 丢最旧, 保证有限延迟且不越界 */
            s_out_rd = (s_out_rd + 1) % OUT_RING;
            s_out_cnt--;
        }
        s_out[s_out_wr] = src[i];
        s_out_wr = (s_out_wr + 1) % OUT_RING;
        s_out_cnt++;
    }
}

/* ------------------------------------------------------------------ 帧处理 */

static void ns_frame(void)
{
    /* ---- 1. 加分析窗 + 正变换 ---- */
    for (int i = 0; i < NS_N; i++) {
        s_re[i] = s_win[i] * s_hann[i];
        s_im[i] = 0.0f;
    }
    fft_run(s_re, s_im, -1);

    /* ---- 2. 噪声底 + 逐 bin 维纳增益 ---- */
    float psd_sum = 0.0f;
    float noise_sum = 0.0f;
    float log_sum = 0.0f;
    float psd_w_sum = 0.0f;

    for (int b = 0; b < NS_BINS; b++) {
        const float re = s_re[b];
        const float im = s_im[b];
        const float psd = re * re + im * im;

        if (!s_primed) {
            s_noise[b] = psd;
        } else if (psd < s_noise[b]) {
            s_noise[b] += NOISE_FALL * (psd - s_noise[b]); /* 平滑下降 */
        } else if (s_hang == 0) {
            /* 只在本帧"没判为语音"时才允许上升。
             * 否则连续语音期间, 人声的高能量 bin 会以 NOISE_RISE 的速度
             * 把噪声底一路抬高 (20 dB 的 bin 持续 200 ms 就能抬高 9 dB),
             * 结果是语音自己被当成噪声压掉, 尾音拖很长。 */
            s_noise[b] += NOISE_RISE * (psd - s_noise[b]);
        }
        if (s_noise[b] < 1e-12f) {
            s_noise[b] = 1e-12f;
        }
        const float nz = s_noise[b] * NOISE_BIAS;

        const float post = psd / nz;
        const float prev = (s_prev_clean[b] * s_prev_clean[b]) / nz;
        float pri = DD_ALPHA * prev + (1.0f - DD_ALPHA) * (post > 1.0f ? post - 1.0f : 0.0f);
        if (pri < 0.0f) {
            pri = 0.0f;
        }

        float g = pri / (1.0f + pri);
        /* 本帧语音存在概率越高, 下限越宽松 (见 GAIN_SOFT_FLOOR 的说明)。
         * s_vad_p 是上一帧的结果: 语音通常持续几十毫秒以上, 用一帧的延迟换
         * "不需要先知"是划算的。 */
        const float floor_g = GAIN_FLOOR + (GAIN_SOFT_FLOOR - GAIN_FLOOR) * s_vad_p;
        if (g < floor_g) {
            g = floor_g;
        }
        g = GAIN_SMOOTH * s_prev_gain[b] + (1.0f - GAIN_SMOOTH) * g;
        s_prev_gain[b] = g;

        s_re[b] *= g;
        s_im[b] *= g;
        s_prev_clean[b] = sqrtf(s_re[b] * s_re[b] + s_im[b] * s_im[b]);

        s_psd[b] = psd;
        psd_sum += psd;
        noise_sum += s_noise[b];

        /*
         * 平坦度用原始 psd 计算 (不乘频率、也不除以噪声底)。
         *
         * 试过两种"白化", 都不能用:
         *   · 乘频率 f (补偿 1/f): 等于给低频谐波乘小权重、给高频噪声乘大权重,
         *     语音反被判成噪声, VAD 从 0.8 掉到 0.23;
         *   · 除以噪声底: 噪声底是逐 bin 独立估计的, 会把谐波峰也一起归一掉,
         *     语音段 VAD 掉到 0.05。
         * 原始 psd 的平坦度对两者都免疫, 实测静音 0.47~0.58 / 浊音 0.04~0.13,
         * 区分度最好。有色噪声的误判交给阈值收紧 + AGC 的 band_snr 第二道闸门。
         */
        log_sum += logf(psd + 1e-12f);
        psd_w_sum += psd;
    }
    s_primed = 1;



    /* ---- 3. 软 VAD: 谱平坦度 ---- */
    const float arith = psd_w_sum / (float)NS_BINS;
    const float geo = expf(log_sum / (float)NS_BINS);
    const float flatness = (arith > 1e-12f) ? (geo / arith) : 1.0f;

    /* 平坦度得分: 谱平坦 → 0, 有峰谷 → 1 */
    float p = (VAD_FLAT_QUIET - flatness) / (VAD_FLAT_QUIET - VAD_FLAT_LOUD);
    if (p < 0.0f) {
        p = 0.0f;
    } else if (p > 1.0f) {
        p = 1.0f;
    }
    /* 时间平滑: 避免单帧抖动导致增益下限忽高忽低 */
    s_vad_p = 0.7f * s_vad_p + 0.3f * p;

    if (s_vad_p > 0.5f) {
        s_hang = VAD_HANGOVER;
    } else if (s_hang > 0) {
        s_hang--;
    }

    /* ---- 5. 恢复共轭对称, 保证逆变换输出为实数 ---- */
    for (int b = 1; b < NS_N / 2; b++) {
        s_re[NS_N - b] = s_re[b];
        s_im[NS_N - b] = -s_im[b];
    }
    s_im[0] = 0.0f;
    s_im[NS_N / 2] = 0.0f;

    /* ---- 6. 逆变换 ---- */
    fft_run(s_re, s_im, +1);

    /* ---- 7. OLA: 累加、取前 hop、左移 ---- */
    float frame[NS_HOP];
    /*
     * 归一化因子 = 1, 不是 1/1.5。
     *
     * 因为这里只加了**分析窗**(s_win[i] * s_hann[i]), 没有合成窗。
     * Hann 窗在 50% 重叠下满足 COLA: w[n] + w[n+N/2] = 1,
     * 所以重叠相加本身就是原信号, 除以 1 即可。
     * (只有在分析窗和合成窗各加一次时, 窗平方和才近似 1.5。)
     * 之前写成 1/1.5 会把电平压到 2/3, 逼得 AGC 一路顶到上限。
     */
    const float ola_norm = 1.0f;
    for (int i = 0; i < NS_N; i++) {
        s_ola[i] += s_re[i];
    }
    for (int i = 0; i < NS_HOP; i++) {
        frame[i] = s_ola[i] * ola_norm;
    }
    memmove(s_ola, s_ola + NS_HOP, NS_HOP * sizeof(float));
    memset(s_ola + NS_HOP, 0, NS_HOP * sizeof(float));

    /* ---- 8. AGC: 只在语音段、且本帧不静音时更新 ---- */
    float rms = 0.0f;
    for (int i = 0; i < NS_HOP; i++) {
        rms += frame[i] * frame[i];
    }
    rms = sqrtf(rms / (float)NS_HOP);

    /* 全带 SNR: 作为 VAD 之外的第二道闸门。
     * 只看平坦度的话, 一个"偶然长得像语音"的噪声帧仍可能骗过 AGC;
     * 加上"整体能量必须明显高于噪声底"就不容易被骗。 */
    const float band_snr = (noise_sum > 1e-12f) ? (psd_sum / noise_sum) : 0.0f;

    /*
     * 注意分支结构: 必须是 if / else if / else 三条闭合路径。
     *
     * 之前写成 "if (升增益) ... else if (s_hang==0) (回落)",
     * 于是 s_hang>0 但 band_snr<=3 时两个分支都不进, s_agc 冻结在历史峰值。
     * 配合 AGC_MAX=4.0 与 floor 0.45, 最坏 0.45*4.0=1.8 (+5.1 dB) ——
     * "误判时绝不放大"的承诺就不成立了。
     */
    if (s_hang > 0 && rms > AGC_SILENCE_RMS && band_snr > AGC_BAND_SNR_MIN) {
        float want = AGC_TARGET_RMS / rms;
        if (want > AGC_MAX_GAIN) {
            want = AGC_MAX_GAIN;
        } else if (want < AGC_MIN_GAIN) {
            want = AGC_MIN_GAIN;
        }
        /* 每帧最多移动 AGC_STEP_DB, 避免"抽吸" */
        const float step = powf(10.0f, AGC_STEP_DB / 20.0f);
        if (want > s_agc * step) {
            want = s_agc * step;
        } else if (want < s_agc / step) {
            want = s_agc / step;
        }
        s_agc = want;
    } else {
        /* 其余一切情况 (语音结束 / band_snr 不足 / 静音) 都回落。
         * 这是兜底分支, 保证 s_agc 永远不会冻结。
         * 双向向 1.0 靠 2%/帧, 约 0.4 秒到位, 听不出"呼吸"。 */
        s_agc += (1.0f - s_agc) * 0.02f;
        if (fabsf(s_agc - 1.0f) < 0.01f) {
            s_agc = 1.0f;
        }
    }

    /* ---- 9. 应用 AGC 后入输出环 ----
     * 第一帧只用来"垫"重叠区: 它的前半段只有单边窗贡献 (Hann 两端为 0),
     * 直接输出会听到一次从零淡入, 而且 s_win 的前 128 个样本会被播两遍。
     * 跳过首帧, 从第二帧 (有完整重叠) 开始输出。 */
    for (int i = 0; i < NS_HOP; i++) {
        frame[i] *= s_agc;
    }
    if (s_frames_done > 0) {
        out_push(frame, NS_HOP);
    }
    s_frames_done++;
}

/* ------------------------------------------------------------------ 对外接口 */

void mic_ns_init(void)
{
    if (!s_tables_ready) {
        fft_tables_init();
    }
    mic_ns_reset();
}

void mic_ns_reset(void)
{
    s_hp_y1 = s_hp_y2 = 0.0f;
    memset(s_win, 0, sizeof(s_win));
    memset(s_ola, 0, sizeof(s_ola));
    memset(s_noise, 0, sizeof(s_noise));
    memset(s_prev_clean, 0, sizeof(s_prev_clean));
    memset(s_prev_gain, 0, sizeof(s_prev_gain));
    s_fill = 0;
    s_primed = 0;
    s_hang = 0;
    s_frames_done = 0;
    s_vad_p = 0.0f;
    s_agc = 1.0f;
    s_out_rd = s_out_wr = s_out_cnt = 0;
}

float mic_ns_voice_probability(void)
{
    return s_vad_p;
}

float mic_ns_current_gain(void)
{
    return s_agc;
}

void mic_ns_process(int16_t *buf, size_t n)
{
    if (buf == NULL || n == 0) {
        return;
    }
    if (!s_tables_ready) {
        fft_tables_init();
    }

    for (size_t i = 0; i < n; i++) {
        const float raw = (float)buf[i] / 32768.0f * NS_PREGAIN;
        const float x = hpf(raw);

        s_win[s_fill++] = x;
        if (s_fill == NS_N) {
            ns_frame();
            memmove(s_win, s_win + NS_HOP, NS_HOP * sizeof(float));
            s_fill = NS_N - NS_HOP;
        }

        float v;
        if (s_out_cnt > 0) {
            v = s_out[s_out_rd];
            s_out_rd = (s_out_rd + 1) % OUT_RING;
            s_out_cnt--;
        } else {
            /*
             * 预热期 (前 384 个样本 ≈ 24 ms) 输出静音。
             *
             * 之前这里做"直通", 想让开头不静音 —— 但直通覆盖的输入区间
             * 与随后 OLA 输出的区间重叠, 结果是开头约 255 个样本 (16 ms)
             * 被播放两遍, 听感是第一个字卡了一下。
             * 输出静音虽然少 24 ms, 但序列严格连续、无重复、无错位,
             * 而且人按下说话本来就有反应延迟, 实际感知不到。
             */
            v = 0.0f;
        }

        /* 软限幅 */
        if (v > NS_LIMIT) {
            v = NS_LIMIT + (v - NS_LIMIT) * 0.25f;
            if (v > 1.0f) {
                v = 1.0f;
            }
        } else if (v < -NS_LIMIT) {
            v = -NS_LIMIT + (v + NS_LIMIT) * 0.25f;
            if (v < -1.0f) {
                v = -1.0f;
            }
        }

        int32_t out = (int32_t)(v * 32767.0f);
        if (out > 32767) {
            out = 32767;
        } else if (out < -32768) {
            out = -32768;
        }
        buf[i] = (int16_t)out;
    }
}
