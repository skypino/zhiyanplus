/*
 * main.c —— 降噪算法主机验证台 (不需要 ESP32)
 *
 * 目的: 用户反馈"说话嘈杂", 但听感无法静态验证。
 * 这里用可控的合成信号把降噪效果量化:
 *
 *   干净语音  = 基频 120/220 Hz 的谐波堆 + 共振峰包络 + 音节包络
 *   噪声      = 白噪 + 50 Hz 工频及谐波 + 低频隆隆
 *   混合      = 语音 + 噪声 (可调 SNR)
 *
 * 指标:
 *   · 噪声段抑制量 (dB)  —— 静音段输出比输入小多少, 越大越安静
 *   · 语音段失真 (dB)    —— 语音段输出与"干净语音"的误差能量 (越低越保真)
 *   · 总体 SNR 提升 (dB) —— 最关键的一个数
 *
 * 用法: bash tools/ns_host/build.sh
 */
#include "mic_ns.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SR 16000

/* 写 16-bit 单声道 WAV, 便于用播放器直接试听降噪前后差异。 */
static void write_wav(const char *path, const int16_t *buf, int n)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        perror(path);
        return;
    }
    const uint32_t data_bytes = (uint32_t)n * 2u;
    const uint32_t riff = 36u + data_bytes;
    const uint32_t fmt_size = 16u; /* Subchunk1Size, PCM 固定 16 —— 漏了就解不出来 */
    const uint16_t fmt = 1, ch = 1, bits = 16, align = 2;
    const uint32_t rate = SR, byte_rate = SR * 2u;
    fwrite("RIFF", 1, 4, f);
    fwrite(&riff, 4, 1, f);
    fwrite("WAVEfmt ", 1, 8, f);
    fwrite(&fmt_size, 4, 1, f);
    fwrite(&fmt, 2, 1, f);
    fwrite(&ch, 2, 1, f);
    fwrite(&rate, 4, 1, f);
    fwrite(&byte_rate, 4, 1, f);
    fwrite(&align, 2, 1, f);
    fwrite(&bits, 2, 1, f);
    fwrite("data", 1, 4, f);
    fwrite(&data_bytes, 4, 1, f);
    fwrite(buf, 2, (size_t)n, f);
    fclose(f);
    printf("WAV: %s\n", path);
}
#define DUR_S 4
#define NSAMP (SR * DUR_S)

static int16_t s_clean[NSAMP];
static int16_t s_noisy[NSAMP];
static int16_t s_out[NSAMP];

static uint32_t s_rng = 12345u;
static float rnd_uniform(void)
{
    s_rng = s_rng * 1664525u + 1013904223u;
    return ((float)((s_rng >> 8) & 0xFFFFu) / 32768.0f) - 1.0f;
}

/* 合成干净语音: 前 2 秒静音, 中间 1.2 秒"说话", 末尾静音。
 * 说话段由 3 个音节组成, 每段有 attack/decay, 基频缓慢滑动。 */
static void synth_clean(void)
{
    const double f0_base = 140.0;
    for (int i = 0; i < NSAMP; i++) {
        const double t = (double)i / SR;
        double v = 0.0;

        /* 三个音节: 1.0-1.3 / 1.5-1.8 / 2.0-2.5 秒 */
        const double syl[3][2] = {{1.00, 1.30}, {1.50, 1.80}, {2.00, 2.50}};
        double env = 0.0;
        for (int s = 0; s < 3; s++) {
            if (t >= syl[s][0] && t < syl[s][1]) {
                const double dur = syl[s][1] - syl[s][0];
                const double p = (t - syl[s][0]) / dur;
                /* 升余弦包络, 避免咔哒声 */
                env = sin(M_PI * p);
                env *= env;
            }
        }
        if (env <= 0.0) {
            s_clean[i] = 0;
            continue;
        }

        /* 谐波堆, 幅度按 1/n 衰减模拟声门脉冲 */
        const double f0 = f0_base * (1.0 + 0.04 * sin(2 * M_PI * 0.7 * t));
        for (int h = 1; h <= 12; h++) {
            const double f = f0 * h;
            if (f > SR / 2.0 - 200.0) {
                break;
            }
            /* 两个共振峰: ~700 Hz / ~1200 Hz */
            double form = 0.35;
            form += 1.0 * exp(-pow((f - 700.0) / 260.0, 2));
            form += 0.7 * exp(-pow((f - 1220.0) / 320.0, 2));
            v += (form / h) * sin(2 * M_PI * f * t);
        }
        v *= env * 0.16;
        if (v > 0.95) {
            v = 0.95;
        } else if (v < -0.95) {
            v = -0.95;
        }
        s_clean[i] = (int16_t)(v * 32767.0);
    }
}

/*
 * 噪声类型 —— 审查指出"只有白噪"的验证台不足以证明降噪有效,
 * 因为风扇/空调是 1/f 噪声, 谱天然不平坦, 最容易骗过平坦度 VAD。
 *   0 = 白噪 (平坦)
 *   1 = 粉噪 1/f  (风扇、空调)
 *   2 = 布朗 1/f² (电机、低频隆隆)
 */
static int s_noise_kind;

static void mix_noise(float snr_db)
{
    double speech_pow = 0.0;
    int speech_n = 0;
    for (int i = 0; i < NSAMP; i++) {
        if (s_clean[i] != 0) {
            const double v = s_clean[i] / 32768.0;
            speech_pow += v * v;
            speech_n++;
        }
    }
    if (speech_n == 0) {
        speech_n = 1;
    }
    speech_pow /= speech_n;

    /* 先按单位功率生成噪声, 再按目标 SNR 缩放 */
    static double noise[NSAMP];
    double np = 0.0;
    /* 三个不同截止的一阶低通求和 ≈ 1/f 谱。 */
    double lp1 = 0, lp2 = 0, lp3 = 0, integ = 0;
    for (int i = 0; i < NSAMP; i++) {
        const double t = (double)i / SR;
        const double w = rnd_uniform();
        double n;
        if (s_noise_kind == 1) { /* 粉噪 1/f */
            lp1 += 0.0008 * (w - lp1);
            lp2 += 0.008 * (w - lp2);
            lp3 += 0.08 * (w - lp3);
            n = (lp1 * 6.0 + lp2 * 2.0 + lp3 * 0.6 + w * 0.15);
        } else if (s_noise_kind == 2) { /* 布朗 1/f² */
            integ += w * 0.02;
            if (integ > 1.0) integ = 1.0;
            if (integ < -1.0) integ = -1.0;
            n = integ * 3.0;
        } else { /* 白噪 */
            n = w;
        }
        n += 0.55 * sin(2 * M_PI * 50.0 * t);
        n += 0.30 * sin(2 * M_PI * 150.0 * t);
        n += 0.18 * sin(2 * M_PI * 250.0 * t);
        n += 0.25 * sin(2 * M_PI * 22.0 * t); /* 低频隆隆 */
        noise[i] = n;
        np += n * n;
    }
    np /= NSAMP;

    const double target_noise_pow = speech_pow / pow(10.0, snr_db / 10.0);
    const double scale = sqrt(target_noise_pow / np);

    for (int i = 0; i < NSAMP; i++) {
        double v = s_clean[i] / 32768.0 + noise[i] * scale;
        if (v > 0.999) {
            v = 0.999;
        } else if (v < -0.999) {
            v = -0.999;
        }
        s_noisy[i] = (int16_t)(v * 32767.0);
    }
}

static double seg_rms(const int16_t *b, int from, int to)
{
    double acc = 0.0;
    for (int i = from; i < to; i++) {
        const double v = b[i] / 32768.0;
        acc += v * v;
    }
    return sqrt(acc / (to - from));
}

int main(int argc, char **argv)
{
    float snr_in = 6.0f;
    if (argc > 1) {
        snr_in = (float)atof(argv[1]);
    }
    s_noise_kind = 0;
    if (argc > 2) {
        s_noise_kind = atoi(argv[2]);
    }

    synth_clean();
    mix_noise(snr_in);

    memcpy(s_out, s_noisy, sizeof(s_out));
    mic_ns_init();
    /* 按协议帧长 120 分块喂, 模拟真实调用节奏 */
    double vad_sp = 0.0, agc_sp = 0.0, sil_vad = 0.0;
    int vad_n = 0, sil_n = 0;
    const int probe_a = (int)(2.05 * SR), probe_b = (int)(2.40 * SR);
    for (int i = 0; i < NSAMP; i += 120) {
        const int n = (i + 120 <= NSAMP) ? 120 : (NSAMP - i);
        mic_ns_process(&s_out[i], (size_t)n);
        if (i >= probe_a && i < probe_b) {
            vad_sp += mic_ns_voice_probability();
            agc_sp += mic_ns_current_gain();
            vad_n++;
        }
        if (i >= (int)(0.30 * SR) && i < (int)(0.90 * SR)) {
            sil_vad += mic_ns_voice_probability();
            sil_n++;
        }
    }

    /* 区间: 静音段 0.2-0.9 s, 语音段 2.0-2.45 s */
    const int sil_a = (int)(0.20 * SR), sil_b = (int)(0.90 * SR);
    const int sp_a = (int)(2.00 * SR), sp_b = (int)(2.45 * SR);

    const double n_in = seg_rms(s_noisy, sil_a, sil_b);
    const double n_out = seg_rms(s_out, sil_a, sil_b);
    const double s_in = seg_rms(s_noisy, sp_a, sp_b);
    const double s_out_rms = seg_rms(s_out, sp_a, sp_b);

    static const char *kN[] = {"白噪", "粉噪 1/f", "布朗 1/f^2"};
    printf("=== 输入 SNR %.1f dB, 噪声类型: %s ===\n", snr_in,
           kN[(s_noise_kind >= 0 && s_noise_kind <= 2) ? s_noise_kind : 0]);

    if (n_out > 1e-9) {
        printf("噪声段抑制      : %6.1f dB  (%.5f -> %.5f)\n",
               20.0 * log10(n_in / n_out), n_in, n_out);
    } else {
        printf("噪声段抑制      :    >60 dB  (输出接近静音)\n");
    }
    printf("语音段电平变化  : %+6.1f dB  (%.5f -> %.5f)\n",
           20.0 * log10(s_out_rms / s_in), s_in, s_out_rms);

    /*
     * 失真指标必须先归一化电平再比较。
     * 否则 AGC 只要改变了整体响度, 误差就会爆掉 —— 量到的是"音量差",
     * 不是"波形被改坏"。这里把输出缩放到与干净源相同的 RMS,
     * 只看形状失真 (降噪把语音结构改了多少)。
     */
    const double ref = seg_rms(s_clean, sp_a, sp_b);
    const double out_rms_sp = seg_rms(s_out, sp_a, sp_b);
    const double k = (out_rms_sp > 1e-9) ? (ref / out_rms_sp) : 1.0;

    static int16_t tmp[NSAMP];
    for (int i = 0; i < NSAMP; i++) {
        double v = s_out[i] * k;
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        tmp[i] = (int16_t)v;
    }
    /*
     * STFT 有固定算法延迟 (N-hop = 128 样本 ≈ 8 ms), 直接逐点比较会把
     * 纯延迟算成失真。这里对输出做一遍延迟搜索, 取误差最小的对齐位置,
     * 只衡量"波形被改成什么样", 不含延迟。
     */
    int best_lag = 0;
    double best_err = 1e9;
    for (int lag = -400; lag <= 400; lag++) {
        double acc = 0.0;
        int cnt = 0;
        for (int i = sp_a; i < sp_b; i++) {
            const int j = i + lag;
            if (j < 0 || j >= NSAMP) continue;
            const double d = (tmp[j] - s_clean[i]) / 32768.0;
            acc += d * d;
            cnt++;
        }
        if (cnt > 100) {
            const double e = sqrt(acc / cnt);
            if (e < best_err) {
                best_err = e;
                best_lag = lag;
            }
        }
    }

    double e_noisy_best = 1e9;
    for (int lag = -400; lag <= 400; lag++) {
        double acc = 0.0;
        int cnt = 0;
        for (int i = sp_a; i < sp_b; i++) {
            const int j = i + lag;
            if (j < 0 || j >= NSAMP) continue;
            const double d = (s_noisy[j] - s_clean[i]) / 32768.0;
            acc += d * d;
            cnt++;
        }
        if (cnt > 100) {
            const double e = sqrt(acc / cnt);
            if (e < e_noisy_best) e_noisy_best = e;
        }
    }
    printf("语音段失真(对齐后): 输入 %.1f dB -> 输出 %.1f dB  [输出延迟 %+d 样本 / %+.1f ms]\n",
           20.0 * log10(e_noisy_best / ref), 20.0 * log10(best_err / ref),
           best_lag, best_lag * 1000.0 / SR);

    /* 总体 SNR 提升 (审查指出这一项之前只写在文档里, 工具没输出) */
    const double snr_out_db = 20.0 * log10((s_out_rms + 1e-12) / (n_out + 1e-12));
    printf("总体 SNR 提升   : 输入 %+.1f dB -> 输出 %+.1f dB  (净提升 %+.1f dB)\n",
           snr_in, snr_out_db, snr_out_db - snr_in);

    /* 语音段的 VAD/AGC 行为: 只看末尾状态会误判成"AGC 没工作" */
    if (vad_n > 0) {
        printf("语音段平均      : VAD=%.2f  AGC=%.2f\n", vad_sp / vad_n, agc_sp / vad_n);
    }
    printf("静音段平均 VAD  : %.2f  (越低越好, >0.5 说明有色噪声被误判成语音)\n",
           sil_vad / (sil_n > 0 ? sil_n : 1));
    printf("末帧状态        : VAD=%.2f  AGC=%.2f\n",
           mic_ns_voice_probability(), mic_ns_current_gain());

    /* 导出三份 WAV: 干净源 / 加噪输入 / 降噪输出。
     * 指标只能证明"噪声少了多少", 好不好听必须靠耳朵。 */
    write_wav("out/clean.wav", s_clean, NSAMP);
    write_wav("out/noisy.wav", s_noisy, NSAMP);
    write_wav("out/denoised.wav", s_out, NSAMP);
    return 0;
}
