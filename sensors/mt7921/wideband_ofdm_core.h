#ifndef WIDEBAND_OFDM_CORE_H
#define WIDEBAND_OFDM_CORE_H
/* SPDX-License-Identifier: MIT
 * Wideband multi-channel 802.11a/g OFDM (6..54 Mbps) management/roaming decoder.
 *
 * Takes raw interleaved int16 I,Q (e.g., BirriaSDR 40/80 MSps, scaled by 8192),
 * channelizes into N x 20 MHz Wi-Fi subchannels via an odd-stacked polyphase
 * filter bank, and decodes all IEEE 802.11a/g OFDM rates (6, 9, 12, 18, 24,
 * 36, 48, 54 Mbps) in parallel, emitting a Radiotap PCAP + summary log.
 */
#include <math.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct { float re, im; } cpx_t;

static inline cpx_t cadd(cpx_t a, cpx_t b) { return (cpx_t){a.re + b.re, a.im + b.im}; }
static inline cpx_t csub(cpx_t a, cpx_t b) { return (cpx_t){a.re - b.re, a.im - b.im}; }
static inline cpx_t cmul(cpx_t a, cpx_t b) {
    return (cpx_t){a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re};
}
static inline cpx_t cconj(cpx_t a) { return (cpx_t){a.re, -a.im}; }
static inline float cnorm2(cpx_t a) { return a.re * a.re + a.im * a.im; }

/* ---------------- 64-point Radix-2 FFT ---------------- */
static cpx_t g_tw64_fwd[32];
static cpx_t g_tw64_inv[32];
static uint8_t g_bitrev64[64];

static void fft64_init(void)
{
    for (int i = 0; i < 32; ++i) {
        double ang = -2.0 * M_PI * i / 64.0;
        g_tw64_fwd[i] = (cpx_t){(float)cos(ang), (float)sin(ang)};
        g_tw64_inv[i] = (cpx_t){(float)cos(-ang), (float)sin(-ang)};
    }
    for (int i = 0; i < 64; ++i) {
        int r = 0;
        for (int b = 0; b < 6; ++b) r = (r << 1) | ((i >> b) & 1);
        g_bitrev64[i] = (uint8_t)r;
    }
}

static void fft64(const cpx_t in[64], cpx_t out[64], bool inverse)
{
    const cpx_t *tw = inverse ? g_tw64_inv : g_tw64_fwd;
    for (int i = 0; i < 64; ++i) out[g_bitrev64[i]] = in[i];
    for (int len = 2; len <= 64; len <<= 1) {
        int half = len >> 1;
        int step = 64 / len;
        for (int i = 0; i < 64; i += len) {
            for (int j = 0; j < half; ++j) {
                cpx_t u = out[i + j];
                cpx_t v = cmul(out[i + j + half], tw[j * step]);
                out[i + j] = cadd(u, v);
                out[i + j + half] = csub(u, v);
            }
        }
    }
    if (inverse) {
        for (int i = 0; i < 64; ++i) { out[i].re *= (1.0f / 64.0f); out[i].im *= (1.0f / 64.0f); }
    }
}

/* ---------------- 2048-point Radix-2 Wideband Spectrum FFT ---------------- */
#define SPEC_NFFT 2048
static cpx_t g_tw2048[SPEC_NFFT / 2];
static uint16_t g_bitrev2048[SPEC_NFFT];
static float g_hann2048[SPEC_NFFT];
static float g_hann2048_norm = 1.0f;

static void spec_fft_init(void)
{
    double wsum = 0.0;
    for (int i = 0; i < SPEC_NFFT / 2; ++i) {
        double ang = -2.0 * M_PI * i / (double)SPEC_NFFT;
        g_tw2048[i] = (cpx_t){(float)cos(ang), (float)sin(ang)};
    }
    for (int i = 0; i < SPEC_NFFT; ++i) {
        int r = 0;
        for (int b = 0; b < 11; ++b) r = (r << 1) | ((i >> b) & 1);
        g_bitrev2048[i] = (uint16_t)r;
        double w = 0.5 * (1.0 - cos(2.0 * M_PI * i / (double)(SPEC_NFFT - 1)));
        g_hann2048[i] = (float)w;
        wsum += w * w;
    }
    g_hann2048_norm = (float)(1.0 / (wsum * (double)SPEC_NFFT));
}

/* Computes FFT-shifted average and max-hold power (dBFS) over up to max_wins
 * 2048-sample windows from raw int16 I,Q (scaled by 1/8192). */
static inline void compute_wideband_spectrum(const int16_t *raw, size_t n_in, int max_wins,
                                             float avg_dbfs[SPEC_NFFT], float max_dbfs[SPEC_NFFT])
{
    int avail = (int)(n_in / SPEC_NFFT);
    if (avail <= 0) return;
    int step_wins = (avail > max_wins) ? (avail / max_wins) : 1;
    int used = 0;

    float sum_p[SPEC_NFFT], pk_p[SPEC_NFFT], sub_p[SPEC_NFFT];
    memset(sum_p, 0, sizeof(sum_p));
    memset(pk_p, 0, sizeof(pk_p));
    memset(sub_p, 0, sizeof(sub_p));

    /* Estimate DC from first window */
    double dcr = 0.0, dci = 0.0;
    for (int i = 0; i < SPEC_NFFT; ++i) { dcr += raw[2 * i]; dci += raw[2 * i + 1]; }
    float dc_re = (float)(dcr / SPEC_NFFT) * (1.0f / 8192.0f);
    float dc_im = (float)(dci / SPEC_NFFT) * (1.0f / 8192.0f);

    cpx_t buf[SPEC_NFFT];
    int sub_n = 0;
    for (int w = 0; w < avail && used < max_wins; w += step_wins, ++used) {
        const int16_t *p = raw + (size_t)w * SPEC_NFFT * 2;
        for (int i = 0; i < SPEC_NFFT; ++i) {
            float wr = g_hann2048[i];
            cpx_t s = {(p[2 * i] * (1.0f / 8192.0f) - dc_re) * wr,
                       (p[2 * i + 1] * (1.0f / 8192.0f) - dc_im) * wr};
            buf[g_bitrev2048[i]] = s;
        }
        for (int len = 2; len <= SPEC_NFFT; len <<= 1) {
            int half = len >> 1;
            int tstep = SPEC_NFFT / len;
            for (int i = 0; i < SPEC_NFFT; i += len) {
                for (int j = 0; j < half; ++j) {
                    cpx_t u = buf[i + j];
                    cpx_t v = cmul(buf[i + j + half], g_tw2048[j * tstep]);
                    buf[i + j] = cadd(u, v);
                    buf[i + j + half] = csub(u, v);
                }
            }
        }
        for (int i = 0; i < SPEC_NFFT; ++i) {
            int sh = (i + SPEC_NFFT / 2) & (SPEC_NFFT - 1);
            float pwr = cnorm2(buf[i]) * g_hann2048_norm;
            sum_p[sh] += pwr;
            sub_p[sh] += pwr;
        }
        if (++sub_n == 2) {
            for (int i = 0; i < SPEC_NFFT; ++i) {
                float sp = sub_p[i] * 0.5f;
                if (sp > pk_p[i]) pk_p[i] = sp;
                sub_p[i] = 0.0f;
            }
            sub_n = 0;
        }
    }
    if (sub_n > 0) {
        float inv_sub = 1.0f / (float)sub_n;
        for (int i = 0; i < SPEC_NFFT; ++i) {
            float sp = sub_p[i] * inv_sub;
            if (sp > pk_p[i]) pk_p[i] = sp;
        }
    }
    float inv_u = 1.0f / (float)(used > 0 ? used : 1);
    for (int i = 0; i < SPEC_NFFT; ++i) {
        avg_dbfs[i] = 10.0f * log10f(sum_p[i] * inv_u + 1e-12f);
        max_dbfs[i] = 10.0f * log10f(pk_p[i] + 1e-12f);
    }
}

/* Burst-aware single-window (25.6 us @ 80 Msps) 2048-pt FFT for both Spectrum Analyzer sweeps
 * and Wi-Fi Scanner SDR IQ:
 *  - Evaluates 32 evenly-spaced background windows to track true thermal noise mean (avg_dbfs)
 *  - Scans ALL available 2048-sample windows via fast 16x-strided AC energy to pinpoint up to
 *    64 peak-energy burst windows across the entire dwell so low-duty (0.3-1%) Beacons and ACKs
 *    are never missed between blind strided FFT windows. */
static inline void compute_wideband_spectrum_1win(const int16_t *raw, uint32_t count, int max_wins,
                                                  float *avg_dbfs, float *max_dbfs, int *out_used)
{
    int avail = (int)(count / SPEC_NFFT);
    if (avail <= 0) {
        for (int i = 0; i < SPEC_NFFT; ++i) avg_dbfs[i] = max_dbfs[i] = -120.0f;
        if (out_used) *out_used = 0;
        return;
    }

    int sel_wins[128];
    uint8_t sel_is_bg[128];
    int n_sel = 0;
    int bg_target = (max_wins < 32) ? max_wins : 32;
    if (bg_target < 1) bg_target = 1;
    int bg_step = (avail > bg_target) ? (avail / bg_target) : 1;
    for (int w = 0; w < avail && n_sel < bg_target; w += bg_step) {
        sel_wins[n_sel] = w;
        sel_is_bg[n_sel] = 1u;
        ++n_sel;
    }

    /* Fast strided AC variance scan across all windows when avail > bg_target so every burst in
     * an 85 ms dwell is captured on its peak OFDM symbols. */
    if (avail > n_sel && max_wins > n_sel) {
        int n_slices = max_wins - n_sel;
        if (n_slices > 80) n_slices = 80;
        for (int sl = 0; sl < n_slices && n_sel < 128; ++sl) {
            int w0 = (int)(((int64_t)sl * avail) / n_slices);
            int w1 = (int)(((int64_t)(sl + 1) * avail) / n_slices);
            if (w1 <= w0) w1 = w0 + 1;
            float best_var = -1.0f;
            int best_w = -1;
            for (int w = w0; w < w1 && w < avail; ++w) {
                const int16_t *p = raw + (size_t)w * SPEC_NFFT * 2;
                float si = 0.0f, sq = 0.0f, sp = 0.0f;
                for (int k = 0; k < SPEC_NFFT; k += 16) {
                    float ir = (float)p[2 * k];
                    float qr = (float)p[2 * k + 1];
                    si += ir;
                    sq += qr;
                    sp += ir * ir + qr * qr;
                }
                float mi = si * (1.0f / 128.0f);
                float mq = sq * (1.0f / 128.0f);
                float vp = sp * (1.0f / 128.0f) - (mi * mi + mq * mq);
                if (vp > best_var) {
                    best_var = vp;
                    best_w = w;
                }
            }
            if (best_w >= 0) {
                int dup = 0;
                for (int e = 0; e < n_sel; ++e) {
                    if (sel_wins[e] == best_w) { dup = 1; break; }
                }
                if (!dup) {
                    sel_wins[n_sel] = best_w;
                    sel_is_bg[n_sel] = 0u;
                    ++n_sel;
                }
            }
        }
    }

    float bg_sum_p[SPEC_NFFT], all_sum_p[SPEC_NFFT], pk_p[SPEC_NFFT];
    memset(bg_sum_p, 0, sizeof(bg_sum_p));
    memset(all_sum_p, 0, sizeof(all_sum_p));
    memset(pk_p, 0, sizeof(pk_p));
    int bg_used = 0;

    cpx_t buf[SPEC_NFFT];
    for (int si = 0; si < n_sel; ++si) {
        const int16_t *p = raw + (size_t)sel_wins[si] * SPEC_NFFT * 2;
        double dcr = 0.0, dci = 0.0;
        for (int i = 0; i < SPEC_NFFT; i += 4) { dcr += p[2 * i]; dci += p[2 * i + 1]; }
        float dc_re = (float)(dcr * (4.0 / SPEC_NFFT)) * (1.0f / 8192.0f);
        float dc_im = (float)(dci * (4.0 / SPEC_NFFT)) * (1.0f / 8192.0f);

        for (int i = 0; i < SPEC_NFFT; ++i) {
            float wr = g_hann2048[i];
            cpx_t s = {(p[2 * i] * (1.0f / 8192.0f) - dc_re) * wr,
                       (p[2 * i + 1] * (1.0f / 8192.0f) - dc_im) * wr};
            buf[g_bitrev2048[i]] = s;
        }
        for (int len = 2; len <= SPEC_NFFT; len <<= 1) {
            int half = len >> 1;
            int tstep = SPEC_NFFT / len;
            for (int i = 0; i < SPEC_NFFT; i += len) {
                for (int j = 0; j < half; ++j) {
                    cpx_t u = buf[i + j];
                    cpx_t v = cmul(buf[i + j + half], g_tw2048[j * tstep]);
                    buf[i + j] = cadd(u, v);
                    buf[i + j + half] = csub(u, v);
                }
            }
        }
        for (int i = 0; i < SPEC_NFFT; ++i) {
            int sh = (i + SPEC_NFFT / 2) & (SPEC_NFFT - 1);
            float pwr = cnorm2(buf[i]) * g_hann2048_norm;
            all_sum_p[sh] += pwr;
            if (sel_is_bg[si]) bg_sum_p[sh] += pwr;
            if (pwr > pk_p[sh]) pk_p[sh] = pwr;
        }
        if (sel_is_bg[si]) ++bg_used;
    }
    const float *mean_src = (bg_used >= 4) ? bg_sum_p : all_sum_p;
    float inv_u = 1.0f / (float)((bg_used >= 4) ? bg_used : (n_sel > 0 ? n_sel : 1));
    for (int i = 0; i < SPEC_NFFT; ++i) {
        avg_dbfs[i] = 10.0f * log10f(mean_src[i] * inv_u + 1e-12f);
        max_dbfs[i] = 10.0f * log10f(pk_p[i] + 1e-12f);
    }
    /* Notch residual LO DC spike across bins 1018..1030 */
    float al = 0.5f * (avg_dbfs[1016] + avg_dbfs[1017]);
    float ar = 0.5f * (avg_dbfs[1031] + avg_dbfs[1032]);
    float ml = 0.5f * (max_dbfs[1016] + max_dbfs[1017]);
    float mr = 0.5f * (max_dbfs[1031] + max_dbfs[1032]);
    for (int k = 0; k <= 12; ++k) {
        float t = (float)(k + 1) * (1.0f / 14.0f);
        avg_dbfs[1018 + k] = (1.0f - t) * al + t * ar;
        max_dbfs[1018 + k] = (1.0f - t) * ml + t * mr;
    }
    if (out_used) *out_used = n_sel;
}

/* ---------------- IEEE 802.11a/g Constants ---------------- */
/* L-LTF frequency-domain sequence on subcarriers -26..+26 (DC=0 is 0). */
static const int8_t g_ltf_freq[53] = {
    1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,  1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,
    0,
    1, -1, -1,  1,  1, -1,  1, -1,  1, -1, -1, -1, -1, -1,  1,  1, -1, -1,  1, -1,  1, -1,  1,  1,  1,  1
};

/* Pilot subcarrier indices (signed) and base signs */
static const int g_pilot_sc[4] = {-21, -7, 7, 21};
static const float g_pilot_base[4] = {1.0f, 1.0f, 1.0f, -1.0f};

/* 127-length pilot polarity sequence p[0..126] (IEEE 802.11-2020 17.3.5.10) */
static const int8_t g_pilot_pol[127] = {
     1, 1, 1, 1,-1,-1,-1, 1,-1,-1,-1,-1, 1, 1,-1, 1,
    -1,-1, 1, 1,-1, 1, 1,-1, 1, 1, 1, 1, 1, 1,-1, 1,
     1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1, 1,-1,-1,-1, 1,
    -1, 1,-1,-1, 1,-1,-1, 1, 1, 1, 1, 1,-1,-1, 1, 1,
    -1,-1, 1,-1, 1,-1, 1, 1,-1,-1,-1, 1, 1,-1,-1,-1,
    -1, 1,-1,-1, 1,-1, 1, 1, 1, 1,-1, 1,-1, 1,-1, 1,
    -1,-1,-1,-1,-1, 1,-1, 1, 1,-1, 1,-1, 1, 1, 1,-1,
    -1, 1,-1,-1,-1, 1, 1, 1,-1,-1,-1,-1,-1,-1,-1
};

/* 48 data subcarrier FFT bin indices (0..63), ordered from -26 to +26 skipping pilots & DC */
static int g_data_bins[48];
static cpx_t g_ltf_time[64];
static float g_ltf_energy = 0.0f;

static void wifi_tables_init(void)
{
    fft64_init();
    spec_fft_init();
    int idx = 0;
    for (int sc = -26; sc <= 26; ++sc) {
        if (sc == 0 || sc == -21 || sc == -7 || sc == 7 || sc == 21) continue;
        g_data_bins[idx++] = (sc + 64) & 63;
    }
    cpx_t freq[64];
    memset(freq, 0, sizeof(freq));
    for (int sc = -26; sc <= 26; ++sc) {
        freq[(sc + 64) & 63].re = (float)g_ltf_freq[sc + 26];
    }
    fft64(freq, g_ltf_time, true);
    g_ltf_energy = 0.0f;
    for (int i = 0; i < 64; ++i) g_ltf_energy += cnorm2(g_ltf_time[i]);
}

/* Rate table indexed by 4-bit L-SIG RATE field */
typedef struct {
    bool valid;
    uint8_t mbps;       /* 6, 9, 12, 18, 24, 36, 48, 54 */
    uint8_t n_bpsc;     /* 1, 2, 4, 6 */
    uint16_t n_cbps;    /* 48, 96, 192, 288 */
    uint16_t n_dbps;    /* 24, 36, 48, 72, 96, 144, 192, 216 */
    uint8_t code_rate;  /* 0=1/2, 1=2/3, 2=3/4 */
} rate_info_t;

static rate_info_t decode_lsig_rate(uint8_t r4)
{
    /* L-SIG bits 0..3 (LSB first): R1 R2 R3 R4 */
    switch (r4) {
    case 0x0b: return (rate_info_t){true,  6, 1,  48,  24, 0}; /* 1101 -> 0xb */
    case 0x0f: return (rate_info_t){true,  9, 1,  48,  36, 2}; /* 1111 -> 0xf */
    case 0x0a: return (rate_info_t){true, 12, 2,  96,  48, 0}; /* 0101 -> 0xa */
    case 0x0e: return (rate_info_t){true, 18, 2,  96,  72, 2}; /* 0111 -> 0xe */
    case 0x09: return (rate_info_t){true, 24, 4, 192,  96, 0}; /* 1001 -> 0x9 */
    case 0x0d: return (rate_info_t){true, 36, 4, 192, 144, 2}; /* 1011 -> 0xd */
    case 0x08: return (rate_info_t){true, 48, 6, 288, 192, 1}; /* 0001 -> 0x8 */
    case 0x0c: return (rate_info_t){true, 54, 6, 288, 216, 2}; /* 0011 -> 0xc */
    default:   return (rate_info_t){false, 0, 0, 0, 0, 0};
    }
}

/* ---------------- 64-State Soft-Decision Viterbi (G0=0133, G1=0171) ---------------- */
/* State s has bit0 = x[n-1] (most recent), bit5 = x[n-6] (oldest).
 * With input bit b (0 or 1):
 *   7-bit shift reg u = (s << 1) | b
 *   G0 = 0133 (octal) = 0b1011011 = 0x5b -> parity(u & 0x5b)
 *   G1 = 0171 (octal) = 0b1111001 = 0x79 -> parity(u & 0x79)
 *   next_state = u & 0x3f
 */
static uint8_t g_viterbi_out[64][2]; /* bit0 = c0, bit1 = c1 */

static void viterbi_init(void)
{
    for (int s = 0; s < 64; ++s) {
        for (int b = 0; b < 2; ++b) {
            int u = (s << 1) | b;
            /* IEEE 802.11 G0=133_8 (bit-reversed to LSB=newest -> 0x6d), G1=171_8 (-> 0x4f) */
            int c0 = __builtin_parity(u & 0x6d);
            int c1 = __builtin_parity(u & 0x4f);
            g_viterbi_out[s][b] = (uint8_t)(c0 | (c1 << 1));
        }
    }
}

/* soft_pairs[2*t + 0] = LLR for c0 (>0 => bit 1, <0 => bit 0, 0 => erasure)
 * soft_pairs[2*t + 1] = LLR for c1
 * Decodes n_bits bits (including 6 tail bits) into out_bits[0..n_bits-1].
 */
static void viterbi_decode(const float *soft_pairs, int n_bits, uint8_t *out_bits, bool force_zero_end)
{
    uint8_t *tb = (uint8_t *)malloc((size_t)n_bits * 64);
    if (!tb) return;
    float pm[64], pm_next[64];
    for (int s = 0; s < 64; ++s) pm[s] = -1e30f;
    pm[0] = 0.0f;

    for (int t = 0; t < n_bits; ++t) {
        float y0 = soft_pairs[2 * t];
        float y1 = soft_pairs[2 * t + 1];
        uint8_t *tb_row = tb + (size_t)t * 64;
        for (int ns = 0; ns < 64; ++ns) {
            int b = ns & 1;
            int prev0 = (ns >> 1);
            int prev1 = prev0 | 32;
            uint8_t o0 = g_viterbi_out[prev0][b];
            uint8_t o1 = g_viterbi_out[prev1][b];
            float m0 = pm[prev0] + ((o0 & 1) ? y0 : -y0) + ((o0 & 2) ? y1 : -y1);
            float m1 = pm[prev1] + ((o1 & 1) ? y0 : -y0) + ((o1 & 2) ? y1 : -y1);
            if (m0 >= m1) {
                pm_next[ns] = m0;
                tb_row[ns] = (uint8_t)prev0;
            } else {
                pm_next[ns] = m1;
                tb_row[ns] = (uint8_t)prev1;
            }
        }
        memcpy(pm, pm_next, sizeof(pm));
    }

    int state = 0;
    if (!force_zero_end) {
        float best = pm[0];
        for (int s = 1; s < 64; ++s) {
            if (pm[s] > best) { best = pm[s]; state = s; }
        }
    }
    for (int t = n_bits - 1; t >= 0; --t) {
        out_bits[t] = (uint8_t)(state & 1);
        state = tb[(size_t)t * 64 + state];
    }
    free(tb);
}

/* ---------------- IEEE 802.11 De-interleaver & Depuncturer ---------------- */
static void deinterleave(const float *in, float *out, int n_cbps, int n_bpsc)
{
    int s = (n_bpsc / 2) > 1 ? (n_bpsc / 2) : 1;
    for (int j = 0; j < n_cbps; ++j) {
        int i = s * (j / s) + ((j + (16 * j) / n_cbps) % s);
        int k = 16 * i - (n_cbps - 1) * ((16 * i) / n_cbps);
        out[k] = in[j];
    }
}

static int depuncture(const float *in, int n_in, uint8_t code_rate, float *out)
{
    int n_out = 0;
    if (code_rate == 0) { /* 1/2: no puncturing */
        memcpy(out, in, (size_t)n_in * sizeof(float));
        return n_in;
    } else if (code_rate == 1) { /* 2/3: pattern 1,1, 1,0 (3 in -> 4 out) */
        for (int i = 0; i + 2 < n_in; i += 3) {
            out[n_out++] = in[i + 0];
            out[n_out++] = in[i + 1];
            out[n_out++] = in[i + 2];
            out[n_out++] = 0.0f;
        }
    } else { /* 3/4: pattern 1,1, 1,0, 0,1 (4 in -> 6 out) */
        for (int i = 0; i + 3 < n_in; i += 4) {
            out[n_out++] = in[i + 0];
            out[n_out++] = in[i + 1];
            out[n_out++] = in[i + 2];
            out[n_out++] = 0.0f;
            out[n_out++] = 0.0f;
            out[n_out++] = in[i + 3];
        }
    }
    return n_out;
}

/* ---------------- Soft-bit Demapper ---------------- */
/* Maps equalized constellation point z (with channel power weight w = |H|^2)
 * to N_bpsc soft LLR values (>0 => bit 1, <0 => bit 0).
 */
static void demap_symbol(const cpx_t eq[48], const float w[48], int n_bpsc, float *soft_out)
{
    const float k16 = 2.0f / sqrtf(10.0f);
    const float k64_4 = 4.0f / sqrtf(42.0f);
    const float k64_2 = 2.0f / sqrtf(42.0f);
    int p = 0;
    for (int i = 0; i < 48; ++i) {
        float re = eq[i].re, im = eq[i].im, wt = w[i];
        if (n_bpsc == 1) {
            soft_out[p++] = re * wt;
        } else if (n_bpsc == 2) {
            soft_out[p++] = re * wt;
            soft_out[p++] = im * wt;
        } else if (n_bpsc == 4) {
            soft_out[p++] = re * wt;
            soft_out[p++] = (k16 - fabsf(re)) * wt;
            soft_out[p++] = im * wt;
            soft_out[p++] = (k16 - fabsf(im)) * wt;
        } else { /* 64-QAM */
            soft_out[p++] = re * wt;
            soft_out[p++] = (k64_4 - fabsf(re)) * wt;
            soft_out[p++] = (k64_2 - fabsf(fabsf(re) - k64_4)) * wt;
            soft_out[p++] = im * wt;
            soft_out[p++] = (k64_4 - fabsf(im)) * wt;
            soft_out[p++] = (k64_2 - fabsf(fabsf(im) - k64_4)) * wt;
        }
    }
}

/* ---------------- Descrambler & CRC-32 ---------------- */
static void descramble_bits(const uint8_t *in_bits, int n_bits, uint8_t *out_bytes, int n_bytes)
{
    /* First 7 bits of SERVICE are 0, so in_bits[0..6] ARE the first 7 scrambler outputs!
     * Scrambler LFSR: out = bit6 ^ bit3; state = ((state << 1) | out) & 0x7f
     * Recover state after bit 6 directly:
     * Let s[k] = in_bits[k] for k=0..6. Then after 7 steps, the 7-bit register holds
     * bit0 = s[6], bit1 = s[5], ..., bit6 = s[0]!
     */
    uint8_t reg = 0;
    for (int k = 0; k < 7 && k < n_bits; ++k) {
        reg = (uint8_t)(((reg << 1) | (in_bits[k] & 1)) & 0x7f);
    }
    /* Advance through remaining 9 SERVICE bits (bits 7..15) */
    for (int k = 7; k < 16 && k < n_bits; ++k) {
        uint8_t fb = (uint8_t)(((reg >> 6) ^ (reg >> 3)) & 1);
        reg = (uint8_t)(((reg << 1) | fb) & 0x7f);
    }
    /* Decode PSDU bytes (LSB first per byte) starting at bit 16 */
    for (int byte_i = 0; byte_i < n_bytes; ++byte_i) {
        uint8_t v = 0;
        for (int b = 0; b < 8; ++b) {
            int bit_idx = 16 + byte_i * 8 + b;
            uint8_t fb = (uint8_t)(((reg >> 6) ^ (reg >> 3)) & 1);
            reg = (uint8_t)(((reg << 1) | fb) & 0x7f);
            uint8_t dec = (uint8_t)((bit_idx < n_bits ? in_bits[bit_idx] : 0) ^ fb);
            v |= (uint8_t)(dec << b);
        }
        out_bytes[byte_i] = v;
    }
}

static uint32_t crc32_ieee(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc >> 1) ^ (0xedb88320u & (uint32_t)(-(int32_t)(crc & 1)));
    }
    return ~crc;
}

/* ---------------- PCAP + Radiotap + Binary SSH Mux Writer ---------------- */
typedef struct {
    FILE *fp;
    FILE *mux_fp;
    bool mgmt_only;
    bool apply_cal;
    uint32_t count;
    pthread_mutex_t mu;
    bool use_mutex;
} pcap_writer_t;

/* Per-frequency RF gain flatness correction (dB) for MT7921AU (0e8d:7961) with LNA=2 on 2.4 GHz
 * and LNA=5 on 5/6 GHz, referenced against an Aaronia SPECTRAN V6 ECO (39.0625 kHz RBW) across
 * 2400-7125 MHz. Anchored at 0.0 dB on 5 GHz UNII-1..2C so packet Radiotap RSSI (-15 dB shift)
 * stays aligned with true beacon dBm across 2.4, 5, and full 6 GHz (UNII-5..UNII-8). */
#define MT7921_SPEC_BIN_CAL_OFFSET_DB (-8.9f)

static inline float mt7921_cal_adj_db(uint16_t mhz)
{
    static const struct { uint16_t mhz; float adj_db; } kCal[] = {
        { 2412,  -2.5f }, { 2484,  -2.5f },
        { 5180,   0.0f }, { 5610,   0.0f }, { 5690,  -1.5f }, { 5885,  -2.3f },
        { 5945,  -6.8f }, { 5985,  -6.8f }, { 6065,  -5.9f }, { 6145,  -5.3f },
        { 6225,  -4.7f }, { 6305,  -4.8f }, { 6385,  -5.1f }, { 6465,  -6.8f },
        { 6545,  -7.9f }, { 6625,  -8.8f }, { 6705,  -9.4f }, { 6785, -10.0f },
        { 6865, -11.2f }, { 6945, -13.5f }, { 7025, -15.7f }, { 7095, -17.2f },
        { 7125, -17.6f },
    };
    const int n = (int)(sizeof(kCal) / sizeof(kCal[0]));
    if (mhz <= kCal[0].mhz) return kCal[0].adj_db;
    if (mhz >= kCal[n - 1].mhz) return kCal[n - 1].adj_db;
    for (int i = 0; i + 1 < n; i++) {
        if (mhz >= kCal[i].mhz && mhz <= kCal[i + 1].mhz) {
            float t = (float)(mhz - kCal[i].mhz) / (float)(kCal[i + 1].mhz - kCal[i].mhz);
            return kCal[i].adj_db + t * (kCal[i + 1].adj_db - kCal[i].adj_db);
        }
    }
    return 0.0f;
}

static inline void pcap_init_mutex(pcap_writer_t *pw)
{
    if (!pw->use_mutex) {
        pw->use_mutex = (pthread_mutex_init(&pw->mu, NULL) == 0);
    }
}

static inline bool pcap_open(pcap_writer_t *pw, const char *path)
{
    pw->fp = fopen(path, "wb");
    pw->count = 0;
    pcap_init_mutex(pw);
    if (!pw->fp) return false;
    uint32_t hdr[6] = {
        0xa1b2c3d4u, /* magic */
        0x00040002u, /* major=2, minor=4 */
        0u, 0u,
        65535u,      /* snaplen */
        127u         /* DLT_IEEE802_11_RADIO */
    };
    return fwrite(hdr, 1, sizeof(hdr), pw->fp) == sizeof(hdr);
}

static inline void pcap_enable_mux(pcap_writer_t *pw, FILE *mux_fp, bool mgmt_only)
{
    pw->mux_fp = mux_fp;
    pw->mgmt_only = mgmt_only;
    pcap_init_mutex(pw);
}

static inline void pcap_write_frame(pcap_writer_t *pw, double time_sec, uint16_t freq_mhz,
                             uint8_t rate_mbps, int8_t rssi_dbfs,
                             const uint8_t *mpdu, uint16_t mpdu_len)
{
    if (!pw || (!pw->fp && !pw->mux_fp)) return;
    uint8_t rt[16];
    memset(rt, 0, sizeof(rt));
    rt[2] = 16; rt[3] = 0;
    /* present: bit1=Flags(0x02), bit2=Rate(0x04), bit3=Channel(0x08), bit5=AntSignal(0x20) -> 0x2e */
    rt[4] = 0x2e;
    rt[8] = 0x10; /* Flags: FCS at end */
    rt[9] = (uint8_t)(rate_mbps * 2);
    rt[10] = (uint8_t)(freq_mhz & 0xff);
    rt[11] = (uint8_t)(freq_mhz >> 8);
    uint16_t ch_flags = (freq_mhz >= 4000) ? 0x0140u : ((rate_mbps <= 2 || rate_mbps == 5 || rate_mbps == 11) ? 0x00a0u : 0x00c0u);
    rt[12] = (uint8_t)(ch_flags & 0xff);
    rt[13] = (uint8_t)(ch_flags >> 8);
    int adj_rssi = (int)rssi_dbfs;
    if (pw->apply_cal) {
        adj_rssi += (int)lrintf(mt7921_cal_adj_db(freq_mhz));
        if (adj_rssi < -127) adj_rssi = -127;
        if (adj_rssi > 0) adj_rssi = 0;
    }
    rt[14] = (uint8_t)(int8_t)adj_rssi;

    uint32_t ts_sec = (uint32_t)time_sec;
    uint32_t ts_usec = (uint32_t)((time_sec - (double)ts_sec) * 1e6);
    uint32_t caplen = (uint32_t)(sizeof(rt) + mpdu_len);
    uint32_t rec[4] = {ts_sec, ts_usec, caplen, caplen};

    if (pw->use_mutex) pthread_mutex_lock(&pw->mu);
    if (pw->fp) {
        fwrite(rec, 1, sizeof(rec), pw->fp);
        fwrite(rt, 1, sizeof(rt), pw->fp);
        fwrite(mpdu, 1, mpdu_len, pw->fp);
    }
    if (pw->mux_fp && (!pw->mgmt_only || ((mpdu[0] >> 2) & 0x03) == 0)) {
        uint64_t ts_us = (uint64_t)(time_sec * 1e6);
        uint32_t plen = (uint32_t)(8 + 2 + sizeof(rt) + mpdu_len);
        uint8_t mhdr[7] = {
            'W', 'C', 1u,
            (uint8_t)(plen & 0xff), (uint8_t)((plen >> 8) & 0xff),
            (uint8_t)((plen >> 16) & 0xff), (uint8_t)((plen >> 24) & 0xff)
        };
        fwrite(mhdr, 1, sizeof(mhdr), pw->mux_fp);
        fwrite(&ts_us, 1, sizeof(ts_us), pw->mux_fp);
        fwrite(&freq_mhz, 1, sizeof(freq_mhz), pw->mux_fp);
        fwrite(rt, 1, sizeof(rt), pw->mux_fp);
        fwrite(mpdu, 1, mpdu_len, pw->mux_fp);
    }
    pw->count++;
    if (pw->use_mutex) pthread_mutex_unlock(&pw->mu);
}

static inline void pcap_write_mux_fft(pcap_writer_t *pw, double time_sec, uint16_t center_mhz,
                               uint16_t rate_msps, const float *max_dbfs, const float *avg_dbfs,
                               uint16_t nfft)
{
    if (!pw || !pw->mux_fp || nfft > 2048) return;
    int16_t max_q[2048], avg_q[2048];
    for (uint16_t i = 0; i < nfft; ++i) {
        float mv = max_dbfs[i] * 10.0f;
        float av = avg_dbfs[i] * 10.0f;
        max_q[i] = (int16_t)(mv < -1500.0f ? -1500 : (mv > 100.0f ? 100 : (int)mv));
        avg_q[i] = (int16_t)(av < -1500.0f ? -1500 : (av > 100.0f ? 100 : (int)av));
    }
    uint64_t ts_us = (uint64_t)(time_sec * 1e6);
    uint32_t plen = (uint32_t)(8 + 2 + 2 + 2 + (size_t)nfft * 4);
    uint8_t mhdr[7] = {
        'W', 'C', 2u,
        (uint8_t)(plen & 0xff), (uint8_t)((plen >> 8) & 0xff),
        (uint8_t)((plen >> 16) & 0xff), (uint8_t)((plen >> 24) & 0xff)
    };
    if (pw->use_mutex) pthread_mutex_lock(&pw->mu);
    fwrite(mhdr, 1, sizeof(mhdr), pw->mux_fp);
    fwrite(&ts_us, 1, sizeof(ts_us), pw->mux_fp);
    fwrite(&center_mhz, 1, sizeof(center_mhz), pw->mux_fp);
    fwrite(&rate_msps, 1, sizeof(rate_msps), pw->mux_fp);
    fwrite(&nfft, 1, sizeof(nfft), pw->mux_fp);
    fwrite(max_q, sizeof(int16_t), nfft, pw->mux_fp);
    fwrite(avg_q, sizeof(int16_t), nfft, pw->mux_fp);
    fflush(pw->mux_fp);
    if (pw->use_mutex) pthread_mutex_unlock(&pw->mu);
}

static inline void pcap_write_mux_raw(pcap_writer_t *pw, const uint8_t *buf, size_t len)
{
    if (!pw || !pw->mux_fp || !buf || len == 0u) return;
    if (pw->use_mutex) pthread_mutex_lock(&pw->mu);
    fwrite(buf, 1, len, pw->mux_fp);
    fflush(pw->mux_fp);
    if (pw->use_mutex) pthread_mutex_unlock(&pw->mu);
}

static inline void pcap_flush(pcap_writer_t *pw)
{
    if (!pw || (!pw->fp && !pw->mux_fp)) return;
    if (pw->use_mutex) pthread_mutex_lock(&pw->mu);
    if (pw->fp) fflush(pw->fp);
    if (pw->mux_fp) fflush(pw->mux_fp);
    if (pw->use_mutex) pthread_mutex_unlock(&pw->mu);
}

static inline void pcap_close(pcap_writer_t *pw)
{
    if (pw->fp) { fclose(pw->fp); pw->fp = NULL; }
    if (pw->use_mutex) { pthread_mutex_destroy(&pw->mu); pw->use_mutex = false; }
}

/* ---------------- 802.11 Frame Summary Printer ---------------- */
static const char *frame_type_name(uint8_t type, uint8_t sub)
{
    if (type == 0) {
        switch (sub) {
        case 0: return "AssocReq";
        case 1: return "AssocResp";
        case 2: return "ReassocReq";
        case 3: return "ReassocResp";
        case 4: return "ProbeReq";
        case 5: return "ProbeResp";
        case 8: return "Beacon";
        case 10: return "Disassoc";
        case 11: return "Auth";
        case 12: return "Deauth";
        case 13: return "Action";
        case 14: return "ActionNoAck";
        default: return "Mgmt";
        }
    } else if (type == 1) {
        switch (sub) {
        case 8: return "BAR";
        case 9: return "BA";
        case 10: return "PS-Poll";
        case 11: return "RTS";
        case 12: return "CTS";
        case 13: return "ACK";
        case 14: return "CF-End";
        default: return "Ctrl";
        }
    } else if (type == 2) {
        return (sub & 8) ? "QoSData" : "Data";
    }
    return "Other";
}

static int freq_to_chan(uint16_t f)
{
    if (f >= 2412 && f <= 2472) return (f - 2407) / 5;
    if (f == 2484) return 14;
    if (f >= 5180 && f <= 5885) return (f - 5000) / 5;
    if (f >= 5955 && f <= 7115) return (f - 5950) / 5;
    return 0;
}

static void print_frame_summary(double t_ms, uint16_t freq_mhz, uint8_t rate_mbps,
                                float power_dbfs, const uint8_t *mpdu, uint16_t len)
{
    uint16_t fc = (uint16_t)(mpdu[0] | (mpdu[1] << 8));
    uint8_t type = (fc >> 2) & 3;
    uint8_t sub = (fc >> 4) & 15;
    char a1[18] = "-", a2[18] = "-";
    if (len >= 10) {
        snprintf(a1, sizeof(a1), "%02x:%02x:%02x:%02x:%02x:%02x",
                 mpdu[4], mpdu[5], mpdu[6], mpdu[7], mpdu[8], mpdu[9]);
    }
    if (len >= 16) {
        snprintf(a2, sizeof(a2), "%02x:%02x:%02x:%02x:%02x:%02x",
                 mpdu[10], mpdu[11], mpdu[12], mpdu[13], mpdu[14], mpdu[15]);
    }
    char ssid[36] = "";
    if (type == 0 && (sub == 8 || sub == 5) && len > 38) {
        /* Beacon/ProbeResp: 24-byte hdr + 12-byte fixed params = offset 36 */
        int pos = 36;
        while (pos + 2 <= len - 4) {
            uint8_t eid = mpdu[pos], elen = mpdu[pos + 1];
            if (pos + 2 + elen > len - 4) break;
            if (eid == 0 && elen <= 32) {
                int o = 0;
                for (int i = 0; i < elen; ++i) {
                    uint8_t c = mpdu[pos + 2 + i];
                    ssid[o++] = (c >= 32 && c < 127) ? (char)c : '.';
                }
                ssid[o] = '\0';
                break;
            }
            pos += 2 + elen;
        }
    } else if (type == 0 && sub == 4 && len > 26) {
        /* ProbeReq: IEs start at offset 24 */
        int pos = 24;
        while (pos + 2 <= len - 4) {
            uint8_t eid = mpdu[pos], elen = mpdu[pos + 1];
            if (pos + 2 + elen > len - 4) break;
            if (eid == 0 && elen <= 32) {
                int o = 0;
                for (int i = 0; i < elen; ++i) {
                    uint8_t c = mpdu[pos + 2 + i];
                    ssid[o++] = (c >= 32 && c < 127) ? (char)c : '.';
                }
                ssid[o] = '\0';
                break;
            }
            pos += 2 + elen;
        }
    }
    printf("  %7.2f ms | ch %3d (%4u MHz) | %2u Mbps | %5.1f dBFS | %-11s | %4u B | SA=%s DA=%s%s%s\n",
           t_ms, freq_to_chan(freq_mhz), freq_mhz, rate_mbps, power_dbfs,
           frame_type_name(type, sub), len, a2, a1,
           ssid[0] ? " | SSID=" : "", ssid);
}

/* ---------------- Per-20 MHz Channel 802.11a/g Receiver ---------------- */
typedef struct {
    uint32_t triggers;
    uint32_t lsig_ok;
    uint32_t crc_ok;
    uint32_t crc_fail;
    uint32_t by_rate[60];
} chan_stats_t;

static void decode_20mhz_channel_ts(const cpx_t *y, size_t n_samp, uint16_t freq_mhz,
                                    double base_epoch_sec, double base_rel_ms,
                                    pcap_writer_t *pw, chan_stats_t *st, bool verbose)
{
    if (n_samp < 512) return;

    /* Estimate noise floor from 10th percentile of short-window power */
    double total_p = 0.0;
    size_t step_n = n_samp / 256;
    if (step_n < 1) step_n = 1;
    float p_samples[256];
    int np = 0;
    for (size_t i = 0; i + 64 < n_samp && np < 256; i += step_n) {
        float acc = 0.0f;
        for (int k = 0; k < 64; ++k) acc += cnorm2(y[i + k]);
        p_samples[np++] = acc / 64.0f;
        total_p += acc / 64.0f;
    }
    /* Simple sort to pick 25th percentile as noise floor */
    for (int i = 0; i < np; ++i)
        for (int j = i + 1; j < np; ++j)
            if (p_samples[j] < p_samples[i]) { float t = p_samples[i]; p_samples[i] = p_samples[j]; p_samples[j] = t; }
    float noise_floor = (np > 4) ? p_samples[np / 4] : (float)(total_p / (np ? np : 1));
    if (noise_floor < 1e-10f) noise_floor = 1e-10f;

    /* Sliding L-STF autocorrelation (D=16, W=48) */
    const int D = 16, W = 48;
    cpx_t P = {0, 0};
    float R = 0.0f;
    for (int i = 0; i < W; ++i) {
        P = cadd(P, cmul(cconj(y[i]), y[i + D]));
        R += cnorm2(y[i + D]);
    }

    int consec = 0;
    size_t n = (size_t)(D + W);
    while (n + 400 < n_samp) {
        if ((n & 1023u) == 0) {
            /* Periodically recompute P and R to prevent float drift */
            P = (cpx_t){0, 0}; R = 0.0f;
            for (int i = 0; i < W; ++i) {
                P = cadd(P, cmul(cconj(y[n - D - W + 1 + i]), y[n - W + 1 + i]));
                R += cnorm2(y[n - W + 1 + i]);
            }
        } else {
            cpx_t add_p = cmul(cconj(y[n - D]), y[n]);
            cpx_t sub_p = cmul(cconj(y[n - D - W]), y[n - W]);
            P.re += add_p.re - sub_p.re;
            P.im += add_p.im - sub_p.im;
            R += cnorm2(y[n]) - cnorm2(y[n - W]);
        }
        if (R < 1e-12f) R = 1e-12f;

        float metric = cnorm2(P) / (R * R);
        float avg_p = R / (float)W;
        if (metric > 0.45f && avg_p > 3.0f * noise_floor) {
            consec++;
        } else {
            consec = 0;
        }

        if (consec >= 40) {
            st->triggers++;
            /* Coarse CFO from L-STF autocorrelation */
            float cfo_coarse = atan2f(P.im, P.re) / 16.0f;

            /* Search for L-LTF1 peak in [n - 32, n + 180] */
            size_t search_start = (n > 32) ? (n - 32) : 0;
            size_t search_end = n + 180;
            if (search_end + 192 >= n_samp) break;

            float best_corr = 0.0f;
            size_t best_pos = search_start;
            for (size_t pos = search_start; pos <= search_end; ++pos) {
                cpx_t acc = {0, 0};
                float eng = 1e-12f;
                for (int k = 0; k < 64; ++k) {
                    float ang = -cfo_coarse * (float)k;
                    cpx_t rot = {cosf(ang), sinf(ang)};
                    cpx_t s = cmul(y[pos + k], rot);
                    acc = cadd(acc, cmul(s, cconj(g_ltf_time[k])));
                    eng += cnorm2(s);
                }
                float score = cnorm2(acc) / (eng * g_ltf_energy);
                if (score > best_corr) {
                    best_corr = score;
                    best_pos = pos;
                }
            }

            if (best_corr < 0.25f) {
                consec = 0;
                n += 40;
                continue;
            }

            /* Check if best_pos is LTF1 or LTF2 by checking correlation 64 samples later/earlier */
            size_t ltf1 = best_pos;
            if (ltf1 + 192 < n_samp) {
                /* Compute correlation at best_pos + 64 and best_pos - 64 */
                float c_plus = 0.0f, c_minus = 0.0f;
                for (int dir = -1; dir <= 1; dir += 2) {
                    size_t p2 = (dir > 0) ? (best_pos + 64) : (best_pos >= 64 ? best_pos - 64 : 0);
                    cpx_t acc = {0, 0};
                    float eng = 1e-12f;
                    for (int k = 0; k < 64; ++k) {
                        float ang = -cfo_coarse * (float)k;
                        cpx_t s = cmul(y[p2 + k], (cpx_t){cosf(ang), sinf(ang)});
                        acc = cadd(acc, cmul(s, cconj(g_ltf_time[k])));
                        eng += cnorm2(s);
                    }
                    float sc = cnorm2(acc) / (eng * g_ltf_energy);
                    if (dir > 0) c_plus = sc; else c_minus = sc;
                }
                if (c_minus > c_plus && c_minus > 0.25f && best_pos >= 64) {
                    ltf1 = best_pos - 64;
                }
            }
            size_t ltf2 = ltf1 + 64;
            size_t sig_start = ltf1 + 128;
            if (sig_start + 80 >= n_samp) break;

            /* Fine CFO from LTF1 vs LTF2 */
            cpx_t fine_acc = {0, 0};
            float sig_pow = 0.0f;
            for (int k = 0; k < 64; ++k) {
                float a1 = -cfo_coarse * (float)k;
                float a2 = -cfo_coarse * (float)(k + 64);
                cpx_t s1 = cmul(y[ltf1 + k], (cpx_t){cosf(a1), sinf(a1)});
                cpx_t s2 = cmul(y[ltf2 + k], (cpx_t){cosf(a2), sinf(a2)});
                fine_acc = cadd(fine_acc, cmul(cconj(s1), s2));
                sig_pow += cnorm2(s1) + cnorm2(s2);
            }
            float cfo = cfo_coarse + atan2f(fine_acc.im, fine_acc.re) / 64.0f;
            float power_dbfs = 10.0f * log10f(sig_pow / 128.0f + 1e-12f);

            /* Channel estimate H[k] from averaged LTF1 & LTF2 */
            cpx_t t1[64], t2[64], F1[64], F2[64], H[64];
            for (int k = 0; k < 64; ++k) {
                float a1 = -cfo * (float)k;
                float a2 = -cfo * (float)(k + 64);
                t1[k] = cmul(y[ltf1 + k], (cpx_t){cosf(a1), sinf(a1)});
                t2[k] = cmul(y[ltf2 + k], (cpx_t){cosf(a2), sinf(a2)});
            }
            fft64(t1, F1, false);
            fft64(t2, F2, false);
            memset(H, 0, sizeof(H));
            for (int sc = -26; sc <= 26; ++sc) {
                if (sc == 0) continue;
                int b = (sc + 64) & 63;
                float ref = (float)g_ltf_freq[sc + 26];
                H[b].re = 0.5f * (F1[b].re + F2[b].re) * ref;
                H[b].im = 0.5f * (F1[b].im + F2[b].im) * ref;
            }

            /* Helper to process one OFDM symbol at index sym_idx (0=L-SIG, >=1=DATA) */
            cpx_t sym_in[64], sym_F[64], eq[48];
            float w_eq[48];
            const int cp_back = 0; /* exact LTF-aligned symbol start */

            /* Decode L-SIG (sym_idx = 0) */
            size_t s0 = sig_start + 16 - cp_back;
            for (int k = 0; k < 64; ++k) {
                float ang = -cfo * (float)((int)(s0 + k) - (int)ltf1);
                sym_in[k] = cmul(y[s0 + k], (cpx_t){cosf(ang), sinf(ang)});
            }
            fft64(sym_in, sym_F, false);
            /* Undo cp_back cyclic shift and equalize */
            cpx_t pil_acc = {0, 0};
            for (int pi = 0; pi < 4; ++pi) {
                int sc = g_pilot_sc[pi];
                int b = (sc + 64) & 63;
                float shift_ang = 2.0f * (float)M_PI * (float)(sc * cp_back) / 64.0f;
                cpx_t Y = cmul(sym_F[b], (cpx_t){cosf(shift_ang), sinf(shift_ang)});
                cpx_t eqp = cmul(Y, cconj(H[b]));
                float exp_p = g_pilot_base[pi] * (float)g_pilot_pol[0];
                pil_acc.re += eqp.re * exp_p;
                pil_acc.im += eqp.im * exp_p;
            }
            float cpe0 = atan2f(pil_acc.im, pil_acc.re);
            cpx_t derot0 = {cosf(-cpe0), sinf(-cpe0)};
            for (int i = 0; i < 48; ++i) {
                int b = g_data_bins[i];
                int sc = (b > 32) ? (b - 64) : b;
                float shift_ang = 2.0f * (float)M_PI * (float)(sc * cp_back) / 64.0f;
                cpx_t Y = cmul(sym_F[b], (cpx_t){cosf(shift_ang), sinf(shift_ang)});
                float h2 = cnorm2(H[b]) + 1e-12f;
                cpx_t z = cmul(cmul(Y, cconj(H[b])), derot0);
                eq[i] = (cpx_t){z.re / h2, z.im / h2};
                w_eq[i] = h2;
            }
            float lsig_soft[48], lsig_deint[48];
            uint8_t lsig_bits[24];
            demap_symbol(eq, w_eq, 1, lsig_soft);
            deinterleave(lsig_soft, lsig_deint, 48, 1);
            viterbi_decode(lsig_deint, 24, lsig_bits, true);

            /* Parse L-SIG: R1..R4 (0..3), Rsv(4)==0, Length(5..16), Parity(17), Tail(18..23)==0 */
            uint8_t r4 = (uint8_t)(lsig_bits[0] | (lsig_bits[1] << 1) | (lsig_bits[2] << 2) | (lsig_bits[3] << 3));
            uint8_t rsv = lsig_bits[4];
            uint16_t length = 0;
            for (int i = 0; i < 12; ++i) length |= (uint16_t)(lsig_bits[5 + i] << i);
            uint8_t parity = 0;
            for (int i = 0; i < 18; ++i) parity ^= lsig_bits[i];
            uint8_t tail = 0;
            for (int i = 18; i < 24; ++i) tail |= lsig_bits[i];
            rate_info_t ri = decode_lsig_rate(r4);

            if (!ri.valid || rsv != 0 || parity != 0 || tail != 0 || length < 14 || length > 4095) {
                consec = 0;
                n = ltf1 + 64;
                continue;
            }
            st->lsig_ok++;

            int n_data_bits = 16 + (int)length * 8 + 6;
            int n_syms = (n_data_bits + ri.n_dbps - 1) / ri.n_dbps;
            size_t pkt_end = sig_start + (size_t)(1 + n_syms) * 80;
            if (pkt_end >= n_samp) {
                consec = 0;
                n = ltf1 + 128;
                continue;
            }

            /* Decode all DATA symbols */
            int max_depunc = n_syms * ri.n_dbps * 2 + 64;
            float *depunc_buf = (float *)malloc((size_t)max_depunc * sizeof(float));
            uint8_t *dec_bits = (uint8_t *)malloc((size_t)(max_depunc / 2 + 16));
            uint8_t *mpdu = (uint8_t *)malloc(length);
            if (!depunc_buf || !dec_bits || !mpdu) {
                free(depunc_buf); free(dec_bits); free(mpdu);
                break;
            }

            int dep_pos = 0;
            for (int sym = 0; sym < n_syms; ++sym) {
                size_t sp = sig_start + (size_t)(1 + sym) * 80 + 16 - cp_back;
                for (int k = 0; k < 64; ++k) {
                    float ang = -cfo * (float)((int)(sp + k) - (int)ltf1);
                    sym_in[k] = cmul(y[sp + k], (cpx_t){cosf(ang), sinf(ang)});
                }
                fft64(sym_in, sym_F, false);

                /* Track pilot phase error */
                cpx_t pa = {0, 0};
                int pol = g_pilot_pol[(sym + 1) % 127];
                for (int pi = 0; pi < 4; ++pi) {
                    int sc = g_pilot_sc[pi];
                    int b = (sc + 64) & 63;
                    float shift_ang = 2.0f * (float)M_PI * (float)(sc * cp_back) / 64.0f;
                    cpx_t Y = cmul(sym_F[b], (cpx_t){cosf(shift_ang), sinf(shift_ang)});
                    cpx_t eqp = cmul(Y, cconj(H[b]));
                    float exp_p = g_pilot_base[pi] * (float)pol;
                    pa.re += eqp.re * exp_p;
                    pa.im += eqp.im * exp_p;
                }
                float cpe = atan2f(pa.im, pa.re);
                cpx_t derot = {cosf(-cpe), sinf(-cpe)};
                for (int i = 0; i < 48; ++i) {
                    int b = g_data_bins[i];
                    int sc = (b > 32) ? (b - 64) : b;
                    float shift_ang = 2.0f * (float)M_PI * (float)(sc * cp_back) / 64.0f;
                    cpx_t Y = cmul(sym_F[b], (cpx_t){cosf(shift_ang), sinf(shift_ang)});
                    float h2 = cnorm2(H[b]) + 1e-12f;
                    cpx_t z = cmul(cmul(Y, cconj(H[b])), derot);
                    eq[i] = (cpx_t){z.re / h2, z.im / h2};
                    w_eq[i] = h2;
                }
                float soft[288], deint[288];
                demap_symbol(eq, w_eq, ri.n_bpsc, soft);
                deinterleave(soft, deint, ri.n_cbps, ri.n_bpsc);
                dep_pos += depuncture(deint, ri.n_cbps, ri.code_rate, depunc_buf + dep_pos);
            }

            int total_vbits = dep_pos / 2;
            viterbi_decode(depunc_buf, total_vbits, dec_bits, false);
            descramble_bits(dec_bits, total_vbits, mpdu, length);

            /* Verify IEEE 802.11 CRC-32 FCS */
            uint32_t calc_crc = crc32_ieee(mpdu, (size_t)(length - 4));
            uint32_t rx_crc = (uint32_t)mpdu[length - 4] |
                              ((uint32_t)mpdu[length - 3] << 8) |
                              ((uint32_t)mpdu[length - 2] << 16) |
                              ((uint32_t)mpdu[length - 1] << 24);
            if (calc_crc == rx_crc) {
                st->crc_ok++;
                if (ri.mbps < 60) st->by_rate[ri.mbps]++;
                double off_sec = (double)ltf1 / 20e6;
                int8_t rssi_i8 = (int8_t)(power_dbfs < -120 ? -120 : (power_dbfs > 0 ? 0 : (int)power_dbfs));
                pcap_write_frame(pw, base_epoch_sec + off_sec, freq_mhz, ri.mbps, rssi_i8, mpdu, length);
                if (verbose) print_frame_summary(base_rel_ms + off_sec * 1000.0, freq_mhz, ri.mbps, power_dbfs, mpdu, length);
            } else {
                st->crc_fail++;
            }

            free(depunc_buf); free(dec_bits); free(mpdu);
            consec = 0;
            /* Advance past packet and reset sliding window */
            n = pkt_end;
            if (n + 400 >= n_samp) break;
            P = (cpx_t){0, 0}; R = 0.0f;
            for (int i = 0; i < W; ++i) {
                P = cadd(P, cmul(cconj(y[n - D - W + i]), y[n - W + i]));
                R += cnorm2(y[n - W + i]);
            }
            continue;
        }
        n++;
    }
}

static inline void decode_20mhz_channel(const cpx_t *y, size_t n_samp, uint16_t freq_mhz,
                                        pcap_writer_t *pw, chan_stats_t *st, bool verbose)
{
    decode_20mhz_channel_ts(y, n_samp, freq_mhz, 0.0, 0.0, pw, st, verbose);
}

/* ---------------- Odd-Stacked Polyphase Channelizer ---------------- */
/* Designs a Hamming-windowed sinc low-pass prototype of length M * TAPS_PER_PHASE */
#define TAPS_PER_PHASE 8
static void design_lpf(float *h, int len, float cutoff_norm)
{
    int mid = len / 2;
    double sum = 0.0;
    for (int i = 0; i < len; ++i) {
        double n = (double)i - (double)mid + 0.5;
        double sinc = (fabs(n) < 1e-9) ? 1.0 : sin(2.0 * M_PI * cutoff_norm * n) / (2.0 * M_PI * cutoff_norm * n);
        double win = 0.54 - 0.46 * cos(2.0 * M_PI * i / (len - 1));
        h[i] = (float)(sinc * win);
        sum += h[i];
    }
    for (int i = 0; i < len; ++i) h[i] /= (float)sum;
}

/* Channelizes input cs16 (scaled by 1/8192) at rate_hz (20/40/80/160 MHz) into
 * M = rate_hz / 20 MHz subchannels (M = 1, 2, 4, or 8).
 *   M=1: center + 0 MHz
 *   M=2: center - 10, +10 MHz
 *   M=4: center - 30, -10, +10, +30 MHz
 *   M=8: center - 70, -50, -30, -10, +10, +30, +50, +70 MHz
 */
static void channelize_iq(const int16_t *raw, size_t n_in, int M,
                          cpx_t **out_ch, size_t *out_len)
{
    size_t n_out = n_in / (size_t)M;
    *out_len = n_out;
    for (int c = 0; c < M; ++c) out_ch[c] = (cpx_t *)calloc(n_out, sizeof(cpx_t));

    /* Compute and remove global DC offset from raw IQ before channelizing */
    double dc_re = 0.0, dc_im = 0.0;
    for (size_t i = 0; i < n_in; ++i) {
        dc_re += raw[2 * i];
        dc_im += raw[2 * i + 1];
    }
    float dc_i = (float)(dc_re / (double)n_in) * (1.0f / 8192.0f);
    float dc_q = (float)(dc_im / (double)n_in) * (1.0f / 8192.0f);

    if (M == 1) {
        for (size_t i = 0; i < n_in; ++i) {
            out_ch[0][i] = (cpx_t){raw[2 * i] * (1.0f / 8192.0f) - dc_i,
                                   raw[2 * i + 1] * (1.0f / 8192.0f) - dc_q};
        }
        return;
    }

    int fir_len = M * TAPS_PER_PHASE;
    float h[8 * TAPS_PER_PHASE];
    /* Cutoff = 9.0 MHz / (M * 20 MHz) */
    design_lpf(h, fir_len, 9.0f / (float)(M * 20));

    /* Pre-shift by +10 MHz: exp(+j * 2*pi * n / (2*M)) */
    cpx_t shift_lut[16];
    int lut_len = 2 * M;
    for (int i = 0; i < lut_len; ++i) {
        double ang = 2.0 * M_PI * (double)i / (double)lut_len;
        shift_lut[i] = (cpx_t){(float)cos(ang), (float)sin(ang)};
    }

    /* Ring buffer of shifted input samples (last fir_len samples) */
    cpx_t ring[8 * TAPS_PER_PHASE];
    memset(ring, 0, sizeof(ring));
    int rpos = 0;

    const float inv_sqrt2 = 0.7071067811865475f;
    for (size_t m = 0; m < n_out; ++m) {
        for (int r = 0; r < M; ++r) {
            size_t idx = m * (size_t)M + (size_t)r;
            cpx_t s = {raw[2 * idx] * (1.0f / 8192.0f) - dc_i,
                       raw[2 * idx + 1] * (1.0f / 8192.0f) - dc_q};
            cpx_t rot = shift_lut[idx & (size_t)(lut_len - 1)];
            ring[rpos] = cmul(s, rot);
            rpos = (rpos + 1) % fir_len;
        }
        /* Polyphase branch sums v[0..M-1] where branch r uses x[latest - (p*M + r)] */
        cpx_t v[8];
        for (int r = 0; r < M; ++r) {
            float re = 0.0f, im = 0.0f;
            for (int p = 0; p < TAPS_PER_PHASE; ++p) {
                int delay = p * M + r;
                int pos = (rpos - 1 - delay + 2 * fir_len) % fir_len;
                float tap = h[delay];
                re += ring[pos].re * tap;
                im += ring[pos].im * tap;
            }
            v[r] = (cpx_t){re, im};
        }
        if (M == 2) {
            out_ch[0][m] = cadd(v[0], v[1]);
            out_ch[1][m] = csub(v[0], v[1]);
        } else if (M == 4) {
            cpx_t a0 = cadd(v[0], v[2]);
            cpx_t a1 = csub(v[0], v[2]);
            cpx_t b0 = cadd(v[1], v[3]);
            cpx_t b1 = csub(v[1], v[3]);
            cpx_t jb1 = {-b1.im, b1.re};
            out_ch[1][m] = cadd(a0, b0);   /* bin 0: -10 MHz */
            out_ch[2][m] = cadd(a1, jb1);  /* bin 1: +10 MHz */
            out_ch[3][m] = csub(a0, b0);   /* bin 2: +30 MHz */
            out_ch[0][m] = csub(a1, jb1);  /* bin 3: -30 MHz */
        } else { /* M == 8: Radix-2 IDFT-8 (exp(+j*2*pi*k*r/8)) */
            /* Even IDFT-4 on v[0,2,4,6] */
            cpx_t e0 = cadd(v[0], v[4]), e1 = csub(v[0], v[4]);
            cpx_t e2 = cadd(v[2], v[6]), e3 = csub(v[2], v[6]);
            cpx_t je3 = {-e3.im, e3.re};
            cpx_t E[4] = {cadd(e0, e2), cadd(e1, je3), csub(e0, e2), csub(e1, je3)};
            /* Odd IDFT-4 on v[1,3,5,7] */
            cpx_t o0 = cadd(v[1], v[5]), o1 = csub(v[1], v[5]);
            cpx_t o2 = cadd(v[3], v[7]), o3 = csub(v[3], v[7]);
            cpx_t jo3 = {-o3.im, o3.re};
            cpx_t O[4] = {cadd(o0, o2), cadd(o1, jo3), csub(o0, o2), csub(o1, jo3)};
            /* Twiddles W8^k = exp(+j*2*pi*k/8) for k=0..3 */
            cpx_t W1 = cmul(O[1], (cpx_t){inv_sqrt2, inv_sqrt2});
            cpx_t W2 = {-O[2].im, O[2].re};
            cpx_t W3 = cmul(O[3], (cpx_t){-inv_sqrt2, inv_sqrt2});
            /* Bins 0..7 -> out_ch[(bin + 3) & 7] */
            out_ch[3][m] = cadd(E[0], O[0]); /* bin 0: -10 MHz */
            out_ch[4][m] = cadd(E[1], W1);   /* bin 1: +10 MHz */
            out_ch[5][m] = cadd(E[2], W2);   /* bin 2: +30 MHz */
            out_ch[6][m] = cadd(E[3], W3);   /* bin 3: +50 MHz */
            out_ch[7][m] = csub(E[0], O[0]); /* bin 4: +70 MHz */
            out_ch[0][m] = csub(E[1], W1);   /* bin 5: -70 MHz */
            out_ch[1][m] = csub(E[2], W2);   /* bin 6: -50 MHz */
            out_ch[2][m] = csub(E[3], W3);   /* bin 7: -30 MHz */
        }
    }
}

/* ---------------- IEEE 802.11b DSSS (1 & 2 Mbps) Receiver ---------------- */
static uint16_t crc16_plcp(const uint8_t bits[32])
{
    uint16_t crc = 0xffffu;
    for (int i = 0; i < 32; ++i) {
        uint16_t fb = (uint16_t)(((crc >> 15) ^ (bits[i] & 1)) & 1);
        crc = (uint16_t)(crc << 1);
        if (fb) crc ^= 0x1021u;
    }
    return (uint16_t)(~crc);
}

/* Extracts a single 20 MSps subchannel at arbitrary offset_mhz from raw IQ. */
static inline cpx_t *extract_20mhz_offset(const int16_t *raw, size_t n_in, int rate_msps,
                                          double offset_mhz, size_t *out_len)
{
    int M = rate_msps / 20;
    size_t n_out = n_in / (size_t)M;
    *out_len = n_out;
    cpx_t *out = (cpx_t *)calloc(n_out, sizeof(cpx_t));
    if (!out) return NULL;

    /* Fast DC offset estimate (stride 8 -> 65K samples per 512K chunk) */
    double dc_re = 0.0, dc_im = 0.0;
    size_t dc_n = 0;
    for (size_t i = 0; i < n_in; i += 8) {
        dc_re += raw[2 * i];
        dc_im += raw[2 * i + 1];
        dc_n++;
    }
    float dc_i = (float)(dc_re / (double)(dc_n ? dc_n : 1)) * (1.0f / 8192.0f);
    float dc_q = (float)(dc_im / (double)(dc_n ? dc_n : 1)) * (1.0f / 8192.0f);

    if (M == 1) {
        for (size_t i = 0; i < n_in; ++i)
            out[i] = (cpx_t){raw[2 * i] * (1.0f / 8192.0f) - dc_i,
                             raw[2 * i + 1] * (1.0f / 8192.0f) - dc_q};
        return out;
    }

    int fir_len = M * TAPS_PER_PHASE; /* power of 2: 16, 32, or 64 */
    int fir_mask = fir_len - 1;
    float h[8 * TAPS_PER_PHASE];
    design_lpf(h, fir_len, 9.0f / (float)rate_msps);

    cpx_t ring[8 * TAPS_PER_PHASE];
    memset(ring, 0, sizeof(ring));
    int rpos = 0;

    /* Fast path 1: 0 MHz offset (no mixer) */
    if (fabs(offset_mhz) < 1e-6) {
        for (size_t m = 0; m < n_out; ++m) {
            size_t base = m * (size_t)M;
            for (int r = 0; r < M; ++r) {
                size_t idx = base + (size_t)r;
                ring[rpos] = (cpx_t){raw[2 * idx] * (1.0f / 8192.0f) - dc_i,
                                     raw[2 * idx + 1] * (1.0f / 8192.0f) - dc_q};
                rpos = (rpos + 1) & fir_mask;
            }
            float re = 0.0f, im = 0.0f;
            for (int k = 0; k < fir_len; ++k) {
                int pos = (rpos - 1 - k) & fir_mask;
                re += ring[pos].re * h[k];
                im += ring[pos].im * h[k];
            }
            out[m] = (cpx_t){re, im};
        }
        return out;
    }

    /* Fast path 2: exact period-16 LUT (e.g. +/-25 MHz at 80 MSps -> +/-5/16) */
    double cyc16 = offset_mhz * 16.0 / (double)rate_msps;
    if (fabs(cyc16 - round(cyc16)) < 1e-6) {
        cpx_t lut[16];
        for (int i = 0; i < 16; ++i) {
            double ang = -2.0 * M_PI * offset_mhz * (double)i / (double)rate_msps;
            lut[i] = (cpx_t){(float)cos(ang), (float)sin(ang)};
        }
        for (size_t m = 0; m < n_out; ++m) {
            size_t base = m * (size_t)M;
            for (int r = 0; r < M; ++r) {
                size_t idx = base + (size_t)r;
                float si = raw[2 * idx] * (1.0f / 8192.0f) - dc_i;
                float sq = raw[2 * idx + 1] * (1.0f / 8192.0f) - dc_q;
                cpx_t rot = lut[idx & 15u];
                ring[rpos] = (cpx_t){si * rot.re - sq * rot.im,
                                     si * rot.im + sq * rot.re};
                rpos = (rpos + 1) & fir_mask;
            }
            float re = 0.0f, im = 0.0f;
            for (int k = 0; k < fir_len; ++k) {
                int pos = (rpos - 1 - k) & fir_mask;
                re += ring[pos].re * h[k];
                im += ring[pos].im * h[k];
            }
            out[m] = (cpx_t){re, im};
        }
        return out;
    }

    /* General arbitrary offset using incremental phasor */
    double dphi = -2.0 * M_PI * offset_mhz / (double)rate_msps;
    double step_re = cos(dphi), step_im = sin(dphi);
    double ph_re = 1.0, ph_im = 0.0;

    for (size_t m = 0; m < n_out; ++m) {
        size_t base = m * (size_t)M;
        for (int r = 0; r < M; ++r) {
            size_t idx = base + (size_t)r;
            float si = raw[2 * idx] * (1.0f / 8192.0f) - dc_i;
            float sq = raw[2 * idx + 1] * (1.0f / 8192.0f) - dc_q;
            ring[rpos] = (cpx_t){(float)(si * ph_re - sq * ph_im),
                                 (float)(si * ph_im + sq * ph_re)};
            rpos = (rpos + 1) & fir_mask;
            double nr = ph_re * step_re - ph_im * step_im;
            double ni = ph_re * step_im + ph_im * step_re;
            ph_re = nr; ph_im = ni;
            if ((idx & 1023u) == 0) {
                double inv = 1.0 / sqrt(ph_re * ph_re + ph_im * ph_im);
                ph_re *= inv; ph_im *= inv;
            }
        }
        float re = 0.0f, im = 0.0f;
        for (int k = 0; k < fir_len; ++k) {
            int pos = (rpos - 1 - k) & fir_mask;
            re += ring[pos].re * h[k];
            im += ring[pos].im * h[k];
        }
        out[m] = (cpx_t){re, im};
    }
    return out;
}

/* Decodes IEEE 802.11b DSSS 1 Mbps (DBPSK) and 2 Mbps (DQPSK) frames from a
 * 20 MSps complex baseband stream. */
static inline void decode_dsss_20mhz_ts(const cpx_t *y20, size_t n20, uint16_t freq_mhz,
                                        double base_epoch_sec, double base_rel_ms,
                                        pcap_writer_t *pw, chan_stats_t *st, bool verbose)
{
    if (n20 < 2000) return;

    /* Resample 20 MSps -> 22 MSps (2 samples per 11-Mchip/s chip = 22 samples/symbol) */
    size_t n22 = (size_t)((double)(n20 - 2) * (22.0 / 20.0));
    cpx_t *y22 = (cpx_t *)malloc(n22 * sizeof(cpx_t));
    if (!y22) return;
    const double ratio = 20.0 / 22.0;
    for (size_t i = 0; i < n22; ++i) {
        double pos = (double)i * ratio;
        size_t idx = (size_t)pos;
        float f = (float)(pos - (double)idx);
        cpx_t a = y20[idx], b = y20[idx + 1];
        y22[i] = (cpx_t){a.re + (b.re - a.re) * f, a.im + (b.im - a.im) * f};
    }

    /* Compute Barker matched-filter output z[i] (branchless unrolled 11-chip x2) */
    size_t nz = (n22 > 22) ? (n22 - 22) : 0;
    cpx_t *z = (cpx_t *)malloc(nz * sizeof(cpx_t));
    if (!z) { free(y22); return; }
    for (size_t i = 0; i < nz; ++i) {
        const cpx_t *p = y22 + i;
        float re = (p[0].re + p[1].re - p[2].re - p[3].re + p[4].re + p[5].re +
                    p[6].re + p[7].re - p[8].re - p[9].re + p[10].re + p[11].re +
                    p[12].re + p[13].re + p[14].re + p[15].re - p[16].re - p[17].re -
                    p[18].re - p[19].re - p[20].re - p[21].re) * (1.0f / 22.0f);
        float im = (p[0].im + p[1].im - p[2].im - p[3].im + p[4].im + p[5].im +
                    p[6].im + p[7].im - p[8].im - p[9].im + p[10].im + p[11].im +
                    p[12].im + p[13].im + p[14].im + p[15].im - p[16].im - p[17].im -
                    p[18].im - p[19].im - p[20].im - p[21].im) * (1.0f / 22.0f);
        z[i] = (cpx_t){re, im};
    }
    free(y22);

    /* Estimate noise floor of |z|^2 */
    float zpow[256];
    int np = 0;
    size_t step_p = nz / 256;
    if (step_p < 1) step_p = 1;
    for (size_t i = 0; i < nz && np < 256; i += step_p) zpow[np++] = cnorm2(z[i]);
    for (int i = 0; i < np; ++i)
        for (int j = i + 1; j < np; ++j)
            if (zpow[j] < zpow[i]) { float t = zpow[i]; zpow[i] = zpow[j]; zpow[j] = t; }
    float nf = (np > 4) ? zpow[np / 4] : 1e-10f;
    if (nf < 1e-10f) nf = 1e-10f;

    /* Scan for Barker peak trains spaced by 22 samples */
    size_t i = 0;
    while (i + 22 * 220 < nz) {
        float p0 = cnorm2(z[i]);
        if (p0 < 12.0f * nf) { i += 4; continue; }

        /* Refine peak within one 22-sample symbol window */
        size_t best_ph = i;
        float best_p = p0;
        for (size_t k = 1; k < 22 && i + k < nz; ++k) {
            float pk = cnorm2(z[i + k]);
            if (pk > best_p) { best_p = pk; best_ph = i + k; }
        }

        /* Check at least 24 consecutive strong symbols (preamble) */
        int strong = 0;
        cpx_t sq_acc = {0, 0};
        for (int s = 1; s <= 32 && best_ph + (size_t)s * 22 < nz; ++s) {
            cpx_t cur = z[best_ph + (size_t)s * 22];
            cpx_t prv = z[best_ph + (size_t)(s - 1) * 22];
            if (cnorm2(cur) > 6.0f * nf) strong++;
            cpx_t d = cmul(cur, cconj(prv));
            sq_acc = cadd(sq_acc, cmul(d, d));
        }
        if (strong < 24) { i = best_ph + 22; continue; }

        /* Estimate CFO per 1 us symbol (rad/sym) from squared differential */
        float cfo_sym = 0.5f * atan2f(sq_acc.im, sq_acc.re);
        cpx_t derot = {cosf(-cfo_sym), sinf(-cfo_sym)};

        /* Demodulate up to 192 preamble+SFD bits at 1 Mbps DBPSK, looking for
         * Long SFD (0xF3A0 -> LSB-first 0x05CF in shift reg) or Short SFD */
        uint8_t scr = 0;
        uint16_t sfd_win = 0;
        int sfd_sym = -1;
        bool short_hdr = false;
        size_t sym_pos = best_ph;
        float sig_acc = 0.0f;
        int sig_cnt = 0;

        for (int s = 1; s < 192 && sym_pos + (size_t)s * 22 < nz; ++s) {
            /* Tiny timing-phase track (+/-1 sample) */
            size_t base = sym_pos + (size_t)s * 22;
            if (base > 1 && base + 1 < nz) {
                float pm = cnorm2(z[base - 1]), p0s = cnorm2(z[base]), pp = cnorm2(z[base + 1]);
                if (pp > p0s * 1.15f) { sym_pos++; base++; }
                else if (pm > p0s * 1.15f) { sym_pos--; base--; }
            }
            cpx_t cur = z[base], prv = z[base - 22];
            sig_acc += cnorm2(cur); sig_cnt++;
            cpx_t d = cmul(cmul(cur, cconj(prv)), derot);
            uint8_t rx_bit = (d.re < 0.0f) ? 1u : 0u;
            /* IEEE 802.11b self-synchronizing descrambler: x^-4 ^ x^-7 */
            uint8_t dec_bit = (uint8_t)(rx_bit ^ ((scr >> 3) & 1u) ^ ((scr >> 6) & 1u));
            scr = (uint8_t)(((scr << 1) | rx_bit) & 0x7fu);
            /* Shift LSB-first into 16-bit window: MSB gets newest bit */
            sfd_win = (uint16_t)((sfd_win >> 1) | ((uint16_t)dec_bit << 15));
            if (s >= 24 && sfd_win == 0xf3a0u) {
                sfd_sym = s;
                short_hdr = false;
                break;
            }
            if (s >= 24 && sfd_win == 0x05cfu) {
                sfd_sym = s;
                short_hdr = true;
                break;
            }
        }

        if (sfd_sym < 0) { i = best_ph + 22 * 32; continue; }

        /* Decode 48-bit PLCP header (1 Mbps for long preamble, 2 Mbps for short) */
        uint8_t hdr_bits[48];
        int hdr_syms = short_hdr ? 24 : 48;
        if (sym_pos + (size_t)(sfd_sym + hdr_syms + 16) * 22 >= nz) break;

        int bit_i = 0;
        for (int s = 1; s <= hdr_syms; ++s) {
            size_t base = sym_pos + (size_t)(sfd_sym + s) * 22;
            cpx_t cur = z[base], prv = z[base - 22];
            cpx_t d = cmul(cmul(cur, cconj(prv)), derot);
            if (!short_hdr) {
                uint8_t rb = (d.re < 0.0f) ? 1u : 0u;
                hdr_bits[bit_i++] = (uint8_t)(rb ^ ((scr >> 3) & 1u) ^ ((scr >> 6) & 1u));
                scr = (uint8_t)(((scr << 1) | rb) & 0x7fu);
            } else {
                /* DQPSK Gray map: 0deg=00, +90deg=01, 180deg=11, -90deg=10 */
                uint8_t b0, b1;
                if (fabsf(d.re) >= fabsf(d.im)) {
                    if (d.re >= 0) { b0 = 0; b1 = 0; } else { b0 = 1; b1 = 1; }
                } else {
                    if (d.im >= 0) { b0 = 0; b1 = 1; } else { b0 = 1; b1 = 0; }
                }
                hdr_bits[bit_i++] = (uint8_t)(b0 ^ ((scr >> 3) & 1u) ^ ((scr >> 6) & 1u));
                scr = (uint8_t)(((scr << 1) | b0) & 0x7fu);
                hdr_bits[bit_i++] = (uint8_t)(b1 ^ ((scr >> 3) & 1u) ^ ((scr >> 6) & 1u));
                scr = (uint8_t)(((scr << 1) | b1) & 0x7fu);
            }
        }

        /* Verify PLCP CRC-16 (MSB-first in bits 32..47) */
        uint16_t rx_crc16 = 0;
        for (int k = 0; k < 16; ++k) rx_crc16 = (uint16_t)((rx_crc16 << 1) | hdr_bits[32 + k]);
        uint16_t calc_crc16 = crc16_plcp(hdr_bits);
        if (rx_crc16 != calc_crc16) {
            i = best_ph + 22 * 48;
            continue;
        }

        uint8_t signal = 0;
        uint16_t length_us = 0;
        for (int k = 0; k < 8; ++k) signal |= (uint8_t)(hdr_bits[k] << k);
        for (int k = 0; k < 16; ++k) length_us |= (uint16_t)(hdr_bits[16 + k] << k);

        uint8_t rate_mbps = 0;
        int mpdu_len = 0;
        if (signal == 0x0au && (length_us % 8) == 0) {
            rate_mbps = 1;
            mpdu_len = length_us / 8;
        } else if (signal == 0x14u && (length_us % 4) == 0) {
            rate_mbps = 2;
            mpdu_len = length_us / 4;
        } else {
            i = best_ph + 22 * (size_t)(sfd_sym + hdr_syms);
            continue;
        }
        if (mpdu_len < 14 || mpdu_len > 2500) {
            i = best_ph + 22 * (size_t)(sfd_sym + hdr_syms);
            continue;
        }
        st->lsig_ok++;

        int data_syms = (rate_mbps == 1) ? (mpdu_len * 8) : (mpdu_len * 4);
        size_t data_start_sym = (size_t)(sfd_sym + hdr_syms);
        if (sym_pos + (data_start_sym + (size_t)data_syms + 2) * 22 >= nz) break;

        uint8_t *mpdu = (uint8_t *)calloc((size_t)mpdu_len, 1);
        if (!mpdu) break;

        int total_bits = 0;
        for (int s = 1; s <= data_syms; ++s) {
            size_t base = sym_pos + (data_start_sym + (size_t)s) * 22;
            if (base > 1 && base + 1 < nz) {
                float pm = cnorm2(z[base - 1]), p0s = cnorm2(z[base]), pp = cnorm2(z[base + 1]);
                if (pp > p0s * 1.2f) { sym_pos++; base++; }
                else if (pm > p0s * 1.2f) { sym_pos--; base--; }
            }
            cpx_t cur = z[base], prv = z[base - 22];
            cpx_t d = cmul(cmul(cur, cconj(prv)), derot);
            if (rate_mbps == 1) {
                uint8_t rb = (d.re < 0.0f) ? 1u : 0u;
                uint8_t db = (uint8_t)(rb ^ ((scr >> 3) & 1u) ^ ((scr >> 6) & 1u));
                scr = (uint8_t)(((scr << 1) | rb) & 0x7fu);
                mpdu[total_bits >> 3] |= (uint8_t)(db << (total_bits & 7));
                total_bits++;
            } else {
                uint8_t b0, b1;
                if (fabsf(d.re) >= fabsf(d.im)) {
                    if (d.re >= 0) { b0 = 0; b1 = 0; } else { b0 = 1; b1 = 1; }
                } else {
                    if (d.im >= 0) { b0 = 0; b1 = 1; } else { b0 = 1; b1 = 0; }
                }
                uint8_t d0 = (uint8_t)(b0 ^ ((scr >> 3) & 1u) ^ ((scr >> 6) & 1u));
                scr = (uint8_t)(((scr << 1) | b0) & 0x7fu);
                mpdu[total_bits >> 3] |= (uint8_t)(d0 << (total_bits & 7));
                total_bits++;
                uint8_t d1 = (uint8_t)(b1 ^ ((scr >> 3) & 1u) ^ ((scr >> 6) & 1u));
                scr = (uint8_t)(((scr << 1) | b1) & 0x7fu);
                mpdu[total_bits >> 3] |= (uint8_t)(d1 << (total_bits & 7));
                total_bits++;
            }
        }

        uint32_t calc_crc = crc32_ieee(mpdu, (size_t)(mpdu_len - 4));
        uint32_t rx_crc = (uint32_t)mpdu[mpdu_len - 4] |
                          ((uint32_t)mpdu[mpdu_len - 3] << 8) |
                          ((uint32_t)mpdu[mpdu_len - 2] << 16) |
                          ((uint32_t)mpdu[mpdu_len - 1] << 24);
        if (calc_crc == rx_crc) {
            st->crc_ok++;
            if (rate_mbps < 60) st->by_rate[rate_mbps]++;
            double off_sec = (double)best_ph / 22e6;
            float pwr_dbfs = 10.0f * log10f((sig_acc / (float)(sig_cnt ? sig_cnt : 1)) + 1e-12f);
            int8_t rssi_i8 = (int8_t)(pwr_dbfs < -120 ? -120 : (pwr_dbfs > 0 ? 0 : (int)pwr_dbfs));
            pcap_write_frame(pw, base_epoch_sec + off_sec, freq_mhz, rate_mbps, rssi_i8,
                             mpdu, (uint16_t)mpdu_len);
            if (verbose) print_frame_summary(base_rel_ms + off_sec * 1000.0, freq_mhz, rate_mbps,
                                             pwr_dbfs, mpdu, (uint16_t)mpdu_len);
        } else {
            st->crc_fail++;
        }
        free(mpdu);
        i = sym_pos + (data_start_sym + (size_t)data_syms) * 22;
    }
    free(z);
}
#endif /* WIDEBAND_OFDM_CORE_H */
