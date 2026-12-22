/* SPDX-License-Identifier: MIT
 *
 * Bluetooth LE 1M advertising channel demodulator for wideband 2.4 GHz IQ captures.
 * Derived in part from apps/radio-detector/src/ble.rs in
 * https://github.com/flipperdevices/flipctl-apps, commit
 * 1952acf9adc9552595fc0fc257f579946d02c83f ("apps: Add Radio Detector", by Yury MonZon).
 * This is not a clean-room implementation.
 *
 * From that file: the decoder for one channel at 5 Msps. That is the 17-tap channel
 * filter's place in the chain, the phase step read as frequency, the five-sample sum per
 * bit on five symbol phases, the search for the advertising access address, the slicing
 * level midway between the address's ones and zeros, dewhitening, the CRC check, and the
 * reading of the advertiser's address, name and company. It was rewritten from Rust to C.
 *
 * Written for this kit: tuning and decimation from 20/40/80/160 Msps, the Kaiser filters,
 * work on whole buffers, one tolerated bit error in the access address, removal of repeat
 * detections, TX power and manufacturer bytes, and the C interface.
 *
 * The upstream file has no notice of its own. The LICENSE of its repository reads:
 *
 * MIT License
 *
 * Copyright (c) 2026 Flipper Devices
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#include "wc_ble_demod.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define WC_BLE_CHUNK_10M  8192u
#define WC_BLE_STAGE2_LEN 49u
#define WC_BLE_STAGE3_LEN 17u
#define WC_BLE_MAX_S1_LEN 193u /* 12 * 16 + 1 for 160 Msps -> 10 Msps */

typedef struct {
    uint8_t  ch;
    uint16_t mhz;
} ble_adv_ch_t;

static const ble_adv_ch_t kBleAdvChannels[3] = {
    { 37u, 2402u },
    { 38u, 2426u },
    { 39u, 2480u },
};

struct wc_ble_ctx {
    uint32_t rate_msps;
    uint32_t dec1;          /* rate_msps / 10 (2, 4, 8, 16) */
    uint32_t dec_total;     /* rate_msps / 5  (4, 8, 16, 32) */
    size_t   n_taps1;       /* 12 * dec1 + 1 */
    float    h1[WC_BLE_MAX_S1_LEN];
    float    h2[WC_BLE_STAGE2_LEN];
    float    h3[WC_BLE_STAGE3_LEN];

    /* Scratch buffers grown on demand */
    float   *in_r;
    float   *in_i;
    size_t   cap_in;

    float   *mix_r;
    float   *mix_i;
    size_t   cap_mix;

    float   *s10_r;
    float   *s10_i;
    size_t   cap_s10;

    float   *s5_r;
    float   *s5_i;
    float   *bb_r;
    float   *bb_i;
    float   *dphi;
    float   *sum5;
    size_t   cap_s5;
};

static double bessel_i0(double x) {
    double sum = 1.0;
    double term = 1.0;
    double half_x = 0.5 * x;
    for (int k = 1; k <= 30; k++) {
        term *= (half_x / (double)k);
        double t2 = term * term;
        sum += t2;
        if (t2 < 1e-16 * sum) break;
    }
    return sum;
}

static void design_kaiser_lpf(float *taps, size_t n_taps, double fc_norm, double beta) {
    double denom = bessel_i0(beta);
    double half = 0.5 * (double)(n_taps - 1u);
    double sum = 0.0;
    double tmp[WC_BLE_MAX_S1_LEN];

    for (size_t i = 0; i < n_taps; i++) {
        double m = (double)i - half;
        double sinc = (fabs(m) < 1e-12)
                      ? (2.0 * fc_norm)
                      : (sin(2.0 * M_PI * fc_norm * m) / (M_PI * m));
        double r = (half > 0.0) ? (m / half) : 0.0;
        double arg = 1.0 - r * r;
        double win = bessel_i0(beta * sqrt(arg > 0.0 ? arg : 0.0)) / denom;
        tmp[i] = sinc * win;
        sum += tmp[i];
    }
    for (size_t i = 0; i < n_taps; i++) {
        taps[i] = (float)(tmp[i] / sum);
    }
}

static int ensure_pair(float **a, float **b, size_t *cap, size_t need) {
    if (need <= *cap) return 0;
    float *na = (float *)realloc(*a, need * sizeof(float));
    if (!na) return -1;
    *a = na;
    float *nb = (float *)realloc(*b, need * sizeof(float));
    if (!nb) return -1;
    *b = nb;
    *cap = need;
    return 0;
}

static int ensure_s5_buffers(wc_ble_ctx_t *ctx, size_t need) {
    if (need <= ctx->cap_s5) return 0;
    float *p1 = (float *)realloc(ctx->s5_r, need * sizeof(float));
    if (!p1) return -1;
    ctx->s5_r = p1;
    float *p2 = (float *)realloc(ctx->s5_i, need * sizeof(float));
    if (!p2) return -1;
    ctx->s5_i = p2;
    float *p3 = (float *)realloc(ctx->bb_r, need * sizeof(float));
    if (!p3) return -1;
    ctx->bb_r = p3;
    float *p4 = (float *)realloc(ctx->bb_i, need * sizeof(float));
    if (!p4) return -1;
    ctx->bb_i = p4;
    float *p5 = (float *)realloc(ctx->dphi, need * sizeof(float));
    if (!p5) return -1;
    ctx->dphi = p5;
    float *p6 = (float *)realloc(ctx->sum5, need * sizeof(float));
    if (!p6) return -1;
    ctx->sum5 = p6;
    ctx->cap_s5 = need;
    return 0;
}

wc_ble_ctx_t *wc_ble_create(uint32_t rate_msps) {
    if (rate_msps != 20u && rate_msps != 40u && rate_msps != 80u && rate_msps != 160u) {
        return NULL;
    }
    wc_ble_ctx_t *ctx = (wc_ble_ctx_t *)calloc(1, sizeof(*ctx));
    if (!ctx) return NULL;

    ctx->rate_msps = rate_msps;
    ctx->dec1 = rate_msps / 10u;
    ctx->dec_total = rate_msps / 5u;
    ctx->n_taps1 = (size_t)ctx->dec1 * 12u + 1u;

    /* Stage 1: rate_msps -> 10 Msps. Passband >= 1.0 MHz, stopband <= 5.0 MHz. */
    design_kaiser_lpf(ctx->h1, ctx->n_taps1, 3.0 / (double)rate_msps, 6.5);
    /* Stage 2: 10 Msps -> 5 Msps. Passband 0.65 MHz, stopband 1.50 MHz. */
    design_kaiser_lpf(ctx->h2, WC_BLE_STAGE2_LEN, 1.075 / 10.0, 6.5);
    /* Stage 3: 17-tap baseband channel filter at 5 Msps. */
    design_kaiser_lpf(ctx->h3, WC_BLE_STAGE3_LEN, 0.85 / 5.0, 4.5);

    size_t max_win = WC_BLE_CHUNK_10M * (size_t)ctx->dec1 + ctx->n_taps1;
    if (ensure_pair(&ctx->mix_r, &ctx->mix_i, &ctx->cap_mix, max_win) < 0) {
        wc_ble_destroy(ctx);
        return NULL;
    }
    return ctx;
}

void wc_ble_destroy(wc_ble_ctx_t *ctx) {
    if (!ctx) return;
    free(ctx->in_r);
    free(ctx->in_i);
    free(ctx->mix_r);
    free(ctx->mix_i);
    free(ctx->s10_r);
    free(ctx->s10_i);
    free(ctx->s5_r);
    free(ctx->s5_i);
    free(ctx->bb_r);
    free(ctx->bb_i);
    free(ctx->dphi);
    free(ctx->sum5);
    free(ctx);
}

static inline uint8_t rev8(uint8_t x) {
    x = (uint8_t)(((x & 0xF0u) >> 4) | ((x & 0x0Fu) << 4));
    x = (uint8_t)(((x & 0xCCu) >> 2) | ((x & 0x33u) << 2));
    x = (uint8_t)(((x & 0xAAu) >> 1) | ((x & 0x55u) << 1));
    return x;
}

static inline uint32_t popcnt32(uint32_t x) {
#if defined(__GNUC__) || defined(__clang__)
    return (uint32_t)__builtin_popcount(x);
#else
    x = x - ((x >> 1) & 0x55555555u);
    x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
    x = (x + (x >> 4)) & 0x0F0F0F0Fu;
    return (x * 0x01010101u) >> 24;
#endif
}

uint32_t wc_ble_crc24(const uint8_t *data, size_t len) {
    uint32_t crc = 0x555555u;
    if (!data) return crc;
    for (size_t i = 0; i < len; i++) {
        uint8_t byte = data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t bit = (byte >> b) & 1u;
            uint32_t msb = (crc >> 23) & 1u;
            crc = (crc << 1) & 0xFFFFFFu;
            if (msb ^ bit) crc ^= 0x00065Bu;
        }
    }
    return crc;
}

void wc_ble_whiten(uint8_t *data, size_t len, uint8_t channel) {
    if (!data) return;
    uint8_t lfsr = (uint8_t)(0x40u | (channel & 0x3Fu));
    for (size_t i = 0; i < len; i++) {
        uint8_t out_byte = 0u;
        for (int b = 0; b < 8; b++) {
            uint8_t wbit = lfsr & 1u;
            lfsr >>= 1;
            if (wbit) lfsr ^= 0x44u;
            uint8_t dbit = (uint8_t)(((data[i] >> b) & 1u) ^ wbit);
            out_byte |= (uint8_t)(dbit << b);
        }
        data[i] = out_byte;
    }
}

static uint8_t read_dewhiten_byte(const float *sum5, size_t sym_idx, float cfo_bias, uint8_t *lfsr) {
    uint8_t byte = 0u;
    for (int b = 0; b < 8; b++) {
        uint8_t raw_bit = (sum5[sym_idx + (size_t)b * 5u] > cfo_bias) ? 1u : 0u;
        uint8_t wbit = *lfsr & 1u;
        *lfsr >>= 1;
        if (wbit) *lfsr ^= 0x44u;
        byte |= (uint8_t)((raw_bit ^ wbit) << b);
    }
    return byte;
}

static void parse_adv_pdu(wc_ble_pkt_t *pkt) {
    const uint8_t *pdu = pkt->pdu;
    pkt->pdu_type = pdu[0] & 0x0Fu;
    pkt->tx_add = (pdu[0] >> 6) & 0x01u;
    pkt->rx_add = (pdu[0] >> 7) & 0x01u;
    pkt->payload_len = pdu[1];

    pkt->has_adva = 0u;
    pkt->has_name = 0u;
    pkt->name_complete = 0u;
    pkt->name[0] = '\0';
    pkt->has_company_id = 0u;
    pkt->company_id = 0u;
    pkt->mfg_len = 0u;
    pkt->has_tx_power = 0u;
    pkt->tx_power_dbm = 0;

    size_t adva_off = 0u;
    int has_ad_data = 0;

    switch (pkt->pdu_type) {
    case WC_BLE_PDU_ADV_IND:
    case WC_BLE_PDU_ADV_NONCONN_IND:
    case WC_BLE_PDU_SCAN_RSP:
    case WC_BLE_PDU_ADV_SCAN_IND:
        if (pkt->payload_len >= 6u) {
            adva_off = 2u;
            pkt->has_adva = 1u;
            has_ad_data = (pkt->payload_len > 6u);
        }
        break;
    case WC_BLE_PDU_ADV_DIRECT_IND:
        if (pkt->payload_len >= 6u) {
            adva_off = 2u;
            pkt->has_adva = 1u;
        }
        break;
    case WC_BLE_PDU_SCAN_REQ:
    case WC_BLE_PDU_CONNECT_IND:
        if (pkt->payload_len >= 12u) {
            adva_off = 8u;
            pkt->has_adva = 1u;
        }
        break;
    default:
        break;
    }

    if (pkt->has_adva) {
        /* OTA address is little-endian; store MSB-first for standard XX:XX:XX:XX:XX:XX display */
        for (size_t i = 0; i < 6u; i++) {
            pkt->adva[i] = pdu[adva_off + (5u - i)];
        }
    }

    if (!has_ad_data) return;

    size_t pos = 8u;
    size_t end = 2u + (size_t)pkt->payload_len;
    while (pos < end) {
        uint8_t ad_len = pdu[pos++];
        if (ad_len == 0u) break;
        if (pos + (size_t)ad_len > end) break;

        uint8_t ad_type = pdu[pos];
        const uint8_t *val = &pdu[pos + 1u];
        size_t val_len = (size_t)ad_len - 1u;

        if (ad_type == 0x08u || ad_type == 0x09u) {
            if (!pkt->has_name || ad_type == 0x09u) {
                size_t copy_len = val_len;
                if (copy_len >= sizeof(pkt->name)) copy_len = sizeof(pkt->name) - 1u;
                memcpy(pkt->name, val, copy_len);
                pkt->name[copy_len] = '\0';
                pkt->has_name = 1u;
                pkt->name_complete = (ad_type == 0x09u) ? 1u : 0u;
            }
        } else if (ad_type == 0xFFu) {
            if (val_len >= 2u && !pkt->has_company_id) {
                pkt->company_id = (uint16_t)val[0] | ((uint16_t)val[1] << 8);
                pkt->has_company_id = 1u;
                size_t ml = val_len - 2u;
                if (ml > sizeof(pkt->mfg_data)) ml = sizeof(pkt->mfg_data);
                if (ml > 0u) memcpy(pkt->mfg_data, val + 2u, ml);
                pkt->mfg_len = (uint8_t)ml;
            }
        } else if (ad_type == 0x0Au) {
            if (val_len >= 1u) {
                pkt->tx_power_dbm = (int8_t)val[0];
                pkt->has_tx_power = 1u;
            }
        }

        pos += (size_t)ad_len;
    }
}

static void downconvert_to_5m(wc_ble_ctx_t *ctx,
                              const float *re, const float *im, size_t n_samp,
                              double df_mhz, size_t n10, size_t n5) {
    const size_t dec1 = (size_t)ctx->dec1;
    const size_t n_taps1 = ctx->n_taps1;
    const size_t half1 = (n_taps1 - 1u) / 2u;
    const double dphi_nco = -2.0 * M_PI * (df_mhz / (double)ctx->rate_msps);
    const float dc = (float)cos(dphi_nco);
    const float ds = (float)sin(dphi_nco);

    /* Stage 1: Frequency-shift to DC and decimate to 10 Msps in L2-friendly chunks */
    for (size_t k1_start = 0; k1_start < n10; k1_start += WC_BLE_CHUNK_10M) {
        size_t n10_chunk = n10 - k1_start;
        if (n10_chunk > WC_BLE_CHUNK_10M) n10_chunk = WC_BLE_CHUNK_10M;

        long long win_start = (long long)(k1_start * dec1) - (long long)half1;
        long long win_end = (long long)((k1_start + n10_chunk - 1u) * dec1) + (long long)half1;
        size_t win_len = (size_t)(win_end - win_start + 1);

        float c = 1.0f, s = 0.0f;
        int nco_valid = 0;
        for (size_t w = 0; w < win_len; w++) {
            long long m = win_start + (long long)w;
            if (m < 0 || (size_t)m >= n_samp) {
                ctx->mix_r[w] = 0.0f;
                ctx->mix_i[w] = 0.0f;
                nco_valid = 0;
                continue;
            }
            if (!nco_valid || ((w & 255u) == 0u)) {
                double ang = dphi_nco * (double)m;
                c = (float)cos(ang);
                s = (float)sin(ang);
                nco_valid = 1;
            } else {
                float nc = c * dc - s * ds;
                float ns = s * dc + c * ds;
                c = nc;
                s = ns;
            }
            float xr = re[m];
            float xi = im[m];
            ctx->mix_r[w] = xr * c - xi * s;
            ctx->mix_i[w] = xr * s + xi * c;
        }

        for (size_t k1 = 0; k1 < n10_chunk; k1++) {
            size_t center = k1 * dec1 + half1;
            const float *pr = &ctx->mix_r[center - half1];
            const float *pi = &ctx->mix_i[center - half1];
            float ar = ctx->h1[half1] * pr[half1];
            float ai = ctx->h1[half1] * pi[half1];
            for (size_t t = 0; t < half1; t++) {
                float h = ctx->h1[t];
                size_t j = n_taps1 - 1u - t;
                ar += h * (pr[t] + pr[j]);
                ai += h * (pi[t] + pi[j]);
            }
            ctx->s10_r[k1_start + k1] = ar;
            ctx->s10_i[k1_start + k1] = ai;
        }
    }

    /* Stage 2: 49-tap FIR + decimate by 2 (10 Msps -> 5 Msps) */
    const size_t half2 = (WC_BLE_STAGE2_LEN - 1u) / 2u;
    for (size_t k2 = 0; k2 < n5; k2++) {
        long long center = (long long)(k2 * 2u);
        float ar = ctx->h2[half2] * ctx->s10_r[center];
        float ai = ctx->h2[half2] * ctx->s10_i[center];
        for (size_t t = 0; t < half2; t++) {
            long long d = (long long)(half2 - t);
            long long i_lo = center - d;
            long long i_hi = center + d;
            float sr = ((i_lo >= 0) ? ctx->s10_r[i_lo] : 0.0f) +
                       (((size_t)i_hi < n10) ? ctx->s10_r[i_hi] : 0.0f);
            float si = ((i_lo >= 0) ? ctx->s10_i[i_lo] : 0.0f) +
                       (((size_t)i_hi < n10) ? ctx->s10_i[i_hi] : 0.0f);
            float h = ctx->h2[t];
            ar += h * sr;
            ai += h * si;
        }
        ctx->s5_r[k2] = ar;
        ctx->s5_i[k2] = ai;
    }

    /* Stage 3: 17-tap baseband channel filter at 5 Msps */
    const size_t half3 = (WC_BLE_STAGE3_LEN - 1u) / 2u;
    for (size_t k3 = 0; k3 < n5; k3++) {
        long long center = (long long)k3;
        float ar = ctx->h3[half3] * ctx->s5_r[k3];
        float ai = ctx->h3[half3] * ctx->s5_i[k3];
        for (size_t t = 0; t < half3; t++) {
            long long d = (long long)(half3 - t);
            long long i_lo = center - d;
            long long i_hi = center + d;
            float sr = ((i_lo >= 0) ? ctx->s5_r[i_lo] : 0.0f) +
                       (((size_t)i_hi < n5) ? ctx->s5_r[i_hi] : 0.0f);
            float si = ((i_lo >= 0) ? ctx->s5_i[i_lo] : 0.0f) +
                       (((size_t)i_hi < n5) ? ctx->s5_i[i_hi] : 0.0f);
            float h = ctx->h3[t];
            ar += h * sr;
            ai += h * si;
        }
        ctx->bb_r[k3] = ar;
        ctx->bb_i[k3] = ai;
    }
}

static size_t demod_ble_channel(wc_ble_ctx_t *ctx,
                                const float *re, const float *im, size_t n_samp,
                                uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                const ble_adv_ch_t *ch, wc_ble_pkt_cb cb, void *user) {
    size_t n10 = (n_samp + (size_t)ctx->dec1 - 1u) / (size_t)ctx->dec1;
    size_t n5 = (n10 + 1u) / 2u;
    if (n5 < 400u) return 0;

    if (ensure_pair(&ctx->s10_r, &ctx->s10_i, &ctx->cap_s10, n10) < 0) return 0;
    if (ensure_s5_buffers(ctx, n5) < 0) return 0;

    double df_mhz = (double)ch->mhz - (double)center_mhz;
    downconvert_to_5m(ctx, re, im, n_samp, df_mhz, n10, n5);

    /* FM phase-step discriminator: arg(z[n] * conj(z[n-1])) */
    ctx->dphi[0] = 0.0f;
    for (size_t n = 1; n < n5; n++) {
        float dr = ctx->bb_r[n] * ctx->bb_r[n - 1u] + ctx->bb_i[n] * ctx->bb_i[n - 1u];
        float di = ctx->bb_i[n] * ctx->bb_r[n - 1u] - ctx->bb_r[n] * ctx->bb_i[n - 1u];
        ctx->dphi[n] = (dr == 0.0f && di == 0.0f) ? 0.0f : atan2f(di, dr);
    }

    /* 5-sample integrate-and-dump across all offsets */
    for (size_t idx = 1; idx + 4u < n5; idx++) {
        ctx->sum5[idx] = ctx->dphi[idx] + ctx->dphi[idx + 1u] + ctx->dphi[idx + 2u]
                       + ctx->dphi[idx + 3u] + ctx->dphi[idx + 4u];
    }

    uint32_t aa_reg[5] = { 0u, 0u, 0u, 0u, 0u };
    size_t aa_cnt[5] = { 0u, 0u, 0u, 0u, 0u };

    int has_last = 0;
    size_t last_idx = 0u;
    uint16_t last_pdu_len = 0u;
    uint32_t last_crc = 0u;

    size_t emitted = 0u;
    wc_ble_pkt_t pkt;

    for (size_t idx = 1; idx + 4u < n5; idx++) {
        size_t phase = (idx - 1u) % 5u;
        uint32_t bit = (ctx->sum5[idx] > 0.0f) ? 1u : 0u;
        aa_reg[phase] = (aa_reg[phase] >> 1) | (bit << 31);
        aa_cnt[phase]++;

        if (aa_cnt[phase] < 32u) continue;
        if (popcnt32(aa_reg[phase] ^ WC_BLE_ADV_AA) > 1u) continue;

        /* Ensure at least 2 header bytes + 3 CRC bytes (40 bits) remain */
        if (idx + 40u * 5u >= n5 - 4u) continue;

        /* Estimate CFO bias from the 32-bit Access Address symbols */
        float sum1 = 0.0f, sum0 = 0.0f;
        int n1 = 0, n0 = 0;
        for (size_t b = 0; b < 32u; b++) {
            float v = ctx->sum5[idx - (31u - b) * 5u];
            if ((WC_BLE_ADV_AA >> b) & 1u) { sum1 += v; n1++; }
            else                           { sum0 += v; n0++; }
        }
        float m1 = sum1 / (float)n1;
        float m0 = sum0 / (float)n0;
        if (m1 - m0 < 0.15f) continue;
        float cfo_bias = 0.5f * (m1 + m0);

        uint8_t lfsr = (uint8_t)(0x40u | (ch->ch & 0x3Fu));
        size_t cur = idx + 5u;

        uint8_t hdr0 = read_dewhiten_byte(ctx->sum5, cur, cfo_bias, &lfsr);
        cur += 40u;
        uint8_t hdr1 = read_dewhiten_byte(ctx->sum5, cur, cfo_bias, &lfsr);
        cur += 40u;

        uint8_t pdu_type = hdr0 & 0x0Fu;
        uint8_t payload_len = hdr1;
        if (pdu_type <= 6u && (payload_len < 6u || payload_len > 37u)) continue;

        uint16_t pdu_len = (uint16_t)(2u + (uint16_t)payload_len);
        size_t rem_bytes = (size_t)payload_len + 3u;
        if (cur + (rem_bytes * 8u - 1u) * 5u >= n5 - 4u) continue;

        pkt.pdu[0] = hdr0;
        pkt.pdu[1] = hdr1;
        for (size_t i = 0; i < (size_t)payload_len; i++) {
            pkt.pdu[2u + i] = read_dewhiten_byte(ctx->sum5, cur, cfo_bias, &lfsr);
            cur += 40u;
        }
        uint8_t rx_crc[3];
        for (size_t i = 0; i < 3u; i++) {
            rx_crc[i] = read_dewhiten_byte(ctx->sum5, cur, cfo_bias, &lfsr);
            cur += 40u;
        }

        uint32_t calc_crc = wc_ble_crc24(pkt.pdu, pdu_len);
        if (rx_crc[0] != rev8((uint8_t)((calc_crc >> 16) & 0xFFu)) ||
            rx_crc[1] != rev8((uint8_t)((calc_crc >> 8) & 0xFFu)) ||
            rx_crc[2] != rev8((uint8_t)(calc_crc & 0xFFu))) {
            continue;
        }

        /* Deduplicate adjacent symbol-phase / offset triggers of the same packet */
        if (has_last && (idx - last_idx) <= 20u &&
            pdu_len == last_pdu_len && calc_crc == last_crc) {
            continue;
        }
        has_last = 1;
        last_idx = idx;
        last_pdu_len = pdu_len;
        last_crc = calc_crc;

        /* Measure mean in-channel signal power over packet duration in 5 Msps baseband */
        size_t s_start = (idx > 39u * 5u) ? (idx - 39u * 5u - 1u) : 0u;
        size_t s_end = cur;
        if (s_end > n5) s_end = n5;
        double pwr_sum = 0.0;
        for (size_t s = s_start; s < s_end; s++) {
            double r = (double)ctx->bb_r[s];
            double im_s = (double)ctx->bb_i[s];
            pwr_sum += r * r + im_s * im_s;
        }
        double mean_pwr = (s_end > s_start) ? (pwr_sum / (double)(s_end - s_start)) : 0.0;
        float pwr_dbfs = (mean_pwr > 1e-20) ? (float)(10.0 * log10(mean_pwr)) : -200.0f;
        long rssi_l = llround((double)pwr_dbfs + (double)cal_db);
        if (rssi_l < -128L) rssi_l = -128L;
        if (rssi_l > 127L) rssi_l = 127L;

        pkt.ts_us = start_ts_us + (uint64_t)((s_start + 2u) / 5u);
        pkt.channel_mhz = ch->mhz;
        pkt.channel = ch->ch;
        pkt.pwr_dbfs = pwr_dbfs;
        pkt.rssi_dbm = (int8_t)rssi_l;
        pkt.pdu_len = pdu_len;
        parse_adv_pdu(&pkt);

        cb(&pkt, user);
        emitted++;
    }

    return emitted;
}

size_t wc_ble_process_cf32(wc_ble_ctx_t *ctx,
                           const float *re, const float *im, size_t n_samp,
                           uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                           wc_ble_pkt_cb cb, void *user) {
    if (!ctx || !re || !im || !cb) return 0;
    if (n_samp < (size_t)ctx->rate_msps * 64u) return 0;

    size_t total = 0u;
    double half_span = (double)ctx->rate_msps * 0.5;
    for (size_t i = 0; i < sizeof(kBleAdvChannels) / sizeof(kBleAdvChannels[0]); i++) {
        double df = fabs((double)kBleAdvChannels[i].mhz - (double)center_mhz);
        if (df > half_span + 1e-6) continue;
        total += demod_ble_channel(ctx, re, im, n_samp, start_ts_us, center_mhz, cal_db,
                                   &kBleAdvChannels[i], cb, user);
    }
    return total;
}

size_t wc_ble_process_dense14(wc_ble_ctx_t *ctx,
                              const uint32_t *words, size_t n_samp,
                              float mean_i, float mean_q, int invert_q,
                              uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                              wc_ble_pkt_cb cb, void *user) {
    if (!ctx || !words || !cb) return 0;
    if (n_samp < (size_t)ctx->rate_msps * 64u) return 0;
    if (ensure_pair(&ctx->in_r, &ctx->in_i, &ctx->cap_in, n_samp) < 0) return 0;

    float q_sign = invert_q ? -1.0f : 1.0f;
    for (size_t k = 0; k < n_samp; k++) {
        uint32_t w = words[k];
        int32_t qv = (int32_t)(w & 0x3FFFu);
        int32_t iv = (int32_t)((w >> 16) & 0x3FFFu);
        if (qv >= 8192) qv -= 16384;
        if (iv >= 8192) iv -= 16384;
        ctx->in_r[k] = (float)iv - mean_i;
        ctx->in_i[k] = q_sign * ((float)qv - mean_q);
    }
    return wc_ble_process_cf32(ctx, ctx->in_r, ctx->in_i, n_samp,
                               start_ts_us, center_mhz, cal_db, cb, user);
}
