/* SPDX-License-Identifier: MIT
 * Clean-room IEEE 802.15.4-2015 Clause 12 (2.4 GHz O-QPSK DSSS) demodulator
 * for wideband (20/40/80/160 Msps) 2.4 GHz IQ captures.
 */
#include "wc_zigbee_demod.h"
#include "wc_downconvert.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define WC_ZIGBEE_CHUNK_S1   512u
#define WC_ZIGBEE_STAGE2_LEN 49u
#define WC_ZIGBEE_STAGE3_LEN 17u
#define WC_ZIGBEE_MAX_S1_LEN 201u /* 8 * 20 + 1 taps are used for 160 Msps -> 8 Msps */
#define WC_ZIGBEE_N_CHANNELS 16u  /* IEEE 802.15.4 ch 11..26 */

/* IEEE 802.15.4-2015 Table 12-1 32-chip PN sequences:
 * bit (31 - k) is chip c_k (k = 0..31). */
static const uint32_t kTable12_1[16] = {
    0xD9C3522Eu, 0xED9C3522u, 0x2ED9C352u, 0x22ED9C35u,
    0x522ED9C3u, 0x3522ED9Cu, 0xC3522ED9u, 0x9C3522EDu,
    0x8C96077Bu, 0xB8C96077u, 0x7B8C9607u, 0x77B8C960u,
    0x077B8C96u, 0x6077B8C9u, 0x96077B8Cu, 0xC96077B8u
};

struct wc_zigbee_ctx {
    uint32_t rate_msps;
    uint32_t dec1;          /* rate_msps / 4 (at 20 Msps) or rate_msps / 8 (40/80/160 Msps) */
    uint32_t dec2;          /* 1 (at 20 Msps) or 2 (at 40/80/160 Msps) */
    size_t   n_taps1;
    float    h1[WC_ZIGBEE_MAX_S1_LEN];
    float    h2[WC_ZIGBEE_STAGE2_LEN];
    float    h3[WC_ZIGBEE_STAGE3_LEN];

    /* Precomputed differential chip transition templates for symbols 0..7:
     * diff_t[m][k-1] = (-1)^(k-1) * (2*c_k - 1) * (2*c_{k-1} - 1), k = 1..31.
     * Symbols 8..15 invert odd chips, so their templates are -diff_t[m]. */
    float    diff_t[8][31];

    /* Scratch buffers grown on demand */
    float   *in_r;
    float   *in_i;
    size_t   cap_in;

    float   *mix_r;
    float   *mix_i;
    size_t   cap_mix;

    float   *s8_r;
    float   *s8_i;
    size_t   cap_s8;

    float   *s4_r;
    float   *s4_i;
    float   *bb_r;
    float   *bb_i;
    float   *w_r;
    float   *w_i;
    float   *w_mag;
    size_t   cap_s4;
    size_t   w_odd;

    wc_zigbee_pkt_t *pkts;
    size_t           n_pkts;
    size_t           cap_pkts;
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
    double tmp[WC_ZIGBEE_MAX_S1_LEN];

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

static int ensure_s4_buffers(wc_zigbee_ctx_t *ctx, size_t need) {
    if (need <= ctx->cap_s4) return 0;
    float *p1 = (float *)realloc(ctx->s4_r, need * sizeof(float));
    if (!p1) return -1;
    ctx->s4_r = p1;
    float *p2 = (float *)realloc(ctx->s4_i, need * sizeof(float));
    if (!p2) return -1;
    ctx->s4_i = p2;
    float *p3 = (float *)realloc(ctx->bb_r, need * sizeof(float));
    if (!p3) return -1;
    ctx->bb_r = p3;
    float *p4 = (float *)realloc(ctx->bb_i, need * sizeof(float));
    if (!p4) return -1;
    ctx->bb_i = p4;
    float *p5 = (float *)realloc(ctx->w_r, need * sizeof(float));
    if (!p5) return -1;
    ctx->w_r = p5;
    float *p6 = (float *)realloc(ctx->w_i, need * sizeof(float));
    if (!p6) return -1;
    ctx->w_i = p6;
    float *p7 = (float *)realloc(ctx->w_mag, need * sizeof(float));
    if (!p7) return -1;
    ctx->w_mag = p7;
    ctx->cap_s4 = need;
    return 0;
}

static void init_diff_templates(wc_zigbee_ctx_t *ctx) {
    for (size_t sym = 0; sym < 8u; sym++) {
        uint32_t seq = kTable12_1[sym];
        for (size_t k = 1; k < 32u; k++) {
            int c_cur = ((seq >> (31u - k)) & 1u) ? 1 : -1;
            int c_prev = ((seq >> (32u - k)) & 1u) ? 1 : -1;
            int alt = ((k - 1u) & 1u) ? -1 : 1;
            ctx->diff_t[sym][k - 1u] = (float)(alt * c_cur * c_prev);
        }
    }
}

wc_zigbee_ctx_t *wc_zigbee_create(uint32_t rate_msps) {
    if (rate_msps != 20u && rate_msps != 40u && rate_msps != 80u && rate_msps != 160u) {
        return NULL;
    }
    wc_zigbee_ctx_t *ctx = (wc_zigbee_ctx_t *)calloc(1, sizeof(*ctx));
    if (!ctx) return NULL;

    ctx->rate_msps = rate_msps;
    if (rate_msps == 20u) {
        ctx->dec1 = 5u;
        ctx->dec2 = 1u;
        ctx->n_taps1 = 81u;
        /* Single stage: 20 Msps -> 4 Msps. Passband ~1.0 MHz, stopband ~1.6 MHz. */
        design_kaiser_lpf(ctx->h1, ctx->n_taps1, 1.30 / 20.0, 6.5);
    } else {
        ctx->dec1 = rate_msps / 8u;
        ctx->dec2 = 2u;
        ctx->n_taps1 = (size_t)ctx->dec1 * 8u + 1u;
        /* Stage 1: rate_msps -> 8 Msps. Passband 1.4 MHz, stopband 6.5 MHz: what is left between
         * them folds outside the passband of stage 2. */
        design_kaiser_lpf(ctx->h1, ctx->n_taps1, 4.0 / (double)rate_msps, 6.5);
        /* Stage 2: 8 Msps -> 4 Msps. Passband ~1.1 MHz, stopband ~1.5 MHz. */
        design_kaiser_lpf(ctx->h2, WC_ZIGBEE_STAGE2_LEN, 1.30 / 8.0, 6.5);
    }
    /* Stage 3: 17-tap baseband channel filter at 4 Msps. */
    design_kaiser_lpf(ctx->h3, WC_ZIGBEE_STAGE3_LEN, 1.25 / 4.0, 4.5);

    init_diff_templates(ctx);

    size_t max_win = WC_ZIGBEE_CHUNK_S1 * (size_t)ctx->dec1 + ctx->n_taps1;
    if (ensure_pair(&ctx->mix_r, &ctx->mix_i, &ctx->cap_mix, max_win) < 0) {
        wc_zigbee_destroy(ctx);
        return NULL;
    }
    return ctx;
}

void wc_zigbee_destroy(wc_zigbee_ctx_t *ctx) {
    if (!ctx) return;
    free(ctx->in_r);
    free(ctx->in_i);
    free(ctx->mix_r);
    free(ctx->mix_i);
    free(ctx->s8_r);
    free(ctx->s8_i);
    free(ctx->s4_r);
    free(ctx->s4_i);
    free(ctx->bb_r);
    free(ctx->bb_i);
    free(ctx->w_r);
    free(ctx->w_i);
    free(ctx->w_mag);
    free(ctx->pkts);
    free(ctx);
}

uint16_t wc_zigbee_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0x0000u;
    if (!data) return crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1u) crc = (uint16_t)((crc >> 1) ^ 0x8408u);
            else          crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

static void downconvert_to_4m(wc_zigbee_ctx_t *ctx,
                              const float *re, const float *im, size_t n_samp,
                              int df_mhz, size_t n_s1, size_t n4) {
    const int one_stage = ctx->dec2 == 1u;

    /* Stage 1: shift to DC, decimate to 8 Msps (or 4). Stage 2: 49 taps, to 4 Msps. Stage 3: 17-tap channel filter. */
    wc_shift_decimate(re, im, n_samp, df_mhz, ctx->rate_msps, ctx->h1, ctx->n_taps1, ctx->dec1, WC_ZIGBEE_CHUNK_S1,
                      ctx->mix_r, ctx->mix_i, one_stage ? ctx->s4_r : ctx->s8_r, one_stage ? ctx->s4_i : ctx->s8_i, n_s1);
    if (!one_stage) wc_fir_decimate(ctx->h2, WC_ZIGBEE_STAGE2_LEN, 2u, ctx->s8_r, ctx->s8_i, n_s1, ctx->s4_r, ctx->s4_i, n4);
    wc_fir_decimate(ctx->h3, WC_ZIGBEE_STAGE3_LEN, 1u, ctx->s4_r, ctx->s4_i, n4, ctx->bb_r, ctx->bb_i, n4);
}

/* w_r / w_i hold the even samples first and the odd ones from w_odd on, so that the 31 chips of a
 * symbol, two samples apart, lie side by side. */
static inline size_t w_at(const wc_zigbee_ctx_t *ctx, size_t n) {
    return (n >> 1) + ((n & 1u) ? ctx->w_odd : 0u);
}

static inline void corr_symbol(const wc_zigbee_ctx_t *ctx, size_t sym_end_idx,
                               size_t sym, float *out_r, float *out_i) {
    size_t first = w_at(ctx, sym_end_idx) - 30u;
    wc_fir2(ctx->diff_t[sym], ctx->w_r + first, ctx->w_i + first, 31u, out_r, out_i);
}

static uint8_t decode_symbol(const wc_zigbee_ctx_t *ctx, size_t sym_end_idx,
                             float ur, float ui) {
    uint8_t best_sym = 0u;
    float best_abs = -1.0f;
    for (uint8_t m = 0; m < 8u; m++) {
        float cr, ci;
        corr_symbol(ctx, sym_end_idx, m, &cr, &ci);
        float proj = cr * ur + ci * ui;
        float ap = fabsf(proj);
        if (ap > best_abs) {
            best_abs = ap;
            best_sym = (proj >= 0.0f) ? m : (uint8_t)(m + 8u);
        }
    }
    return best_sym;
}

static void parse_mac_header(wc_zigbee_pkt_t *pkt) {
    pkt->frame_type = 0u;
    pkt->secured = 0u;
    pkt->seq_num = 0u;
    pkt->has_seq = 0u;
    pkt->has_dst_pan = 0u;
    pkt->dst_pan_id = 0u;
    pkt->dst_addr_mode = 0u;
    memset(pkt->dst_addr, 0, sizeof(pkt->dst_addr));
    pkt->has_src_pan = 0u;
    pkt->src_pan_id = 0u;
    pkt->src_addr_mode = 0u;
    memset(pkt->src_addr, 0, sizeof(pkt->src_addr));

    if (pkt->mpdu_len < WC_ZIGBEE_MIN_MPDU) return;

    const uint8_t *m = pkt->mpdu;
    size_t hdr_end = (size_t)pkt->mpdu_len - 2u; /* Exclude 2-byte FCS */
    uint16_t fc = (uint16_t)m[0] | ((uint16_t)m[1] << 8);

    pkt->frame_type = (uint8_t)(fc & 0x07u);
    pkt->secured = (uint8_t)((fc >> 3) & 0x01u);
    uint8_t pan_comp = (uint8_t)((fc >> 6) & 0x01u);
    uint8_t seq_sup = (uint8_t)((fc >> 8) & 0x01u);
    uint8_t dst_mode = (uint8_t)((fc >> 10) & 0x03u);
    uint8_t frame_ver = (uint8_t)((fc >> 12) & 0x03u);
    uint8_t src_mode = (uint8_t)((fc >> 14) & 0x03u);

    pkt->dst_addr_mode = dst_mode;
    pkt->src_addr_mode = src_mode;

    size_t pos = 2u;
    if (!(frame_ver == 2u && seq_sup)) {
        if (pos + 1u > hdr_end) return;
        pkt->seq_num = m[pos++];
        pkt->has_seq = 1u;
    }

    int want_dst_pan = 0;
    int want_src_pan = 0;
    if (frame_ver == 2u) {
        /* IEEE 802.15.4-2015 Table 7-2 PAN ID presence rules */
        if (dst_mode == 0u && src_mode == 0u) {
            want_dst_pan = (pan_comp != 0u);
        } else if (dst_mode != 0u && src_mode == 0u) {
            want_dst_pan = (pan_comp == 0u);
        } else if (dst_mode == 0u && src_mode != 0u) {
            want_src_pan = (pan_comp == 0u);
        } else if (dst_mode == WC_ZIGBEE_ADDR_EXT && src_mode == WC_ZIGBEE_ADDR_EXT) {
            want_dst_pan = (pan_comp == 0u);
        } else {
            want_dst_pan = 1;
            want_src_pan = (pan_comp == 0u);
        }
    } else {
        /* IEEE 802.15.4-2003/2006/2011 Clause 7.2.1.1 */
        want_dst_pan = (dst_mode != 0u);
        want_src_pan = (src_mode != 0u) && (!pan_comp || dst_mode == 0u);
    }

    if (dst_mode == 1u || src_mode == 1u) {
        /* Reserved addressing mode */
        return;
    }

    if (want_dst_pan) {
        if (pos + 2u > hdr_end) return;
        pkt->dst_pan_id = (uint16_t)m[pos] | ((uint16_t)m[pos + 1u] << 8);
        pkt->has_dst_pan = 1u;
        pos += 2u;
    }

    if (dst_mode == WC_ZIGBEE_ADDR_SHORT) {
        if (pos + 2u > hdr_end) return;
        pkt->dst_addr[0] = m[pos + 1u];
        pkt->dst_addr[1] = m[pos];
        pos += 2u;
    } else if (dst_mode == WC_ZIGBEE_ADDR_EXT) {
        if (pos + 8u > hdr_end) return;
        for (size_t i = 0; i < 8u; i++) {
            pkt->dst_addr[i] = m[pos + 7u - i];
        }
        pos += 8u;
    }

    if (want_src_pan) {
        if (pos + 2u > hdr_end) return;
        pkt->src_pan_id = (uint16_t)m[pos] | ((uint16_t)m[pos + 1u] << 8);
        pkt->has_src_pan = 1u;
        pos += 2u;
    }

    if (src_mode == WC_ZIGBEE_ADDR_SHORT) {
        if (pos + 2u > hdr_end) return;
        pkt->src_addr[0] = m[pos + 1u];
        pkt->src_addr[1] = m[pos];
        pos += 2u;
    } else if (src_mode == WC_ZIGBEE_ADDR_EXT) {
        if (pos + 8u > hdr_end) return;
        for (size_t i = 0; i < 8u; i++) {
            pkt->src_addr[i] = m[pos + 7u - i];
        }
    }
}

static size_t demod_zigbee_channel(wc_zigbee_ctx_t *ctx,
                                   const float *re, const float *im, size_t n_samp,
                                   uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                   uint8_t ch, uint16_t ch_mhz,
                                   wc_zigbee_pkt_cb cb, void *user) {
    size_t n_s1 = (n_samp + (size_t)ctx->dec1 - 1u) / (size_t)ctx->dec1;
    size_t n4 = (ctx->dec2 == 1u) ? n_s1 : ((n_s1 + 1u) / 2u);
    if (n4 < 768u) return 0u;

    if (ctx->dec2 == 2u) {
        if (ensure_pair(&ctx->s8_r, &ctx->s8_i, &ctx->cap_s8, n_s1) < 0) return 0u;
    }
    if (ensure_s4_buffers(ctx, n4) < 0) return 0u;

    int df_mhz = (int)ch_mhz - (int)center_mhz;
    downconvert_to_4m(ctx, re, im, n_samp, df_mhz, n_s1, n4);

    /* Differential 1-chip product at 4 Msps (2 samples = 1 chip Tc):
     * w[n] = -j * bb[n] * conj(bb[n - 2]). */
    ctx->w_odd = (n4 + 1u) / 2u;
    ctx->w_r[0] = ctx->w_r[ctx->w_odd] = 0.0f;
    ctx->w_i[0] = ctx->w_i[ctx->w_odd] = 0.0f;
    ctx->w_mag[0] = ctx->w_mag[1] = 0.0f;
    for (size_t n = 2u; n < n4; n++) {
        float dr = ctx->bb_r[n] * ctx->bb_r[n - 2u] + ctx->bb_i[n] * ctx->bb_i[n - 2u];
        float di = ctx->bb_i[n] * ctx->bb_r[n - 2u] - ctx->bb_r[n] * ctx->bb_i[n - 2u];
        ctx->w_r[w_at(ctx, n)] = di;
        ctx->w_i[w_at(ctx, n)] = -dr;
        ctx->w_mag[n] = sqrtf(dr * dr + di * di);
    }

    /* Two-phase sliding energy sum over 31 differential chips */
    double e_acc[2] = { 0.0, 0.0 };
    for (size_t k = 0; k < 31u; k++) {
        e_acc[0] += (double)ctx->w_mag[2u * k];
        e_acc[1] += (double)ctx->w_mag[2u * k + 1u];
    }

    int has_last = 0;
    size_t last_sfd_idx = 0u;
    uint8_t last_len = 0u;
    uint8_t last_fcs0 = 0u, last_fcs1 = 0u;

    size_t emitted = 0u;
    wc_zigbee_pkt_t pkt;

    /* Need room for SFD (128 samples), PHR (128 samples), and >= 5 MPDU bytes (640 samples) */
    if (n4 <= 896u) return 0u;
    size_t scan_limit = n4 - 896u;

    for (size_t n = 62u; n < scan_limit; n++) {
        size_t ph = n & 1u;
        if ((n & 4095u) <= 1u) {
            double s = 0.0;
            for (size_t k = 0; k < 31u; k++) {
                s += (double)ctx->w_mag[n - 2u * (30u - k)];
            }
            e_acc[ph] = s;
        } else {
            e_acc[ph] += (double)ctx->w_mag[n] - (double)ctx->w_mag[n - 62u];
        }

        float e = (float)e_acc[ph];
        if (e < 1e-6f) continue;

        float c0_r, c0_i;
        corr_symbol(ctx, n, 0u, &c0_r, &c0_i);
        float c0_sq = c0_r * c0_r + c0_i * c0_i;
        if (c0_sq <= 0.2304f * e * e) continue; /* |C_0| <= 0.48 * e */

        /* Estimate CFO phase vector from up to 4 consistent preamble sym-0 hits */
        float u_r = c0_r, u_i = c0_i;
        for (size_t p = 1u; p <= 3u; p++) {
            if (n < 62u + p * 64u) break;
            float pr, pi;
            corr_symbol(ctx, n - p * 64u, 0u, &pr, &pi);
            if (pr * c0_r + pi * c0_i > 0.50f * c0_sq) {
                u_r += pr;
                u_i += pi;
            }
        }
        float u_norm = sqrtf(u_r * u_r + u_i * u_i);
        if (u_norm < 1e-12f) continue;
        float ur = u_r / u_norm;
        float ui = u_i / u_norm;
        if (ur < 0.70f) continue; /* Reject |CFO| > ~250 kHz and +-5 MHz adjacent-channel bleed */

        /* Check SFD = 0xA7 -> sym 7 (low nibble) at n+64, sym 10 (-sym 2) at n+128 */
        float c7_r, c7_i, c2_r, c2_i;
        corr_symbol(ctx, n + 64u, 7u, &c7_r, &c7_i);
        float sc7 = c7_r * ur + c7_i * ui;
        if (sc7 <= 0.40f * e) continue;

        corr_symbol(ctx, n + 128u, 2u, &c2_r, &c2_i);
        float sc10 = -(c2_r * ur + c2_i * ui);
        if (sc10 <= 0.40f * e) continue;

        /* Refine alignment across {n-1, n, n+1} using combined SHR/SFD correlation */
        size_t n_best = n;
        float best_shr = sqrtf(c0_sq) + sc7 + sc10;
        for (int d = -1; d <= 1; d += 2) {
            long long nd = (long long)n + (long long)d;
            if (nd < 62 || (size_t)nd >= scan_limit) continue;
            size_t nu = (size_t)nd;
            float d0r, d0i, d7r, d7i, d2r, d2i;
            corr_symbol(ctx, nu, 0u, &d0r, &d0i);
            corr_symbol(ctx, nu + 64u, 7u, &d7r, &d7i);
            corr_symbol(ctx, nu + 128u, 2u, &d2r, &d2i);
            float sc = sqrtf(d0r * d0r + d0i * d0i) +
                       (d7r * ur + d7i * ui) -
                       (d2r * ur + d2i * ui);
            if (sc > best_shr) {
                best_shr = sc;
                n_best = nu;
            }
        }

        /* Verify 1-sample phase coherence: rejects +-1 MHz conjugate aliases where
         * 2*pi*(1 MHz)*(0.5 us) = pi mimics normal O-QPSK sign under Q-inversion. */
        {
            double v_re = 0.0, v_im = 0.0;
            size_t vs0 = (n_best >= 60u) ? (n_best - 60u) : 1u;
            size_t vs1 = (n_best + 128u < n4) ? (n_best + 128u) : (n4 - 1u);
            for (size_t s = vs0; s <= vs1; s++) {
                double vr = (double)ctx->bb_r[s] * (double)ctx->bb_r[s - 1u] +
                            (double)ctx->bb_i[s] * (double)ctx->bb_i[s - 1u];
                double vi = (double)ctx->bb_i[s] * (double)ctx->bb_r[s - 1u] -
                            (double)ctx->bb_r[s] * (double)ctx->bb_i[s - 1u];
                v_re += vr;
                v_im += vi;
            }
            if (v_re <= 0.0 || fabs(v_im) > 0.65 * v_re) continue;
        }

        /* Refine CFO phase vector at n_best across preamble + SFD */
        corr_symbol(ctx, n_best, 0u, &c0_r, &c0_i);
        corr_symbol(ctx, n_best + 64u, 7u, &c7_r, &c7_i);
        corr_symbol(ctx, n_best + 128u, 2u, &c2_r, &c2_i);
        u_r = c0_r + c7_r - c2_r;
        u_i = c0_i + c7_i - c2_i;
        for (size_t p = 1u; p <= 3u; p++) {
            if (n_best < 62u + p * 64u) break;
            float pr, pi;
            corr_symbol(ctx, n_best - p * 64u, 0u, &pr, &pi);
            if (pr * c0_r + pi * c0_i > 0.40f * (c0_r * c0_r + c0_i * c0_i)) {
                u_r += pr;
                u_i += pi;
            }
        }
        u_norm = sqrtf(u_r * u_r + u_i * u_i);
        if (u_norm < 1e-12f) continue;
        ur = u_r / u_norm;
        ui = u_i / u_norm;

        /* Decode 7-bit PHR (frame length 5..127) */
        uint8_t phr_lo = decode_symbol(ctx, n_best + 192u, ur, ui);
        uint8_t phr_hi = decode_symbol(ctx, n_best + 256u, ur, ui);
        uint8_t phr = (uint8_t)(phr_lo | (phr_hi << 4));
        uint8_t mpdu_len = phr & 0x7Fu;
        if (mpdu_len < WC_ZIGBEE_MIN_MPDU || mpdu_len > WC_ZIGBEE_MAX_MPDU) continue;

        size_t end_sym_idx = n_best + 256u + (size_t)mpdu_len * 128u;
        if (end_sym_idx >= n4) continue;

        size_t cur = n_best + 320u;
        for (size_t i = 0; i < (size_t)mpdu_len; i++) {
            uint8_t lo = decode_symbol(ctx, cur, ur, ui);
            uint8_t hi = decode_symbol(ctx, cur + 64u, ur, ui);
            pkt.mpdu[i] = (uint8_t)(lo | (hi << 4));
            cur += 128u;
        }

        if (wc_zigbee_crc16(pkt.mpdu, mpdu_len) != 0u) continue;

        /* Deduplicate adjacent sample-phase triggers of the same packet */
        if (has_last && n_best >= last_sfd_idx && (n_best - last_sfd_idx) <= 32u &&
            mpdu_len == last_len &&
            pkt.mpdu[mpdu_len - 2u] == last_fcs0 &&
            pkt.mpdu[mpdu_len - 1u] == last_fcs1) {
            continue;
        }
        has_last = 1;
        last_sfd_idx = n_best;
        last_len = mpdu_len;
        last_fcs0 = pkt.mpdu[mpdu_len - 2u];
        last_fcs1 = pkt.mpdu[mpdu_len - 1u];

        /* Measure mean in-channel signal power over packet duration in 4 Msps baseband */
        size_t s_start = (n_best >= 62u + 7u * 64u) ? (n_best - 62u - 7u * 64u)
                         : ((n_best >= 62u) ? (n_best - 62u) : 0u);
        size_t s_end = end_sym_idx + 2u;
        if (s_end > n4) s_end = n4;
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

        pkt.ts_us = start_ts_us + (uint64_t)((s_start + 2u) / 4u);
        pkt.channel_mhz = ch_mhz;
        pkt.channel = ch;
        pkt.pwr_dbfs = pwr_dbfs;
        pkt.rssi_dbm = (int8_t)rssi_l;
        pkt.mpdu_len = mpdu_len;
        parse_mac_header(&pkt);

        cb(&pkt, user);
        emitted++;
    }

    return emitted;
}

static void collect_pkt_cb(const wc_zigbee_pkt_t *pkt, void *user) {
    wc_zigbee_ctx_t *ctx = (wc_zigbee_ctx_t *)user;
    if (ctx->n_pkts >= ctx->cap_pkts) {
        size_t new_cap = ctx->cap_pkts ? (ctx->cap_pkts * 2u) : 32u;
        wc_zigbee_pkt_t *np = (wc_zigbee_pkt_t *)realloc(ctx->pkts, new_cap * sizeof(*np));
        if (!np) return;
        ctx->pkts = np;
        ctx->cap_pkts = new_cap;
    }
    ctx->pkts[ctx->n_pkts++] = *pkt;
}

size_t wc_zigbee_process_cf32(wc_zigbee_ctx_t *ctx,
                              const float *re, const float *im, size_t n_samp,
                              uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                              wc_zigbee_pkt_cb cb, void *user) {
    if (!ctx || !re || !im || !cb) return 0u;
    if (n_samp < (size_t)ctx->rate_msps * 128u) return 0u;

    ctx->n_pkts = 0u;
    double max_df = (double)ctx->rate_msps * 0.5 - 1.5;
    for (uint8_t ch = WC_ZIGBEE_CH_MIN; ch <= WC_ZIGBEE_CH_MAX; ch++) {
        uint16_t ch_mhz = (uint16_t)(2405u + 5u * (uint16_t)(ch - 11u));
        double df = fabs((double)ch_mhz - (double)center_mhz);
        if (df > max_df + 1e-6) continue;
        demod_zigbee_channel(ctx, re, im, n_samp, start_ts_us, center_mhz, cal_db,
                             ch, ch_mhz, collect_pkt_cb, ctx);
    }

    /* Suppress adjacent-channel O-QPSK spectral sidelobe bleed (>= 15 dB weaker
     * identical MPDU within 64 us on an adjacent channel). */
    size_t total = 0u;
    for (size_t i = 0; i < ctx->n_pkts; i++) {
        const wc_zigbee_pkt_t *a = &ctx->pkts[i];
        int suppressed = 0;
        for (size_t j = 0; j < ctx->n_pkts; j++) {
            if (i == j) continue;
            const wc_zigbee_pkt_t *b = &ctx->pkts[j];
            int ch_diff = (int)a->channel - (int)b->channel;
            if (ch_diff < 0) ch_diff = -ch_diff;
            if (ch_diff == 0 || ch_diff > 2) continue;
            uint64_t ts_diff = (a->ts_us >= b->ts_us) ? (a->ts_us - b->ts_us) : (b->ts_us - a->ts_us);
            if (ts_diff > 64ULL) continue;
            if (a->mpdu_len != b->mpdu_len) continue;
            if (b->pwr_dbfs <= a->pwr_dbfs + 15.0f) continue;
            if (memcmp(a->mpdu, b->mpdu, a->mpdu_len) == 0) {
                suppressed = 1;
                break;
            }
        }
        if (!suppressed) {
            cb(a, user);
            total++;
        }
    }
    return total;
}

size_t wc_zigbee_process_dense14(wc_zigbee_ctx_t *ctx,
                                 const uint32_t *words, size_t n_samp,
                                 float mean_i, float mean_q, int invert_q,
                                 uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                 wc_zigbee_pkt_cb cb, void *user) {
    if (!ctx || !words || !cb) return 0u;
    if (n_samp < (size_t)ctx->rate_msps * 128u) return 0u;
    if (ensure_pair(&ctx->in_r, &ctx->in_i, &ctx->cap_in, n_samp) < 0) return 0u;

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
    return wc_zigbee_process_cf32(ctx, ctx->in_r, ctx->in_i, n_samp,
                                  start_ts_us, center_mhz, cal_db, cb, user);
}
