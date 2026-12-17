/* SPDX-License-Identifier: MIT
 * Clean-room IEEE 802.11a/g (Clause 17) wideband L-LTF Channel State Information
 * (CSI), Power Delay Profile (PDP), LoS/multipath metrics, and 2-antenna Angle
 * of Arrival (AoA) extractor for 1x1 and coherent 2x2 IQ captures (20/40/80/160 Msps).
 */
#include "wc_csi_extract.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define PFB_TAPS_PER_BRANCH 8u
#define MAX_CHANNELS        8u
#define CLEAN_MAX_ITER      16u

/* IEEE 802.11 Clause 17 L-LTF frequency-domain symbols for k = -26..+26 */
static const int8_t kLtfFreq[53] = {
     1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,  1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,
     0,
     1, -1, -1,  1,  1, -1,  1, -1,  1, -1, -1, -1, -1, -1,  1,  1, -1, -1,  1, -1,  1, -1,  1,  1,  1,  1
};

static int g_tables_ready = 0;
static float g_tw64_r[32], g_tw64_i[32];
static float g_ltf_t_r[64], g_ltf_t_i[64];
static float g_d52_r[64], g_d52_i[64];

static void fft_radix2_small(float *re, float *im, int n, int inv) {
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    float sign = inv ? 1.0f : -1.0f;
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1;
        float ang = sign * 2.0f * (float)M_PI / (float)len;
        float wlen_r = cosf(ang), wlen_i = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int j = 0; j < half; j++) {
                float ur = re[i + j], ui = im[i + j];
                float vr = re[i + j + half] * wr - im[i + j + half] * wi;
                float vi = re[i + j + half] * wi + im[i + j + half] * wr;
                re[i + j] = ur + vr;
                im[i + j] = ui + vi;
                re[i + j + half] = ur - vr;
                im[i + j + half] = ui - vi;
                float nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }
    if (inv) {
        float sc = 1.0f / (float)n;
        for (int i = 0; i < n; i++) { re[i] *= sc; im[i] *= sc; }
    }
}

static void fft64(float *re, float *im, int inv) {
    for (int i = 1, j = 0; i < 64; i++) {
        int bit = 32;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    float tw_sign = inv ? -1.0f : 1.0f;
    for (int len = 2; len <= 64; len <<= 1) {
        int half = len >> 1;
        int step = 64 / len;
        for (int i = 0; i < 64; i += len) {
            for (int j = 0; j < half; j++) {
                float c = g_tw64_r[j * step];
                float s = tw_sign * g_tw64_i[j * step];
                float ur = re[i + j], ui = im[i + j];
                float vr = re[i + j + half] * c - im[i + j + half] * s;
                float vi = re[i + j + half] * s + im[i + j + half] * c;
                re[i + j] = ur + vr;
                im[i + j] = ui + vi;
                re[i + j + half] = ur - vr;
                im[i + j + half] = ui - vi;
            }
        }
    }
    if (inv) {
        const float sc = 1.0f / 64.0f;
        for (int i = 0; i < 64; i++) {
            re[i] *= sc;
            im[i] *= sc;
        }
    }
}

static void init_global_tables(void) {
    if (g_tables_ready) return;

    for (int i = 0; i < 32; i++) {
        float ang = -2.0f * (float)M_PI * (float)i / 64.0f;
        g_tw64_r[i] = cosf(ang);
        g_tw64_i[i] = sinf(ang);
    }

    /* L-LTF 64-sample unit-energy time-domain matched-filter template */
    memset(g_ltf_t_r, 0, sizeof(g_ltf_t_r));
    memset(g_ltf_t_i, 0, sizeof(g_ltf_t_i));
    for (int k = -26; k <= 26; k++) {
        int bin = (k < 0) ? (64 + k) : k;
        g_ltf_t_r[bin] = (float)kLtfFreq[k + 26];
    }
    fft64(g_ltf_t_r, g_ltf_t_i, 1);
    float e = 0.0f;
    for (int i = 0; i < 64; i++) {
        e += g_ltf_t_r[i] * g_ltf_t_r[i] + g_ltf_t_i[i] * g_ltf_t_i[i];
    }
    float inv_e = 1.0f / sqrtf(e);
    for (int i = 0; i < 64; i++) {
        g_ltf_t_r[i] *= inv_e;
        g_ltf_t_i[i] *= inv_e;
    }

    /* 52-tone frequency mask Dirichlet kernel d52 = IFFT(mask) for CLEAN PDP */
    memset(g_d52_r, 0, sizeof(g_d52_r));
    memset(g_d52_i, 0, sizeof(g_d52_i));
    for (int k = -26; k <= 26; k++) {
        if (k == 0) continue;
        int bin = (k < 0) ? (64 + k) : k;
        g_d52_r[bin] = 1.0f;
    }
    fft64(g_d52_r, g_d52_i, 1);

    g_tables_ready = 1;
}

static float wrap_pi(float x) {
    if (!isfinite(x)) return 0.0f;
    const float two_pi = 2.0f * (float)M_PI;
    x = remainderf(x, two_pi);
    if (x > (float)M_PI) x -= two_pi;
    if (x < -(float)M_PI) x += two_pi;
    return x;
}

static void build_pfb_proto(uint32_t M,
                            float pfb_h[MAX_CHANNELS][PFB_TAPS_PER_BRANCH],
                            float *shift_r, float *shift_i) {
    uint32_t L = PFB_TAPS_PER_BRANCH * M;
    float proto[PFB_TAPS_PER_BRANCH * MAX_CHANNELS];
    float fc = 0.475f / (float)M;
    float mid = 0.5f * (float)(L - 1u);
    float sum = 0.0f;
    for (uint32_t l = 0; l < L; l++) {
        float x = (float)l - mid;
        float sinc = (fabsf(x) < 1e-6f)
            ? (2.0f * fc)
            : (sinf(2.0f * (float)M_PI * fc * x) / ((float)M_PI * x));
        float w = 0.42f
                - 0.5f * cosf(2.0f * (float)M_PI * (float)l / (float)(L - 1u))
                + 0.08f * cosf(4.0f * (float)M_PI * (float)l / (float)(L - 1u));
        proto[l] = sinc * w;
        sum += proto[l];
    }
    float norm = (sum > 0.0f) ? (1.0f / sum) : 1.0f;
    for (uint32_t l = 0; l < L; l++) proto[l] *= norm;

    for (uint32_t p = 0; p < M; p++) {
        for (uint32_t q = 0; q < PFB_TAPS_PER_BRANCH; q++) {
            pfb_h[p][q] = proto[q * M + (M - 1u - p)];
        }
    }
    for (uint32_t k = 0; k < 4u * M; k++) {
        float ang = -(float)M_PI * (float)k / (2.0f * (float)M);
        shift_r[k] = cosf(ang);
        shift_i[k] = sinf(ang);
    }
}

struct wc_csi_ctx {
    uint32_t rate_msps;
    uint32_t n_ch;
    float antenna_spacing_lambda;
    float phase_cal_rad;

    float pfb_h[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    float shift_r[4u * MAX_CHANNELS];
    float shift_i[4u * MAX_CHANNELS];

    /* Dedicated M=4 (80 Msps) PFB + 2x anti-alias decimator for 2.4 GHz at 160 Msps */
    float pfb4_h[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    float shift4_r[16];
    float shift4_i[16];
    float dec2g_h[16];

    /* Dynamically resized scratch buffers */
    size_t max_in0_len;
    float *in0_r, *in0_i;
    size_t max_in1_len;
    float *in1_r, *in1_i;

    size_t max_dec0_len;
    float *dec0_r, *dec0_i;
    size_t max_dec1_len;
    float *dec1_r, *dec1_i;

    size_t max_sub0_len;
    float *sub0_r[MAX_CHANNELS], *sub0_i[MAX_CHANNELS];
    size_t max_sub1_len;
    float *sub1_r[MAX_CHANNELS], *sub1_i[MAX_CHANNELS];
};

static int ensure_pair_cap(float **pr, float **pi, size_t *pcap, size_t need) {
    if (need <= *pcap) return 0;
    size_t cap = need + 1024u;
    float *nr = (float *)realloc(*pr, cap * sizeof(float));
    float *ni = (float *)realloc(*pi, cap * sizeof(float));
    if (!nr || !ni) {
        if (nr) *pr = nr;
        if (ni) *pi = ni;
        return -1;
    }
    *pr = nr;
    *pi = ni;
    *pcap = cap;
    return 0;
}

static int ensure_sub_cap(uint32_t n_ch,
                          float *sr[MAX_CHANNELS], float *si[MAX_CHANNELS],
                          size_t *pcap, size_t need_sub) {
    if (need_sub <= *pcap) return 0;
    size_t cap = need_sub + 1024u;
    for (uint32_t c = 0; c < n_ch; c++) {
        float *nr = (float *)realloc(sr[c], cap * sizeof(float));
        float *ni = (float *)realloc(si[c], cap * sizeof(float));
        if (!nr || !ni) {
            if (nr) sr[c] = nr;
            if (ni) si[c] = ni;
            return -1;
        }
        sr[c] = nr;
        si[c] = ni;
    }
    *pcap = cap;
    return 0;
}

wc_csi_ctx_t *wc_csi_create(uint32_t rate_msps) {
    if (rate_msps != 20u && rate_msps != 40u && rate_msps != 80u && rate_msps != 160u) {
        return NULL;
    }
    init_global_tables();

    wc_csi_ctx_t *ctx = (wc_csi_ctx_t *)calloc(1, sizeof(*ctx));
    if (!ctx) return NULL;
    ctx->rate_msps = rate_msps;
    ctx->n_ch = rate_msps / 20u;
    ctx->antenna_spacing_lambda = 0.5f;
    ctx->phase_cal_rad = 0.0f;

    if (ctx->n_ch > 1u) {
        build_pfb_proto(ctx->n_ch, ctx->pfb_h, ctx->shift_r, ctx->shift_i);
    }

    if (ctx->n_ch > 4u) {
        build_pfb_proto(4u, ctx->pfb4_h, ctx->shift4_r, ctx->shift4_i);

        const uint32_t D = ctx->n_ch / 4u; /* 2 for 160 Msps */
        const uint32_t Ld = 8u * D;
        float fcd = 0.48f / (float)D;
        float midd = 0.5f * (float)(Ld - 1u);
        float sumd = 0.0f;
        for (uint32_t l = 0; l < Ld; l++) {
            float x = (float)l - midd;
            float sinc = (fabsf(x) < 1e-6f)
                ? (2.0f * fcd)
                : (sinf(2.0f * (float)M_PI * fcd * x) / ((float)M_PI * x));
            float w = 0.42f
                    - 0.5f * cosf(2.0f * (float)M_PI * (float)l / (float)(Ld - 1u))
                    + 0.08f * cosf(4.0f * (float)M_PI * (float)l / (float)(Ld - 1u));
            ctx->dec2g_h[l] = sinc * w;
            sumd += ctx->dec2g_h[l];
        }
        float normd = (sumd > 0.0f) ? (1.0f / sumd) : 1.0f;
        for (uint32_t l = 0; l < Ld; l++) ctx->dec2g_h[l] *= normd;
    }

    return ctx;
}

void wc_csi_set_array_geom(wc_csi_ctx_t *ctx,
                           float antenna_spacing_lambda,
                           float phase_cal_rad) {
    if (!ctx) return;
    if (isfinite(antenna_spacing_lambda) && antenna_spacing_lambda > 0.0f) {
        ctx->antenna_spacing_lambda = antenna_spacing_lambda;
    }
    if (isfinite(phase_cal_rad)) {
        ctx->phase_cal_rad = phase_cal_rad;
    }
}

void wc_csi_destroy(wc_csi_ctx_t *ctx) {
    if (!ctx) return;
    for (uint32_t c = 0; c < MAX_CHANNELS; c++) {
        free(ctx->sub0_r[c]);
        free(ctx->sub0_i[c]);
        free(ctx->sub1_r[c]);
        free(ctx->sub1_i[c]);
    }
    free(ctx->in0_r);
    free(ctx->in0_i);
    free(ctx->in1_r);
    free(ctx->in1_i);
    free(ctx->dec0_r);
    free(ctx->dec0_i);
    free(ctx->dec1_r);
    free(ctx->dec1_i);
    free(ctx);
}

/* ---- L-STF / L-LTF matched filter & per-chain metrics ---- */

static void schmidl_cox_16(const float *sr, const float *si, size_t idx,
                             float *out_cr, float *out_ci,
                             float *out_p0, float *out_p1, float *out_m) {
    float cr = 0.0f, ci = 0.0f, p0 = 0.0f, p1 = 0.0f, dcr = 0.0f, dci = 0.0f;
    for (int k = 0; k < 16; k++) {
        float xr = sr[idx + (size_t)k], xi = si[idx + (size_t)k];
        float yr = sr[idx + (size_t)k + 16u], yi = si[idx + (size_t)k + 16u];
        cr += xr * yr + xi * yi;
        ci += xi * yr - xr * yi;
        p0 += xr * xr + xi * xi;
        p1 += yr * yr + yi * yi;
        dcr += xr;
        dci += xi;
    }
    float ac = p0 - (dcr * dcr + dci * dci) * (1.0f / 16.0f);
    if (ac < 1e-4f || ac < 1e-4f * p0) {
        *out_cr = 0.0f; *out_ci = 0.0f;
        *out_p0 = 0.0f; *out_p1 = 0.0f;
        *out_m = 0.0f;
        return;
    }
    *out_cr = cr; *out_ci = ci;
    *out_p0 = p0; *out_p1 = p1;
    *out_m = (p0 * p1 > 1e-6f) ? ((cr * cr + ci * ci) / (p0 * p1)) : 0.0f;
}

static void ltf_corr_chain(const float *sr, const float *si, size_t idx, float cfo,
                           float *out_n, float *out_ep) {
    float dc = cosf(cfo), ds = sinf(cfo);
    float xr = 0.0f, xi = 0.0f, ep = 0.0f, sumr = 0.0f, sumi = 0.0f;
    float cs = 1.0f, sn = 0.0f;
    for (int k = 0; k < 64; k++) {
        float r = sr[idx + (size_t)k], i = si[idx + (size_t)k];
        sumr += r;
        sumi += i;
        float dr = r * cs + i * sn;
        float di = i * cs - r * sn;
        xr += dr * g_ltf_t_r[k] + di * g_ltf_t_i[k];
        xi += di * g_ltf_t_r[k] - dr * g_ltf_t_i[k];
        ep += dr * dr + di * di;
        float ncs = cs * dc - sn * ds;
        sn = sn * dc + cs * ds;
        cs = ncs;
    }
    float ac = ep - (sumr * sumr + sumi * sumi) * (1.0f / 64.0f);
    if (ac < 1e-4f || ac < 1e-4f * ep) {
        *out_n = 0.0f;
        *out_ep = 0.0f;
        return;
    }
    *out_n = xr * xr + xi * xi;
    *out_ep = ep;
}

static float ltf_correlate(const float *sr0, const float *si0,
                           const float *sr1, const float *si1,
                           size_t idx, float cfo0, float cfo1,
                           float *out_s0, float *out_s1) {
    float n0 = 0.0f, ep0 = 0.0f;
    ltf_corr_chain(sr0, si0, idx, cfo0, &n0, &ep0);

    float n1 = 0.0f, ep1 = 0.0f;
    if (sr1 && si1) {
        ltf_corr_chain(sr1, si1, idx, cfo1, &n1, &ep1);
    }

    float ep_tot = ep0 + ep1;
    float s_comb = (ep_tot > 1e-6f) ? ((n0 + n1) / ep_tot) : 0.0f;
    float min_ep = ep_tot * 0.05f;
    if (min_ep < 1e-6f) min_ep = 1e-6f;
    float s0 = (ep0 > min_ep) ? (n0 / ep0) : 0.0f;
    float s1 = (ep1 > min_ep) ? (n1 / ep1) : 0.0f;

    if (out_s0) *out_s0 = s0;
    if (out_s1) *out_s1 = s1;
    float best = s_comb;
    if (s0 > best) best = s0;
    if (s1 > best) best = s1;
    return best;
}

static void ltf_fine_cfo_stats(const float *sr, const float *si,
                               size_t ltf1, size_t ltf2, float cfo_coarse,
                               float *out_fcr, float *out_fci,
                               float *out_mean_pwr, float *out_ac_var) {
    float fcr = 0.0f, fci = 0.0f, pwr = 0.0f, mr = 0.0f, mi = 0.0f;
    for (int k = 0; k < 64; k++) {
        float a1 = cfo_coarse * (float)k;
        float a2 = cfo_coarse * (float)(k + 64);
        float c1 = cosf(a1), s1 = sinf(a1);
        float c2 = cosf(a2), s2 = sinf(a2);
        float x1r = sr[ltf1 + (size_t)k], x1i = si[ltf1 + (size_t)k];
        float x2r = sr[ltf2 + (size_t)k], x2i = si[ltf2 + (size_t)k];
        float r1 = x1r * c1 + x1i * s1;
        float i1 = x1i * c1 - x1r * s1;
        float r2 = x2r * c2 + x2i * s2;
        float i2 = x2i * c2 - x2r * s2;
        fcr += r1 * r2 + i1 * i2;
        fci += r1 * i2 - i1 * r2;
        pwr += r1 * r1 + i1 * i1 + r2 * r2 + i2 * i2;
        mr += x1r + x2r;
        mi += x1i + x2i;
    }
    float mp = pwr / 128.0f;
    mr /= 128.0f;
    mi /= 128.0f;
    *out_fcr = fcr;
    *out_fci = fci;
    *out_mean_pwr = mp;
    *out_ac_var = mp - (mr * mr + mi * mi);
}

static int extract_chain_csi(const float *sr, const float *si,
                             size_t ltf1, size_t ltf2, size_t backoff,
                             float cfo, float mean_pwr, float ac_var,
                             float H_re[64], float H_im[64],
                             float h_tone_re[WC_CSI_N_TONES],
                             float h_tone_im[WC_CSI_N_TONES],
                             float *out_sigma2, float *out_snr) {
    float f1_r[64], f1_i[64], f2_r[64], f2_i[64];
    float dc = cosf(cfo), ds = sinf(cfo);
    float c1 = 1.0f, s1 = 0.0f;
    float a2_0 = cfo * 64.0f;
    float c2 = cosf(a2_0), s2 = sinf(a2_0);
    const size_t base1 = ltf1 - backoff;
    const size_t base2 = ltf2 - backoff;

    for (int k = 0; k < 64; k++) {
        float x1r = sr[base1 + (size_t)k], x1i = si[base1 + (size_t)k];
        float x2r = sr[base2 + (size_t)k], x2i = si[base2 + (size_t)k];
        f1_r[k] = x1r * c1 + x1i * s1;
        f1_i[k] = x1i * c1 - x1r * s1;
        f2_r[k] = x2r * c2 + x2i * s2;
        f2_i[k] = x2i * c2 - x2r * s2;

        float nc1 = c1 * dc - s1 * ds;
        s1 = s1 * dc + c1 * ds;
        c1 = nc1;

        float nc2 = c2 * dc - s2 * ds;
        s2 = s2 * dc + c2 * ds;
        c2 = nc2;
    }

    fft64(f1_r, f1_i, 0);
    fft64(f2_r, f2_i, 0);

    memset(H_re, 0, 64u * sizeof(float));
    memset(H_im, 0, 64u * sizeof(float));
    float sum_p = 0.0f, sum_n = 0.0f;
    size_t tone_idx = 0u;

    for (int k = -26; k <= 26; k++) {
        if (k == 0) continue;
        int bin = (k < 0) ? (64 + k) : k;
        float ltf_sym = (float)kLtfFreq[k + 26];
        float hr = 0.5f * (f1_r[bin] + f2_r[bin]) * ltf_sym;
        float hi = 0.5f * (f1_i[bin] + f2_i[bin]) * ltf_sym;
        float dr = f1_r[bin] - f2_r[bin];
        float di = f1_i[bin] - f2_i[bin];

        H_re[bin] = hr;
        H_im[bin] = hi;
        h_tone_re[tone_idx] = hr;
        h_tone_im[tone_idx] = hi;
        tone_idx++;

        sum_p += hr * hr + hi * hi;
        sum_n += dr * dr + di * di;
    }

    float P_f = sum_p / 52.0f;
    float s2_raw = sum_n / 104.0f;
    float s2_floor = 1e-6f * P_f + 1e-12f;
    float sigma2 = (s2_raw > s2_floor) ? s2_raw : s2_floor;
    float sig = P_f - 0.5f * s2_raw;
    float snr = (sig > 0.0f) ? (sig / sigma2) : 0.0f;

    *out_sigma2 = sigma2;
    *out_snr = snr;

    return isfinite(P_f) && isfinite(sigma2) &&
           (mean_pwr > 1e-6f) && (ac_var > 1e-6f) &&
           (P_f > 1e-10f) && (snr >= 0.5f);
}

/* Compute normalized 64-tap circular PDP (peak = 1.0f) and multipath metrics via
 * noise-thresholded 52-tone CLEAN deconvolution with circular delay wrapping. */
static void compute_pdp_and_metrics(const float H0_re[64], const float H0_im[64],
                                    const float H1_re[64], const float H1_im[64],
                                    uint8_t n_active, float sigma2_avg,
                                    wc_csi_report_t *rep) {
    float h_re[2][64], h_im[2][64];
    memcpy(h_re[0], H0_re, 64u * sizeof(float));
    memcpy(h_im[0], H0_im, 64u * sizeof(float));
    fft64(h_re[0], h_im[0], 1);

    if (n_active == 2u) {
        memcpy(h_re[1], H1_re, 64u * sizeof(float));
        memcpy(h_im[1], H1_im, 64u * sizeof(float));
        fft64(h_re[1], h_im[1], 1);
    }

    float p_raw[WC_CSI_PDP_LEN];
    float raw_peak = 0.0f;
    for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
        float p = h_re[0][n] * h_re[0][n] + h_im[0][n] * h_im[0][n];
        if (n_active == 2u) {
            p = 0.5f * (p + h_re[1][n] * h_re[1][n] + h_im[1][n] * h_im[1][n]);
        }
        p_raw[n] = p;
        if (p > raw_peak) raw_peak = p;
    }

    if (raw_peak <= 1e-30f) {
        memset(rep->pdp, 0, sizeof(rep->pdp));
        rep->direct_path_ns = 0.0f;
        rep->rms_delay_ns = 0.0f;
        rep->k_factor_db = 0.0f;
        rep->is_los = 0u;
        return;
    }

    float inv_raw_peak = 1.0f / raw_peak;
    for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
        rep->pdp[n] = p_raw[n] * inv_raw_peak;
    }

    /* Complex 52-tone Dirichlet CLEAN on residual h_re/h_im to strip rectangular
     * band-limit sidelobes while thresholding against AWGN time-domain floor. */
    const float noise_tap = (26.0f / 4096.0f) * sigma2_avg;
    const float mult = (n_active == 1u) ? 10.0f : 8.0f;
    float stop_thr = noise_tap * mult;
    if (raw_peak * 5e-3f > stop_thr) stop_thr = raw_peak * 5e-3f;

    const float d0_r = g_d52_r[0];
    const float d0_i = g_d52_i[0];
    const float d0_mag2 = d0_r * d0_r + d0_i * d0_i;

    float p_clean[WC_CSI_PDP_LEN];
    memset(p_clean, 0, sizeof(p_clean));

    for (uint32_t iter = 0; iter < CLEAN_MAX_ITER; iter++) {
        uint32_t best_n = 0u;
        float best_p = 0.0f;
        for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
            float p = h_re[0][n] * h_re[0][n] + h_im[0][n] * h_im[0][n];
            if (n_active == 2u) {
                p = 0.5f * (p + h_re[1][n] * h_re[1][n] + h_im[1][n] * h_im[1][n]);
            }
            if (p > best_p) {
                best_p = p;
                best_n = n;
            }
        }
        if (best_p < stop_thr) break;

        float e_add = 0.0f;
        for (uint8_t c = 0; c < n_active; c++) {
            float hr = h_re[c][best_n];
            float hi = h_im[c][best_n];
            e_add += hr * hr + hi * hi;

            /* alpha = h[best_n] / d52[0] */
            float ar = (hr * d0_r + hi * d0_i) / d0_mag2;
            float ai = (hi * d0_r - hr * d0_i) / d0_mag2;
            for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
                uint32_t dn = (n - best_n) & (WC_CSI_PDP_LEN - 1u);
                float dr = g_d52_r[dn];
                float di = g_d52_i[dn];
                h_re[c][n] -= ar * dr - ai * di;
                h_im[c][n] -= ar * di + ai * dr;
            }
        }
        p_clean[best_n] += e_add / (float)n_active;
    }

    float clean_peak = 0.0f;
    uint32_t pk_idx = 0u;
    for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
        if (p_clean[n] > clean_peak) {
            clean_peak = p_clean[n];
            pk_idx = n;
        }
    }
    if (clean_peak <= 1e-30f) {
        for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
            p_clean[n] = rep->pdp[n];
            if (p_clean[n] > clean_peak) {
                clean_peak = p_clean[n];
                pk_idx = n;
            }
        }
    } else {
        float inv_cpk = 1.0f / clean_peak;
        for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
            p_clean[n] *= inv_cpk;
        }
    }

    /* Circular delay wrap around pk_idx in [-32, +31] taps ([-1600, +1550] ns) */
    int first_d = 0;
    int have_first = 0;
    float sum_p = 0.0f;
    float sum_tau_p = 0.0f;

    for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
        float p = p_clean[n];
        if (p <= 1e-3f) continue;
        int d = (((int)n - (int)pk_idx + 96) % 64) - 32;
        float tau_ns = (float)d * 50.0f;
        sum_p += p;
        sum_tau_p += tau_ns * p;
        if (p >= 0.05f && (!have_first || d < first_d)) {
            first_d = d;
            have_first = 1;
        }
    }

    float mean_tau = (sum_p > 0.0f) ? (sum_tau_p / sum_p) : 0.0f;
    float sum_var_p = 0.0f;
    for (uint32_t n = 0; n < WC_CSI_PDP_LEN; n++) {
        float p = p_clean[n];
        if (p <= 1e-3f) continue;
        int d = (((int)n - (int)pk_idx + 96) % 64) - 32;
        float diff = (float)d * 50.0f - mean_tau;
        sum_var_p += diff * diff * p;
    }

    rep->direct_path_ns = have_first ? ((float)first_d * 50.0f) : 0.0f;
    rep->rms_delay_ns = (sum_p > 0.0f) ? sqrtf(sum_var_p / sum_p) : 0.0f;

    float p_direct = p_clean[pk_idx];
    float p_diffuse = sum_p - p_direct;
    if (p_diffuse < p_direct * 1e-6f) p_diffuse = p_direct * 1e-6f;
    float k_db = 10.0f * log10f(p_direct / p_diffuse);
    if (k_db < -40.0f) k_db = -40.0f;
    if (k_db >  60.0f) k_db =  60.0f;
    rep->k_factor_db = k_db;
    rep->is_los = (k_db >= 8.0f && rep->rms_delay_ns < 25.0f) ? 1u : 0u;
}

/* ---- Single 20 MHz subchannel L-STF/L-LTF CSI & AoA extractor (1x1 or 2x2) ---- */

static size_t extract_channel_20m(const wc_csi_ctx_t *ctx,
                                  const float *sr0, const float *si0,
                                  const float *sr1, const float *si1,
                                  size_t n, uint64_t start_ts_us,
                                  uint16_t ch_mhz, float cal_db,
                                  wc_csi_cb cb, void *user) {
    if (n < 320u) return 0;

    const int has_ch1 = (sr1 != NULL && si1 != NULL);
    size_t extracted = 0u;
    size_t pos = 0u;

    while (pos + 320u <= n) {
        float c0_r = 0.0f, c0_i = 0.0f, p0_0 = 0.0f, p0_1 = 0.0f, m_0 = 0.0f;
        schmidl_cox_16(sr0, si0, pos, &c0_r, &c0_i, &p0_0, &p0_1, &m_0);

        float c1_r = 0.0f, c1_i = 0.0f, p1_0 = 0.0f, p1_1 = 0.0f, m_1 = 0.0f;
        if (has_ch1) {
            schmidl_cox_16(sr1, si1, pos, &c1_r, &c1_i, &p1_0, &p1_1, &m_1);
        }

        float cc_r = c0_r + c1_r, cc_i = c0_i + c1_i;
        float cp_0 = p0_0 + p1_0, cp_1 = p0_1 + p1_1;
        if (cp_0 * cp_1 < 1e-6f) {
            pos += 8u;
            continue;
        }
        float m_c = (cc_r * cc_r + cc_i * cc_i) / (cp_0 * cp_1);
        float m_init = fmaxf(m_c, fmaxf(m_0, m_1));
        if (m_init < 0.55f) {
            pos += 8u;
            continue;
        }

        /* Confirm sustained L-STF plateau (>= 3 hits) */
        int hits_joint = 1;
        int hits0 = (m_0 >= 0.50f) ? 1 : 0;
        int hits1 = (m_1 >= 0.50f) ? 1 : 0;
        float sum_c0r = (m_0 >= 0.50f) ? c0_r : 0.0f;
        float sum_c0i = (m_0 >= 0.50f) ? c0_i : 0.0f;
        float sum_c1r = (m_1 >= 0.50f) ? c1_r : 0.0f;
        float sum_c1i = (m_1 >= 0.50f) ? c1_i : 0.0f;
        float sum_ccr = cc_r, sum_cci = cc_i;

        for (int s = 1; s < 5 && pos + (size_t)s * 16u + 32u <= n; s++) {
            size_t q = pos + (size_t)s * 16u;
            float t0r = 0.0f, t0i = 0.0f, tp0_0 = 0.0f, tp0_1 = 0.0f, sm_0 = 0.0f;
            schmidl_cox_16(sr0, si0, q, &t0r, &t0i, &tp0_0, &tp0_1, &sm_0);

            float t1r = 0.0f, t1i = 0.0f, tp1_0 = 0.0f, tp1_1 = 0.0f, sm_1 = 0.0f;
            if (has_ch1) {
                schmidl_cox_16(sr1, si1, q, &t1r, &t1i, &tp1_0, &tp1_1, &sm_1);
            }

            float tcr = t0r + t1r, tci = t0i + t1i;
            float tcp0 = tp0_0 + tp1_0, tcp1 = tp0_1 + tp1_1;
            float sm_c = (tcp0 * tcp1 > 1e-6f) ? ((tcr * tcr + tci * tci) / (tcp0 * tcp1)) : 0.0f;
            if (fmaxf(sm_c, fmaxf(sm_0, sm_1)) >= 0.50f) {
                hits_joint++;
                sum_ccr += tcr;
                sum_cci += tci;
            }
            if (sm_0 >= 0.50f) { hits0++; sum_c0r += t0r; sum_c0i += t0i; }
            if (sm_1 >= 0.50f) { hits1++; sum_c1r += t1r; sum_c1i += t1i; }
        }
        if (hits_joint < 3) {
            pos += 16u;
            continue;
        }

        float cfo_cc = -atan2f(sum_cci, sum_ccr) / 16.0f;
        float cfo_c0 = (hits0 >= 2) ? (-atan2f(sum_c0i, sum_c0r) / 16.0f) : cfo_cc;
        float cfo_c1 = (hits1 >= 2) ? (-atan2f(sum_c1i, sum_c1r) / 16.0f) : cfo_cc;

        /* Fine L-LTF matched-filter search */
        size_t s_begin = pos + 48u;
        size_t s_end   = pos + 240u;
        if (s_begin + 128u > n) break;
        if (s_end + 128u > n) s_end = n - 128u;
        if (s_end <= s_begin) break;

        float best_score = 0.0f;
        size_t best_idx = 0u;
        for (size_t idx = s_begin; idx < s_end; idx++) {
            float sc = ltf_correlate(sr0, si0, sr1, si1, idx, cfo_c0, cfo_c1, NULL, NULL);
            if (sc > best_score) {
                best_score = sc;
                best_idx = idx;
            }
        }
        if (best_score < 0.40f) {
            pos += 32u;
            continue;
        }

        size_t ltf1 = best_idx;
        if (best_idx >= 64u) {
            float sc_prev = ltf_correlate(sr0, si0, sr1, si1, best_idx - 64u, cfo_c0, cfo_c1, NULL, NULL);
            float sc_next = 0.0f;
            if (best_idx + 128u <= n) {
                sc_next = ltf_correlate(sr0, si0, sr1, si1, best_idx + 64u, cfo_c0, cfo_c1, NULL, NULL);
            }
            if (sc_prev > sc_next && sc_prev > 0.25f) {
                ltf1 = best_idx - 64u;
            }
        }
        size_t ltf2 = ltf1 + 64u;
        if (ltf2 + 64u > n) break;

        /* Fine CFO & per-chain signal health */
        float fc0_r = 0.0f, fc0_i = 0.0f, mean_pwr0 = 0.0f, ac_var0 = 0.0f;
        ltf_fine_cfo_stats(sr0, si0, ltf1, ltf2, cfo_c0, &fc0_r, &fc0_i, &mean_pwr0, &ac_var0);
        float cfo0 = cfo_c0 + atan2f(fc0_i, fc0_r) / 64.0f;

        float fc1_r = 0.0f, fc1_i = 0.0f, mean_pwr1 = 0.0f, ac_var1 = 0.0f, cfo1 = cfo0;
        if (has_ch1) {
            ltf_fine_cfo_stats(sr1, si1, ltf1, ltf2, cfo_c1, &fc1_r, &fc1_i, &mean_pwr1, &ac_var1);
            cfo1 = cfo_c1 + atan2f(fc1_i, fc1_r) / 64.0f;
        }

        int alive0 = (mean_pwr0 > 1e-6f) && (ac_var0 > 1e-6f);
        int alive1 = has_ch1 && (mean_pwr1 > 1e-6f) && (ac_var1 > 1e-6f);
        if (!alive0 && !alive1) {
            pos += 32u;
            continue;
        }

        /* Single shared CFO for both chains so inter-chain phase cancels identically */
        float cfo;
        if (alive0 && alive1) {
            if (fabsf(cfo0 - cfo1) > 0.005f) {
                /* Divergent LOs: fall back to cleaner chain */
                float ltf_s0 = 0.0f, ltf_s1 = 0.0f;
                ltf_correlate(sr0, si0, sr1, si1, ltf1, cfo0, cfo1, &ltf_s0, &ltf_s1);
                if (ltf_s0 >= ltf_s1) { alive1 = 0; cfo = cfo0; }
                else                  { alive0 = 0; cfo = cfo1; }
            } else {
                float cfo_base = 0.5f * (cfo_c0 + cfo_c1);
                ltf_fine_cfo_stats(sr0, si0, ltf1, ltf2, cfo_base, &fc0_r, &fc0_i, &mean_pwr0, &ac_var0);
                ltf_fine_cfo_stats(sr1, si1, ltf1, ltf2, cfo_base, &fc1_r, &fc1_i, &mean_pwr1, &ac_var1);
                cfo = cfo_base + atan2f(fc0_i + fc1_i, fc0_r + fc1_r) / 64.0f;
            }
        } else {
            cfo = alive0 ? cfo0 : cfo1;
        }

        /* Verify both L-LTF1 and L-LTF2 match template under final CFO to reject data false triggers */
        float sc_ltf1 = ltf_correlate(sr0, si0, alive1 ? sr1 : NULL, alive1 ? si1 : NULL,
                                      ltf1, cfo, cfo, NULL, NULL);
        float sc_ltf2 = ltf_correlate(sr0, si0, alive1 ? sr1 : NULL, alive1 ? si1 : NULL,
                                      ltf2, cfo, cfo, NULL, NULL);
        if (sc_ltf1 < 0.35f || sc_ltf2 < 0.35f) {
            pos += 32u;
            continue;
        }

        /* Safe 2-sample CP backoff matching wc_ofdm_demod.c, applied identically to both chains */
        const size_t backoff = (ltf1 >= 2u) ? 2u : 0u;
        float H0_re[64], H0_im[64], H1_re[64], H1_im[64];
        float t0_re[WC_CSI_N_TONES], t0_im[WC_CSI_N_TONES];
        float t1_re[WC_CSI_N_TONES], t1_im[WC_CSI_N_TONES];
        float sigma2_0 = 0.0f, snr0 = 0.0f;
        float sigma2_1 = 0.0f, snr1 = 0.0f;

        int ok0 = alive0 && extract_chain_csi(sr0, si0, ltf1, ltf2, backoff, cfo,
                                              mean_pwr0, ac_var0,
                                              H0_re, H0_im, t0_re, t0_im,
                                              &sigma2_0, &snr0);
        int ok1 = alive1 && extract_chain_csi(sr1, si1, ltf1, ltf2, backoff, cfo,
                                              mean_pwr1, ac_var1,
                                              H1_re, H1_im, t1_re, t1_im,
                                              &sigma2_1, &snr1);

        if (!ok0 && !ok1) {
            pos += 32u;
            continue;
        }

        wc_csi_report_t rep;
        memset(&rep, 0, sizeof(rep));
        rep.ts_us = start_ts_us + (uint64_t)(ltf1 / 20u);
        rep.channel_mhz = ch_mhz;

        float mean_pwr, snr_lin, sigma2_avg;
        if (ok0 && ok1) {
            rep.num_chains = 2u;
            memcpy(rep.h0_re, t0_re, sizeof(t0_re));
            memcpy(rep.h0_im, t0_im, sizeof(t0_im));
            memcpy(rep.h1_re, t1_re, sizeof(t1_re));
            memcpy(rep.h1_im, t1_im, sizeof(t1_im));
            mean_pwr = 0.5f * (mean_pwr0 + mean_pwr1);
            snr_lin = 0.5f * (snr0 + snr1);
            sigma2_avg = 0.5f * (sigma2_0 + sigma2_1);

            compute_pdp_and_metrics(H0_re, H0_im, H1_re, H1_im, 2u, sigma2_avg, &rep);

            /* Coherent cross-spectrum AoA across all 52 L-LTF tones */
            float s10_re = 0.0f, s10_im = 0.0f, e0 = 0.0f, e1 = 0.0f;
            for (size_t t = 0; t < WC_CSI_N_TONES; t++) {
                float a0 = rep.h0_re[t], b0 = rep.h0_im[t];
                float a1 = rep.h1_re[t], b1 = rep.h1_im[t];
                /* H1 * conj(H0) */
                s10_re += a1 * a0 + b1 * b0;
                s10_im += b1 * a0 - a1 * b0;
                e0 += a0 * a0 + b0 * b0;
                e1 += a1 * a1 + b1 * b1;
            }
            float denom_e = sqrtf(e0 * e1);
            if (denom_e > 1e-12f && isfinite(denom_e)) {
                float coh = sqrtf(s10_re * s10_re + s10_im * s10_im) / denom_e;
                if (coh < 0.0f) coh = 0.0f;
                if (coh > 1.0f) coh = 1.0f;
                float dphi = wrap_pi(atan2f(s10_im, s10_re) - ctx->phase_cal_rad);
                float u = dphi / (2.0f * (float)M_PI * ctx->antenna_spacing_lambda);
                if (u < -1.0f) u = -1.0f;
                if (u >  1.0f) u =  1.0f;
                rep.has_aoa = 1u;
                rep.inter_chain_phase_rad = dphi;
                rep.aoa_deg = asinf(u) * (180.0f / (float)M_PI);
                rep.aoa_confidence = coh;
            }
        } else {
            rep.num_chains = 1u;
            if (ok0) {
                memcpy(rep.h0_re, t0_re, sizeof(t0_re));
                memcpy(rep.h0_im, t0_im, sizeof(t0_im));
                mean_pwr = mean_pwr0;
                snr_lin = snr0;
                sigma2_avg = sigma2_0;
                compute_pdp_and_metrics(H0_re, H0_im, NULL, NULL, 1u, sigma2_avg, &rep);
            } else {
                memcpy(rep.h0_re, t1_re, sizeof(t1_re));
                memcpy(rep.h0_im, t1_im, sizeof(t1_im));
                mean_pwr = mean_pwr1;
                snr_lin = snr1;
                sigma2_avg = sigma2_1;
                compute_pdp_and_metrics(H1_re, H1_im, NULL, NULL, 1u, sigma2_avg, &rep);
            }
        }

        float rssi_f = 10.0f * log10f(mean_pwr > 1e-12f ? mean_pwr : 1e-12f) + cal_db;
        if (rssi_f < -127.0f) rssi_f = -127.0f;
        if (rssi_f > 0.0f)    rssi_f = 0.0f;
        rep.rssi_dbm = rssi_f;

        float snr_db = 10.0f * log10f(snr_lin > 1e-6f ? snr_lin : 1e-6f);
        rep.snr_db = snr_db;

        if (cb) cb(&rep, user);
        extracted++;
        pos = ltf1 + 128u;
    }

    return extracted;
}

/* ---- Wideband polyphase channelizer ---- */

static int is_valid_2g_channel_mhz(int32_t ch_mhz) {
    if (ch_mhz == 2484) return 1;
    if (ch_mhz < 2412 || ch_mhz > 2472) return 0;
    return ((ch_mhz - 2412) % 5) == 0;
}

static void pfb_channelize_chain(const float *src_r, const float *src_i,
                                 size_t n_blocks, uint32_t Meff, uint32_t step,
                                 const float (*use_pfb)[PFB_TAPS_PER_BRANCH],
                                 const float *use_shr, const float *use_shi,
                                 float *sub_r[MAX_CHANNELS],
                                 float *sub_i[MAX_CHANNELS]) {
    uint32_t shift_mask = (4u * Meff) - 1u;
    float dl_r[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    float dl_i[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    memset(dl_r, 0, sizeof(dl_r));
    memset(dl_i, 0, sizeof(dl_i));

    float fft_r[MAX_CHANNELS], fft_i[MAX_CHANNELS];
    uint32_t shift_idx = 0u;

    for (size_t blk = 0; blk < n_blocks; blk++) {
        size_t base = blk * Meff;
        for (uint32_t p = 0; p < Meff; p++) {
            float sr = use_shr[shift_idx];
            float si = use_shi[shift_idx];
            shift_idx = (shift_idx + step) & shift_mask;

            float xr = src_r[base + p];
            float xi = src_i[base + p];
            float mr = xr * sr - xi * si;
            float mi = xr * si + xi * sr;

            for (uint32_t t = PFB_TAPS_PER_BRANCH - 1u; t > 0u; t--) {
                dl_r[p][t] = dl_r[p][t - 1u];
                dl_i[p][t] = dl_i[p][t - 1u];
            }
            dl_r[p][0] = mr;
            dl_i[p][0] = mi;

            const float *hp = use_pfb[p];
            float ar = 0.0f, ai = 0.0f;
            for (uint32_t t = 0; t < PFB_TAPS_PER_BRANCH; t++) {
                float h = hp[t];
                ar += h * dl_r[p][t];
                ai += h * dl_i[p][t];
            }
            fft_r[p] = ar;
            fft_i[p] = ai;
        }
        if (Meff == 4u) {
            float r0 = fft_r[0], i0 = fft_i[0], r1 = fft_r[1], i1 = fft_i[1];
            float r2 = fft_r[2], i2 = fft_i[2], r3 = fft_r[3], i3 = fft_i[3];
            float sr02 = r0 + r2, si02 = i0 + i2, dr02 = r0 - r2, di02 = i0 - i2;
            float sr13 = r1 + r3, si13 = i1 + i3, dr13 = r1 - r3, di13 = i1 - i3;
            sub_r[0][blk] = sr02 + sr13; sub_i[0][blk] = si02 + si13;
            sub_r[1][blk] = dr02 + di13; sub_i[1][blk] = di02 - dr13;
            sub_r[2][blk] = sr02 - sr13; sub_i[2][blk] = si02 - si13;
            sub_r[3][blk] = dr02 - di13; sub_i[3][blk] = di02 + dr13;
        } else {
            fft_radix2_small(fft_r, fft_i, (int)Meff, 0);
            for (uint32_t k = 0; k < Meff; k++) {
                sub_r[k][blk] = fft_r[k];
                sub_i[k][blk] = fft_i[k];
            }
        }
    }
}

static size_t decimate_2g_chain(const float *re, const float *im, size_t n_samp,
                                uint32_t D, const float *hd,
                                float **dec_r, float **dec_i, size_t *max_dec_len) {
    uint32_t Ld = 8u * D;
    if (n_samp <= Ld) return 0;
    size_t n_dec = (n_samp - Ld) / D;
    if (n_dec < 1280u) return 0;
    if (ensure_pair_cap(dec_r, dec_i, max_dec_len, n_dec) < 0) return 0;
    for (size_t o = 0; o < n_dec; o++) {
        size_t base = o * D;
        float ar = 0.0f, ai = 0.0f;
        for (uint32_t l = 0; l < Ld; l++) {
            float h = hd[l];
            ar += re[base + l] * h;
            ai += im[base + l] * h;
        }
        (*dec_r)[o] = ar;
        (*dec_i)[o] = ai;
    }
    return n_dec;
}

size_t wc_csi_process_cf32(wc_csi_ctx_t *ctx,
                           const float *re0, const float *im0,
                           const float *re1, const float *im1,
                           size_t n_samp, uint64_t start_ts_us,
                           uint16_t center_mhz, float cal_db,
                           wc_csi_cb cb, void *user) {
    if (!ctx || !re0 || !im0 || n_samp < 320u) return 0;

    const int has_ch1 = (re1 != NULL && im1 != NULL);
    const uint32_t M = ctx->n_ch;

    if (M == 1u) {
        return extract_channel_20m(ctx, re0, im0,
                                   has_ch1 ? re1 : NULL, has_ch1 ? im1 : NULL,
                                   n_samp, start_ts_us, center_mhz, cal_db, cb, user);
    }

    int is_2g = (center_mhz >= 2400u && center_mhz < 2500u);
    const float *src0_r = re0, *src0_i = im0;
    const float *src1_r = has_ch1 ? re1 : NULL;
    const float *src1_i = has_ch1 ? im1 : NULL;
    size_t src_len = n_samp;
    uint32_t Meff = M;

    if (is_2g && M > 4u) {
        uint32_t D = M / 4u;
        size_t n_dec0 = decimate_2g_chain(re0, im0, n_samp, D, ctx->dec2g_h,
                                          &ctx->dec0_r, &ctx->dec0_i, &ctx->max_dec0_len);
        if (n_dec0 == 0u) return 0;
        src0_r = ctx->dec0_r;
        src0_i = ctx->dec0_i;
        if (has_ch1) {
            size_t n_dec1 = decimate_2g_chain(re1, im1, n_samp, D, ctx->dec2g_h,
                                              &ctx->dec1_r, &ctx->dec1_i, &ctx->max_dec1_len);
            if (n_dec1 != n_dec0) return 0;
            src1_r = ctx->dec1_r;
            src1_i = ctx->dec1_i;
        }
        src_len = n_dec0;
        Meff = 4u;
    }

    size_t n_blocks = src_len / Meff;
    if (n_blocks < 320u) return 0;
    if (ensure_sub_cap(Meff, ctx->sub0_r, ctx->sub0_i, &ctx->max_sub0_len, n_blocks) < 0) return 0;
    if (has_ch1 &&
        ensure_sub_cap(Meff, ctx->sub1_r, ctx->sub1_i, &ctx->max_sub1_len, n_blocks) < 0) {
        return 0;
    }

    static const uint32_t kSteps5G[1] = { 2u };
    static const uint32_t kSteps2G[4] = { 2u, 3u, 0u, 1u };
    const uint32_t *steps = is_2g ? kSteps2G : kSteps5G;
    int n_passes = is_2g ? 4 : 1;

    const float (*use_pfb)[PFB_TAPS_PER_BRANCH] = (Meff == 4u && M > 4u) ? ctx->pfb4_h : ctx->pfb_h;
    const float *use_shr = (Meff == 4u && M > 4u) ? ctx->shift4_r : ctx->shift_r;
    const float *use_shi = (Meff == 4u && M > 4u) ? ctx->shift4_i : ctx->shift_i;

    size_t total = 0u;
    for (int pass = 0; pass < n_passes; pass++) {
        uint32_t step = steps[pass];
        int32_t offset_mhz = (int32_t)(step * 5u);

        pfb_channelize_chain(src0_r, src0_i, n_blocks, Meff, step,
                             use_pfb, use_shr, use_shi,
                             ctx->sub0_r, ctx->sub0_i);
        if (has_ch1) {
            pfb_channelize_chain(src1_r, src1_i, n_blocks, Meff, step,
                                 use_pfb, use_shr, use_shi,
                                 ctx->sub1_r, ctx->sub1_i);
        }

        float ch_max_pwr[MAX_CHANNELS];
        float global_max_pwr = 0.0f;
        for (uint32_t k = 0; k < Meff; k++) {
            float mp = 0.0f;
            const float *sr0 = ctx->sub0_r[k], *si0 = ctx->sub0_i[k];
            const float *sr1 = has_ch1 ? ctx->sub1_r[k] : NULL;
            const float *si1 = has_ch1 ? ctx->sub1_i[k] : NULL;
            for (size_t b = 0; b + 8u <= n_blocks; b += 8u) {
                float p = sr0[b] * sr0[b] + si0[b] * si0[b];
                if (has_ch1) p += sr1[b] * sr1[b] + si1[b] * si1[b];
                if (p > mp) mp = p;
            }
            ch_max_pwr[k] = mp;
            if (mp > global_max_pwr) global_max_pwr = mp;
        }

        float min_ch_pwr = global_max_pwr * 1e-6f;
        if (min_ch_pwr < 1e-12f) min_ch_pwr = 1e-12f;

        for (uint32_t k = 0; k < Meff; k++) {
            if (ch_max_pwr[k] < min_ch_pwr) continue;
            int32_t signed_k = (k < (Meff / 2u)) ? (int32_t)k : ((int32_t)k - (int32_t)Meff);
            int32_t ch_mhz = (int32_t)center_mhz + signed_k * 20 + offset_mhz;
            if (is_2g) {
                if (!is_valid_2g_channel_mhz(ch_mhz)) continue;
            } else {
                if (ch_mhz <= 0 || ch_mhz > 7200) continue;
            }
            total += extract_channel_20m(ctx,
                                         ctx->sub0_r[k], ctx->sub0_i[k],
                                         has_ch1 ? ctx->sub1_r[k] : NULL,
                                         has_ch1 ? ctx->sub1_i[k] : NULL,
                                         n_blocks, start_ts_us, (uint16_t)ch_mhz,
                                         cal_db, cb, user);
        }
    }

    return total;
}

static void unpack_dense14_chain(const uint32_t *words, size_t n_samp, size_t stride,
                                 float mean_i, float mean_q, float q_sign,
                                 float *out_r, float *out_i) {
    for (size_t k = 0; k < n_samp; k++) {
        uint32_t w = words[k * stride];
        int32_t qv = (int32_t)(w & 0x3fffu);
        int32_t iv = (int32_t)((w >> 16) & 0x3fffu);
        if (qv >= 8192) qv -= 16384;
        if (iv >= 8192) iv -= 16384;
        out_r[k] = (float)iv - mean_i;
        out_i[k] = q_sign * ((float)qv - mean_q);
    }
}

size_t wc_csi_process_dense14(wc_csi_ctx_t *ctx,
                              const uint32_t *words0, const uint32_t *words1,
                              size_t n_samp, size_t word_stride,
                              float mean_i0, float mean_q0,
                              float mean_i1, float mean_q1,
                              int invert_q,
                              uint64_t start_ts_us, uint16_t center_mhz,
                              float cal_db,
                              wc_csi_cb cb, void *user) {
    if (!ctx || !words0 || n_samp < 320u) return 0;

    size_t stride = (word_stride > 0u) ? word_stride : 1u;
    float q_sign = invert_q ? -1.0f : 1.0f;

    if (ensure_pair_cap(&ctx->in0_r, &ctx->in0_i, &ctx->max_in0_len, n_samp) < 0) {
        return 0;
    }
    unpack_dense14_chain(words0, n_samp, stride, mean_i0, mean_q0, q_sign,
                         ctx->in0_r, ctx->in0_i);

    if (words1) {
        if (ensure_pair_cap(&ctx->in1_r, &ctx->in1_i, &ctx->max_in1_len, n_samp) < 0) {
            return 0;
        }
        unpack_dense14_chain(words1, n_samp, stride, mean_i1, mean_q1, q_sign,
                             ctx->in1_r, ctx->in1_i);
    }

    return wc_csi_process_cf32(ctx, ctx->in0_r, ctx->in0_i,
                               words1 ? ctx->in1_r : NULL,
                               words1 ? ctx->in1_i : NULL,
                               n_samp, start_ts_us, center_mhz, cal_db, cb, user);
}
