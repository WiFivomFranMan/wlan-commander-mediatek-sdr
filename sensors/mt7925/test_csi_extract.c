/* SPDX-License-Identifier: MIT
 * Unit tests for wc_csi_extract: synthesizes IEEE 802.11 Clause 17 L-STF + L-LTF
 * + 1 data symbol bursts across 1x1 and coherent 2x2 arrays, multipath channels,
 * AWGN, cable phase calibration, and 80 Msps DenseRaw14 wideband channels.
 */
#include "wc_csi_extract.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const int8_t kStfFreq[53] = {
    0,0, 1,0,0,0,-1,0,0,0, 1,0,0,0,-1,0,0,0,-1,0,0,0, 1,0,0,0,
    0,
    0,0,0,-1,0,0,0,-1,0,0,0, 1,0,0,0, 1,0,0,0, 1,0,0,0, 1,0,0
};

static const int8_t kLtfFreq[53] = {
     1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,  1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,
     0,
     1, -1, -1,  1,  1, -1,  1, -1,  1, -1, -1, -1, -1, -1,  1,  1, -1, -1,  1, -1,  1, -1,  1,  1,  1,  1
};

static void ifft64(float *re, float *im) {
    for (int i = 1, j = 0; i < 64; i++) {
        int bit = 32;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= 64; len <<= 1) {
        int half = len >> 1;
        float ang = 2.0f * (float)M_PI / (float)len;
        float wr0 = cosf(ang), wi0 = sinf(ang);
        for (int i = 0; i < 64; i += len) {
            float wr = 1.0f, wi = 0.0f;
            for (int j = 0; j < half; j++) {
                float ur = re[i + j], ui = im[i + j];
                float vr = re[i + j + half] * wr - im[i + j + half] * wi;
                float vi = re[i + j + half] * wi + im[i + j + half] * wr;
                re[i + j] = ur + vr; im[i + j] = ui + vi;
                re[i + j + half] = ur - vr; im[i + j + half] = ui - vi;
                float nwr = wr * wr0 - wi * wi0;
                wi = wr * wi0 + wi * wr0;
                wr = nwr;
            }
        }
    }
    for (int i = 0; i < 64; i++) { re[i] /= 64.0f; im[i] /= 64.0f; }
}

/* Deterministic PRNG for reproducible AWGN and payload symbols */
typedef struct {
    uint64_t s;
} prng_t;

static uint32_t prng_u32(prng_t *p) {
    p->s ^= p->s >> 12;
    p->s ^= p->s << 25;
    p->s ^= p->s >> 27;
    return (uint32_t)((p->s * 0x2545F4914F6CDD1DULL) >> 32);
}

static float prng_uniform(prng_t *p) {
    return (float)(prng_u32(p) + 1u) / 4294967297.0f;
}

static void prng_gauss2(prng_t *p, float *g0, float *g1) {
    float u1 = prng_uniform(p);
    float u2 = prng_uniform(p);
    float r = sqrtf(-2.0f * logf(u1));
    float ang = 2.0f * (float)M_PI * u2;
    *g0 = r * cosf(ang);
    *g1 = r * sinf(ang);
}

typedef struct {
    float re;
    float im;
    int delay_taps;
} chan_tap_t;

typedef struct {
    float aoa_deg;
    float phase_cal_rad;
    float d_lambda;
    float cfo_hz;
    float amp;
    const chan_tap_t *taps;
    size_t n_taps;
} synth_cfg_t;

/* Synthesize 20 Msps L-STF (160) + L-LTF (160) + 1 data symbol (80) = 400 samples
 * with optional leading/trailing padding. Returns total samples written. */
static size_t synth_ofdm_burst(float *re0, float *im0,
                               float *re1, float *im1,
                               size_t lead_pad, size_t trail_pad,
                               const synth_cfg_t *cfg, prng_t *rng) {
    const size_t pkt_len = 400u;
    const size_t tot = lead_pad + pkt_len + trail_pad;
    float *tx_r = (float *)calloc(pkt_len, sizeof(float));
    float *tx_i = (float *)calloc(pkt_len, sizeof(float));
    assert(tx_r && tx_i);

    /* L-STF (160 samples): 12 active tones scaled by sqrt(52/12) for equal power */
    float f_r[64], f_i[64];
    memset(f_r, 0, sizeof(f_r));
    memset(f_i, 0, sizeof(f_i));
    float stf_scale = sqrtf(52.0f / 12.0f);
    for (int k = -26; k <= 26; k++) {
        if (kStfFreq[k + 26] != 0) {
            int bin = (k < 0) ? (64 + k) : k;
            float val = (float)kStfFreq[k + 26] * stf_scale;
            /* IEEE 802.11 L-STF uses (1 + j)/sqrt(2) * S_k */
            float s = val / sqrtf(2.0f);
            f_r[bin] = s;
            f_i[bin] = s;
        }
    }
    ifft64(f_r, f_i);
    for (size_t n = 0; n < 160u; n++) {
        tx_r[n] = f_r[n & 63u];
        tx_i[n] = f_i[n & 63u];
    }

    /* L-LTF (160 samples): 32 GI2 + 64 LTF1 + 64 LTF2 */
    memset(f_r, 0, sizeof(f_r));
    memset(f_i, 0, sizeof(f_i));
    for (int k = -26; k <= 26; k++) {
        if (k == 0) continue;
        int bin = (k < 0) ? (64 + k) : k;
        f_r[bin] = (float)kLtfFreq[k + 26];
    }
    ifft64(f_r, f_i);
    for (size_t n = 0; n < 32u; n++) {
        tx_r[160u + n] = f_r[32u + n];
        tx_i[160u + n] = f_i[32u + n];
    }
    for (size_t n = 0; n < 64u; n++) {
        tx_r[192u + n] = f_r[n];
        tx_i[192u + n] = f_i[n];
        tx_r[256u + n] = f_r[n];
        tx_i[256u + n] = f_i[n];
    }

    /* 1 data symbol (80 samples): 16 CP + 64 FFT */
    memset(f_r, 0, sizeof(f_r));
    memset(f_i, 0, sizeof(f_i));
    for (int k = -26; k <= 26; k++) {
        if (k == 0) continue;
        int bin = (k < 0) ? (64 + k) : k;
        f_r[bin] = (prng_u32(rng) & 1u) ? 1.0f : -1.0f;
        f_i[bin] = 0.0f;
    }
    ifft64(f_r, f_i);
    for (size_t n = 0; n < 16u; n++) {
        tx_r[320u + n] = f_r[48u + n];
        tx_i[320u + n] = f_i[48u + n];
    }
    for (size_t n = 0; n < 64u; n++) {
        tx_r[336u + n] = f_r[n];
        tx_i[336u + n] = f_i[n];
    }

    /* Normalize to unit RMS power over L-LTF */
    float p_acc = 0.0f;
    for (size_t n = 192u; n < 320u; n++) {
        p_acc += tx_r[n] * tx_r[n] + tx_i[n] * tx_i[n];
    }
    float gain = cfg->amp / sqrtf(p_acc / 128.0f);

    memset(re0, 0, tot * sizeof(float));
    memset(im0, 0, tot * sizeof(float));
    if (re1 && im1) {
        memset(re1, 0, tot * sizeof(float));
        memset(im1, 0, tot * sizeof(float));
    }

    float dphi_true = 2.0f * (float)M_PI * cfg->d_lambda *
                      sinf(cfg->aoa_deg * (float)M_PI / 180.0f) +
                      cfg->phase_cal_rad;
    float c_phi = cosf(dphi_true);
    float s_phi = sinf(dphi_true);
    float w_cfo = 2.0f * (float)M_PI * cfg->cfo_hz / 20e6f;

    for (size_t n = 0; n < pkt_len; n++) {
        float cr = 0.0f, ci = 0.0f;
        for (size_t t = 0; t < cfg->n_taps; t++) {
            int d = cfg->taps[t].delay_taps;
            if ((int)n >= d) {
                float xr = tx_r[n - (size_t)d] * gain;
                float xi = tx_i[n - (size_t)d] * gain;
                cr += xr * cfg->taps[t].re - xi * cfg->taps[t].im;
                ci += xr * cfg->taps[t].im + xi * cfg->taps[t].re;
            }
        }
        float ang = w_cfo * (float)n;
        float ca = cosf(ang), sa = sinf(ang);
        float yr0 = cr * ca - ci * sa;
        float yi0 = cr * sa + ci * ca;

        size_t out_i = lead_pad + n;
        re0[out_i] = yr0;
        im0[out_i] = yi0;
        if (re1 && im1) {
            re1[out_i] = yr0 * c_phi - yi0 * s_phi;
            im1[out_i] = yr0 * s_phi + yi0 * c_phi;
        }
    }

    free(tx_r);
    free(tx_i);
    return tot;
}

static void add_awgn(float *re, float *im, size_t n, float sig_pwr, float snr_db, prng_t *rng) {
    float snr_lin = powf(10.0f, snr_db / 10.0f);
    float noise_var = sig_pwr / snr_lin;
    float sigma = sqrtf(0.5f * noise_var);
    for (size_t i = 0; i < n; i++) {
        float g0, g1;
        prng_gauss2(rng, &g0, &g1);
        re[i] += sigma * g0;
        im[i] += sigma * g1;
    }
}

typedef struct {
    wc_csi_report_t reports[16];
    size_t count;
} cap_t;

static void on_csi(const wc_csi_report_t *rep, void *user) {
    cap_t *c = (cap_t *)user;
    if (c->count < 16u) {
        c->reports[c->count] = *rep;
    }
    c->count++;
}

static void test_aoa_sweep_and_phase_cal(void) {
    printf("[1/7] AoA sweep (-45, 0, +30, +60 deg) & phase calibration...\n");
    const float angles[4] = { -45.0f, 0.0f, 30.0f, 60.0f };
    const chan_tap_t los_tap[1] = { { 1.0f, 0.0f, 0 } };
    prng_t rng = { 0x123456789ABCDEF0ULL };

    wc_csi_ctx_t *ctx = wc_csi_create(20u);
    assert(ctx != NULL);

    float re0[528], im0[528], re1[528], im1[528];
    for (int i = 0; i < 4; i++) {
        synth_cfg_t cfg = {
            .aoa_deg = angles[i],
            .phase_cal_rad = 0.0f,
            .d_lambda = 0.5f,
            .cfo_hz = 25000.0f,
            .amp = 1.0f,
            .taps = los_tap,
            .n_taps = 1u
        };
        size_t n = synth_ofdm_burst(re0, im0, re1, im1, 64u, 64u, &cfg, &rng);
        cap_t cap = { .count = 0u };
        wc_csi_set_array_geom(ctx, 0.5f, 0.0f);
        size_t got = wc_csi_process_cf32(ctx, re0, im0, re1, im1, n,
                                         1000ULL, 5180u, -40.0f, on_csi, &cap);
        assert(got == 1u && cap.count == 1u);
        const wc_csi_report_t *r = &cap.reports[0];
        assert(r->num_chains == 2u);
        assert(r->has_aoa == 1u);
        assert(r->channel_mhz == 5180u);
        assert(fabsf(r->aoa_deg - angles[i]) <= 1.0f);
        assert(r->aoa_confidence > 0.95f);
        printf("      true=%+5.1f deg -> est=%+6.2f deg, conf=%.4f\n",
               angles[i], r->aoa_deg, r->aoa_confidence);
    }

    printf("[2/7] Non-zero phase_cal_rad (1.2 rad cable mismatch)...\n");
    {
        const float cal_rad = 1.2f;
        const float target_aoa = 30.0f;
        synth_cfg_t cfg = {
            .aoa_deg = target_aoa,
            .phase_cal_rad = cal_rad,
            .d_lambda = 0.5f,
            .cfo_hz = -18000.0f,
            .amp = 1.0f,
            .taps = los_tap,
            .n_taps = 1u
        };
        size_t n = synth_ofdm_burst(re0, im0, re1, im1, 64u, 64u, &cfg, &rng);
        cap_t cap = { .count = 0u };
        wc_csi_set_array_geom(ctx, 0.5f, cal_rad);
        size_t got = wc_csi_process_cf32(ctx, re0, im0, re1, im1, n,
                                         2000ULL, 5200u, -40.0f, on_csi, &cap);
        assert(got == 1u && cap.count == 1u);
        const wc_csi_report_t *r = &cap.reports[0];
        assert(r->has_aoa == 1u);
        assert(fabsf(r->aoa_deg - target_aoa) <= 1.0f);
        assert(r->aoa_confidence > 0.95f);
        printf("      phase_cal=%.2f rad, true=%+.1f deg -> est=%+.2f deg, dphi=%+.3f rad\n",
               cal_rad, target_aoa, r->aoa_deg, r->inter_chain_phase_rad);
    }

    wc_csi_destroy(ctx);
}

static void test_los_vs_multipath(void) {
    printf("[3/7] LoS vs 150 ns two-path multipath PDP metrics...\n");
    prng_t rng = { 0xCAFEBABE12345678ULL };
    wc_csi_ctx_t *ctx = wc_csi_create(20u);
    assert(ctx != NULL);

    float re0[528], im0[528], re1[528], im1[528];

    /* Case A: Pure LoS */
    const chan_tap_t los_tap[1] = { { 1.0f, 0.0f, 0 } };
    synth_cfg_t cfg_los = {
        .aoa_deg = 15.0f, .phase_cal_rad = 0.0f, .d_lambda = 0.5f,
        .cfo_hz = 10000.0f, .amp = 1.0f, .taps = los_tap, .n_taps = 1u
    };
    size_t n = synth_ofdm_burst(re0, im0, re1, im1, 64u, 64u, &cfg_los, &rng);
    cap_t cap_los = { .count = 0u };
    assert(wc_csi_process_cf32(ctx, re0, im0, re1, im1, n, 0ULL, 5180u, -40.0f,
                               on_csi, &cap_los) == 1u);
    const wc_csi_report_t *rl = &cap_los.reports[0];
    assert(rl->k_factor_db > 10.0f);
    assert(rl->rms_delay_ns < 20.0f);
    assert(rl->is_los == 1u);
    printf("      LoS: K=%.1f dB, rms_delay=%.1f ns, direct=%.1f ns, is_los=%u\n",
           rl->k_factor_db, rl->rms_delay_ns, rl->direct_path_ns, rl->is_los);

    /* Case B: Two-path [0 ns: 1.0, 150 ns (3 taps): 0.65] */
    const chan_tap_t mp_taps[2] = { { 1.0f, 0.0f, 0 }, { 0.65f, 0.0f, 3 } };
    synth_cfg_t cfg_mp = {
        .aoa_deg = 15.0f, .phase_cal_rad = 0.0f, .d_lambda = 0.5f,
        .cfo_hz = 10000.0f, .amp = 1.0f, .taps = mp_taps, .n_taps = 2u
    };
    n = synth_ofdm_burst(re0, im0, re1, im1, 64u, 64u, &cfg_mp, &rng);
    cap_t cap_mp = { .count = 0u };
    assert(wc_csi_process_cf32(ctx, re0, im0, re1, im1, n, 0ULL, 5180u, -40.0f,
                               on_csi, &cap_mp) == 1u);
    const wc_csi_report_t *rm = &cap_mp.reports[0];

    /* Verify secondary peak at +3 taps (150 ns) after PDP peak */
    uint32_t pk = 0u;
    for (uint32_t k = 1u; k < WC_CSI_PDP_LEN; k++) {
        if (rm->pdp[k] > rm->pdp[pk]) pk = k;
    }
    uint32_t sec_idx = (pk + 3u) & (WC_CSI_PDP_LEN - 1u);
    assert(fabsf(rm->pdp[pk] - 1.0f) < 1e-5f);
    assert(rm->pdp[sec_idx] > 0.30f);
    assert(rm->k_factor_db < rl->k_factor_db);
    assert(rm->rms_delay_ns >= 40.0f);
    assert(rm->is_los == 0u);
    printf("      2-path 150 ns: pk=%u (%.2f), +150ns[%u]=%.3f, K=%.1f dB, rms_delay=%.1f ns, is_los=%u\n",
           pk, rm->pdp[pk], sec_idx, rm->pdp[sec_idx], rm->k_factor_db, rm->rms_delay_ns, rm->is_los);

    wc_csi_destroy(ctx);
}

static void test_awgn_and_siso(void) {
    printf("[4/7] AWGN robustness (SNR ~15 dB)...\n");
    const chan_tap_t los_tap[1] = { { 1.0f, 0.0f, 0 } };
    prng_t rng = { 0xDEADBEEF00004242ULL };
    wc_csi_ctx_t *ctx = wc_csi_create(20u);
    assert(ctx != NULL);

    float re0[528], im0[528], re1[528], im1[528];
    synth_cfg_t cfg = {
        .aoa_deg = -25.0f, .phase_cal_rad = 0.0f, .d_lambda = 0.5f,
        .cfo_hz = 12000.0f, .amp = 1.0f, .taps = los_tap, .n_taps = 1u
    };
    size_t n = synth_ofdm_burst(re0, im0, re1, im1, 64u, 64u, &cfg, &rng);
    add_awgn(re0, im0, n, 1.0f, 15.0f, &rng);
    add_awgn(re1, im1, n, 1.0f, 15.0f, &rng);

    cap_t cap = { .count = 0u };
    size_t got = wc_csi_process_cf32(ctx, re0, im0, re1, im1, n, 0ULL, 5220u, -40.0f,
                                     on_csi, &cap);
    assert(got == 1u && cap.count == 1u);
    const wc_csi_report_t *r = &cap.reports[0];
    assert(r->has_aoa == 1u);
    assert(fabsf(r->aoa_deg - (-25.0f)) <= 3.0f);
    assert(r->snr_db > 10.0f && r->snr_db < 22.0f);
    assert(r->is_los == 1u);
    assert(r->rms_delay_ns < 20.0f);
    printf("      SNR_est=%.1f dB, AoA=%+.2f deg (err=%.2f deg), conf=%.3f\n",
           r->snr_db, r->aoa_deg, fabsf(r->aoa_deg + 25.0f), r->aoa_confidence);

    printf("[5/7] 1x1 single-chain extraction...\n");
    n = synth_ofdm_burst(re0, im0, NULL, NULL, 64u, 64u, &cfg, &rng);
    cap.count = 0u;
    got = wc_csi_process_cf32(ctx, re0, im0, NULL, NULL, n, 5000ULL, 5240u, -40.0f,
                              on_csi, &cap);
    assert(got == 1u && cap.count == 1u);
    r = &cap.reports[0];
    assert(r->num_chains == 1u);
    assert(r->has_aoa == 0u);
    assert(r->aoa_deg == 0.0f && r->aoa_confidence == 0.0f);
    assert(r->is_los == 1u);
    float h0_energy = 0.0f, h1_energy = 0.0f;
    for (size_t t = 0; t < WC_CSI_N_TONES; t++) {
        h0_energy += r->h0_re[t] * r->h0_re[t] + r->h0_im[t] * r->h0_im[t];
        h1_energy += r->h1_re[t] * r->h1_re[t] + r->h1_im[t] * r->h1_im[t];
    }
    assert(h0_energy > 1.0f);
    assert(h1_energy == 0.0f);
    printf("      1x1 ok: H0_energy=%.2f, has_aoa=%u, ts_us=%llu\n",
           h0_energy, r->has_aoa, (unsigned long long)r->ts_us);

    wc_csi_destroy(ctx);
}

/* Upsample 20 Msps -> 80 Msps (M=4) via zero-stuff + Blackman-sinc anti-imaging LPF
 * and frequency-shift to offset_mhz (+10 or -30 MHz). */
static void upsample_and_shift_4x(const float *in_r, const float *in_i, size_t n20,
                                  float offset_mhz, float *out_r, float *out_i) {
    const int L = 33;
    const int mid = 16;
    float lpf[33];
    float sum = 0.0f;
    float fc = 0.25f * 0.90f;
    for (int l = 0; l < L; l++) {
        float x = (float)(l - mid);
        float sinc = (fabsf(x) < 1e-6f) ? (2.0f * fc) : (sinf(2.0f * (float)M_PI * fc * x) / ((float)M_PI * x));
        float w = 0.42f - 0.5f * cosf(2.0f * (float)M_PI * (float)l / (float)(L - 1))
                        + 0.08f * cosf(4.0f * (float)M_PI * (float)l / (float)(L - 1));
        lpf[l] = sinc * w;
        sum += lpf[l];
    }
    for (int l = 0; l < L; l++) lpf[l] *= (4.0f / sum);

    size_t n80 = n20 * 4u;
    float *up_r = (float *)calloc(n80, sizeof(float));
    float *up_i = (float *)calloc(n80, sizeof(float));
    assert(up_r && up_i);
    for (size_t k = 0; k < n20; k++) {
        up_r[k * 4u] = in_r[k];
        up_i[k * 4u] = in_i[k];
    }

    float w_shift = 2.0f * (float)M_PI * (offset_mhz / 80.0f);
    for (size_t n = 0; n < n80; n++) {
        float ar = 0.0f, ai = 0.0f;
        for (int l = 0; l < L; l++) {
            int idx = (int)n - l + mid;
            if (idx >= 0 && (size_t)idx < n80) {
                ar += up_r[idx] * lpf[l];
                ai += up_i[idx] * lpf[l];
            }
        }
        float ang = w_shift * (float)n;
        float cs = cosf(ang), sn = sinf(ang);
        out_r[n] += ar * cs - ai * sn;
        out_i[n] += ar * sn + ai * cs;
    }

    free(up_r);
    free(up_i);
}

static uint32_t pack_dense14(float iv_f, float qv_f, int invert_q) {
    int32_t iv = (int32_t)lrintf(iv_f);
    int32_t qv = (int32_t)lrintf(invert_q ? -qv_f : qv_f);
    if (iv > 8191) iv = 8191;
    if (iv < -8192) iv = -8192;
    if (qv > 8191) qv = 8191;
    if (qv < -8192) qv = -8192;
    uint32_t iu = (uint32_t)iv & 0x3fffu;
    uint32_t qu = (uint32_t)qv & 0x3fffu;
    return (iu << 16) | qu;
}

static void test_wideband_dense14_80msps(void) {
    printf("[6/7] 80 Msps wideband DenseRaw14 2-ch (+10 MHz & -30 MHz)...\n");
    const size_t n20 = 640u;
    const size_t n80 = n20 * 4u;
    const chan_tap_t los_tap[1] = { { 1.0f, 0.0f, 0 } };
    prng_t rng = { 0x9988776655443322ULL };

    float *b0r = (float *)calloc(n20, sizeof(float));
    float *b0i = (float *)calloc(n20, sizeof(float));
    float *b1r = (float *)calloc(n20, sizeof(float));
    float *b1i = (float *)calloc(n20, sizeof(float));
    float *w0r = (float *)calloc(n80, sizeof(float));
    float *w0i = (float *)calloc(n80, sizeof(float));
    float *w1r = (float *)calloc(n80, sizeof(float));
    float *w1i = (float *)calloc(n80, sizeof(float));
    uint32_t *interleaved = (uint32_t *)calloc(n80 * 2u, sizeof(uint32_t));
    assert(b0r && b0i && b1r && b1i && w0r && w0i && w1r && w1i && interleaved);

    /* Packet A at +10 MHz (5210 + 10 = 5220 MHz), AoA = -30 deg */
    synth_cfg_t cfgA = {
        .aoa_deg = -30.0f, .phase_cal_rad = 0.0f, .d_lambda = 0.5f,
        .cfo_hz = 15000.0f, .amp = 1000.0f, .taps = los_tap, .n_taps = 1u
    };
    synth_ofdm_burst(b0r, b0i, b1r, b1i, 80u, 160u, &cfgA, &rng);
    upsample_and_shift_4x(b0r, b0i, n20, +10.0f, w0r, w0i);
    upsample_and_shift_4x(b1r, b1i, n20, +10.0f, w1r, w1i);

    /* Packet B at -30 MHz (5210 - 30 = 5180 MHz), AoA = +45 deg */
    synth_cfg_t cfgB = {
        .aoa_deg = 45.0f, .phase_cal_rad = 0.0f, .d_lambda = 0.5f,
        .cfo_hz = -20000.0f, .amp = 1000.0f, .taps = los_tap, .n_taps = 1u
    };
    synth_ofdm_burst(b0r, b0i, b1r, b1i, 120u, 120u, &cfgB, &rng);
    upsample_and_shift_4x(b0r, b0i, n20, -30.0f, w0r, w0i);
    upsample_and_shift_4x(b1r, b1i, n20, -30.0f, w1r, w1i);

    /* Add hardware-style DC offsets and pack interleaved with invert_q = 1 */
    const float mi0 = 120.0f, mq0 = -85.0f, mi1 = -40.0f, mq1 = 95.0f;
    for (size_t k = 0; k < n80; k++) {
        interleaved[2u * k + 0u] = pack_dense14(w0r[k] + mi0, w0i[k] + mq0, 1);
        interleaved[2u * k + 1u] = pack_dense14(w1r[k] + mi1, w1i[k] + mq1, 1);
    }

    wc_csi_ctx_t *ctx = wc_csi_create(80u);
    assert(ctx != NULL);
    cap_t cap = { .count = 0u };
    /* note: invert_q = 1 negates (qv - mean_q), so pass -mq0/-mq1 for negated hardware DC */
    size_t got = wc_csi_process_dense14(ctx,
                                        interleaved, interleaved + 1,
                                        n80, 2u,
                                        mi0, -mq0, mi1, -mq1,
                                        1, 10000ULL, 5210u, -90.0f,
                                        on_csi, &cap);
    assert(got == 2u && cap.count == 2u);

    int saw_5220 = 0, saw_5180 = 0;
    for (size_t i = 0; i < cap.count; i++) {
        const wc_csi_report_t *r = &cap.reports[i];
        assert(r->num_chains == 2u && r->has_aoa == 1u);
        assert(r->is_los == 1u);
        assert(r->aoa_confidence > 0.95f);
        if (r->channel_mhz == 5220u) {
            saw_5220 = 1;
            assert(fabsf(r->aoa_deg - (-30.0f)) <= 1.0f);
            printf("      ch 5220 (+10M): AoA=%+.2f deg (expected -30.0), conf=%.4f\n",
                   r->aoa_deg, r->aoa_confidence);
        } else if (r->channel_mhz == 5180u) {
            saw_5180 = 1;
            assert(fabsf(r->aoa_deg - 45.0f) <= 1.0f);
            printf("      ch 5180 (-30M): AoA=%+.2f deg (expected +45.0), conf=%.4f\n",
                   r->aoa_deg, r->aoa_confidence);
        }
    }
    assert(saw_5220 && saw_5180);

    wc_csi_destroy(ctx);
    free(b0r); free(b0i); free(b1r); free(b1i);
    free(w0r); free(w0i); free(w1r); free(w1i);
    free(interleaved);
}

static void test_api_guards(void) {
    printf("[7/7] Unsupported rate & NULL-pointer API guards...\n");
    assert(wc_csi_create(0u) == NULL);
    assert(wc_csi_create(10u) == NULL);
    assert(wc_csi_create(320u) == NULL);
    wc_csi_set_array_geom(NULL, 0.5f, 0.0f);
    wc_csi_destroy(NULL);

    wc_csi_ctx_t *ctx40 = wc_csi_create(40u);
    wc_csi_ctx_t *ctx160 = wc_csi_create(160u);
    assert(ctx40 != NULL && ctx160 != NULL);

    float buf[64] = { 0 };
    uint32_t wbuf[64] = { 0 };
    assert(wc_csi_process_cf32(NULL, buf, buf, NULL, NULL, 64u, 0ULL, 5180u, 0.0f, NULL, NULL) == 0u);
    assert(wc_csi_process_cf32(ctx40, NULL, buf, NULL, NULL, 64u, 0ULL, 5180u, 0.0f, NULL, NULL) == 0u);
    assert(wc_csi_process_cf32(ctx40, buf, NULL, NULL, NULL, 64u, 0ULL, 5180u, 0.0f, NULL, NULL) == 0u);
    assert(wc_csi_process_cf32(ctx40, buf, buf, NULL, NULL, 64u, 0ULL, 5180u, 0.0f, NULL, NULL) == 0u);
    assert(wc_csi_process_dense14(NULL, wbuf, NULL, 64u, 1u, 0, 0, 0, 0, 0, 0ULL, 5180u, 0.0f, NULL, NULL) == 0u);
    assert(wc_csi_process_dense14(ctx160, NULL, NULL, 64u, 1u, 0, 0, 0, 0, 0, 0ULL, 5180u, 0.0f, NULL, NULL) == 0u);
    assert(wc_csi_process_dense14(ctx160, wbuf, NULL, 64u, 0u, 0, 0, 0, 0, 0, 0ULL, 5180u, 0.0f, NULL, NULL) == 0u);

    wc_csi_destroy(ctx40);
    wc_csi_destroy(ctx160);
    printf("      All API guard assertions passed.\n");
}

int main(void) {
    test_aoa_sweep_and_phase_cal();
    test_los_vs_multipath();
    test_awgn_and_siso();
    test_wideband_dense14_80msps();
    test_api_guards();
    printf("ALL wc_csi_extract TESTS PASSED.\n");
    return 0;
}
