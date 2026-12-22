/* SPDX-License-Identifier: MIT
 * Unit test for wc_ofdm_demod: synthesizes standards-compliant IEEE 802.11a/g
 * beacons on multiple 20 MHz primaries simultaneously inside 160 Msps and
 * 320 Msps wideband streams with CFO and AWGN, then verifies 100% decode.
 */
#include "wc_ofdm_demod.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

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

static const int8_t kPilotPol[127] = {
     1, 1, 1, 1,-1,-1,-1, 1,-1,-1,-1,-1, 1, 1,-1, 1,
    -1,-1, 1, 1,-1, 1, 1,-1, 1, 1, 1, 1, 1, 1,-1, 1,
     1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1, 1,-1,-1,-1, 1,
    -1, 1,-1,-1, 1,-1,-1, 1, 1, 1, 1, 1,-1,-1, 1, 1,
    -1,-1, 1,-1, 1,-1, 1, 1,-1,-1,-1, 1, 1,-1,-1,-1,
    -1, 1,-1,-1, 1,-1, 1, 1, 1, 1,-1, 1,-1, 1,-1, 1,
    -1,-1,-1,-1,-1, 1,-1, 1, 1,-1, 1,-1, 1, 1, 1,-1,
    -1, 1,-1,-1,-1, 1, 1, 1,-1,-1,-1,-1,-1,-1,-1
};

static const uint8_t kDataBins[48] = {
    38, 39, 40, 41, 42,
    44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56,
    58, 59, 60, 61, 62, 63,
     1,  2,  3,  4,  5,  6,
     8,  9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20,
    22, 23, 24, 25, 26
};
static const uint8_t kPilotBins[4] = { 43, 57, 7, 21 };
static const float kPilotBase[4] = { 1.0f, 1.0f, 1.0f, -1.0f };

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

static uint8_t par7(uint32_t v) { v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return (uint8_t)(v & 1u); }

static void conv_encode(const uint8_t *in, int n_in, int num, int den, uint8_t *out, int *n_out) {
    uint32_t st = 0;
    int o = 0;
    for (int i = 0; i < n_in; i++) {
        uint32_t reg = (st << 1) | (in[i] & 1u);
        uint8_t c0 = par7(reg & 0x6du);
        uint8_t c1 = par7(reg & 0x4fu);
        st = reg & 0x3fu;
        if (num == 1 && den == 2) {
            out[o++] = c0; out[o++] = c1;
        } else if (num == 2 && den == 3) {
            out[o++] = c0;
            if ((i & 1) == 0) out[o++] = c1;
        } else {
            int ph = i % 3;
            if (ph == 0) { out[o++] = c0; out[o++] = c1; }
            else if (ph == 1) { out[o++] = c0; }
            else { out[o++] = c1; }
        }
    }
    *n_out = o;
}

static void interleave(const uint8_t *in, int n_cbps, int n_bpsc, uint8_t *out) {
    int s = (n_bpsc > 2) ? (n_bpsc / 2) : 1;
    for (int k = 0; k < n_cbps; k++) {
        int i = (n_cbps / 16) * (k % 16) + (k / 16);
        int j = s * (i / s) + ((i + n_cbps - (16 * i) / n_cbps) % s);
        out[j] = in[k];
    }
}

static void map_symbol(const uint8_t *bits, int n_bpsc, float *re, float *im) {
    static const float kQam16[4] = { -3.0f, -1.0f, 3.0f, 1.0f };
    static const float kQam64[8] = { -7.0f, -5.0f, -1.0f, -3.0f, 7.0f, 5.0f, 1.0f, 3.0f };
    if (n_bpsc == 1) {
        for (int k = 0; k < 48; k++) { re[k] = bits[k] ? 1.0f : -1.0f; im[k] = 0.0f; }
    } else if (n_bpsc == 2) {
        float sc = 1.0f / sqrtf(2.0f);
        for (int k = 0; k < 48; k++) {
            re[k] = (bits[2 * k] ? 1.0f : -1.0f) * sc;
            im[k] = (bits[2 * k + 1] ? 1.0f : -1.0f) * sc;
        }
    } else if (n_bpsc == 4) {
        float sc = 1.0f / sqrtf(10.0f);
        for (int k = 0; k < 48; k++) {
            int bi = (bits[4 * k] << 1) | bits[4 * k + 1];
            int bq = (bits[4 * k + 2] << 1) | bits[4 * k + 3];
            re[k] = kQam16[bi] * sc;
            im[k] = kQam16[bq] * sc;
        }
    } else {
        float sc = 1.0f / sqrtf(42.0f);
        for (int k = 0; k < 48; k++) {
            int bi = (bits[6 * k] << 2) | (bits[6 * k + 1] << 1) | bits[6 * k + 2];
            int bq = (bits[6 * k + 3] << 2) | (bits[6 * k + 4] << 1) | bits[6 * k + 5];
            re[k] = kQam64[bi] * sc;
            im[k] = kQam64[bq] * sc;
        }
    }
}

static size_t build_beacon_mpdu(uint8_t *buf, const char *ssid, uint8_t bssid_last) {
    size_t n = 0;
    /* Frame Control: Beacon (0x0080) */
    buf[n++] = 0x80; buf[n++] = 0x00;
    buf[n++] = 0x00; buf[n++] = 0x00; /* Duration */
    /* DA = broadcast */
    for (int i = 0; i < 6; i++) buf[n++] = 0xff;
    /* SA & BSSID */
    uint8_t mac[6] = { 0x02, 0x57, 0x43, 0x00, 0x01, bssid_last };
    memcpy(buf + n, mac, 6); n += 6;
    memcpy(buf + n, mac, 6); n += 6;
    buf[n++] = 0x10; buf[n++] = 0x00; /* Seq ctrl */
    /* Fixed params: 8B timestamp + 2B beacon int + 2B capab */
    memset(buf + n, 0, 8); n += 8;
    buf[n++] = 0x64; buf[n++] = 0x00;
    buf[n++] = 0x01; buf[n++] = 0x04;
    /* SSID IE (tag 0) */
    size_t slen = strlen(ssid);
    buf[n++] = 0x00; buf[n++] = (uint8_t)slen;
    memcpy(buf + n, ssid, slen); n += slen;
    /* Supported Rates IE (tag 1) */
    buf[n++] = 0x01; buf[n++] = 0x04;
    buf[n++] = 0x8c; buf[n++] = 0x12; buf[n++] = 0x98; buf[n++] = 0x24;
    /* FCS */
    uint32_t crc = wc_ofdm_crc32(buf, n);
    buf[n++] = (uint8_t)(crc & 0xffu);
    buf[n++] = (uint8_t)((crc >> 8) & 0xffu);
    buf[n++] = (uint8_t)((crc >> 16) & 0xffu);
    buf[n++] = (uint8_t)((crc >> 24) & 0xffu);
    return n;
}

static size_t synth_ofdm_20m(const uint8_t *mpdu, size_t mpdu_len,
                             uint8_t rcode, int n_bpsc, int cnum, int cden,
                             int n_cbps, int n_dbps,
                             float *out_r, float *out_i) {
    size_t pos = 0;
    float fr[64], fi[64];

    /* 1. L-STF (160 samples = 2.5 x 64) */
    memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
    float stf_sc = sqrtf(13.0f / 6.0f);
    for (int k = -26; k <= 26; k++) {
        int bin = (k < 0) ? (64 + k) : k;
        fr[bin] = (float)kStfFreq[k + 26] * stf_sc;
        fi[bin] = (float)kStfFreq[k + 26] * stf_sc;
    }
    ifft64(fr, fi);
    for (int i = 0; i < 160; i++) { out_r[pos] = fr[i & 63]; out_i[pos] = fi[i & 63]; pos++; }

    /* 2. L-LTF (32-sample CP + 2 x 64 = 160 samples) */
    memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
    for (int k = -26; k <= 26; k++) {
        int bin = (k < 0) ? (64 + k) : k;
        fr[bin] = (float)kLtfFreq[k + 26];
    }
    ifft64(fr, fi);
    for (int i = 32; i < 64; i++) { out_r[pos] = fr[i]; out_i[pos] = fi[i]; pos++; }
    for (int i = 0; i < 128; i++) { out_r[pos] = fr[i & 63]; out_i[pos] = fi[i & 63]; pos++; }

    /* 3. L-SIG (80 samples) */
    uint8_t sig_in[24] = {0}, sig_enc[48], sig_int[48];
    sig_in[0] = (rcode >> 3) & 1; sig_in[1] = (rcode >> 2) & 1;
    sig_in[2] = (rcode >> 1) & 1; sig_in[3] = rcode & 1;
    for (int b = 0; b < 12; b++) sig_in[5 + b] = (uint8_t)((mpdu_len >> b) & 1u);
    uint8_t p = 0; for (int b = 0; b < 17; b++) p ^= sig_in[b];
    sig_in[17] = p;
    int nenc = 0;
    conv_encode(sig_in, 24, 1, 2, sig_enc, &nenc);
    interleave(sig_enc, 48, 1, sig_int);

    float dr[48], di[48];
    map_symbol(sig_int, 1, dr, di);
    memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
    for (int k = 0; k < 48; k++) { fr[kDataBins[k]] = dr[k]; fi[kDataBins[k]] = di[k]; }
    for (int q = 0; q < 4; q++) fr[kPilotBins[q]] = kPilotBase[q] * (float)kPilotPol[0];
    ifft64(fr, fi);
    for (int i = 48; i < 64; i++) { out_r[pos] = fr[i]; out_i[pos] = fi[i]; pos++; }
    for (int i = 0; i < 64; i++) { out_r[pos] = fr[i]; out_i[pos] = fi[i]; pos++; }

    /* 4. Data symbols */
    int n_sym = (int)((16u + 8u * mpdu_len + 6u + (size_t)n_dbps - 1u) / (size_t)n_dbps);
    int n_data_bits = n_sym * n_dbps;
    uint8_t *dbits = (uint8_t *)calloc((size_t)n_data_bits, 1);
    for (size_t bi = 0; bi < mpdu_len; bi++) {
        for (int b = 0; b < 8; b++) dbits[16u + bi * 8u + (size_t)b] = (mpdu[bi] >> b) & 1u;
    }
    /* Scramble with seed 0x5d; keep 6 tail bits 0 after scrambling */
    uint32_t sc = 0x5du;
    int tail_pos = 16 + 8 * (int)mpdu_len;
    for (int i = 0; i < n_data_bits; i++) {
        uint32_t fb = ((sc >> 6) ^ (sc >> 3)) & 1u;
        sc = ((sc << 1) | fb) & 0x7fu;
        if (i >= tail_pos && i < tail_pos + 6) dbits[i] = 0;
        else dbits[i] ^= (uint8_t)fb;
    }
    uint8_t *enc = (uint8_t *)malloc((size_t)n_sym * (size_t)n_cbps + 64u);
    conv_encode(dbits, n_data_bits, cnum, cden, enc, &nenc);
    for (int s = 0; s < n_sym; s++) {
        uint8_t sym_int[288];
        interleave(enc + s * n_cbps, n_cbps, n_bpsc, sym_int);
        map_symbol(sym_int, n_bpsc, dr, di);
        memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
        for (int k = 0; k < 48; k++) { fr[kDataBins[k]] = dr[k]; fi[kDataBins[k]] = di[k]; }
        float pol = (float)kPilotPol[(s + 1) % 127];
        for (int q = 0; q < 4; q++) fr[kPilotBins[q]] = kPilotBase[q] * pol;
        ifft64(fr, fi);
        for (int i = 48; i < 64; i++) { out_r[pos] = fr[i]; out_i[pos] = fi[i]; pos++; }
        for (int i = 0; i < 64; i++) { out_r[pos] = fr[i]; out_i[pos] = fi[i]; pos++; }
    }
    free(dbits);
    free(enc);
    return pos;
}

/* Upsample 20 Msps -> M*20 Msps by zero-stuff + windowed-sinc interpolation, then frequency-shift */
static void mix_into_wideband(const float *s20_r, const float *s20_i, size_t n20,
                              float *wb_r, float *wb_i, size_t n_wb,
                              uint32_t M, float freq_offset_mhz, float cfo_hz, float amp, size_t start_20) {
    /* Simple sinc interpolation with radius 8 at 20 Msps */
    float fs = (float)M * 20e6f;
    float w = 2.0f * (float)M_PI * (freq_offset_mhz * 1e6f + cfo_hz) / fs;
    for (size_t n = 0; n < n20 * M; n++) {
        size_t dst = start_20 * M + n;
        if (dst >= n_wb) break;
        float t = (float)n / (float)M;
        int center = (int)floorf(t);
        float vr = 0.0f, vi = 0.0f;
        for (int k = center - 8; k <= center + 8; k++) {
            if (k < 0 || (size_t)k >= n20) continue;
            float x = t - (float)k;
            float sinc = (fabsf(x) < 1e-6f) ? 1.0f : (sinf((float)M_PI * x) / ((float)M_PI * x));
            float win = 0.5f + 0.5f * cosf((float)M_PI * x / 8.5f);
            float h = sinc * win;
            vr += s20_r[k] * h;
            vi += s20_i[k] * h;
        }
        float ang = w * (float)dst;
        float cs = cosf(ang), sn = sinf(ang);
        wb_r[dst] += amp * (vr * cs - vi * sn);
        wb_i[dst] += amp * (vr * sn + vi * cs);
    }
}

typedef struct {
    int count;
    uint16_t ch[16];
    uint8_t rate[16];
    uint16_t len[16];
    char ssid[16][33];
} rx_log_t;

static void on_frame(const wc_ofdm_frame_t *f, void *user) {
    rx_log_t *log = (rx_log_t *)user;
    if (log->count >= 16) return;
    int idx = log->count++;
    log->ch[idx] = f->channel_mhz;
    log->rate[idx] = f->rate_500kbps;
    log->len[idx] = f->mpdu_len;
    /* Extract SSID IE (offset 36 in standard beacon: 24B MAC + 12B fixed) */
    if (f->mpdu_len > 38 && f->mpdu[36] == 0) {
        uint8_t slen = f->mpdu[37];
        if (slen > 32) slen = 32;
        memcpy(log->ssid[idx], f->mpdu + 38, slen);
        log->ssid[idx][slen] = '\0';
    }
    /* Also verify Radiotap builder */
    uint8_t rt[2400];
    size_t rt_len = wc_ofdm_build_radiotap(f, rt, sizeof(rt));
    assert(rt_len == 18u + f->mpdu_len);
    printf("  DECODED ch=%u MHz rate=%.1f Mbps rssi=%d dBm len=%u SSID=\"%s\"\n",
           f->channel_mhz, f->rate_500kbps * 0.5f, f->rssi_dbm, f->mpdu_len, log->ssid[idx]);
}

static void run_wideband_test(uint32_t rate_msps, uint16_t center_mhz,
                              const float *offsets, const char **ssids,
                              const uint8_t *rcodes, const int *nbpsc,
                              const int *cnum, const int *cden,
                              const int *ncbps, const int *ndbps,
                              int n_beacons) {
    uint32_t M = rate_msps / 20u;
    size_t n20_total = 4000;
    size_t n_wb = n20_total * M;
    float *wb_r = (float *)calloc(n_wb, sizeof(float));
    float *wb_i = (float *)calloc(n_wb, sizeof(float));
    float *s20_r = (float *)malloc(4000 * sizeof(float));
    float *s20_i = (float *)malloc(4000 * sizeof(float));

    printf("\n=== Testing %u Msps (%u x 20 MHz) simultaneous multi-primary beacons (LO=%u MHz) ===\n",
           rate_msps, M, center_mhz);
    for (int b = 0; b < n_beacons; b++) {
        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, ssids[b], (uint8_t)(0x10 + b));
        size_t ns = synth_ofdm_20m(mpdu, mlen, rcodes[b], nbpsc[b], cnum[b], cden[b],
                                   ncbps[b], ndbps[b], s20_r, s20_i);
        mix_into_wideband(s20_r, s20_i, ns, wb_r, wb_i, n_wb, M, offsets[b],
                          12000.0f - b * 5000.0f, 1000.0f, 200u + (size_t)b * 40u);
    }
    /* Add light AWGN */
    srand(42);
    for (size_t i = 0; i < n_wb; i++) {
        wb_r[i] += ((float)rand() / (float)RAND_MAX - 0.5f) * 8.0f;
        wb_i[i] += ((float)rand() / (float)RAND_MAX - 0.5f) * 8.0f;
    }

    wc_ofdm_ctx_t *ctx = wc_ofdm_create(rate_msps);
    assert(ctx != NULL);
    rx_log_t log = {0};

    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    size_t got = wc_ofdm_process_cf32(ctx, wb_r, wb_i, n_wb, 1000000ULL, center_mhz, -95.0f, on_frame, &log);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ms = (t1.tv_sec - t0.tv_sec) * 1e3 + (t1.tv_nsec - t0.tv_nsec) * 1e-6;
    printf("  Result: %zu/%d simultaneous beacons decoded in %.2f ms (%.1f Msps throughput)\n",
           got, n_beacons, ms, ((double)n_wb / 1e6) / (ms / 1e3));

    assert((int)got == n_beacons);
    for (int b = 0; b < n_beacons; b++) {
        uint16_t want_ch = (uint16_t)((int)center_mhz + (int)offsets[b]);
        int found = 0;
        for (int j = 0; j < log.count; j++) {
            if (log.ch[j] == want_ch && strcmp(log.ssid[j], ssids[b]) == 0) {
                found = 1;
                break;
            }
        }
        assert(found && "Expected beacon not decoded on target 20 MHz primary!");
    }

    wc_ofdm_destroy(ctx);
    free(wb_r); free(wb_i); free(s20_r); free(s20_i);
}

static uint32_t lcg_next(uint32_t *st) {
    *st = (*st) * 1664525u + 1013904223u;
    return *st;
}

static float rand_uniform(uint32_t *st) {
    return (float)(lcg_next(st) >> 8) / 16777216.0f;
}

static void add_awgn(float *re, float *im, size_t n, float sigma_comp, uint32_t *rng) {
    for (size_t i = 0; i < n; i++) {
        float u1 = rand_uniform(rng);
        if (u1 < 1e-7f) u1 = 1e-7f;
        float u2 = rand_uniform(rng);
        float r = sqrtf(-2.0f * logf(u1)) * sigma_comp;
        float th = 2.0f * (float)M_PI * u2;
        re[i] += r * cosf(th);
        im[i] += r * sinf(th);
    }
}

static void apply_fir3(const float *in_r, const float *in_i,
                       float *out_r, float *out_i, size_t n,
                       const float h[3]) {
    for (size_t i = 0; i < n; i++) {
        float ar = 0.0f, ai = 0.0f;
        for (int t = 0; t < 3; t++) {
            if (i >= (size_t)t) {
                ar += h[t] * in_r[i - (size_t)t];
                ai += h[t] * in_i[i - (size_t)t];
            }
        }
        out_r[i] = ar;
        out_i[i] = ai;
    }
}

static void apply_cfo(float *re, float *im, size_t n, float cfo_hz, float fs_hz, float phase0) {
    float w = 2.0f * (float)M_PI * cfo_hz / fs_hz;
    for (size_t i = 0; i < n; i++) {
        float a = phase0 + w * (float)i;
        float cs = cosf(a), sn = sinf(a);
        float xr = re[i], xi = im[i];
        re[i] = xr * cs - xi * sn;
        im[i] = xr * sn + xi * cs;
    }
}

static void run_mimo_2rx_tests(void) {
    printf("\n=== Testing 2x2 MIMO L-LTF MRC (notches, +3dB AWGN, fallbacks, DSSS dedup) ===\n");

    /* 1. Complementary frequency-selective fading notch test:
     *    h0 = [1, 0, -0.98], h1 = [1, 0, +0.98] -> both SISO chains 0%, 2-RX MRC 100% */
    {
        const size_t n20 = 4000u;
        const size_t pad0 = 400u;
        float *clean_r = (float *)calloc(n20, sizeof(float));
        float *clean_i = (float *)calloc(n20, sizeof(float));
        float *c0_r = (float *)calloc(n20, sizeof(float));
        float *c0_i = (float *)calloc(n20, sizeof(float));
        float *c1_r = (float *)calloc(n20, sizeof(float));
        float *c1_i = (float *)calloc(n20, sizeof(float));
        assert(clean_r && clean_i && c0_r && c0_i && c1_r && c1_i);

        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, "WC-MIMO-NOTCH-54M", 0x41);
        /* 54 Mbps (64-QAM, R=3/4) so deep spectral notch causes 100% SISO failure */
        size_t ns = synth_ofdm_20m(mpdu, mlen, 0x03, 6, 3, 4, 288, 216, clean_r + pad0, clean_i + pad0);
        assert(pad0 + ns < n20);
        for (size_t i = 0; i < n20; i++) { clean_r[i] *= 1000.0f; clean_i[i] *= 1000.0f; }

        const float h0[3] = { 1.0f, 0.0f, -0.98f };
        const float h1[3] = { 1.0f, 0.0f, +0.98f };
        apply_fir3(clean_r, clean_i, c0_r, c0_i, n20, h0);
        apply_fir3(clean_r, clean_i, c1_r, c1_i, n20, h1);
        apply_cfo(c0_r, c0_i, n20, +11500.0f, 20e6f, 0.3f);
        apply_cfo(c1_r, c1_i, n20, +11500.0f, 20e6f, 2.1f);

        uint32_t rng = 0x51500001u;
        /* The single-chain decoder weights soft bits by |H|^2 and survives this notch at 14. */
        add_awgn(c0_r, c0_i, n20, 20.0f, &rng);
        add_awgn(c1_r, c1_i, n20, 20.0f, &rng);

        wc_ofdm_ctx_t *ctx = wc_ofdm_create(20);
        assert(ctx != NULL);
        rx_log_t l0 = {0}, l1 = {0}, l2 = {0};
        size_t s0 = wc_ofdm_process_cf32(ctx, c0_r, c0_i, n20, 1000ULL, 5180, -95.0f, on_frame, &l0);
        size_t s1 = wc_ofdm_process_cf32(ctx, c1_r, c1_i, n20, 1000ULL, 5180, -95.0f, on_frame, &l1);
        size_t mrc = wc_ofdm_process_cf32_2rx(ctx, c0_r, c0_i, c1_r, c1_i, n20, 1000ULL, 5180, -95.0f, on_frame, &l2);
        printf("  Complementary notch (h0=[1,0,-0.98], h1=[1,0,+0.98]): SISO0=%zu SISO1=%zu 2RX-MRC=%zu\n",
               s0, s1, mrc);
        assert(s0 == 0u && s1 == 0u && mrc == 1u);
        assert(strcmp(l2.ssid[0], "WC-MIMO-NOTCH-54M") == 0);

        /* Also verify interleaved DenseRaw14_2rx (word_stride=2) at 80 Msps */
        const size_t n80 = n20 * 4u;
        float *wb0_r = (float *)calloc(n80, sizeof(float));
        float *wb0_i = (float *)calloc(n80, sizeof(float));
        float *wb1_r = (float *)calloc(n80, sizeof(float));
        float *wb1_i = (float *)calloc(n80, sizeof(float));
        uint32_t *inter = (uint32_t *)calloc(n80 * 2u, sizeof(uint32_t));
        assert(wb0_r && wb0_i && wb1_r && wb1_i && inter);
        mix_into_wideband(c0_r, c0_i, n20, wb0_r, wb0_i, n80, 4u, -30.0f, 0.0f, 1.0f, 0u);
        mix_into_wideband(c1_r, c1_i, n20, wb1_r, wb1_i, n80, 4u, -30.0f, 0.0f, 1.0f, 0u);
        for (size_t i = 0; i < n80; i++) {
            int32_t i0 = (int32_t)lrintf(wb0_r[i]); int32_t q0 = (int32_t)lrintf(wb0_i[i]);
            int32_t i1 = (int32_t)lrintf(wb1_r[i]); int32_t q1 = (int32_t)lrintf(wb1_i[i]);
            inter[2u * i + 0u] = (((uint32_t)i0 & 0x3fffu) << 16) | ((uint32_t)q0 & 0x3fffu);
            inter[2u * i + 1u] = (((uint32_t)i1 & 0x3fffu) << 16) | ((uint32_t)q1 & 0x3fffu);
        }
        wc_ofdm_ctx_t *ctx80 = wc_ofdm_create(80);
        assert(ctx80 != NULL);
        rx_log_t l80 = {0};
        size_t mrc80 = wc_ofdm_process_dense14_2rx(ctx80, inter, inter + 1, n80, 2u,
                                                   0.0f, 0.0f, 0.0f, 0.0f, 0,
                                                   2000ULL, 5210, -95.0f, on_frame, &l80);
        printf("  80 Msps dense14_2rx interleaved notch: 2RX-MRC=%zu\n", mrc80);
        assert(mrc80 == 1u && l80.ch[0] == 5180 && strcmp(l80.ssid[0], "WC-MIMO-NOTCH-54M") == 0);

        wc_ofdm_destroy(ctx80);
        wc_ofdm_destroy(ctx);
        free(wb0_r); free(wb0_i); free(wb1_r); free(wb1_i); free(inter);
        free(clean_r); free(clean_i); free(c0_r); free(c0_i); free(c1_r); free(c1_i);
    }

    /* 2. 20-seed AWGN +3 dB threshold test (SISO0 <=70%, SISO1 <=70%, 2-RX MRC >=95%) */
    {
        const size_t n20 = 3600u;
        const size_t pad0 = 300u;
        float *clean_r = (float *)calloc(n20, sizeof(float));
        float *clean_i = (float *)calloc(n20, sizeof(float));
        float *c0_r = (float *)malloc(n20 * sizeof(float));
        float *c0_i = (float *)malloc(n20 * sizeof(float));
        float *c1_r = (float *)malloc(n20 * sizeof(float));
        float *c1_i = (float *)malloc(n20 * sizeof(float));
        assert(clean_r && clean_i && c0_r && c0_i && c1_r && c1_i);

        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, "WC-MIMO-AWGN-3DB", 0x42);
        /* 12 Mbps (QPSK R=1/2) gives sharp waterfall between SISO and +3 dB MRC */
        size_t ns = synth_ofdm_20m(mpdu, mlen, 0x05, 2, 1, 2, 96, 48, clean_r + pad0, clean_i + pad0);
        assert(pad0 + ns < n20);
        for (size_t i = 0; i < n20; i++) { clean_r[i] *= 1000.0f; clean_i[i] *= 1000.0f; }

        wc_ofdm_ctx_t *ctx = wc_ofdm_create(20);
        assert(ctx != NULL);

        int ok0 = 0, ok1 = 0, ok_mrc = 0;
        for (int seed = 0; seed < 20; seed++) {
            memcpy(c0_r, clean_r, n20 * sizeof(float));
            memcpy(c0_i, clean_i, n20 * sizeof(float));
            memcpy(c1_r, clean_r, n20 * sizeof(float));
            memcpy(c1_i, clean_i, n20 * sizeof(float));
            apply_cfo(c0_r, c0_i, n20, +7500.0f, 20e6f, 0.4f);
            apply_cfo(c1_r, c1_i, n20, +7500.0f, 20e6f, 1.9f);
            uint32_t r0 = 0x10000u + (uint32_t)seed * 997u;
            uint32_t r1 = 0x90000u + (uint32_t)seed * 997u;
            /* sigma_comp = 50 (~4 dB SNR per chain, ~7 dB post-MRC for QPSK R=1/2) */
            add_awgn(c0_r, c0_i, n20, 50.0f, &r0);
            add_awgn(c1_r, c1_i, n20, 50.0f, &r1);

            rx_log_t l0 = {0}, l1 = {0}, l2 = {0};
            if (wc_ofdm_process_cf32(ctx, c0_r, c0_i, n20, 3000ULL, 5180, -95.0f, NULL, &l0) == 1u) ok0++;
            if (wc_ofdm_process_cf32(ctx, c1_r, c1_i, n20, 3000ULL, 5180, -95.0f, NULL, &l1) == 1u) ok1++;
            if (wc_ofdm_process_cf32_2rx(ctx, c0_r, c0_i, c1_r, c1_i, n20, 3000ULL, 5180, -95.0f, NULL, &l2) == 1u) ok_mrc++;
        }
        printf("  20-seed AWGN +3 dB threshold: SISO0=%d/20 (%d%%) SISO1=%d/20 (%d%%) 2RX-MRC=%d/20 (%d%%)\n",
               ok0, ok0 * 5, ok1, ok1 * 5, ok_mrc, ok_mrc * 5);
        assert(ok0 <= 14 && ok1 <= 14 && ok_mrc >= 19);

        wc_ofdm_destroy(ctx);
        free(clean_r); free(clean_i); free(c0_r); free(c0_i); free(c1_r); free(c1_i);
    }

    /* 3. Dead-chain, DC-rail, low-SNR, and CFO-mismatch fallback tests (100% decode) */
    {
        const size_t n20 = 3600u;
        const size_t pad0 = 300u;
        float *clean_r = (float *)calloc(n20, sizeof(float));
        float *clean_i = (float *)calloc(n20, sizeof(float));
        float *bad_r = (float *)calloc(n20, sizeof(float));
        float *bad_i = (float *)calloc(n20, sizeof(float));
        float *c0_r = (float *)malloc(n20 * sizeof(float));
        float *c0_i = (float *)malloc(n20 * sizeof(float));
        assert(clean_r && clean_i && bad_r && bad_i && c0_r && c0_i);

        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, "WC-MIMO-FALLBACK", 0x43);
        size_t ns = synth_ofdm_20m(mpdu, mlen, 0x0d, 1, 1, 2, 48, 24, clean_r + pad0, clean_i + pad0);
        assert(pad0 + ns < n20);
        for (size_t i = 0; i < n20; i++) { clean_r[i] *= 1000.0f; clean_i[i] *= 1000.0f; }

        wc_ofdm_ctx_t *ctx = wc_ofdm_create(20);
        assert(ctx != NULL);

        /* 3a. Dead chain 1 (zeros) and dead chain 0 (zeros) */
        memset(bad_r, 0, n20 * sizeof(float));
        memset(bad_i, 0, n20 * sizeof(float));
        assert(wc_ofdm_process_cf32_2rx(ctx, clean_r, clean_i, bad_r, bad_i, n20, 4000ULL, 5180, -95.0f, NULL, NULL) == 1u);
        assert(wc_ofdm_process_cf32_2rx(ctx, bad_r, bad_i, clean_r, clean_i, n20, 4000ULL, 5180, -95.0f, NULL, NULL) == 1u);

        /* 3b. DC-railed chain 1 (constant +8000) */
        for (size_t i = 0; i < n20; i++) { bad_r[i] = 8000.0f; bad_i[i] = -8000.0f; }
        assert(wc_ofdm_process_cf32_2rx(ctx, clean_r, clean_i, bad_r, bad_i, n20, 4000ULL, 5180, -95.0f, NULL, NULL) == 1u);

        /* 3c. No-antenna noise-only chain 1 (SNR < 0.5) */
        memset(bad_r, 0, n20 * sizeof(float));
        memset(bad_i, 0, n20 * sizeof(float));
        uint32_t rn = 0x777u;
        add_awgn(bad_r, bad_i, n20, 150.0f, &rn);
        assert(wc_ofdm_process_cf32_2rx(ctx, clean_r, clean_i, bad_r, bad_i, n20, 4000ULL, 5180, -95.0f, NULL, NULL) == 1u);

        /* 3d. CFO-mismatch fallback (+10 kHz on chain 0 vs +95 kHz on chain 1) */
        memcpy(c0_r, clean_r, n20 * sizeof(float));
        memcpy(c0_i, clean_i, n20 * sizeof(float));
        memcpy(bad_r, clean_r, n20 * sizeof(float));
        memcpy(bad_i, clean_i, n20 * sizeof(float));
        apply_cfo(c0_r, c0_i, n20, +10000.0f, 20e6f, 0.0f);
        apply_cfo(bad_r, bad_i, n20, +95000.0f, 20e6f, 0.7f);
        rx_log_t lcfo = {0};
        size_t got_cfo = wc_ofdm_process_cf32_2rx(ctx, c0_r, c0_i, bad_r, bad_i, n20, 4000ULL, 5180, -95.0f, on_frame, &lcfo);
        assert(got_cfo == 1u && strcmp(lcfo.ssid[0], "WC-MIMO-FALLBACK") == 0);
        printf("  Dead-chain / DC-rail / low-SNR / CFO-mismatch fallbacks: ALL 100%% decoded\n");

        wc_ofdm_destroy(ctx);
        free(clean_r); free(clean_i); free(bad_r); free(bad_i); free(c0_r); free(c0_i);
    }

    /* 4. Dual-chain 2.4 GHz DSSS duplicate suppression (+-4 us matching mpdu_len & crc32) */
    {
        const size_t n20 = 12000u;
        float *d0_r = (float *)calloc(n20, sizeof(float));
        float *d0_i = (float *)calloc(n20, sizeof(float));
        float *d1_r = (float *)calloc(n20, sizeof(float));
        float *d1_i = (float *)calloc(n20, sizeof(float));
        assert(d0_r && d0_i && d1_r && d1_i);

        static const int8_t kB11[11] = { 1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1 };
        float b20[20];
        for (int m = 0; m < 20; m++) {
            float a = (float)m * 11.0f / 20.0f, b = (float)(m + 1) * 11.0f / 20.0f, acc = 0.0f;
            for (int c = 0; c < 11; c++) {
                float lo = a > (float)c ? a : (float)c;
                float hi = b < (float)(c + 1) ? b : (float)(c + 1);
                if (hi > lo) acc += (hi - lo) * (float)kB11[c];
            }
            b20[m] = acc;
        }
        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, "WC-2G-DSSS-2RX", 0x44);
        uint8_t raw_bits[4096];
        size_t nb = 0;
        for (int i = 0; i < 56; i++) raw_bits[nb++] = 0u;
        for (int i = 0; i < 16; i++) raw_bits[nb++] = (uint8_t)((0x05cfu >> i) & 1u);
        size_t hdr_off = nb;
        uint16_t lus = (uint16_t)(mlen * 4u);
        for (int i = 0; i < 8; i++)  raw_bits[nb++] = (0x14u >> i) & 1u;
        for (int i = 0; i < 8; i++)  raw_bits[nb++] = 0u;
        for (int i = 0; i < 16; i++) raw_bits[nb++] = (uint8_t)((lus >> i) & 1u);
        uint16_t crc16 = 0xffffu;
        for (int i = 0; i < 32; i++) {
            uint16_t fb = ((uint16_t)raw_bits[hdr_off + (size_t)i] ^ (crc16 >> 15)) & 1u;
            crc16 = (uint16_t)((crc16 << 1) ^ (fb ? 0x1021u : 0u));
        }
        crc16 = (uint16_t)(~crc16);
        for (int i = 0; i < 16; i++) raw_bits[nb++] = (uint8_t)((crc16 >> (15 - i)) & 1u);
        for (size_t bi = 0; bi < mlen; bi++) {
            for (int b = 0; b < 8; b++) raw_bits[nb++] = (mpdu[bi] >> b) & 1u;
        }
        uint32_t tx_sc = 0x6bu;
        uint8_t scr_bits[4096];
        for (size_t i = 0; i < nb; i++) {
            uint8_t sb = (uint8_t)((raw_bits[i] ^ ((tx_sc >> 3) & 1u) ^ ((tx_sc >> 6) & 1u)) & 1u);
            tx_sc = ((tx_sc << 1) | sb) & 0x7fu;
            scr_bits[i] = sb;
        }
        float pr = 1.0f, pi = 0.0f;
        size_t sp = 20u, bi = 0;
        while (bi < nb && (sp + 1u) * 20u + 40u <= n20) {
            if (bi < hdr_off) {
                if (scr_bits[bi++]) { pr = -pr; pi = -pi; }
            } else {
                uint8_t b0 = scr_bits[bi++], b1 = scr_bits[bi++];
                float nr = pr, ni = pi;
                if (b0 == 0 && b1 == 1)      { nr = -pi; ni =  pr; }
                else if (b0 == 1 && b1 == 1) { nr = -pr; ni = -pi; }
                else if (b0 == 1 && b1 == 0) { nr =  pi; ni = -pr; }
                pr = nr; pi = ni;
            }
            for (int m = 0; m < 20; m++) {
                float vr = pr * b20[m] * 500.0f, vi = pi * b20[m] * 500.0f;
                d0_r[sp * 20u + (size_t)m] = vr;
                d0_i[sp * 20u + (size_t)m] = vi;
                /* Shift chain 1 by +2 us (40 samples) to verify +-4 us duplicate window */
                d1_r[sp * 20u + 40u + (size_t)m] = vr;
                d1_i[sp * 20u + 40u + (size_t)m] = vi;
            }
            sp++;
        }

        wc_ofdm_ctx_t *ctx = wc_ofdm_create(20);
        assert(ctx != NULL);
        rx_log_t ldsss = {0};
        size_t got = wc_ofdm_process_cf32_2rx(ctx, d0_r, d0_i, d1_r, d1_i, n20, 5000ULL, 2437, -90.0f, on_frame, &ldsss);
        printf("  2.4 GHz 2-RX DSSS duplicate suppression (20 Msps): %zu emitted (expect 1)\n", got);
        assert(got == 1u && ldsss.count == 1 && strcmp(ldsss.ssid[0], "WC-2G-DSSS-2RX") == 0);
        wc_ofdm_destroy(ctx);

        /* Also exercise 320 Msps 2.4 GHz 2-RX pre-decimation + 4-pass lockstep PFB */
        const uint32_t M320 = 16u;
        const size_t n320 = n20 * M320;
        float *w0r = (float *)calloc(n320, sizeof(float));
        float *w0i = (float *)calloc(n320, sizeof(float));
        float *w1r = (float *)calloc(n320, sizeof(float));
        float *w1i = (float *)calloc(n320, sizeof(float));
        assert(w0r && w0i && w1r && w1i);
        mix_into_wideband(d0_r, d0_i, n20, w0r, w0i, n320, M320, -5.0f, +12000.0f, 1.0f, 0u);
        mix_into_wideband(d1_r, d1_i, n20, w1r, w1i, n320, M320, -5.0f, +12000.0f, 1.0f, 0u);
        wc_ofdm_ctx_t *ctx320 = wc_ofdm_create(320);
        assert(ctx320 != NULL);
        rx_log_t l320 = {0};
        size_t got320 = wc_ofdm_process_cf32_2rx(ctx320, w0r, w0i, w1r, w1i, n320, 6000ULL, 2442, -90.0f, on_frame, &l320);
        printf("  2.4 GHz 2-RX 320 Msps pre-decim + lockstep PFB DSSS dedup: %zu emitted (expect 1)\n", got320);
        assert(got320 == 1u && l320.count == 1 && l320.ch[0] == 2437 && strcmp(l320.ssid[0], "WC-2G-DSSS-2RX") == 0);
        wc_ofdm_destroy(ctx320);
        free(w0r); free(w0i); free(w1r); free(w1i);
        free(d0_r); free(d0_i); free(d1_r); free(d1_i);
    }
}

static void qpsk_phasor(int q, float *cr, float *ci) {
    switch (q & 3) {
        case 0:  *cr =  1.0f; *ci =  0.0f; break;
        case 1:  *cr =  0.0f; *ci =  1.0f; break;
        case 2:  *cr = -1.0f; *ci =  0.0f; break;
        default: *cr =  0.0f; *ci = -1.0f; break;
    }
}

static size_t synth_dsss_cck_20m(const uint8_t *mpdu, size_t mlen,
                                 uint8_t rate_500kbps, int is_short, float frac_shift,
                                 float *out_r, float *out_i, size_t max_n20) {
    static const int8_t kB11[11] = { 1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1 };
    uint8_t raw_bits[20480];
    uint8_t scr_bits[20480];
    size_t nb = 0;
    if (!is_short) {
        for (int i = 0; i < 128; i++) raw_bits[nb++] = 1u;
        for (int i = 0; i < 16; i++)  raw_bits[nb++] = (uint8_t)((0xf3a0u >> i) & 1u);
    } else {
        for (int i = 0; i < 56; i++)  raw_bits[nb++] = 0u;
        for (int i = 0; i < 16; i++)  raw_bits[nb++] = (uint8_t)((0x05cfu >> i) & 1u);
    }
    size_t hdr_off = nb;
    uint8_t sig = 0x0au, srv = 0x00u;
    uint16_t lus = 0;
    if (rate_500kbps == 2u) {
        sig = 0x0au; lus = (uint16_t)(mlen * 8u);
    } else if (rate_500kbps == 4u) {
        sig = 0x14u; lus = (uint16_t)(mlen * 4u);
    } else if (rate_500kbps == 11u) {
        sig = 0x37u; lus = (uint16_t)((mlen * 16u + 10u) / 11u);
    } else {
        sig = 0x6eu;
        lus = (uint16_t)((mlen * 8u + 10u) / 11u);
        if ((lus * 11u - (uint32_t)mlen * 8u) >= 8u) srv = 0x80u;
    }
    for (int i = 0; i < 8; i++)  raw_bits[nb++] = (sig >> i) & 1u;
    for (int i = 0; i < 8; i++)  raw_bits[nb++] = (srv >> i) & 1u;
    for (int i = 0; i < 16; i++) raw_bits[nb++] = (uint8_t)((lus >> i) & 1u);
    uint16_t crc16 = 0xffffu;
    for (int i = 0; i < 32; i++) {
        uint16_t fb = ((uint16_t)raw_bits[hdr_off + (size_t)i] ^ (crc16 >> 15)) & 1u;
        crc16 = (uint16_t)((crc16 << 1) ^ (fb ? 0x1021u : 0u));
    }
    crc16 = (uint16_t)(~crc16);
    for (int i = 0; i < 16; i++) raw_bits[nb++] = (uint8_t)((crc16 >> (15 - i)) & 1u);
    size_t data_off = nb;
    for (size_t bi = 0; bi < mlen; bi++) {
        for (int b = 0; b < 8; b++) raw_bits[nb++] = (mpdu[bi] >> b) & 1u;
    }

    uint32_t tx_sc = 0x6bu;
    for (size_t i = 0; i < nb; i++) {
        uint8_t sb = (uint8_t)((raw_bits[i] ^ ((tx_sc >> 3) & 1u) ^ ((tx_sc >> 6) & 1u)) & 1u);
        tx_sc = ((tx_sc << 1) | sb) & 0x7fu;
        scr_bits[i] = sb;
    }

    size_t max_chips = 26000u;
    float *chip_r = (float *)calloc(max_chips, sizeof(float));
    float *chip_i = (float *)calloc(max_chips, sizeof(float));
    assert(chip_r && chip_i);
    size_t nc = 0;
    float pr = 1.0f, pi = 0.0f;
    size_t bi = 0;
    while (bi < data_off) {
        int dqpsk = (is_short && bi >= hdr_off);
        if (!dqpsk) {
            if (scr_bits[bi++]) { pr = -pr; pi = -pi; }
        } else {
            uint8_t b0 = scr_bits[bi++], b1 = scr_bits[bi++];
            float nr = pr, ni = pi;
            if (b0 == 0 && b1 == 1)      { nr = -pi; ni =  pr; }
            else if (b0 == 1 && b1 == 1) { nr = -pr; ni = -pi; }
            else if (b0 == 1 && b1 == 0) { nr =  pi; ni = -pr; }
            pr = nr; pi = ni;
        }
        for (int k = 0; k < 11; k++) {
            chip_r[nc] = pr * (float)kB11[k];
            chip_i[nc] = pi * (float)kB11[k];
            nc++;
        }
    }

    if (rate_500kbps <= 4u) {
        int dqpsk = (rate_500kbps == 4u);
        while (bi < nb) {
            if (!dqpsk) {
                if (scr_bits[bi++]) { pr = -pr; pi = -pi; }
            } else {
                uint8_t b0 = scr_bits[bi++], b1 = scr_bits[bi++];
                float nr = pr, ni = pi;
                if (b0 == 0 && b1 == 1)      { nr = -pi; ni =  pr; }
                else if (b0 == 1 && b1 == 1) { nr = -pr; ni = -pi; }
                else if (b0 == 1 && b1 == 0) { nr =  pi; ni = -pr; }
                pr = nr; pi = ni;
            }
            for (int k = 0; k < 11; k++) {
                chip_r[nc] = pr * (float)kB11[k];
                chip_i[nc] = pi * (float)kB11[k];
                nc++;
            }
        }
    } else {
        int is_11m = (rate_500kbps == 22u);
        size_t sym = 0;
        while (bi < nb) {
            uint8_t d0 = scr_bits[bi++], d1 = scr_bits[bi++];
            float nr = pr, ni = pi;
            if (d0 == 0 && d1 == 1)      { nr = -pi; ni =  pr; }
            else if (d0 == 1 && d1 == 1) { nr = -pr; ni = -pi; }
            else if (d0 == 1 && d1 == 0) { nr =  pi; ni = -pr; }
            if (sym & 1u) { nr = -nr; ni = -ni; }
            pr = nr; pi = ni;

            int q2, q3, q4;
            if (is_11m) {
                q2 = (scr_bits[bi] << 1) | scr_bits[bi + 1];
                q3 = (scr_bits[bi + 2] << 1) | scr_bits[bi + 3];
                q4 = (scr_bits[bi + 4] << 1) | scr_bits[bi + 5];
                bi += 6;
            } else {
                uint8_t d2 = scr_bits[bi++], d3 = scr_bits[bi++];
                q2 = d2 ? 3 : 1;
                q3 = 0;
                q4 = d3 ? 2 : 0;
            }
            const int ph[8] = { q2 + q3 + q4, q3 + q4, q2 + q4, q4, q2 + q3, q3, q2, 0 };
            const float sgn[8] = { 1.0f, 1.0f, 1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f };
            for (int c = 0; c < 8; c++) {
                float qr, qi;
                qpsk_phasor(ph[c], &qr, &qi);
                chip_r[nc] = sgn[c] * (pr * qr - pi * qi);
                chip_i[nc] = sgn[c] * (pr * qi + pi * qr);
                nc++;
            }
            sym++;
        }
    }

    memset(out_r, 0, max_n20 * sizeof(float));
    memset(out_i, 0, max_n20 * sizeof(float));
    const double step = 20.0 / 11.0;
    size_t ns = (size_t)ceil((double)nc * step + (double)frac_shift) + 2u;
    assert(ns <= max_n20);
    for (size_t k = 0; k < nc; k++) {
        double c0 = (double)k * step + (double)frac_shift;
        double c1 = c0 + step;
        size_t m0 = (c0 > 0.0) ? (size_t)floor(c0) : 0u;
        size_t m1 = (size_t)ceil(c1);
        if (m1 > ns) m1 = ns;
        for (size_t m = m0; m < m1; m++) {
            double lo = (c0 > (double)m) ? c0 : (double)m;
            double hi = (c1 < (double)(m + 1u)) ? c1 : (double)(m + 1u);
            if (hi > lo) {
                float w = (float)(hi - lo);
                out_r[m] += w * chip_r[k];
                out_i[m] += w * chip_i[k];
            }
        }
    }
    free(chip_r);
    free(chip_i);
    return ns;
}

static void run_cck_tests(void) {
    printf("\n=== Testing IEEE 802.11 Clause 16 5.5/11 Mbps CCK (long/short, SERVICE LE, AWGN, 2x2 dedup) ===\n");
    const size_t n20 = 12000u;
    float *s_r = (float *)malloc(n20 * sizeof(float));
    float *s_i = (float *)malloc(n20 * sizeof(float));
    float *s1_r = (float *)malloc(n20 * sizeof(float));
    float *s1_i = (float *)malloc(n20 * sizeof(float));
    assert(s_r && s_i && s1_r && s1_i);

    wc_ofdm_ctx_t *ctx = wc_ofdm_create(20);
    assert(ctx != NULL);

    /* Test 5.5M (long & short) and 11M (long & short, both SERVICE 0x00 and SERVICE 0x80 LE=1) */
    const struct {
        const char *ssid;
        uint8_t rate_500k;
        int is_short;
        float cfo_hz;
        float frac_shift;
        uint8_t expect_le;
    } cases[] = {
        { "WC-CCK-5M5-LONG",    11u, 0, +35000.0f, 10.00f, 0u },
        { "WC-CCK-5M5-SHRT",    11u, 1, -42000.0f, 10.40f, 0u },
        { "WC-CCK-11M",         22u, 0, +25000.0f, 10.35f, 1u }, /* 48+10 = 58 -> 58%11=3 -> LE=1 (len_us=43) */
        { "WC-CCK-11M0",        22u, 0, -30000.0f, 10.25f, 0u }, /* 48+11 = 59 -> 59%11=4 -> LE=0 (len_us=43) */
        { "WC-CCK-11M-SHORT1",  22u, 1, -65000.0f, 10.45f, 1u }, /* 48+17 = 65 -> 65%11=10 -> LE=1 (len_us=48) */
        { "WC-CCK-11M-SHORT18", 22u, 1, +48000.0f, 10.15f, 0u }, /* 48+18 = 66 -> 66%11=0 -> LE=0 (len_us=48) */
    };

    for (size_t ci = 0; ci < sizeof(cases) / sizeof(cases[0]); ci++) {
        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, cases[ci].ssid, (uint8_t)(0x60 + ci));
        uint16_t lus = (uint16_t)((mlen * 8u + 10u) / 11u);
        uint8_t le = (cases[ci].rate_500k == 22u && (lus * 11u - (uint32_t)mlen * 8u) >= 8u) ? 1u : 0u;
        assert(le == cases[ci].expect_le);

        size_t ns = synth_dsss_cck_20m(mpdu, mlen, cases[ci].rate_500k, cases[ci].is_short,
                                       cases[ci].frac_shift, s_r, s_i, n20);
        for (size_t k = 0; k < ns; k++) { s_r[k] *= 800.0f; s_i[k] *= 800.0f; }
        apply_cfo(s_r, s_i, ns, cases[ci].cfo_hz, 20e6f, 0.7f);
        uint32_t rng = 0xCC001100u + (uint32_t)ci * 131u;
        add_awgn(s_r, s_i, n20, 45.0f, &rng); /* ~25 dB SNR AWGN */

        rx_log_t log = {0};
        size_t got = wc_ofdm_process_cf32(ctx, s_r, s_i, n20, 7000ULL + ci * 1000ULL, 2437, -95.0f, on_frame, &log);
        assert(got == 1u && log.count == 1);
        assert(log.rate[0] == cases[ci].rate_500k && log.len[0] == mlen);
        assert(strcmp(log.ssid[0], cases[ci].ssid) == 0);
    }

    /* Verify 2x2 DSSS/CCK duplicate suppression and 80 Msps wideband PFB CCK decode */
    {
        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, "WC-CCK-11M-2RX", 0x77);
        size_t ns = synth_dsss_cck_20m(mpdu, mlen, 22u, 1, 20.0f, s_r, s_i, n20);
        memset(s1_r, 0, n20 * sizeof(float));
        memset(s1_i, 0, n20 * sizeof(float));
        for (size_t k = 0; k < ns; k++) {
            s_r[k] *= 600.0f; s_i[k] *= 600.0f;
            if (k + 40u < n20) { s1_r[k + 40u] = s_r[k]; s1_i[k + 40u] = s_i[k]; }
        }
        rx_log_t l2 = {0};
        size_t got2 = wc_ofdm_process_cf32_2rx(ctx, s_r, s_i, s1_r, s1_i, n20, 9000ULL, 2412, -95.0f, on_frame, &l2);
        printf("  11 Mbps 2-RX CCK dedup (20 Msps): %zu emitted (expect 1)\n", got2);
        assert(got2 == 1u && l2.count == 1 && l2.rate[0] == 22u && strcmp(l2.ssid[0], "WC-CCK-11M-2RX") == 0);

        const uint32_t M80 = 4u;
        const size_t n80 = n20 * M80;
        float *w80_r = (float *)calloc(n80, sizeof(float));
        float *w80_i = (float *)calloc(n80, sizeof(float));
        assert(w80_r && w80_i);
        mix_into_wideband(s_r, s_i, n20, w80_r, w80_i, n80, M80, -30.0f, +15000.0f, 1.0f, 0u);
        wc_ofdm_ctx_t *ctx80 = wc_ofdm_create(80);
        assert(ctx80 != NULL);
        rx_log_t l80 = {0};
        size_t got80 = wc_ofdm_process_cf32(ctx80, w80_r, w80_i, n80, 10000ULL, 2442, -95.0f, on_frame, &l80);
        printf("  11 Mbps 80 Msps PFB CCK decode (Ch 1 @ -30 MHz): %zu emitted (expect 1)\n", got80);
        assert(got80 == 1u && l80.ch[0] == 2412 && l80.rate[0] == 22u && strcmp(l80.ssid[0], "WC-CCK-11M-2RX") == 0);
        wc_ofdm_destroy(ctx80);
        free(w80_r); free(w80_i);
    }

    wc_ofdm_destroy(ctx);
    free(s_r); free(s_i); free(s1_r); free(s1_i);
    printf("  Clause 16 CCK (5.5/11 Mbps, long/short, SERVICE LE, AWGN, 2x2 dedup): ALL PASSED\n");
}

static void on_header(const wc_ofdm_frame_t *f, void *user) {
    if (!f->header_only) return;
    assert(f->mpdu_len == 24u && f->mpdu[0] == 0x80);
    ((rx_log_t *)user)->count++;
}

/* Long recordings are decoded in short chunks. Whatever the position of a packet relative to the
 * chunks, it must be decoded exactly once, and beacons-only must drop everything else. */
static void run_stream_tests(void) {
    printf("\n=== Testing chunked decoding, beacons-only and sensitivity ===\n");
    const uint32_t M = 8u;
    const size_t n20 = 24000u;
    float *s_r = (float *)calloc(n20, sizeof(float)), *s_i = (float *)calloc(n20, sizeof(float));
    float *wb_r = (float *)calloc(n20 * M, sizeof(float)), *wb_i = (float *)calloc(n20 * M, sizeof(float));
    assert(s_r && s_i && wb_r && wb_i);

    size_t at = 37u;
    int sent = 0, beacons = 0;
    while (at + 2500u < n20) {
        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, "WC-STREAM", (uint8_t)sent);
        if (sent % 3 == 2) { /* a data frame: same bytes, other type, new FCS */
            mpdu[0] = 0x08;
            uint32_t c = wc_ofdm_crc32(mpdu, mlen - 4u);
            for (int b = 0; b < 4; b++) mpdu[mlen - 4u + (size_t)b] = (uint8_t)(c >> (8 * b));
        } else {
            beacons++;
        }
        at += synth_ofdm_20m(mpdu, mlen, 0x0d, 1, 1, 2, 48, 24, s_r + at, s_i + at) + 211u;
        sent++;
    }
    mix_into_wideband(s_r, s_i, n20, wb_r, wb_i, n20 * M, M, -30.0f, 9000.0f, 1000.0f, 0u);
    uint32_t rng = 0x77001u;
    add_awgn(wb_r, wb_i, n20 * M, 40.0f, &rng);

    wc_ofdm_ctx_t *ctx = wc_ofdm_create(160);
    assert(ctx != NULL);
    size_t all = wc_ofdm_process_cf32(ctx, wb_r, wb_i, n20 * M, 0u, 6185, -95.0f, NULL, NULL);
    wc_ofdm_beacons_only(ctx, 1);
    size_t only = wc_ofdm_process_cf32(ctx, wb_r, wb_i, n20 * M, 0u, 6185, -95.0f, NULL, NULL);
    printf("  %d packets, %d of them beacons: decoded %zu, beacons-only %zu\n", sent, beacons, all, only);
    assert(sent > 8 && all == (size_t)sent && only == (size_t)beacons);

    /* 3 us of saturation in the body of the first beacon (an AGC step does this on the MT7927): the
     * body is lost, the header still names the network. Damage inside the header must not. */
    float *keep = (float *)malloc(n20 * M * sizeof(float));
    assert(keep);
    memcpy(keep, wb_r, n20 * M * sizeof(float));
    for (int pass = 0; pass < 2; pass++) {
        size_t hit = (37u + 400u + (pass ? 6u : 14u) * 80u) * M;
        for (size_t k = hit; k < hit + 480u; k++) wb_r[k] = (k & 64u) ? 8000.0f : -8000.0f;
        rx_log_t log = { 0 };
        size_t n = wc_ofdm_process_cf32(ctx, wb_r, wb_i, n20 * M, 0u, 6185, -95.0f, on_header, &log);
        printf("  damaged %s: %zu delivered, %d by header alone\n", pass ? "header" : "body", n, log.count);
        assert(pass ? n == (size_t)beacons - 1u && log.count == 0 : n == (size_t)beacons && log.count == 1);
        memcpy(wb_r, keep, n20 * M * sizeof(float));
    }
    free(keep);

    /* A steady tone on the channel must not hide a beacon or be taken for one. */
    for (size_t k = 0; k < n20 * M; k++) {
        float a = 2.0f * (float)M_PI * (float)((k * 13u) % 16u) / 16.0f; /* -30 MHz */
        wb_r[k] += 22.0f * cosf(a);
        wb_i[k] += 22.0f * sinf(a);
    }
    only = wc_ofdm_process_cf32(ctx, wb_r, wb_i, n20 * M, 0u, 6185, -95.0f, NULL, NULL);
    printf("  with a tone 14 dB below the signal: %zu\n", only);
    assert(only == (size_t)beacons);
    wc_ofdm_destroy(ctx);

    /* 6 Mbps at 3 dB SNR, frequency offset 100 kHz. */
    ctx = wc_ofdm_create(20);
    assert(ctx != NULL);
    int ok = 0;
    for (int seed = 0; seed < 20; seed++) {
        uint8_t mpdu[256];
        size_t mlen = build_beacon_mpdu(mpdu, "WC-WEAK", 0x55);
        memset(s_r, 0, 4000u * sizeof(float));
        memset(s_i, 0, 4000u * sizeof(float));
        synth_ofdm_20m(mpdu, mlen, 0x0d, 1, 1, 2, 48, 24, s_r + 500 + seed, s_i + 500 + seed);
        float p = 0.0f;
        for (int k = 700; k < 1700; k++) p += (s_r[k] * s_r[k] + s_i[k] * s_i[k]) / 1000.0f;
        apply_cfo(s_r, s_i, 4000u, 100e3f, 20e6f, 0.7f);
        uint32_t r = 0x4000u + (uint32_t)seed * 641u;
        for (size_t k = 0; k < 4000u; k++) { s_r[k] *= 1000.0f; s_i[k] *= 1000.0f; }
        add_awgn(s_r, s_i, 4000u, 1000.0f * sqrtf(p / 2.0f / powf(10.0f, 0.3f)), &r);
        if (wc_ofdm_process_cf32(ctx, s_r, s_i, 4000u, 0u, 5180, -95.0f, NULL, NULL) == 1u) ok++;
    }
    printf("  6 Mbps beacon at 3 dB SNR: %d/20\n", ok);
    assert(ok >= 18);
    wc_ofdm_destroy(ctx);
    free(s_r); free(s_i); free(wb_r); free(wb_i);
}

int main(void) {
    /* Test 1: 160 Msps (8 x 20 MHz), 4 simultaneous beacons at 6/12/24/36 Mbps */
    {
        const float offsets[4]  = { -70.0f, -10.0f, +10.0f, +70.0f };
        const char *ssids[4]    = { "WC-Ch36-6M", "WC-Ch48-12M", "WC-Ch52-24M", "WC-Ch64-36M" };
        const uint8_t rcodes[4] = { 0x0d, 0x05, 0x09, 0x0b };
        const int nbpsc[4]      = { 1, 2, 4, 4 };
        const int cnum[4]       = { 1, 1, 1, 3 };
        const int cden[4]       = { 2, 2, 2, 4 };
        const int ncbps[4]      = { 48, 96, 192, 192 };
        const int ndbps[4]      = { 24, 48, 96, 144 };
        run_wideband_test(160, 5250, offsets, ssids, rcodes, nbpsc, cnum, cden, ncbps, ndbps, 4);
    }

    run_stream_tests();

    /* Test 2: 320 Msps (16 x 20 MHz), 4 simultaneous 6 GHz beacons across full 320 MHz */
    {
        const float offsets[4]  = { -150.0f, -50.0f, +50.0f, +150.0f };
        const char *ssids[4]    = { "WC-6G-Lo", "WC-6G-MidLo", "WC-6G-MidHi", "WC-6G-Hi" };
        const uint8_t rcodes[4] = { 0x0d, 0x0d, 0x05, 0x09 };
        const int nbpsc[4]      = { 1, 1, 2, 4 };
        const int cnum[4]       = { 1, 1, 1, 1 };
        const int cden[4]       = { 2, 2, 2, 2 };
        const int ncbps[4]      = { 48, 48, 96, 192 };
        const int ndbps[4]      = { 24, 24, 48, 96 };
        run_wideband_test(320, 6265, offsets, ssids, rcodes, nbpsc, cnum, cden, ncbps, ndbps, 4);
    }

    /* Test 3: 320 Msps @ 2442 MHz simultaneous 2.4 GHz Ch 1 (2412, 6M OFDM) +
     * Ch 6 (2437, 1M DSSS long preamble) + Ch 11 (2462, 2M DSSS short preamble),
     * plus 46 dB dynamic range check (strong blocker vs weak signal). */
    {
        printf("\n=== Testing 320 Msps @ 2442 MHz simultaneous 2.4 GHz Ch 1 OFDM + Ch 6 1M DSSS + Ch 11 2M DSSS ===\n");
        const uint32_t M = 16u;
        const size_t n20 = 24000u; /* 1.2 ms window at 20 Msps */
        const size_t n_wb = n20 * M;
        float *wb_r = (float *)calloc(n_wb, sizeof(float));
        float *wb_i = (float *)calloc(n_wb, sizeof(float));
        float *s20_r = (float *)calloc(n20, sizeof(float));
        float *s20_i = (float *)calloc(n20, sizeof(float));

        /* 1) Ch 1 (2412 MHz = -30 MHz): weak 6 Mbps OFDM beacon (-45 dB below Ch 6 DSSS!) */
        uint8_t m1[256];
        size_t m1_len = build_beacon_mpdu(m1, "WC-2G-Ch1-OFDM", 0x21);
        size_t ns1 = synth_ofdm_20m(m1, m1_len, 0x0d, 1, 1, 2, 48, 24, s20_r, s20_i);
        mix_into_wideband(s20_r, s20_i, ns1, wb_r, wb_i, n_wb, M, -30.0f, +14000.0f, 120.0f, 300u);

        /* Helper lambda-style synthesis for Clause 15/16 Barker-11 DSSS at 20 Msps */
        static const int8_t kB11[11] = { 1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1 };
        float b20[20];
        for (int m = 0; m < 20; m++) {
            float a = (float)m * 11.0f / 20.0f, b = (float)(m + 1) * 11.0f / 20.0f, acc = 0.0f;
            for (int c = 0; c < 11; c++) {
                float lo = a > (float)c ? a : (float)c;
                float hi = b < (float)(c + 1) ? b : (float)(c + 1);
                if (hi > lo) acc += (hi - lo) * (float)kB11[c];
            }
            b20[m] = acc;
        }

        for (int which = 0; which < 2; which++) {
            int is_2m_short = (which == 1);
            const char *ssid = is_2m_short ? "WC-2G-Ch11-2M" : "WC-2G-Ch6-1M";
            float f_off = is_2m_short ? +20.0f : -5.0f; /* 2462 MHz (Ch 11) vs 2437 MHz (Ch 6) */
            float cfo_hz = is_2m_short ? -28000.0f : +35000.0f;
            float amp = is_2m_short ? 600.0f : 2500.0f; /* Ch 6 is +37 dB above Ch 1 OFDM! */

            uint8_t mpdu[256];
            size_t mlen = build_beacon_mpdu(mpdu, ssid, (uint8_t)(0x30 + which));
            uint8_t raw_bits[4096];
            size_t nb = 0;
            if (!is_2m_short) {
                for (int i = 0; i < 128; i++) raw_bits[nb++] = 1u;
                for (int i = 0; i < 16; i++)  raw_bits[nb++] = (uint8_t)((0xf3a0u >> i) & 1u);
            } else {
                for (int i = 0; i < 56; i++)  raw_bits[nb++] = 0u;
                for (int i = 0; i < 16; i++)  raw_bits[nb++] = (uint8_t)((0x05cfu >> i) & 1u);
            }
            size_t hdr_off = nb;
            uint8_t sig = is_2m_short ? 0x14u : 0x0au;
            uint8_t srv = 0x00u;
            uint16_t lus = (uint16_t)(is_2m_short ? (mlen * 4u) : (mlen * 8u));
            for (int i = 0; i < 8; i++)  raw_bits[nb++] = (sig >> i) & 1u;
            for (int i = 0; i < 8; i++)  raw_bits[nb++] = (srv >> i) & 1u;
            for (int i = 0; i < 16; i++) raw_bits[nb++] = (uint8_t)((lus >> i) & 1u);
            uint16_t crc16 = 0xffffu;
            for (int i = 0; i < 32; i++) {
                uint16_t fb = ((uint16_t)raw_bits[hdr_off + (size_t)i] ^ (crc16 >> 15)) & 1u;
                crc16 = (uint16_t)((crc16 << 1) ^ (fb ? 0x1021u : 0u));
            }
            crc16 = (uint16_t)(~crc16);
            for (int i = 0; i < 16; i++) raw_bits[nb++] = (uint8_t)((crc16 >> (15 - i)) & 1u);
            size_t data_off = nb;
            for (size_t bi = 0; bi < mlen; bi++) {
                for (int b = 0; b < 8; b++) raw_bits[nb++] = (mpdu[bi] >> b) & 1u;
            }

            /* Self-synchronizing TX scrambler 1 + z^-4 + z^-7 */
            uint32_t tx_sc = 0x6bu;
            uint8_t scr_bits[4096];
            for (size_t i = 0; i < nb; i++) {
                uint8_t sb = (uint8_t)((raw_bits[i] ^ ((tx_sc >> 3) & 1u) ^ ((tx_sc >> 6) & 1u)) & 1u);
                tx_sc = ((tx_sc << 1) | sb) & 0x7fu;
                scr_bits[i] = sb;
            }

            /* Differential modulation + Barker spreading at 20 Msps */
            memset(s20_r, 0, n20 * sizeof(float));
            memset(s20_i, 0, n20 * sizeof(float));
            float pr = 1.0f, pi = 0.0f;
            size_t sp = 0, bi = 0;
            while (bi < nb && (sp + 1u) * 20u <= n20) {
                int dqpsk = is_2m_short ? (bi >= hdr_off) : (bi >= data_off && sig == 0x14u);
                if (!dqpsk) {
                    if (scr_bits[bi++]) { pr = -pr; pi = -pi; }
                } else {
                    uint8_t b0 = scr_bits[bi++], b1 = scr_bits[bi++];
                    float nr = pr, ni = pi;
                    if (b0 == 0 && b1 == 1)      { nr = -pi; ni =  pr; } /* +90 deg */
                    else if (b0 == 1 && b1 == 1) { nr = -pr; ni = -pi; } /* 180 deg */
                    else if (b0 == 1 && b1 == 0) { nr =  pi; ni = -pr; } /* -90 deg */
                    pr = nr; pi = ni;
                }
                for (int m = 0; m < 20; m++) {
                    s20_r[sp * 20u + (size_t)m] = pr * b20[m];
                    s20_i[sp * 20u + (size_t)m] = pi * b20[m];
                }
                sp++;
            }
            mix_into_wideband(s20_r, s20_i, sp * 20u, wb_r, wb_i, n_wb, M,
                              f_off, cfo_hz, amp, 200u + (size_t)which * 150u);
        }

        srand(99);
        for (size_t i = 0; i < n_wb; i++) {
            wb_r[i] += ((float)rand() / (float)RAND_MAX - 0.5f) * 2.0f;
            wb_i[i] += ((float)rand() / (float)RAND_MAX - 0.5f) * 2.0f;
        }

        wc_ofdm_ctx_t *ctx = wc_ofdm_create(320);
        assert(ctx != NULL);
        rx_log_t log = {0};
        size_t got = wc_ofdm_process_cf32(ctx, wb_r, wb_i, n_wb, 2000000ULL, 2442, -95.0f, on_frame, &log);
        printf("  Result: %zu/3 2.4 GHz beacons decoded across 5 MHz grid (expect exact 3, 0 bleed)\n", got);
        assert(got == 3u && log.count == 3);

        int saw1 = 0, saw6 = 0, saw11 = 0;
        for (int j = 0; j < log.count; j++) {
            if (log.ch[j] == 2412 && log.rate[j] == 12 && !strcmp(log.ssid[j], "WC-2G-Ch1-OFDM")) saw1++;
            if (log.ch[j] == 2437 && log.rate[j] == 2  && !strcmp(log.ssid[j], "WC-2G-Ch6-1M"))   saw6++;
            if (log.ch[j] == 2462 && log.rate[j] == 4  && !strcmp(log.ssid[j], "WC-2G-Ch11-2M"))  saw11++;
        }
        assert(saw1 == 1 && saw6 == 1 && saw11 == 1);

        wc_ofdm_destroy(ctx);
        free(wb_r); free(wb_i); free(s20_r); free(s20_i);
    }

    run_mimo_2rx_tests();
    run_cck_tests();

    printf("\nALL_OFDM_DEMOD_TESTS_PASSED\n");
    return 0;
}
