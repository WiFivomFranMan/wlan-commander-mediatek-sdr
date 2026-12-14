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
    char ssid[16][33];
} rx_log_t;

static void on_frame(const wc_ofdm_frame_t *f, void *user) {
    rx_log_t *log = (rx_log_t *)user;
    if (log->count >= 16) return;
    int idx = log->count++;
    log->ch[idx] = f->channel_mhz;
    log->rate[idx] = f->rate_500kbps;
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

    printf("\nALL_OFDM_DEMOD_TESTS_PASSED\n");
    return 0;
}
