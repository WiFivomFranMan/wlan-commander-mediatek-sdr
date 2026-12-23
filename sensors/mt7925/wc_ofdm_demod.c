/* SPDX-License-Identifier: MIT
 * Clean-room IEEE 802.11a/g (Clause 17) multi-channel polyphase channelizer and
 * non-HT OFDM demodulator for wideband (20/40/80/160/320 Msps) IQ captures.
 */
#include "wc_ofdm_demod.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define PFB_TAPS_PER_BRANCH 8
#define MAX_CHANNELS 16
#define MAX_CODED_BITS (2400 * 8 * 2 + 64)
#define MAX_DATA_BITS  (2400 * 8 + 64)

/* IEEE 802.11 Clause 17 L-LTF frequency-domain symbols for k = -26..+26 */
static const int8_t kLtfFreq[53] = {
     1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,  1,  1, -1, -1,  1,  1, -1,  1, -1,  1,  1,  1,  1,
     0,
     1, -1, -1,  1,  1, -1,  1, -1,  1, -1, -1, -1, -1, -1,  1,  1, -1, -1,  1, -1,  1, -1,  1,  1,  1,  1
};

/* IEEE 802.11 Clause 17 127-element pilot polarity sequence p_n */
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

/* 48 data subcarrier FFT bin indices (in 64-pt unshifted FFT: 0..31 = +0..+31, 32..63 = -32..-1) */
static const uint8_t kDataBins[48] = {
    38, 39, 40, 41, 42, /* -26..-22 */
    44, 45, 46, 47, 48, 49, 50, 51, 52, 53, 54, 55, 56, /* -20..-8 */
    58, 59, 60, 61, 62, 63, /* -6..-1 */
     1,  2,  3,  4,  5,  6, /* +1..+6 */
     8,  9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, /* +8..+20 */
    22, 23, 24, 25, 26  /* +22..+26 */
};

/* Pilot FFT bin indices: -21 (43), -7 (57), +7 (7), +21 (21) */
static const uint8_t kPilotBins[4] = { 43, 57, 7, 21 };
static const float kPilotBase[4]   = { 1.0f, 1.0f, 1.0f, -1.0f };

typedef struct {
    uint8_t signal_code;  /* 4-bit L-SIG R1..R4 */
    uint8_t rate_500kbps; /* Radiotap rate in 500 kbps units */
    uint8_t n_bpsc;       /* 1=BPSK, 2=QPSK, 4=16QAM, 6=64QAM */
    uint8_t code_num;     /* 1, 2, 3 */
    uint8_t code_den;     /* 2, 3, 4 */
    uint16_t n_cbps;      /* 48, 96, 192, 288 */
    uint16_t n_dbps;      /* 24, 36, 48, 72, 96, 144, 192, 216 */
} rate_info_t;

/* IEEE 802.11 Table 17-6: L-SIG bits R1..R4 transmitted in order R1 (bit 0) .. R4 (bit 3).
 * Packed as (R1<<3)|(R2<<2)|(R3<<1)|R4: 6M=1101(0x0d), 9M=1111(0x0f), 12M=0101(0x05),
 * 18M=0111(0x07), 24M=1001(0x09), 36M=1011(0x0b), 48M=0001(0x01), 54M=0011(0x03). */
static const rate_info_t kRates[8] = {
    { 0x0d,  12, 1, 1, 2,  48,  24 }, /*  6 Mbps */
    { 0x0f,  18, 1, 3, 4,  48,  36 }, /*  9 Mbps */
    { 0x05,  24, 2, 1, 2,  96,  48 }, /* 12 Mbps */
    { 0x07,  36, 2, 3, 4,  96,  72 }, /* 18 Mbps */
    { 0x09,  48, 4, 1, 2, 192,  96 }, /* 24 Mbps */
    { 0x0b,  72, 4, 3, 4, 192, 144 }, /* 36 Mbps */
    { 0x01,  96, 6, 2, 3, 288, 192 }, /* 48 Mbps */
    { 0x03, 108, 6, 3, 4, 288, 216 }, /* 54 Mbps */
};

static const rate_info_t *lookup_rate(uint8_t code) {
    for (int i = 0; i < 8; i++) {
        if (kRates[i].signal_code == code) return &kRates[i];
    }
    return NULL;
}

/* ---- CRC-32 (IEEE 802.11 FCS) ---- */
static uint32_t g_crc_tab[256];
static int g_tables_ready = 0;

/* Precomputed 64-pt FFT twiddles, L-LTF time-domain template, Barker-11 20-Msps
 * matched filter, Viterbi branch outputs, and deinterleaver maps. */
static float g_tw64_r[32], g_tw64_i[32];
static float g_ltf_t_r[64], g_ltf_t_i[64];
static float g_barker20[20];
static float g_barker20_norm2 = 1.0f;
static uint8_t g_vit_out[64][2][2]; /* [state][in_bit][g0/g1] -> 0 or 1 */
static float g_vit_sign0[32], g_vit_sign1[32]; /* sign of each soft bit for state i, input bit 0 */
static uint16_t g_deint48[48], g_deint96[96], g_deint192[192], g_deint288[288];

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

static void fft64_fwd(float *re, float *im) {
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
        int step = 64 / len;
        for (int i = 0; i < 64; i += len) {
            for (int j = 0; j < half; j++) {
                float c = g_tw64_r[j * step], s = g_tw64_i[j * step];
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
}

static void build_deint_map(uint16_t *map, int n_cbps, int n_bpsc) {
    int s = (n_bpsc > 2) ? (n_bpsc / 2) : 1;
    for (int k = 0; k < n_cbps; k++) {
        int i = (n_cbps / 16) * (k % 16) + (k / 16);
        int j = s * (i / s) + ((i + n_cbps - (16 * i) / n_cbps) % s);
        map[k] = (uint16_t)j;
    }
}

static uint8_t parity7(uint32_t v) {
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return (uint8_t)(v & 1u);
}

static void init_global_tables(void) {
    if (g_tables_ready) return;

    /* CRC-32 */
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int j = 0; j < 8; j++) c = (c & 1u) ? (0xedb88320u ^ (c >> 1)) : (c >> 1);
        g_crc_tab[i] = c;
    }

    /* 64-pt FFT twiddles */
    for (int i = 0; i < 32; i++) {
        float ang = -2.0f * (float)M_PI * (float)i / 64.0f;
        g_tw64_r[i] = cosf(ang);
        g_tw64_i[i] = sinf(ang);
    }

    /* L-LTF 64-sample time-domain template (normalized unit energy) */
    memset(g_ltf_t_r, 0, sizeof(g_ltf_t_r));
    memset(g_ltf_t_i, 0, sizeof(g_ltf_t_i));
    for (int k = -26; k <= 26; k++) {
        int bin = (k < 0) ? (64 + k) : k;
        g_ltf_t_r[bin] = (float)kLtfFreq[k + 26];
    }
    fft_radix2_small(g_ltf_t_r, g_ltf_t_i, 64, 1);
    float e = 0.0f;
    for (int i = 0; i < 64; i++) e += g_ltf_t_r[i] * g_ltf_t_r[i] + g_ltf_t_i[i] * g_ltf_t_i[i];
    float inv_e = 1.0f / sqrtf(e);
    for (int i = 0; i < 64; i++) { g_ltf_t_r[i] *= inv_e; g_ltf_t_i[i] *= inv_e; }

    /* Viterbi K=7 G0=0133 (0x5b), G1=0171 (0x79).
     * State s holds the 6 previous input bits: bit 0 = b[t-1], ..., bit 5 = b[t-6].
     * Shift register with new input bit b at bit 0: reg = (s << 1) | b. */
    for (uint32_t s = 0; s < 64; s++) {
        for (uint32_t b = 0; b < 2; b++) {
            uint32_t reg = (s << 1) | b;
            /* G0 = 1 + D^2 + D^3 + D^5 + D^6 -> bits 0,2,3,5,6 = 0x6d */
            /* G1 = 1 + D + D^2 + D^3 + D^6   -> bits 0,1,2,3,6 = 0x4f */
            g_vit_out[s][b][0] = parity7(reg & 0x6du);
            g_vit_out[s][b][1] = parity7(reg & 0x4fu);
        }
    }
    for (int i = 0; i < 32; i++) {
        g_vit_sign0[i] = g_vit_out[i][0][0] ? 1.0f : -1.0f;
        g_vit_sign1[i] = g_vit_out[i][0][1] ? 1.0f : -1.0f;
    }

    build_deint_map(g_deint48,   48, 1);
    build_deint_map(g_deint96,   96, 2);
    build_deint_map(g_deint192, 192, 4);
    build_deint_map(g_deint288, 288, 6);

    /* IEEE 802.11 Clause 15.4.6.4 Barker-11 chip sequence (+1,-1,+1,+1,-1,+1,+1,+1,-1,-1,-1)
     * integrated over 20 samples/symbol (20 Msps, 1.0 us symbol = 11 chips at 11 Mcps). */
    static const int8_t kBarker11[11] = { 1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1 };
    float bn2 = 0.0f;
    for (int m = 0; m < 20; m++) {
        float a = (float)m * 11.0f / 20.0f;
        float b = (float)(m + 1) * 11.0f / 20.0f;
        float acc = 0.0f;
        for (int c = 0; c < 11; c++) {
            float lo = (a > (float)c) ? a : (float)c;
            float hi = (b < (float)(c + 1)) ? b : (float)(c + 1);
            if (hi > lo) acc += (hi - lo) * (float)kBarker11[c];
        }
        g_barker20[m] = acc;
        bn2 += acc * acc;
    }
    g_barker20_norm2 = (bn2 > 1e-6f) ? bn2 : 1.0f;

    g_tables_ready = 1;
}

uint32_t wc_ofdm_crc32(const uint8_t *data, size_t len) {
    init_global_tables();
    uint32_t c = 0xffffffffu;
    for (size_t i = 0; i < len; i++) {
        c = g_crc_tab[(c ^ data[i]) & 0xffu] ^ (c >> 8);
    }
    return c ^ 0xffffffffu;
}

/* ---- Context ---- */
struct wc_ofdm_ctx {
    uint32_t rate_msps;
    uint32_t n_ch; /* M = rate_msps / 20 */
    int beacons_only;
    int half_lines;
    float pfb_h[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    float shift_r[4 * MAX_CHANNELS];
    float shift_i[4 * MAX_CHANNELS];
    /* Dedicated 80 Msps (M=4) PFB & anti-alias decimator for 2.4 GHz when M > 4 */
    float pfb4_h[4][PFB_TAPS_PER_BRANCH];
    float shift4_r[16];
    float shift4_i[16];
    float dec2g_h[32]; /* 8 * D taps (up to 32 taps for D=4) */
    size_t max_dec_len;
    float *dec_r;
    float *dec_i;

    /* Scratch buffers resized on demand */
    size_t max_sub_len;
    float *sub_r[MAX_CHANNELS];
    float *sub_i[MAX_CHANNELS];
    size_t max_in_len;
    float *in_r;
    float *in_i;

    /* Lazily allocated 2x2 MIMO chain-1 buffers */
    size_t max_dec1_len;
    float *dec1_r;
    float *dec1_i;
    size_t max_sub1_len;
    float *sub1_r[MAX_CHANNELS];
    float *sub1_i[MAX_CHANNELS];
    size_t max_in1_len;
    float *in1_r;
    float *in1_i;

    /* Streaming channelizer: one chunk by branch, and each channel's demodulator window */
    float *chunk;
    float *window;
    uint32_t n_chunk, n_window;   /* rows and windows allocated */
    float *dsss_win[4 * 4];       /* 2.4 GHz only: grown to the longest frame seen */
    size_t dsss_cap[4 * 4];

    /* Viterbi traceback buffer: max_bits * 64 bytes (~1.2 MB) */
    uint8_t *vit_tb;
    float *llr_depunc;
    uint8_t *dec_bits;
    uint8_t mpdu_buf[WC_OFDM_MAX_MPDU + 16];
};

void wc_ofdm_beacons_only(wc_ofdm_ctx_t *ctx, int on) {
    if (ctx) ctx->beacons_only = on;
}

void wc_ofdm_half_lines(wc_ofdm_ctx_t *ctx, int on) {
    if (ctx) ctx->half_lines = on;
}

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

static int ensure_sub_arr_cap(uint32_t n_ch,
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

static int ensure_sub_cap(wc_ofdm_ctx_t *ctx, size_t need_sub) {
    return ensure_sub_arr_cap(ctx->n_ch, ctx->sub_r, ctx->sub_i, &ctx->max_sub_len, need_sub);
}

static int ensure_sub1_cap(wc_ofdm_ctx_t *ctx, size_t need_sub) {
    return ensure_sub_arr_cap(ctx->n_ch, ctx->sub1_r, ctx->sub1_i, &ctx->max_sub1_len, need_sub);
}

wc_ofdm_ctx_t *wc_ofdm_create(uint32_t rate_msps) {
    if (rate_msps != 20u && rate_msps != 40u && rate_msps != 80u &&
        rate_msps != 160u && rate_msps != 320u) {
        return NULL;
    }
    init_global_tables();

    wc_ofdm_ctx_t *ctx = (wc_ofdm_ctx_t *)calloc(1, sizeof(*ctx));
    if (!ctx) return NULL;
    ctx->rate_msps = rate_msps;
    ctx->n_ch = rate_msps / 20u;

    /* Build Blackman-windowed sinc prototype LPF of length L = PFB_TAPS_PER_BRANCH * M */
    uint32_t M = ctx->n_ch;
    uint32_t L = PFB_TAPS_PER_BRANCH * M;
    float proto[PFB_TAPS_PER_BRANCH * MAX_CHANNELS];
    if (M > 1u) {
        float fc = 0.475f / (float)M; /* 95% of 20 MHz passband */
        float mid = 0.5f * (float)(L - 1u);
        float sum = 0.0f;
        for (uint32_t l = 0; l < L; l++) {
            float x = (float)l - mid;
            float sinc = (fabsf(x) < 1e-6f) ? (2.0f * fc) : (sinf(2.0f * (float)M_PI * fc * x) / ((float)M_PI * x));
            float w = 0.42f - 0.5f * cosf(2.0f * (float)M_PI * (float)l / (float)(L - 1u))
                            + 0.08f * cosf(4.0f * (float)M_PI * (float)l / (float)(L - 1u));
            proto[l] = sinc * w;
            sum += proto[l];
        }
        /* Normalize so unity gain per subchannel after M-point FFT */
        float norm = (sum > 0.0f) ? (1.0f / sum) : 1.0f;
        for (uint32_t l = 0; l < L; l++) proto[l] *= norm;

        for (uint32_t p = 0; p < M; p++) {
            for (uint32_t q = 0; q < PFB_TAPS_PER_BRANCH; q++) {
                ctx->pfb_h[p][q] = proto[q * M + (M - 1u - p)];
            }
        }
        /* Quarter-channel (5 MHz) unit shift: exp(-j * pi * n / (2 * M)), period 4*M.
         * Step 2 gives the standard +10 MHz odd-stacked 5/6 GHz grid; steps {0,1,2,3}
         * cover all four 5 MHz alignments (Ch 1..13) in 2.4 GHz from one capture. */
        for (uint32_t k = 0; k < 4u * M; k++) {
            float ang = -(float)M_PI * (float)k / (2.0f * (float)M);
            ctx->shift_r[k] = cosf(ang);
            ctx->shift_i[k] = sinf(ang);
        }
    }

    if (M > 4u) {
        /* Build M=4 (80 Msps) PFB + 8*D-tap Blackman anti-alias LPF for 2.4 GHz pre-decimation */
        const uint32_t M4 = 4u;
        const uint32_t L4 = PFB_TAPS_PER_BRANCH * M4;
        float p4[PFB_TAPS_PER_BRANCH * 4u];
        float fc4 = 0.475f / (float)M4;
        float mid4 = 0.5f * (float)(L4 - 1u), sum4 = 0.0f;
        for (uint32_t l = 0; l < L4; l++) {
            float x = (float)l - mid4;
            float sinc = (fabsf(x) < 1e-6f) ? (2.0f * fc4) : (sinf(2.0f * (float)M_PI * fc4 * x) / ((float)M_PI * x));
            float w = 0.42f - 0.5f * cosf(2.0f * (float)M_PI * (float)l / (float)(L4 - 1u))
                            + 0.08f * cosf(4.0f * (float)M_PI * (float)l / (float)(L4 - 1u));
            p4[l] = sinc * w;
            sum4 += p4[l];
        }
        float norm4 = (sum4 > 0.0f) ? (1.0f / sum4) : 1.0f;
        for (uint32_t l = 0; l < L4; l++) p4[l] *= norm4;
        for (uint32_t p = 0; p < M4; p++) {
            for (uint32_t q = 0; q < PFB_TAPS_PER_BRANCH; q++) {
                ctx->pfb4_h[p][q] = p4[q * M4 + (M4 - 1u - p)];
            }
        }
        for (uint32_t k = 0; k < 16u; k++) {
            float ang = -(float)M_PI * (float)k / 8.0f;
            ctx->shift4_r[k] = cosf(ang);
            ctx->shift4_i[k] = sinf(ang);
        }

        uint32_t D = M / 4u; /* 2 for 160 Msps, 4 for 320 Msps */
        uint32_t Ld = 8u * D;
        float fcd = 0.48f / (float)D;
        float midd = 0.5f * (float)(Ld - 1u), sumd = 0.0f;
        for (uint32_t l = 0; l < Ld; l++) {
            float x = (float)l - midd;
            float sinc = (fabsf(x) < 1e-6f) ? (2.0f * fcd) : (sinf(2.0f * (float)M_PI * fcd * x) / ((float)M_PI * x));
            float w = 0.42f - 0.5f * cosf(2.0f * (float)M_PI * (float)l / (float)(Ld - 1u))
                            + 0.08f * cosf(4.0f * (float)M_PI * (float)l / (float)(Ld - 1u));
            ctx->dec2g_h[l] = sinc * w;
            sumd += ctx->dec2g_h[l];
        }
        float normd = (sumd > 0.0f) ? (1.0f / sumd) : 1.0f;
        for (uint32_t l = 0; l < Ld; l++) ctx->dec2g_h[l] *= normd;
    }

    ctx->vit_tb = (uint8_t *)malloc((size_t)MAX_DATA_BITS * 64u);
    ctx->llr_depunc = (float *)malloc((size_t)MAX_CODED_BITS * sizeof(float));
    ctx->dec_bits = (uint8_t *)malloc(MAX_DATA_BITS);
    if (!ctx->vit_tb || !ctx->llr_depunc || !ctx->dec_bits) {
        wc_ofdm_destroy(ctx);
        return NULL;
    }
    return ctx;
}

void wc_ofdm_destroy(wc_ofdm_ctx_t *ctx) {
    if (!ctx) return;
    for (uint32_t c = 0; c < MAX_CHANNELS; c++) {
        free(ctx->sub_r[c]);
        free(ctx->sub_i[c]);
        free(ctx->sub1_r[c]);
        free(ctx->sub1_i[c]);
    }
    free(ctx->in_r);
    free(ctx->in_i);
    free(ctx->in1_r);
    free(ctx->in1_i);
    free(ctx->dec_r);
    free(ctx->dec_i);
    free(ctx->dec1_r);
    free(ctx->dec1_i);
    free(ctx->chunk);
    free(ctx->window);
    for (int w = 0; w < 4 * 4; w++) free(ctx->dsss_win[w]);
    free(ctx->vit_tb);
    free(ctx->llr_depunc);
    free(ctx->dec_bits);
    free(ctx);
}

/* ---- Soft-decision 64-state K=7 Viterbi decoder ----
 * llr[2*i + 0], llr[2*i + 1]: positive = bit 1 more likely, negative = bit 0 more likely,
 * 0.0f = punctured (erasure). Decodes n_bits output bits starting from state 0.
 * If terminated != 0, traces back from state 0 (standard 6-bit zero tail). */
/* Soft-decision Viterbi decoder. Both generators have their first and last taps set, so the two
 * branches into a state carry opposite outputs and one metric per butterfly is enough; the loops
 * below are plain 32-wide vector code. */
static void viterbi_decode(wc_ofdm_ctx_t *ctx, const float *llr, int n_bits,
                           int terminated, uint8_t *out_bits) {
    float pm[64];
    pm[0] = 0.0f;
    for (int s = 1; s < 64; s++) pm[s] = -1e30f;

    uint8_t *tb = ctx->vit_tb; /* per bit: 32 decisions for even states, then 32 for odd states */
    for (int t = 0; t < n_bits; t++) {
        const float l0 = llr[2 * t], l1 = llr[2 * t + 1];
        const float *lo = pm, *hi = pm + 32;
        float ev[32], od[32], bm[32];
        int32_t de[32], dd[32];
        uint8_t *row = tb + (size_t)t * 64u;
        for (int i = 0; i < 32; i++) bm[i] = g_vit_sign0[i] * l0 + g_vit_sign1[i] * l1;
        for (int i = 0; i < 32; i++) {
            float a = lo[i] + bm[i], b = hi[i] - bm[i];
            float c = lo[i] - bm[i], d = hi[i] + bm[i];
            de[i] = b > a;
            dd[i] = d > c;
            ev[i] = b > a ? b : a;
            od[i] = d > c ? d : c;
        }
        for (int i = 0; i < 32; i++) { row[i] = (uint8_t)de[i]; row[32 + i] = (uint8_t)dd[i]; }
        for (int i = 0; i < 32; i++) { pm[2 * i] = ev[i]; pm[2 * i + 1] = od[i]; }
    }

    int state = 0;
    if (!terminated) {
        float best = pm[0];
        for (int s = 1; s < 64; s++) {
            if (pm[s] > best) { best = pm[s]; state = s; }
        }
    }
    for (int t = n_bits - 1; t >= 0; t--) {
        out_bits[t] = (uint8_t)(state & 1);
        int i = state >> 1;
        state = i | (tb[(size_t)t * 64u + (size_t)((state & 1) * 32 + i)] << 5);
    }
}

/* Soft-decision demapper for 48 equalized data subcarriers -> N_cbps soft LLRs
 * (positive = bit 1, negative = bit 0), following IEEE 802.11 Table 17-7..17-10. */
static void demap_symbol(const float *eq_r, const float *eq_i, int n_bpsc, float *llr_out) {
    if (n_bpsc == 1) {
        /* BPSK: -1 -> 0, +1 -> 1 */
        for (int k = 0; k < 48; k++) llr_out[k] = eq_r[k];
    } else if (n_bpsc == 2) {
        /* QPSK: I -> b0, Q -> b1 (1/sqrt(2) scaling cancels in Viterbi) */
        for (int k = 0; k < 48; k++) {
            llr_out[2 * k]     = eq_r[k];
            llr_out[2 * k + 1] = eq_i[k];
        }
    } else if (n_bpsc == 4) {
        /* 16-QAM: normalized by 1/sqrt(10), inner/outer boundary at 2/sqrt(10) = 0.6324555 */
        const float th = 0.63245553f;
        for (int k = 0; k < 48; k++) {
            float x = eq_r[k], y = eq_i[k];
            llr_out[4 * k + 0] = x;
            llr_out[4 * k + 1] = th - fabsf(x);
            llr_out[4 * k + 2] = y;
            llr_out[4 * k + 3] = th - fabsf(y);
        }
    } else {
        /* 64-QAM: normalized by 1/sqrt(42), thresholds at 4/sqrt(42) and 2/sqrt(42) */
        const float t4 = 0.61721340f;
        const float t2 = 0.30860670f;
        for (int k = 0; k < 48; k++) {
            float x = eq_r[k], y = eq_i[k];
            llr_out[6 * k + 0] = x;
            llr_out[6 * k + 1] = t4 - fabsf(x);
            llr_out[6 * k + 2] = t2 - fabsf(fabsf(x) - t4);
            llr_out[6 * k + 3] = y;
            llr_out[6 * k + 4] = t4 - fabsf(y);
            llr_out[6 * k + 5] = t2 - fabsf(fabsf(y) - t4);
        }
    }
}

static void depunc_symbol_llrs(wc_ofdm_ctx_t *ctx, const float *deint_llr,
                               const rate_info_t *ri, size_t *dep_n, uint32_t *punc_phase) {
    size_t dn = *dep_n;
    uint32_t ph = *punc_phase;
    if (ri->code_num == 1 && ri->code_den == 2) {
        for (int k = 0; k < ri->n_cbps && dn < MAX_CODED_BITS; k++) {
            ctx->llr_depunc[dn++] = deint_llr[k];
        }
    } else if (ri->code_num == 2 && ri->code_den == 3) {
        /* 3 coded bits -> [c0, c1, c2, 0.0] */
        for (int k = 0; k < ri->n_cbps && dn + 2u < MAX_CODED_BITS; k++) {
            ctx->llr_depunc[dn++] = deint_llr[k];
            ph++;
            if (ph == 3u) {
                ctx->llr_depunc[dn++] = 0.0f;
                ph = 0u;
            }
        }
    } else {
        /* Rate 3/4: 4 coded bits -> [c0, c1, c2, 0.0, 0.0, c3] */
        for (int k = 0; k < ri->n_cbps && dn + 3u < MAX_CODED_BITS; k++) {
            if (ph == 3u) {
                ctx->llr_depunc[dn++] = 0.0f;
                ctx->llr_depunc[dn++] = 0.0f;
                ctx->llr_depunc[dn++] = deint_llr[k];
                ph = 0u;
            } else {
                ctx->llr_depunc[dn++] = deint_llr[k];
                ph++;
            }
        }
    }
    *dep_n = dn;
    *punc_phase = ph;
}

/* A beacon header proves itself without the FCS: FC and Duration are fixed, the destination is
 * broadcast, and the address appears twice. That is over 100 known bits against the FCS's 32. */
static int beacon_header_ok(const uint8_t *m) {
    static const uint8_t head[10] = { 0x80, 0, 0, 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    static const uint8_t zero[6] = { 0 };
    return !memcmp(m, head, sizeof(head)) && !memcmp(m + 10, m + 16, 6) && !(m[10] & 1u) && memcmp(m + 10, zero, 6);
}

static int decode_and_emit_mpdu(wc_ofdm_ctx_t *ctx, size_t dep_n,
                                uint32_t total_data_bits, uint16_t psdu_len,
                                const rate_info_t *ri,
                                uint64_t start_ts_us, size_t ltf1, uint16_t ch_mhz,
                                float rssi_f, wc_ofdm_frame_cb cb, void *user) {
    int n_dec_bits = (int)(dep_n / 2u);
    if (n_dec_bits < (int)total_data_bits || n_dec_bits > MAX_DATA_BITS) {
        return 0;
    }
    viterbi_decode(ctx, ctx->llr_depunc, n_dec_bits, 0, ctx->dec_bits);

    /* Descramble using IEEE 802.11 S(x) = x^7 + x^4 + 1.
     * First 7 bits of SERVICE are 0 before scrambling, so dec_bits[0..6] are the
     * first 7 scrambler output bits. Reconstruct the LFSR state after bit 6. */
    uint32_t sc = 0;
    for (int b = 0; b < 7; b++) {
        sc = (sc << 1) | (ctx->dec_bits[b] & 1u);
    }
    /* Advance through remaining 9 bits of SERVICE (bits 7..15) */
    uint16_t service_rest = 0;
    for (int b = 7; b < 16; b++) {
        uint32_t fb = ((sc >> 6) ^ (sc >> 3)) & 1u;
        sc = ((sc << 1) | fb) & 0x7fu;
        service_rest |= (uint16_t)(((ctx->dec_bits[b] ^ fb) & 1u) << (b - 7));
    }
    if (service_rest != 0u) {
        return 0;
    }

    for (uint16_t bi = 0; bi < psdu_len; bi++) {
        uint8_t byte_val = 0;
        for (int bit = 0; bit < 8; bit++) {
            uint32_t fb = ((sc >> 6) ^ (sc >> 3)) & 1u;
            sc = ((sc << 1) | fb) & 0x7fu;
            uint8_t dbit = (uint8_t)((ctx->dec_bits[16u + (size_t)bi * 8u + (size_t)bit] ^ fb) & 1u);
            byte_val |= (uint8_t)(dbit << bit);
        }
        ctx->mpdu_buf[bi] = byte_val;
    }

    /* Verify 32-bit IEEE 802.11 FCS CRC-32 */
    uint32_t calc_crc = wc_ofdm_crc32(ctx->mpdu_buf, (size_t)psdu_len - 4u);
    uint32_t pkt_crc = (uint32_t)ctx->mpdu_buf[psdu_len - 4u]
                     | ((uint32_t)ctx->mpdu_buf[psdu_len - 3u] << 8)
                     | ((uint32_t)ctx->mpdu_buf[psdu_len - 2u] << 16)
                     | ((uint32_t)ctx->mpdu_buf[psdu_len - 1u] << 24);
    const int damaged = calc_crc != pkt_crc;
    if (damaged && !(ctx->beacons_only && psdu_len >= 40u && beacon_header_ok(ctx->mpdu_buf))) {
        return 0;
    }

    wc_ofdm_frame_t frame;
    frame.ts_us = start_ts_us + (uint64_t)(ltf1 / 20u); /* 20 samples = 1 us */
    frame.channel_mhz = ch_mhz;
    frame.rate_500kbps = ri->rate_500kbps;
    frame.rssi_dbm = (int8_t)lrintf(rssi_f);
    frame.mpdu_len = damaged ? 24u : psdu_len;
    frame.mpdu = ctx->mpdu_buf;
    frame.header_only = (uint8_t)damaged;
    if (cb) cb(&frame, user);
    return 1;
}

/* ---- Single 20 MHz subchannel Clause 17 OFDM demodulator ---- */
/* Four floats in one register (GCC/Clang vector extension: NEON, SSE, or plain code elsewhere). */
typedef float v4f __attribute__((vector_size(16)));
typedef int32_t v4i __attribute__((vector_size(16)));
#define VEC_FN static inline __attribute__((always_inline))
VEC_FN v4f v4_load(const float *p) { v4f v; memcpy(&v, p, sizeof(v)); return v; }
VEC_FN void v4_store(float *p, v4f v) { memcpy(p, &v, sizeof(v)); }
VEC_FN v4f v4_all(float x) { return (v4f){ x, x, x, x }; }
VEC_FN float v4_sum(v4f v) { return (v[0] + v[2]) + (v[1] + v[3]); }

/* ---- Streaming 20 MHz demodulator ---------------------------------------------------------
 * Works on a window of one channel's samples that starts at absolute sample `base`. Returns when
 * the window holds nothing more to decide; *pos_io is then the first sample still needed, and
 * *need_io the window length that is worth another call. */
#define DET_BLOCKS 256      /* start positions tested per pass, 8 samples apart */
#define DET_SPAN 16         /* correlation window: 16 blocks = 128 of the 160 L-STF samples */
#define DET_PEAK 28         /* blocks searched for the peak: a strong L-STF is seen up to 144 samples early */
#define DET_MIN_RHO2 0.12f  /* |C|^2 / (P0 * P1); an L-STF at 0 dB SNR gives 0.25 */
#define LTF_MIN_SCORE 0.15f
#define LTF_FIRST 128       /* L-LTF1 search range relative to the correlation peak */
#define LTF_RANGE 112
#define FFT_BACKOFF 4

typedef struct {
    float cr[DET_BLOCKS + DET_PEAK + DET_SPAN];
    float ci[DET_BLOCKS + DET_PEAK + DET_SPAN];
    float pw[DET_BLOCKS + DET_PEAK + DET_SPAN + 2];
    float den[DET_BLOCKS + DET_PEAK];
} det_t;

/* Lag-16 autocorrelation over 128 samples at every eighth sample. Returns the positions computed. */
static int detect_correlate(det_t *d, const float *sr, const float *si, size_t avail) {
    if (avail < DET_SPAN * 8u + 16u) return 0;
    size_t nc = (avail - 16u) / 8u;
    if (nc > DET_BLOCKS + DET_PEAK + DET_SPAN - 1u) nc = DET_BLOCKS + DET_PEAK + DET_SPAN - 1u;
    for (size_t b = 0; b < nc; b++) {
        const float *xr = sr + b * 8u, *xi = si + b * 8u, *yr = xr + 16, *yi = xi + 16;
        v4f a = v4_all(0.0f), c = a, p = a;
        for (int k = 0; k < 8; k += 4) {
            v4f ar = v4_load(xr + k), ai = v4_load(xi + k), br = v4_load(yr + k), bi = v4_load(yi + k);
            a += ar * br + ai * bi;
            c += ai * br - ar * bi;
            p += ar * ar + ai * ai;
        }
        d->cr[b] = v4_sum(a);
        d->ci[b] = v4_sum(c);
        d->pw[b] = v4_sum(p);
    }
    for (size_t b = nc; b < nc + 2u; b++) {
        float p = 0.0f;
        for (int k = 0; k < 8; k++) p += sr[b * 8u + k] * sr[b * 8u + k] + si[b * 8u + k] * si[b * 8u + k];
        d->pw[b] = p;
    }
    /* Window sums by doubling: no running sum, so a strong packet leaves no rounding error behind. */
    size_t np = nc + 2u;
    for (size_t w = 1; w < DET_SPAN; w <<= 1) {
        size_t m = nc - (2u * w - 1u), mp = np - (2u * w - 1u);
        for (size_t b = 0; b < m; b++) { d->cr[b] += d->cr[b + w]; d->ci[b] += d->ci[b + w]; }
        for (size_t b = 0; b < mp; b++) d->pw[b] += d->pw[b + w];
    }
    size_t ns = nc - (DET_SPAN - 1u);
    for (size_t b = 0; b < ns; b++) d->den[b] = d->pw[b] * d->pw[b + 2];
    return (int)ns;
}

static int detect_first(const det_t *d, int from, int to) {
    for (int b = from; b < to; b += 8) {
        int m = to - b < 8 ? to - b : 8, any = 0;
        for (int k = 0; k < m; k++) {
            float c = d->cr[b + k] * d->cr[b + k] + d->ci[b + k] * d->ci[b + k];
            any |= (c > DET_MIN_RHO2 * d->den[b + k]) & (d->den[b + k] > 1e-6f);
        }
        if (!any) continue;
        for (int k = 0; k < m; k++) {
            float c = d->cr[b + k] * d->cr[b + k] + d->ci[b + k] * d->ci[b + k];
            if (c > DET_MIN_RHO2 * d->den[b + k] && d->den[b + k] > 1e-6f) return b + k;
        }
    }
    return -1;
}

/* Remove a frequency offset from 64 samples; `phase` is the offset's phase at the first of them. */
static void derotate64(const float *sr, const float *si, float phase, float cfo, float *or_, float *oi) {
    float c[8], s[8];
    for (int k = 0; k < 8; k++) { c[k] = cosf(phase + cfo * (float)k); s[k] = sinf(phase + cfo * (float)k); }
    const float dc = cosf(8.0f * cfo), ds = sinf(8.0f * cfo);
    for (int b = 0; b < 64; b += 8) {
        for (int k = 0; k < 8; k++) {
            or_[b + k] = sr[b + k] * c[k] + si[b + k] * s[k];
            oi[b + k] = si[b + k] * c[k] - sr[b + k] * s[k];
            float nc = c[k] * dc - s[k] * ds;
            s[k] = s[k] * dc + c[k] * ds;
            c[k] = nc;
        }
    }
}

/* L-LTF1 position from the two L-LTF symbols together, which also resolves the 64-sample ambiguity. */
static int find_ltf(const float *sr, const float *si, float cfo, float *score_out) {
    float tr[64], ti[64], p[LTF_RANGE + 64], e[LTF_RANGE + 64];
    /* Rotate the template once instead of the signal at every position. */
    for (int k = 0; k < 64; k++) {
        float c = cosf(cfo * (float)k), s = sinf(cfo * (float)k);
        tr[k] = g_ltf_t_r[k] * c - g_ltf_t_i[k] * s;
        ti[k] = g_ltf_t_r[k] * s + g_ltf_t_i[k] * c;
    }
    float run = 0.0f;
    for (int k = 0; k < 64; k++) run += sr[k] * sr[k] + si[k] * si[k];
    for (int i = 0; i < LTF_RANGE + 64; i++) {
        v4f ar = v4_all(0.0f), ai = ar, br = ar, bi = ar;
        for (int k = 0; k < 64; k += 8) {
            v4f xr = v4_load(sr + i + k), xi = v4_load(si + i + k), wr = v4_load(tr + k), wi = v4_load(ti + k);
            v4f yr = v4_load(sr + i + k + 4), yi = v4_load(si + i + k + 4), zr = v4_load(tr + k + 4), zi = v4_load(ti + k + 4);
            ar += xr * wr + xi * wi;
            ai += xi * wr - xr * wi;
            br += yr * zr + yi * zi;
            bi += yi * zr - yr * zi;
        }
        float r = v4_sum(ar + br), q = v4_sum(ai + bi);
        p[i] = r * r + q * q;
        e[i] = run;
        run += sr[i + 64] * sr[i + 64] + si[i + 64] * si[i + 64] - sr[i] * sr[i] - si[i] * si[i];
    }
    int best = -1;
    float bs = 0.0f;
    for (int i = 0; i < LTF_RANGE; i++) {
        float den = e[i] + e[i + 64];
        float s = den > 1e-6f ? (p[i] + p[i + 64]) / den : 0.0f;
        if (s > bs) { bs = s; best = i; }
    }
    *score_out = bs;
    return best;
}

/* One data symbol: FFT, pilot phase, equalize, and |H|^2-weighted soft bits in transmit order. */
typedef struct {
    float inv_r[64], inv_i[64], w[48];
    float slope_r, slope_i;
    float amp; /* signal level relative to the L-LTF */
} eq_t;

/* Distance from the nearest constellation level on one axis, for unit mean power. */
static inline float axis_error(float x, int n_bpsc) {
    const float unit = n_bpsc == 1 ? 1.0f : n_bpsc == 2 ? 0.70710678f : n_bpsc == 4 ? 0.31622777f : 0.15430335f;
    const float top = n_bpsc <= 2 ? 1.0f : n_bpsc == 4 ? 3.0f : 7.0f;
    float a = fabsf(x) / unit, l = 2.0f * floorf(0.5f * a) + 1.0f;
    return (a - (l > top ? top : l)) * unit;
}

static void demod_symbol(const float *sr, const float *si, float phase, float cfo, eq_t *q, float pol,
                         int n_bpsc, const uint16_t *map, float *out) {
    float fr[64], fi[64], er[48], ei[48], raw[288];
    derotate64(sr, si, phase, cfo, fr, fi);
    fft64_fwd(fr, fi);
    float nr = 0.0f, ni = 0.0f, pr = 0.0f, pi = 0.0f, h2sum = 1e-30f;
    for (int p = 0; p < 4; p++) {
        int bin = kPilotBins[p];
        /* Weighted by |H|^2 like the data: a faded pilot is mostly noise. */
        float h2 = 1.0f / (q->inv_r[bin] * q->inv_r[bin] + q->inv_i[bin] * q->inv_i[bin] + 1e-30f);
        float ref = kPilotBase[p] * pol * h2;
        h2sum += h2;
        float a = (fr[bin] * q->inv_r[bin] - fi[bin] * q->inv_i[bin]) * ref;
        float b = (fr[bin] * q->inv_i[bin] + fi[bin] * q->inv_r[bin]) * ref;
        if (p < 2) { nr += a; ni += b; } else { pr += a; pi += b; }
    }
    float cpe = atan2f(ni + pi, nr + pr);
    /* The chip's AGC may step its gain by 10 dB inside a packet. */
    float amp = sqrtf((nr + pr) * (nr + pr) + (ni + pi) * (ni + pi)) / h2sum;
    if (amp > 0.75f * q->amp && amp < 1.33f * q->amp) q->amp += 0.15f * (amp - q->amp);
    else q->amp = amp > 1e-3f ? amp : 1e-3f;
    /* The slope across subcarriers drifts slowly (sample clock error), so it is averaged. */
    float cr = pr * nr + pi * ni, ci = pi * nr - pr * ni;
    float mag = sqrtf(cr * cr + ci * ci) + 1e-30f;
    q->slope_r += 0.15f * (cr / mag - q->slope_r);
    q->slope_i += 0.15f * (ci / mag - q->slope_i);
    float slope = atan2f(q->slope_i, q->slope_r) / 28.0f;
    float c0 = cosf(cpe - 26.0f * slope), s0 = sinf(cpe - 26.0f * slope), dc = cosf(slope), ds = sinf(slope);
    const float g = 1.0f / q->amp;
    c0 *= g;
    s0 *= g;
    float pc[53], ps[53];
    for (int k = 0; k < 53; k++) {
        pc[k] = c0; ps[k] = s0;
        float t = c0 * dc - s0 * ds;
        s0 = s0 * dc + c0 * ds;
        c0 = t;
    }
    for (int k = 0; k < 48; k++) {
        int bin = kDataBins[k], x = ((bin >= 32) ? bin - 64 : bin) + 26;
        float a = fr[bin] * q->inv_r[bin] - fi[bin] * q->inv_i[bin];
        float b = fr[bin] * q->inv_i[bin] + fi[bin] * q->inv_r[bin];
        er[k] = a * pc[x] + b * ps[x];
        ei[k] = b * pc[x] - a * ps[x];
    }
    demap_symbol(er, ei, n_bpsc, raw);
    /* Trust each symbol by its own error: one symbol hit by a gain step or by a short burst of
     * interference would otherwise outvote its neighbours. */
    float ev = 0.0f, ws = 1e-30f;
    for (int k = 0; k < 48; k++) {
        float dx = axis_error(er[k], n_bpsc), dy = n_bpsc == 1 ? ei[k] : axis_error(ei[k], n_bpsc);
        ev += q->w[k] * (dx * dx + dy * dy);
        ws += q->w[k];
    }
    const float trust = 1.0f / (ev / ws + 0.03f);
    for (int k = 0, i = 0; k < 48; k++)
        for (int b = 0; b < n_bpsc; b++, i++) raw[i] *= q->w[k] * trust;
    for (int k = 0; k < 48 * n_bpsc; k++) out[k] = raw[map[k]];
}

/* Bits enough for SERVICE, the frame control byte and the decoder's memory. */
#define HEAD_BITS (24 + 48)

/* 1 when the first decoded bits are a zero SERVICE field followed by beacon or probe response. */
static int head_is_beacon(wc_ofdm_ctx_t *ctx, size_t dep_n) {
    uint8_t bits[24 + 48 + 216];
    int n = (int)(dep_n / 2u);
    if (n > (int)sizeof(bits)) n = (int)sizeof(bits);
    viterbi_decode(ctx, ctx->llr_depunc, n, 0, bits);
    uint32_t sc = 0, fc = 0;
    for (int b = 0; b < 7; b++) sc = (sc << 1) | bits[b];
    for (int b = 7; b < 24; b++) {
        uint32_t fb = ((sc >> 6) ^ (sc >> 3)) & 1u;
        sc = ((sc << 1) | fb) & 0x7fu;
        uint32_t v = bits[b] ^ fb;
        if (b < 16) { if (v) return 0; }
        else fc |= v << (b - 16);
    }
    return fc == 0x80u || fc == 0x50u;
}

/* A steady tone (a clock spur, for example) correlates at every lag; an L-STF only at multiples of 16. */
static int is_tone(const float *sr, const float *si, float c16_sq) {
    for (int lag = 4; lag <= 8; lag += 4) {
        v4f a = v4_all(0.0f), c = a;
        for (int k = 0; k < DET_SPAN * 8; k += 4) {
            v4f xr = v4_load(sr + k), xi = v4_load(si + k), yr = v4_load(sr + k + lag), yi = v4_load(si + k + lag);
            a += xr * yr + xi * yi;
            c += xi * yr - xr * yi;
        }
        float x = v4_sum(a), y = v4_sum(c);
        if (x * x + y * y < 0.5f * c16_sq) return 0;
    }
    return 1;
}

static size_t demod_channel_window(wc_ofdm_ctx_t *ctx, const float *sr, const float *si, size_t n,
                                   size_t *pos_io, size_t *need_io, int final, uint64_t base,
                                   uint64_t start_ts_us, uint16_t ch_mhz, float cal_db,
                                   wc_ofdm_frame_cb cb, void *user) {
    det_t det;
    size_t pos = *pos_io, next = *pos_io, frames = 0; /* `det` covers the window from `pos` on */
    int ns = 0, lim = 0;
    *need_io = 0;
    for (;;) {
        int from = (int)((next - pos + 7u) / 8u);
        if (from >= lim) {
            pos = next;
            from = 0;
            ns = pos < n ? detect_correlate(&det, sr + pos, si + pos, n - pos) : 0;
            if (ns <= 0) break;
            lim = ns < DET_BLOCKS ? ns : DET_BLOCKS;
        }
        int h = detect_first(&det, from, lim);
        if (h < 0) { next = pos + 8u * (size_t)lim; continue; }
        int pend = h + DET_PEAK;
        if (pend > ns) {
            if (!final) { pos += 8u * (size_t)h; *need_io = pos + 8u * (DET_PEAK + DET_SPAN) + 16u; break; }
            pend = ns;
        }
        int pk = h;
        float pv = 0.0f;
        for (int b = h; b < pend; b++) {
            float c = det.cr[b] * det.cr[b] + det.ci[b] * det.ci[b];
            if (c > pv) { pv = c; pk = b; }
            else if (c < 0.25f * pv) break; /* past this packet's L-STF */
        }
        size_t p = pos + 8u * (size_t)pk;
        size_t want = p + LTF_FIRST + LTF_RANGE + 192u + 80u;
        if (want > n) {
            if (!final) { pos += 8u * (size_t)h; *need_io = want; break; }
            /* End of the recording: look only as far as the samples go. */
            if (p + LTF_FIRST + LTF_RANGE + 128u > n) { next = p + 64u; continue; }
        }

        if (is_tone(sr + p, si + p, pv)) { next = p + 64u; continue; }

        float cfo0 = -atan2f(det.ci[pk], det.cr[pk]) / 16.0f, score;
        int l = find_ltf(sr + p + LTF_FIRST, si + p + LTF_FIRST, cfo0, &score);
        if (l < 0 || score < LTF_MIN_SCORE) { next = p + 64u; continue; }
        size_t ltf1 = p + LTF_FIRST + (size_t)l, sig = ltf1 + 128u;
        if (sig + 80u > n) { next = p + 64u; continue; }

        /* Fine frequency offset from the two L-LTF symbols, 64 samples apart. */
        float fr = 0.0f, fi = 0.0f, pwr = 0.0f;
        for (size_t k = ltf1; k < ltf1 + 64u; k++) {
            fr += sr[k] * sr[k + 64] + si[k] * si[k + 64];
            fi += sr[k] * si[k + 64] - si[k] * sr[k + 64];
            pwr += sr[k] * sr[k] + si[k] * si[k] + sr[k + 64] * sr[k + 64] + si[k + 64] * si[k + 64];
        }
        float turn = atan2f(fi, fr) - 64.0f * cfo0;
        turn -= 2.0f * (float)M_PI * roundf(turn / (2.0f * (float)M_PI));
        float cfo = cfo0 + turn / 64.0f;
        float rssi = 10.0f * log10f(pwr / 128.0f > 1e-6f ? pwr / 128.0f : 1e-6f) + cal_db;
        rssi = rssi < -127.0f ? -127.0f : rssi > 0.0f ? 0.0f : rssi;

        /* Channel estimate. Every FFT window starts FFT_BACKOFF samples early, inside the guard
         * interval, so a path that arrives before the strongest one stays in the window. */
        size_t ref = ltf1 - FFT_BACKOFF;
        float ar[64], ai[64], br[64], bi[64];
        derotate64(sr + ref, si + ref, 0.0f, cfo, ar, ai);
        derotate64(sr + ref + 64, si + ref + 64, 64.0f * cfo, cfo, br, bi);
        for (int k = 0; k < 64; k++) { ar[k] += br[k]; ai[k] += bi[k]; }
        fft64_fwd(ar, ai);
        eq_t eq = { .slope_r = 1.0f, .amp = 1.0f };
        float wsum = 0.0f;
        for (int k = -26; k <= 26; k++) {
            if (!k) continue;
            int bin = k & 63;
            float hr = 0.5f * ar[bin] * (float)kLtfFreq[k + 26], hi = 0.5f * ai[bin] * (float)kLtfFreq[k + 26];
            float m = hr * hr + hi * hi + 1e-12f;
            eq.inv_r[bin] = hr / m;
            eq.inv_i[bin] = -hi / m;
            wsum += m;
        }
        for (int k = 0; k < 48; k++) {
            int bin = kDataBins[k];
            eq.w[k] = 52.0f / wsum / (eq.inv_r[bin] * eq.inv_r[bin] + eq.inv_i[bin] * eq.inv_i[bin] + 1e-30f);
        }

        float llr[288];
        uint8_t sb[24];
        size_t at = sig + 16u - FFT_BACKOFF;
        demod_symbol(sr + at, si + at, cfo * (float)(at - ref), cfo, &eq, (float)kPilotPol[0], 1, g_deint48, llr);
        viterbi_decode(ctx, llr, 24, 1, sb);
        uint8_t rcode = (uint8_t)((sb[0] << 3) | (sb[1] << 2) | (sb[2] << 1) | sb[3]), par = 0, tail = sb[4];
        uint16_t len = 0;
        for (int b = 0; b < 12; b++) len |= (uint16_t)(sb[5 + b] << b);
        for (int b = 0; b < 18; b++) par ^= sb[b];
        for (int b = 18; b < 24; b++) tail |= sb[b];
        const rate_info_t *ri = lookup_rate(rcode);
        if (!ri || par || tail || len < 14u || len > WC_OFDM_MAX_MPDU || (ctx->beacons_only && len < 40u)) {
            next = ltf1 + 64u;
            continue;
        }
        uint32_t bits = 16u + 8u * (uint32_t)len + 6u;
        uint32_t n_sym = (bits + ri->n_dbps - 1u) / ri->n_dbps;
        size_t data = sig + 80u, end = data + (size_t)n_sym * 80u;
        uint32_t head = ctx->beacons_only ? (HEAD_BITS + ri->n_dbps - 1u) / ri->n_dbps : n_sym;
        if (head > n_sym) head = n_sym;
        if (end > n && !final && (!ctx->beacons_only || data + (size_t)head * 80u > n)) {
            pos += 8u * (size_t)h;
            *need_io = ctx->beacons_only ? data + (size_t)head * 80u : end;
            break;
        }
        if (end > n && final) { next = ltf1 + 64u; continue; }

        const uint16_t *map = ri->n_cbps == 48 ? g_deint48 : ri->n_cbps == 96 ? g_deint96
                            : ri->n_cbps == 192 ? g_deint192 : g_deint288;
        size_t dep_n = 0;
        uint32_t ph = 0, s = 0;
        int beacon = 1;
        for (; s < n_sym; s++) {
            if (s == head && ctx->beacons_only) {
                beacon = head_is_beacon(ctx, dep_n);
                if (!beacon || end > n) break;
            }
            at = data + (size_t)s * 80u + 16u - FFT_BACKOFF;
            demod_symbol(sr + at, si + at, cfo * (float)(at - ref), cfo, &eq, (float)kPilotPol[(s + 1u) % 127u],
                         ri->n_bpsc, map, llr);
            depunc_symbol_llrs(ctx, llr, ri, &dep_n, &ph);
        }
        if (s < n_sym) {
            if (!beacon) { next = data; continue; }
            pos += 8u * (size_t)h; /* a beacon that is not all here yet */
            *need_io = end;
            break;
        }
        if (decode_and_emit_mpdu(ctx, dep_n, bits, len, ri, start_ts_us, base + ltf1, ch_mhz, rssi, cb, user)) {
            frames++;
            next = end;
        } else {
            next = ltf1 + 64u;
        }
    }
    *pos_io = pos;
    return frames;
}

static size_t demod_channel_20m(wc_ofdm_ctx_t *ctx, const float *sr, const float *si, size_t n,
                                uint64_t start_ts_us, uint16_t ch_mhz, float cal_db,
                                wc_ofdm_frame_cb cb, void *user) {
    size_t pos = 0, need;
    if (n < 400u) return 0; /* L-STF, L-LTF and L-SIG */
    return demod_channel_window(ctx, sr, si, n, &pos, &need, 1, 0, start_ts_us, ch_mhz, cal_db, cb, user);
}

/* ---- 2x2 MIMO L-LTF Maximal-Ratio Combining (MRC) 20 MHz OFDM demodulator ---- */
static void ltf_correlate_2rx(const float *sr0, const float *si0,
                              const float *sr1, const float *si1,
                              size_t idx, float cfo0, float cfo1,
                              float *out_score, float *out_s0, float *out_s1) {
    float dc0 = cosf(cfo0), ds0 = sinf(cfo0);
    float dc1 = cosf(cfo1), ds1 = sinf(cfo1);
    float x0r = 0.0f, x0i = 0.0f, ep0 = 0.0f, sum0r = 0.0f, sum0i = 0.0f;
    float x1r = 0.0f, x1i = 0.0f, ep1 = 0.0f, sum1r = 0.0f, sum1i = 0.0f;
    float cs0 = 1.0f, sn0 = 0.0f;
    float cs1 = 1.0f, sn1 = 0.0f;
    for (int k = 0; k < 64; k++) {
        float lr = g_ltf_t_r[k], li = g_ltf_t_i[k];

        float r0 = sr0[idx + (size_t)k], i0 = si0[idx + (size_t)k];
        sum0r += r0; sum0i += i0;
        float d0r = r0 * cs0 + i0 * sn0;
        float d0i = i0 * cs0 - r0 * sn0;
        x0r += d0r * lr + d0i * li;
        x0i += d0i * lr - d0r * li;
        ep0 += d0r * d0r + d0i * d0i;
        float ncs0 = cs0 * dc0 - sn0 * ds0;
        sn0 = sn0 * dc0 + cs0 * ds0;
        cs0 = ncs0;

        float r1 = sr1[idx + (size_t)k], i1 = si1[idx + (size_t)k];
        sum1r += r1; sum1i += i1;
        float d1r = r1 * cs1 + i1 * sn1;
        float d1i = i1 * cs1 - r1 * sn1;
        x1r += d1r * lr + d1i * li;
        x1i += d1i * lr - d1r * li;
        ep1 += d1r * d1r + d1i * d1i;
        float ncs1 = cs1 * dc1 - sn1 * ds1;
        sn1 = sn1 * dc1 + cs1 * ds1;
        cs1 = ncs1;
    }

    /* Exclude DC-railed / constant chains so a stuck ADC rail cannot swamp ep_tot */
    float ac0 = ep0 - (sum0r * sum0r + sum0i * sum0i) * (1.0f / 64.0f);
    float ac1 = ep1 - (sum1r * sum1r + sum1i * sum1i) * (1.0f / 64.0f);
    if (ac0 < 1e-4f || ac0 < 1e-4f * ep0) { ep0 = 0.0f; x0r = 0.0f; x0i = 0.0f; }
    if (ac1 < 1e-4f || ac1 < 1e-4f * ep1) { ep1 = 0.0f; x1r = 0.0f; x1i = 0.0f; }

    float n0 = x0r * x0r + x0i * x0i;
    float n1 = x1r * x1r + x1i * x1i;
    float ep_tot = ep0 + ep1;
    float s_comb = (ep_tot > 1e-6f) ? ((n0 + n1) / ep_tot) : 0.0f;
    /* Guard individual-chain score against near-zero/dead-chain noise floor spikes */
    float min_ep = ep_tot * 0.05f;
    if (min_ep < 1e-6f) min_ep = 1e-6f;
    float s0 = (ep0 > min_ep) ? (n0 / ep0) : 0.0f;
    float s1 = (ep1 > min_ep) ? (n1 / ep1) : 0.0f;

    float best = s_comb;
    if (s0 > best) best = s0;
    if (s1 > best) best = s1;
    if (out_s0) *out_s0 = s0;
    if (out_s1) *out_s1 = s1;
    *out_score = best;
}

static size_t demod_channel_20m_2rx(wc_ofdm_ctx_t *ctx,
                                    const float *sr0, const float *si0,
                                    const float *sr1, const float *si1,
                                    size_t n,
                                    uint64_t start_ts_us, uint16_t ch_mhz, float cal_db,
                                    wc_ofdm_frame_cb cb, void *user) {
    if (n < 400u) return 0;

    size_t decoded_frames = 0;
    size_t pos = 0;

    while (pos + 400u < n) {
        /* 1. Joint 2-chain 16-sample Schmidl-Cox packet detector */
        float c0_r = 0.0f, c0_i = 0.0f, p0_0 = 0.0f, p0_1 = 0.0f, dc0_r = 0.0f, dc0_i = 0.0f;
        float c1_r = 0.0f, c1_i = 0.0f, p1_0 = 0.0f, p1_1 = 0.0f, dc1_r = 0.0f, dc1_i = 0.0f;
        for (int k = 0; k < 16; k++) {
            float x0r = sr0[pos + (size_t)k], x0i = si0[pos + (size_t)k];
            float y0r = sr0[pos + (size_t)k + 16u], y0i = si0[pos + (size_t)k + 16u];
            c0_r += x0r * y0r + x0i * y0i;
            c0_i += x0i * y0r - x0r * y0i;
            p0_0 += x0r * x0r + x0i * x0i;
            p0_1 += y0r * y0r + y0i * y0i;
            dc0_r += x0r; dc0_i += x0i;

            float x1r = sr1[pos + (size_t)k], x1i = si1[pos + (size_t)k];
            float y1r = sr1[pos + (size_t)k + 16u], y1i = si1[pos + (size_t)k + 16u];
            c1_r += x1r * y1r + x1i * y1i;
            c1_i += x1i * y1r - x1r * y1i;
            p1_0 += x1r * x1r + x1i * x1i;
            p1_1 += y1r * y1r + y1i * y1i;
            dc1_r += x1r; dc1_i += x1i;
        }
        float ac0_sc = p0_0 - (dc0_r * dc0_r + dc0_i * dc0_i) * (1.0f / 16.0f);
        float ac1_sc = p1_0 - (dc1_r * dc1_r + dc1_i * dc1_i) * (1.0f / 16.0f);
        if (ac0_sc < 1e-4f || ac0_sc < 1e-4f * p0_0) { c0_r = c0_i = p0_0 = p0_1 = 0.0f; }
        if (ac1_sc < 1e-4f || ac1_sc < 1e-4f * p1_0) { c1_r = c1_i = p1_0 = p1_1 = 0.0f; }

        float cc_r = c0_r + c1_r, cc_i = c0_i + c1_i;
        float cp_0 = p0_0 + p1_0, cp_1 = p0_1 + p1_1;
        float d_tot = cp_0 * cp_1;
        if (d_tot < 1e-6f) {
            pos += 8u;
            continue;
        }
        float m_c = (cc_r * cc_r + cc_i * cc_i) / d_tot;
        float m_0 = (p0_0 * p0_1 > 1e-6f) ? ((c0_r * c0_r + c0_i * c0_i) / (p0_0 * p0_1)) : 0.0f;
        float m_1 = (p1_0 * p1_1 > 1e-6f) ? ((c1_r * c1_r + c1_i * c1_i) / (p1_0 * p1_1)) : 0.0f;
        float m_init = fmaxf(m_c, fmaxf(m_0, m_1));
        if (m_init < 0.55f) {
            pos += 8u;
            continue;
        }

        /* Confirm sustained L-STF plateau (>= 3 hits) and accumulate per-chain coarse CFO */
        int hits_joint = 1;
        int hits0 = (m_0 >= 0.50f) ? 1 : 0;
        int hits1 = (m_1 >= 0.50f) ? 1 : 0;
        float sum_c0r = (m_0 >= 0.50f) ? c0_r : 0.0f, sum_c0i = (m_0 >= 0.50f) ? c0_i : 0.0f;
        float sum_c1r = (m_1 >= 0.50f) ? c1_r : 0.0f, sum_c1i = (m_1 >= 0.50f) ? c1_i : 0.0f;
        float sum_ccr = cc_r, sum_cci = cc_i;

        for (int s = 1; s < 5 && pos + (size_t)s * 16u + 32u < n; s++) {
            size_t q = pos + (size_t)s * 16u;
            float t0r = 0.0f, t0i = 0.0f, tp0_0 = 0.0f, tp0_1 = 0.0f, ts0r = 0.0f, ts0i = 0.0f;
            float t1r = 0.0f, t1i = 0.0f, tp1_0 = 0.0f, tp1_1 = 0.0f, ts1r = 0.0f, ts1i = 0.0f;
            for (int k = 0; k < 16; k++) {
                float x0r = sr0[q + (size_t)k], x0i = si0[q + (size_t)k];
                float y0r = sr0[q + (size_t)k + 16u], y0i = si0[q + (size_t)k + 16u];
                t0r += x0r * y0r + x0i * y0i;
                t0i += x0i * y0r - x0r * y0i;
                tp0_0 += x0r * x0r + x0i * x0i;
                tp0_1 += y0r * y0r + y0i * y0i;
                ts0r += x0r; ts0i += x0i;

                float x1r = sr1[q + (size_t)k], x1i = si1[q + (size_t)k];
                float y1r = sr1[q + (size_t)k + 16u], y1i = si1[q + (size_t)k + 16u];
                t1r += x1r * y1r + x1i * y1i;
                t1i += x1i * y1r - x1r * y1i;
                tp1_0 += x1r * x1r + x1i * x1i;
                tp1_1 += y1r * y1r + y1i * y1i;
                ts1r += x1r; ts1i += x1i;
            }
            float qac0 = tp0_0 - (ts0r * ts0r + ts0i * ts0i) * (1.0f / 16.0f);
            float qac1 = tp1_0 - (ts1r * ts1r + ts1i * ts1i) * (1.0f / 16.0f);
            if (qac0 < 1e-4f || qac0 < 1e-4f * tp0_0) { t0r = t0i = tp0_0 = tp0_1 = 0.0f; }
            if (qac1 < 1e-4f || qac1 < 1e-4f * tp1_0) { t1r = t1i = tp1_0 = tp1_1 = 0.0f; }

            float tcr = t0r + t1r, tci = t0i + t1i;
            float tcp0 = tp0_0 + tp1_0, tcp1 = tp0_1 + tp1_1;
            float sm_c = (tcp0 * tcp1 > 1e-6f) ? ((tcr * tcr + tci * tci) / (tcp0 * tcp1)) : 0.0f;
            float sm_0 = (tp0_0 * tp0_1 > 1e-6f) ? ((t0r * t0r + t0i * t0i) / (tp0_0 * tp0_1)) : 0.0f;
            float sm_1 = (tp1_0 * tp1_1 > 1e-6f) ? ((t1r * t1r + t1i * t1i) / (tp1_0 * tp1_1)) : 0.0f;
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

        /* 2. Joint L-LTF timing search: max(score0, score1, combined) */
        size_t s_begin = pos + 48u;
        size_t s_end   = pos + 240u;
        if (s_end + 128u >= n) break;

        float best_score = 0.0f;
        size_t best_idx = 0;
        for (size_t idx = s_begin; idx < s_end; idx++) {
            float sc = 0.0f;
            ltf_correlate_2rx(sr0, si0, sr1, si1, idx, cfo_c0, cfo_c1, &sc, NULL, NULL);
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
            float sc_prev = 0.0f, sc_next = 0.0f;
            ltf_correlate_2rx(sr0, si0, sr1, si1, best_idx - 64u, cfo_c0, cfo_c1, &sc_prev, NULL, NULL);
            if (best_idx + 128u < n) {
                ltf_correlate_2rx(sr0, si0, sr1, si1, best_idx + 64u, cfo_c0, cfo_c1, &sc_next, NULL, NULL);
            }
            if (sc_prev > sc_next && sc_prev > 0.25f) {
                ltf1 = best_idx - 64u;
            }
        }
        size_t ltf2 = ltf1 + 64u;
        size_t sig_start = ltf1 + 128u;
        if (sig_start + 80u > n) break;

        /* 3. Per-chain fine CFO, power, and DC-rail / dead-chain inspection */
        float fc0_r = 0.0f, fc0_i = 0.0f, ltf_pwr0 = 0.0f;
        float fc1_r = 0.0f, fc1_i = 0.0f, ltf_pwr1 = 0.0f;
        float m0_r = 0.0f, m0_i = 0.0f, m1_r = 0.0f, m1_i = 0.0f;
        for (int k = 0; k < 64; k++) {
            float a1_0 = cfo_c0 * (float)k, a2_0 = cfo_c0 * (float)(k + 64);
            float c1_0 = cosf(a1_0), s1_0 = sinf(a1_0), c2_0 = cosf(a2_0), s2_0 = sinf(a2_0);
            float r1_0 = sr0[ltf1 + (size_t)k] * c1_0 + si0[ltf1 + (size_t)k] * s1_0;
            float i1_0 = si0[ltf1 + (size_t)k] * c1_0 - sr0[ltf1 + (size_t)k] * s1_0;
            float r2_0 = sr0[ltf2 + (size_t)k] * c2_0 + si0[ltf2 + (size_t)k] * s2_0;
            float i2_0 = si0[ltf2 + (size_t)k] * c2_0 - sr0[ltf2 + (size_t)k] * s2_0;
            fc0_r += r1_0 * r2_0 + i1_0 * i2_0;
            fc0_i += r1_0 * i2_0 - i1_0 * r2_0;
            ltf_pwr0 += r1_0 * r1_0 + i1_0 * i1_0 + r2_0 * r2_0 + i2_0 * i2_0;
            m0_r += sr0[ltf1 + (size_t)k] + sr0[ltf2 + (size_t)k];
            m0_i += si0[ltf1 + (size_t)k] + si0[ltf2 + (size_t)k];

            float a1_1 = cfo_c1 * (float)k, a2_1 = cfo_c1 * (float)(k + 64);
            float c1_1 = cosf(a1_1), s1_1 = sinf(a1_1), c2_1 = cosf(a2_1), s2_1 = sinf(a2_1);
            float r1_1 = sr1[ltf1 + (size_t)k] * c1_1 + si1[ltf1 + (size_t)k] * s1_1;
            float i1_1 = si1[ltf1 + (size_t)k] * c1_1 - sr1[ltf1 + (size_t)k] * s1_1;
            float r2_1 = sr1[ltf2 + (size_t)k] * c2_1 + si1[ltf2 + (size_t)k] * s2_1;
            float i2_1 = si1[ltf2 + (size_t)k] * c2_1 - sr1[ltf2 + (size_t)k] * s2_1;
            fc1_r += r1_1 * r2_1 + i1_1 * i2_1;
            fc1_i += r1_1 * i2_1 - i1_1 * r2_1;
            ltf_pwr1 += r1_1 * r1_1 + i1_1 * i1_1 + r2_1 * r2_1 + i2_1 * i2_1;
            m1_r += sr1[ltf1 + (size_t)k] + sr1[ltf2 + (size_t)k];
            m1_i += si1[ltf1 + (size_t)k] + si1[ltf2 + (size_t)k];
        }
        float cfo0 = cfo_c0 + atan2f(fc0_i, fc0_r) / 64.0f;
        float cfo1 = cfo_c1 + atan2f(fc1_i, fc1_r) / 64.0f;
        float mean_pwr0 = ltf_pwr0 / 128.0f;
        float mean_pwr1 = ltf_pwr1 / 128.0f;
        m0_r /= 128.0f; m0_i /= 128.0f;
        m1_r /= 128.0f; m1_i /= 128.0f;
        float ac_var0 = mean_pwr0 - (m0_r * m0_r + m0_i * m0_i);
        float ac_var1 = mean_pwr1 - (m1_r * m1_r + m1_i * m1_i);

        float ltf_s0 = 0.0f, ltf_s1 = 0.0f, ltf_sc = 0.0f;
        ltf_correlate_2rx(sr0, si0, sr1, si1, ltf1, cfo0, cfo1, &ltf_sc, &ltf_s0, &ltf_s1);

        /* 4. Per-chain H_c[k] and frequency-domain noise variance sigma_f^2 (excluding DC bin 0) */
        const size_t backoff = (ltf1 >= 2u) ? 2u : 0u;
        const size_t cp_off = 16u - backoff;
        float f1_0r[64], f1_0i[64], f2_0r[64], f2_0i[64];
        float f1_1r[64], f1_1i[64], f2_1r[64], f2_1i[64];
        for (int k = 0; k < 64; k++) {
            size_t i1 = ltf1 - backoff + (size_t)k;
            size_t i2 = ltf2 - backoff + (size_t)k;
            float d1 = (float)(i1 - (ltf1 - backoff));
            float d2 = (float)(i2 - (ltf1 - backoff));

            float a1_0 = cfo0 * d1, a2_0 = cfo0 * d2;
            float c1_0 = cosf(a1_0), s1_0 = sinf(a1_0), c2_0 = cosf(a2_0), s2_0 = sinf(a2_0);
            f1_0r[k] = sr0[i1] * c1_0 + si0[i1] * s1_0;
            f1_0i[k] = si0[i1] * c1_0 - sr0[i1] * s1_0;
            f2_0r[k] = sr0[i2] * c2_0 + si0[i2] * s2_0;
            f2_0i[k] = si0[i2] * c2_0 - sr0[i2] * s2_0;

            float a1_1 = cfo1 * d1, a2_1 = cfo1 * d2;
            float c1_1 = cosf(a1_1), s1_1 = sinf(a1_1), c2_1 = cosf(a2_1), s2_1 = sinf(a2_1);
            f1_1r[k] = sr1[i1] * c1_1 + si1[i1] * s1_1;
            f1_1i[k] = si1[i1] * c1_1 - sr1[i1] * s1_1;
            f2_1r[k] = sr1[i2] * c2_1 + si1[i2] * s2_1;
            f2_1i[k] = si1[i2] * c2_1 - sr1[i2] * s2_1;
        }
        fft64_fwd(f1_0r, f1_0i); fft64_fwd(f2_0r, f2_0i);
        fft64_fwd(f1_1r, f1_1i); fft64_fwd(f2_1r, f2_1i);

        float H0_r[64], H0_i[64], H1_r[64], H1_i[64];
        memset(H0_r, 0, sizeof(H0_r)); memset(H0_i, 0, sizeof(H0_i));
        memset(H1_r, 0, sizeof(H1_r)); memset(H1_i, 0, sizeof(H1_i));
        float sum_p0 = 0.0f, sum_n0 = 0.0f;
        float sum_p1 = 0.0f, sum_n1 = 0.0f;

        for (int k = -26; k <= 26; k++) {
            if (k == 0) continue;
            int bin = (k < 0) ? (64 + k) : k;
            float ltf_sym = (float)kLtfFreq[k + 26];

            float h0r = 0.5f * (f1_0r[bin] + f2_0r[bin]) * ltf_sym;
            float h0i = 0.5f * (f1_0i[bin] + f2_0i[bin]) * ltf_sym;
            float d0r = f1_0r[bin] - f2_0r[bin];
            float d0i = f1_0i[bin] - f2_0i[bin];
            H0_r[bin] = h0r; H0_i[bin] = h0i;
            sum_p0 += h0r * h0r + h0i * h0i;
            sum_n0 += d0r * d0r + d0i * d0i;

            float h1r = 0.5f * (f1_1r[bin] + f2_1r[bin]) * ltf_sym;
            float h1i = 0.5f * (f1_1i[bin] + f2_1i[bin]) * ltf_sym;
            float d1r = f1_1r[bin] - f2_1r[bin];
            float d1i = f1_1i[bin] - f2_1i[bin];
            H1_r[bin] = h1r; H1_i[bin] = h1i;
            sum_p1 += h1r * h1r + h1i * h1i;
            sum_n1 += d1r * d1r + d1i * d1i;
        }

        float P_f0 = sum_p0 / 52.0f;
        float P_f1 = sum_p1 / 52.0f;
        float s2_raw0 = sum_n0 / 104.0f; /* Var(F1 - F2) = 2 * sigma_f^2 */
        float s2_raw1 = sum_n1 / 104.0f;
        float s2_floor = 1e-6f * fmaxf(P_f0, P_f1) + 1e-12f;
        float sigma2_0 = (s2_raw0 > s2_floor) ? s2_raw0 : s2_floor;
        float sigma2_1 = (s2_raw1 > s2_floor) ? s2_raw1 : s2_floor;

        float sig0 = P_f0 - 0.5f * s2_raw0;
        float sig1 = P_f1 - 0.5f * s2_raw1;
        float snr0 = (sig0 > 0.0f) ? (sig0 / sigma2_0) : 0.0f;
        float snr1 = (sig1 > 0.0f) ? (sig1 / sigma2_1) : 0.0f;

        /* 5. Automatic single-chain fallback checks:
         *    dead / no-antenna / SNR < 0.5 / DC-rail / CFO divergence */
        int ok0 = isfinite(P_f0) && isfinite(sigma2_0) && (mean_pwr0 > 1e-6f) &&
                  (ac_var0 > 1e-6f) && (P_f0 > 1e-10f) && (snr0 >= 0.5f);
        int ok1 = isfinite(P_f1) && isfinite(sigma2_1) && (mean_pwr1 > 1e-6f) &&
                  (ac_var1 > 1e-6f) && (P_f1 > 1e-10f) && (snr1 >= 0.5f);

        if (!ok0 && !ok1) {
            /* If both borderline SNR < 0.5, still attempt whichever chain is alive with higher score */
            int alive0 = isfinite(P_f0) && (mean_pwr0 > 1e-6f) && (ac_var0 > 1e-6f) && (P_f0 > 1e-10f);
            int alive1 = isfinite(P_f1) && (mean_pwr1 > 1e-6f) && (ac_var1 > 1e-6f) && (P_f1 > 1e-10f);
            if (!alive0 && !alive1) {
                pos += 32u;
                continue;
            }
            if (alive0 && (!alive1 || (ltf_s0 >= ltf_s1))) ok0 = 1;
            else ok1 = 1;
        }

        if (ok0 && ok1 && fabsf(cfo0 - cfo1) > 0.0025f) {
            /* CFO divergence between chains: fall back to the stronger/cleaner chain */
            float q0 = ltf_s0 * (1.0f + fminf(snr0, 100.0f));
            float q1 = ltf_s1 * (1.0f + fminf(snr1, 100.0f));
            if (q0 >= q1) ok1 = 0;
            else          ok0 = 0;
        }

        float cfo = ok0 && ok1
            ? ((snr0 * cfo0 + snr1 * cfo1) / fmaxf(snr0 + snr1, 1e-6f))
            : (ok0 ? cfo0 : cfo1);

        float mean_pwr = (ok0 && ok1) ? (0.5f * (mean_pwr0 + mean_pwr1))
                                      : (ok0 ? mean_pwr0 : mean_pwr1);
        float rssi_f = 10.0f * log10f(mean_pwr > 1e-6f ? mean_pwr : 1e-6f) + cal_db;
        if (rssi_f < -127.0f) rssi_f = -127.0f;
        if (rssi_f > 0.0f) rssi_f = 0.0f;

        /* 6. Noise-weighted MRC combining weights W_c[k] and per-subcarrier post-MRC CSI D[k] */
        float W0_r[64], W0_i[64], W1_r[64], W1_i[64], D_bin[64];
        memset(W0_r, 0, sizeof(W0_r)); memset(W0_i, 0, sizeof(W0_i));
        memset(W1_r, 0, sizeof(W1_r)); memset(W1_i, 0, sizeof(W1_i));
        memset(D_bin, 0, sizeof(D_bin));

        float inv_s2_0 = ok0 ? (1.0f / sigma2_0) : 0.0f;
        float inv_s2_1 = ok1 ? (1.0f / sigma2_1) : 0.0f;
        for (int k = -26; k <= 26; k++) {
            if (k == 0) continue;
            int bin = (k < 0) ? (64 + k) : k;
            float d0 = ok0 ? ((H0_r[bin] * H0_r[bin] + H0_i[bin] * H0_i[bin]) * inv_s2_0) : 0.0f;
            float d1 = ok1 ? ((H1_r[bin] * H1_r[bin] + H1_i[bin] * H1_i[bin]) * inv_s2_1) : 0.0f;
            float Dk = d0 + d1;
            D_bin[bin] = Dk;
            if (Dk > 1e-24f) {
                float invD = 1.0f / Dk;
                if (ok0) {
                    W0_r[bin] =  H0_r[bin] * inv_s2_0 * invD;
                    W0_i[bin] = -H0_i[bin] * inv_s2_0 * invD;
                }
                if (ok1) {
                    W1_r[bin] =  H1_r[bin] * inv_s2_1 * invD;
                    W1_i[bin] = -H1_i[bin] * inv_s2_1 * invD;
                }
            }
        }

        float D_sum = 0.0f;
        for (int k = 0; k < 48; k++) D_sum += D_bin[kDataBins[k]];
        float D_mean = D_sum / 48.0f;
        float g_csi[48];
        for (int k = 0; k < 48; k++) {
            float g = (D_mean > 1e-24f) ? (D_bin[kDataBins[k]] / D_mean) : 1.0f;
            if (g > 8.0f) g = 8.0f;
            g_csi[k] = g;
        }

        /* 7. Decode L-SIG with MRC + pilot CPE correction + CSI weighting */
        float s0_r[64], s0_i[64], s1_r[64], s1_i[64];
        for (int k = 0; k < 64; k++) {
            size_t sidx = sig_start + cp_off + (size_t)k;
            float a = cfo * (float)(sidx - (ltf1 - backoff));
            float cs = cosf(a), sn = sinf(a);
            if (ok0) {
                s0_r[k] = sr0[sidx] * cs + si0[sidx] * sn;
                s0_i[k] = si0[sidx] * cs - sr0[sidx] * sn;
            }
            if (ok1) {
                s1_r[k] = sr1[sidx] * cs + si1[sidx] * sn;
                s1_i[k] = si1[sidx] * cs - sr1[sidx] * sn;
            }
        }
        if (ok0) fft64_fwd(s0_r, s0_i);
        if (ok1) fft64_fwd(s1_r, s1_i);

        float pe_r = 0.0f, pe_i = 0.0f;
        for (int p = 0; p < 4; p++) {
            int bin = kPilotBins[p];
            float zr = 0.0f, zi = 0.0f;
            if (ok0) {
                zr += s0_r[bin] * W0_r[bin] - s0_i[bin] * W0_i[bin];
                zi += s0_r[bin] * W0_i[bin] + s0_i[bin] * W0_r[bin];
            }
            if (ok1) {
                zr += s1_r[bin] * W1_r[bin] - s1_i[bin] * W1_i[bin];
                zi += s1_r[bin] * W1_i[bin] + s1_i[bin] * W1_r[bin];
            }
            float wt = D_bin[bin] * kPilotBase[p] * (float)kPilotPol[0];
            pe_r += zr * wt;
            pe_i += zi * wt;
        }
        float cpe = atan2f(pe_i, pe_r);
        float cpe_c = cosf(cpe), cpe_s = sinf(cpe);

        float eq_r[48], eq_i[48], raw_llr[288], deint_llr[288];
        for (int k = 0; k < 48; k++) {
            int bin = kDataBins[k];
            float zr = 0.0f, zi = 0.0f;
            if (ok0) {
                zr += s0_r[bin] * W0_r[bin] - s0_i[bin] * W0_i[bin];
                zi += s0_r[bin] * W0_i[bin] + s0_i[bin] * W0_r[bin];
            }
            if (ok1) {
                zr += s1_r[bin] * W1_r[bin] - s1_i[bin] * W1_i[bin];
                zi += s1_r[bin] * W1_i[bin] + s1_i[bin] * W1_r[bin];
            }
            eq_r[k] = zr * cpe_c + zi * cpe_s;
            eq_i[k] = zi * cpe_c - zr * cpe_s;
        }
        demap_symbol(eq_r, eq_i, 1, raw_llr);
        for (int k = 0; k < 48; k++) raw_llr[k] *= g_csi[k];
        for (int k = 0; k < 48; k++) deint_llr[k] = raw_llr[g_deint48[k]];

        uint8_t sig_bits[24];
        viterbi_decode(ctx, deint_llr, 24, 1, sig_bits);

        uint8_t rcode = (uint8_t)((sig_bits[0] << 3) | (sig_bits[1] << 2) | (sig_bits[2] << 1) | sig_bits[3]);
        uint8_t rsv = sig_bits[4];
        uint16_t psdu_len = 0;
        for (int b = 0; b < 12; b++) psdu_len |= (uint16_t)(sig_bits[5 + b] << b);
        uint8_t par = 0;
        for (int b = 0; b < 18; b++) par ^= sig_bits[b];
        uint8_t tail = 0;
        for (int b = 18; b < 24; b++) tail |= sig_bits[b];

        const rate_info_t *ri = lookup_rate(rcode);
        if (!ri || rsv != 0 || par != 0 || tail != 0 || psdu_len < 14u || psdu_len > WC_OFDM_MAX_MPDU) {
            pos += 32u;
            continue;
        }

        uint32_t total_data_bits = 16u + 8u * (uint32_t)psdu_len + 6u;
        uint32_t n_sym = (total_data_bits + ri->n_dbps - 1u) / ri->n_dbps;
        size_t data_start = sig_start + 80u;
        size_t pkt_end = data_start + (size_t)n_sym * 80u;
        if (pkt_end > n) {
            pos = ltf1 + 64u;
            continue;
        }

        const uint16_t *deint_map =
            (ri->n_cbps == 48)  ? g_deint48  :
            (ri->n_cbps == 96)  ? g_deint96  :
            (ri->n_cbps == 192) ? g_deint192 : g_deint288;

        /* 8. Demap, CSI-scale, deinterleave, and depuncture all n_sym data symbols */
        float dc_f = cosf(cfo), ds_f = sinf(cfo);
        size_t dep_n = 0;
        uint32_t punc_phase = 0;
        for (uint32_t s = 0; s < n_sym; s++) {
            size_t s_base = data_start + (size_t)s * 80u;
            float a0 = cfo * (float)((s_base + cp_off) - (ltf1 - backoff));
            float cs = cosf(a0), sn = sinf(a0);
            for (int k = 0; k < 64; k++) {
                size_t sidx = s_base + cp_off + (size_t)k;
                if (ok0) {
                    s0_r[k] = sr0[sidx] * cs + si0[sidx] * sn;
                    s0_i[k] = si0[sidx] * cs - sr0[sidx] * sn;
                }
                if (ok1) {
                    s1_r[k] = sr1[sidx] * cs + si1[sidx] * sn;
                    s1_i[k] = si1[sidx] * cs - sr1[sidx] * sn;
                }
                float ncs = cs * dc_f - sn * ds_f;
                sn = sn * dc_f + cs * ds_f;
                cs = ncs;
            }
            if (ok0) fft64_fwd(s0_r, s0_i);
            if (ok1) fft64_fwd(s1_r, s1_i);

            /* Post-MRC pilot CPE + SFO tracking */
            float pol = (float)kPilotPol[(s + 1u) % 127u];
            float pneg_r = 0.0f, pneg_i = 0.0f, ppos_r = 0.0f, ppos_i = 0.0f;
            for (int p = 0; p < 4; p++) {
                int bin = kPilotBins[p];
                float zr = 0.0f, zi = 0.0f;
                if (ok0) {
                    zr += s0_r[bin] * W0_r[bin] - s0_i[bin] * W0_i[bin];
                    zi += s0_r[bin] * W0_i[bin] + s0_i[bin] * W0_r[bin];
                }
                if (ok1) {
                    zr += s1_r[bin] * W1_r[bin] - s1_i[bin] * W1_i[bin];
                    zi += s1_r[bin] * W1_i[bin] + s1_i[bin] * W1_r[bin];
                }
                float wt = D_bin[bin] * kPilotBase[p] * pol;
                if (p < 2) { pneg_r += zr * wt; pneg_i += zi * wt; }
                else       { ppos_r += zr * wt; ppos_i += zi * wt; }
            }
            cpe = atan2f(pneg_i + ppos_i, pneg_r + ppos_r);
            float cr_r = ppos_r * pneg_r + ppos_i * pneg_i;
            float cr_i = ppos_i * pneg_r - ppos_r * pneg_i;
            float slope = atan2f(cr_i, cr_r) / 28.0f;

            for (int k = 0; k < 48; k++) {
                int bin = kDataBins[k];
                int sc_idx = (bin >= 32) ? (bin - 64) : bin;
                float phi = cpe + slope * (float)sc_idx;
                float pc = cosf(phi), ps = sinf(phi);
                float zr = 0.0f, zi = 0.0f;
                if (ok0) {
                    zr += s0_r[bin] * W0_r[bin] - s0_i[bin] * W0_i[bin];
                    zi += s0_r[bin] * W0_i[bin] + s0_i[bin] * W0_r[bin];
                }
                if (ok1) {
                    zr += s1_r[bin] * W1_r[bin] - s1_i[bin] * W1_i[bin];
                    zi += s1_r[bin] * W1_i[bin] + s1_i[bin] * W1_r[bin];
                }
                eq_r[k] = zr * pc + zi * ps;
                eq_i[k] = zi * pc - zr * ps;
            }
            demap_symbol(eq_r, eq_i, ri->n_bpsc, raw_llr);
            for (int k = 0; k < 48; k++) {
                float g = g_csi[k];
                for (int b = 0; b < ri->n_bpsc; b++) {
                    raw_llr[k * ri->n_bpsc + b] *= g;
                }
            }
            for (int k = 0; k < ri->n_cbps; k++) deint_llr[k] = raw_llr[deint_map[k]];

            depunc_symbol_llrs(ctx, deint_llr, ri, &dep_n, &punc_phase);
        }

        if (decode_and_emit_mpdu(ctx, dep_n, total_data_bits, psdu_len, ri,
                                 start_ts_us, ltf1, ch_mhz, rssi_f, cb, user)) {
            decoded_frames++;
            pos = pkt_end;
        } else {
            pos = ltf1 + 64u;
        }
    }

    return decoded_frames;
}

/* ---- Single 20 MHz subchannel IEEE 802.11b Clause 15/16 DSSS/CCK (1/2/5.5/11 Mbps) demodulator ---- */
static inline void barker_corr20(const float *sr, const float *si, size_t idx, float *zr, float *zi) {
    float ar = 0.0f, ai = 0.0f;
    for (int m = 0; m < 20; m++) {
        float b = g_barker20[m];
        ar += sr[idx + (size_t)m] * b;
        ai += si[idx + (size_t)m] * b;
    }
    *zr = ar;
    *zi = ai;
}

static inline uint8_t dsss_descramble_bit(uint32_t *dsc, uint8_t in_bit) {
    uint8_t out = (uint8_t)((in_bit ^ ((*dsc >> 3) & 1u) ^ ((*dsc >> 6) & 1u)) & 1u);
    *dsc = ((*dsc << 1) | (in_bit & 1u)) & 0x7fu;
    return out;
}

static inline void dsss_slice_dqpsk(float cr, float ci, uint8_t *b0, uint8_t *b1) {
    if (cr >= fabsf(ci))      { *b0 = 0u; *b1 = 0u; }
    else if (ci > fabsf(cr))  { *b0 = 0u; *b1 = 1u; }
    else if (-cr > fabsf(ci)) { *b0 = 1u; *b1 = 1u; }
    else                      { *b0 = 1u; *b1 = 0u; }
}

static inline void cck_rot_neg_q(float r, float i, int q, float *or_p, float *oi_p) {
    switch (q & 3) {
        case 0:  *or_p =  r; *oi_p =  i; break;
        case 1:  *or_p =  i; *oi_p = -r; break;
        case 2:  *or_p = -r; *oi_p = -i; break;
        default: *or_p = -i; *oi_p =  r; break;
    }
}

/* Decode IEEE 802.11 Clause 16.4.6.5 CCK payload (5.5 or 11 Mbps) using exact
 * fractional chip timing at 11 Mcps (20/11 samples/chip), intra-symbol & inter-symbol
 * CFO derotation, FWT correlation over the 4 (5.5M) or 64 (11M) complementary
 * codes, odd-symbol +pi rotation on phi1, and continuous self-sync descrambling. */
static void demod_cck_payload(const float *sr, const float *si,
                              double cck_base, uint16_t psdu_len, int is_11m,
                              float cfo_ang, float h_prev_r, float h_prev_i,
                              uint32_t h_dsc, uint8_t *mpdu_buf) {
    const double chip_step = 20.0 / 11.0;
    size_t n_syms = is_11m ? (size_t)psdu_len : ((size_t)psdu_len * 2u);

    float chip_c[8], chip_s[8];
    for (int c = 0; c < 8; c++) {
        float ang = ((float)c - 3.5f) * (cfo_ang / 11.0f);
        chip_c[c] = cosf(ang);
        chip_s[c] = sinf(ang);
    }
    /* Time from center of last PLCP header symbol (data_sym_base - 10 samples) to
     * center of CCK symbol 0 (data_sym_base + 80/11 samples) is 19/22 us.
     * Consecutive CCK symbols are 8/11 us apart. */
    float step0_c = cosf(cfo_ang * (19.0f / 22.0f));
    float step0_s = sinf(cfo_ang * (19.0f / 22.0f));
    float step_c  = cosf(cfo_ang * (8.0f / 11.0f));
    float step_s  = sinf(cfo_ang * (8.0f / 11.0f));

    for (size_t sym = 0; sym < n_syms; sym++) {
        double sym_t0 = cck_base + (double)sym * (160.0 / 11.0);
        float ur[8], ui[8];
        for (int c = 0; c < 8; c++) {
            double fidx = sym_t0 + ((double)c + 0.5) * chip_step - 0.5;
            size_t i0 = (size_t)floor(fidx);
            float frac = (float)(fidx - (double)i0);
            float xr = sr[i0] + frac * (sr[i0 + 1u] - sr[i0]);
            float xi = si[i0] + frac * (si[i0 + 1u] - si[i0]);
            ur[c] = xr * chip_c[c] + xi * chip_s[c];
            ui[c] = xi * chip_c[c] - xr * chip_s[c];
        }
        /* Strip fixed signs of c3 and c6 in Eq. (16-2) */
        ur[3] = -ur[3]; ui[3] = -ui[3];
        ur[6] = -ur[6]; ui[6] = -ui[6];

        float best_mag2 = -1.0f;
        float best_zr = 0.0f, best_zi = 0.0f;
        int best_q2 = 0, best_q3 = 0, best_q4 = 0;

        if (is_11m) {
            for (int q2 = 0; q2 < 4; q2++) {
                float a0r, a0i, a1r, a1i, a2r, a2i, a3r, a3i;
                float t0r, t0i, t1r, t1i, t2r, t2i, t3r, t3i;
                cck_rot_neg_q(ur[0], ui[0], q2, &t0r, &t0i);
                cck_rot_neg_q(ur[2], ui[2], q2, &t1r, &t1i);
                cck_rot_neg_q(ur[4], ui[4], q2, &t2r, &t2i);
                cck_rot_neg_q(ur[6], ui[6], q2, &t3r, &t3i);
                a0r = t0r + ur[1]; a0i = t0i + ui[1];
                a1r = t1r + ur[3]; a1i = t1i + ui[3];
                a2r = t2r + ur[5]; a2i = t2i + ui[5];
                a3r = t3r + ur[7]; a3i = t3i + ui[7];

                for (int q3 = 0; q3 < 4; q3++) {
                    float s0r, s0i, s1r, s1i;
                    cck_rot_neg_q(a0r, a0i, q3, &s0r, &s0i);
                    cck_rot_neg_q(a2r, a2i, q3, &s1r, &s1i);
                    float b0r = s0r + a1r, b0i = s0i + a1i;
                    float b1r = s1r + a3r, b1i = s1i + a3i;

                    for (int q4 = 0; q4 < 4; q4++) {
                        float r4r, r4i;
                        cck_rot_neg_q(b0r, b0i, q4, &r4r, &r4i);
                        float zr = r4r + b1r, zi = r4i + b1i;
                        float mag2 = zr * zr + zi * zi;
                        if (mag2 > best_mag2) {
                            best_mag2 = mag2;
                            best_zr = zr;
                            best_zi = zi;
                            best_q2 = q2;
                            best_q3 = q3;
                            best_q4 = q4;
                        }
                    }
                }
            }
        } else {
            /* 5.5 Mbps: phi2 in {pi/2, 3pi/2} (q2 in {1,3}), phi3=0 (q3=0), phi4 in {0, pi} (q4 in {0,2}) */
            for (int iq2 = 0; iq2 < 2; iq2++) {
                int q2 = iq2 ? 3 : 1;
                float t0r, t0i, t1r, t1i, t2r, t2i, t3r, t3i;
                cck_rot_neg_q(ur[0], ui[0], q2, &t0r, &t0i);
                cck_rot_neg_q(ur[2], ui[2], q2, &t1r, &t1i);
                cck_rot_neg_q(ur[4], ui[4], q2, &t2r, &t2i);
                cck_rot_neg_q(ur[6], ui[6], q2, &t3r, &t3i);
                float b0r = (t0r + ur[1]) + (t1r + ur[3]);
                float b0i = (t0i + ui[1]) + (t1i + ui[3]);
                float b1r = (t2r + ur[5]) + (t3r + ur[7]);
                float b1i = (t2i + ui[5]) + (t3i + ui[7]);
                for (int iq4 = 0; iq4 < 2; iq4++) {
                    int q4 = iq4 ? 2 : 0;
                    float r4r, r4i;
                    cck_rot_neg_q(b0r, b0i, q4, &r4r, &r4i);
                    float zr = r4r + b1r, zi = r4i + b1i;
                    float mag2 = zr * zr + zi * zi;
                    if (mag2 > best_mag2) {
                        best_mag2 = mag2;
                        best_zr = zr;
                        best_zi = zi;
                        best_q2 = q2;
                        best_q4 = q4;
                    }
                }
            }
        }

        float dr = best_zr * h_prev_r + best_zi * h_prev_i;
        float di = best_zi * h_prev_r - best_zr * h_prev_i;
        h_prev_r = best_zr;
        h_prev_i = best_zi;

        float sc = (sym == 0u) ? step0_c : step_c;
        float ss = (sym == 0u) ? step0_s : step_s;
        float cr = dr * sc + di * ss;
        float ci = di * sc - dr * ss;
        if (sym & 1u) { cr = -cr; ci = -ci; } /* Table 16-4 odd-symbol +pi rotation */

        uint8_t d0 = 0u, d1 = 0u;
        dsss_slice_dqpsk(cr, ci, &d0, &d1);

        if (is_11m) {
            uint8_t bits[8] = {
                d0, d1,
                (uint8_t)((best_q2 >> 1) & 1), (uint8_t)(best_q2 & 1),
                (uint8_t)((best_q3 >> 1) & 1), (uint8_t)(best_q3 & 1),
                (uint8_t)((best_q4 >> 1) & 1), (uint8_t)(best_q4 & 1)
            };
            uint8_t bv = 0u;
            for (int b = 0; b < 8; b++) {
                bv |= (uint8_t)(dsss_descramble_bit(&h_dsc, bits[b]) << b);
            }
            mpdu_buf[sym] = bv;
        } else {
            uint8_t d2 = (best_q2 == 3) ? 1u : 0u;
            uint8_t d3 = (best_q4 == 2) ? 1u : 0u;
            uint8_t nib = 0u;
            nib |= (uint8_t)(dsss_descramble_bit(&h_dsc, d0) << 0);
            nib |= (uint8_t)(dsss_descramble_bit(&h_dsc, d1) << 1);
            nib |= (uint8_t)(dsss_descramble_bit(&h_dsc, d2) << 2);
            nib |= (uint8_t)(dsss_descramble_bit(&h_dsc, d3) << 3);
            if ((sym & 1u) == 0u) {
                mpdu_buf[sym >> 1] = nib;
            } else {
                mpdu_buf[sym >> 1] |= (uint8_t)(nib << 4);
            }
        }
    }
}

/* The payload of a DSSS/CCK frame whose PLCP header has been decoded. */
typedef struct {
    const float *sr, *si;
    size_t at;                /* first payload symbol (1 and 2 Mbps) */
    double cck_at;            /* the same with sub-sample timing (5.5 and 11 Mbps) */
    uint8_t rate_500k;
    float cfo_ang, prev_r, prev_i;
    uint32_t dsc;
} dsss_payload_t;

static void demod_dsss_payload(const dsss_payload_t *d, uint16_t bytes, uint8_t *out) {
    if (d->rate_500k > 4u) {
        demod_cck_payload(d->sr, d->si, d->cck_at, bytes, d->rate_500k == 22u,
                          d->cfo_ang, d->prev_r, d->prev_i, d->dsc, out);
        return;
    }
    const float cfo_c = cosf(d->cfo_ang), cfo_s = sinf(d->cfo_ang);
    const int per_byte = d->rate_500k == 2u ? 8 : 4;
    float pr = d->prev_r, pi = d->prev_i;
    uint32_t dsc = d->dsc;
    size_t at = d->at;
    for (uint16_t bi = 0; bi < bytes; bi++) {
        uint8_t bv = 0;
        for (int q = 0; q < per_byte; q++, at += 20u) {
            float zr, zi;
            barker_corr20(d->sr, d->si, at, &zr, &zi);
            float dr = zr * pr + zi * pi, di = zi * pr - zr * pi;
            pr = zr;
            pi = zi;
            float cr = dr * cfo_c + di * cfo_s;
            if (per_byte == 8) {
                bv |= (uint8_t)(dsss_descramble_bit(&dsc, (cr < 0.0f) ? 1u : 0u) << q);
            } else {
                uint8_t b0, b1;
                dsss_slice_dqpsk(cr, di * cfo_c - dr * cfo_s, &b0, &b1);
                bv |= (uint8_t)(dsss_descramble_bit(&dsc, b0) << (2 * q));
                bv |= (uint8_t)(dsss_descramble_bit(&dsc, b1) << (2 * q + 1));
            }
        }
        out[bi] = bv;
    }
}

/* Decodes from *pos_io on. Unless `final`, it stops where a frame could reach past the window and
 * sets *need_io to the window length it wants before it is called again. Samples before
 * *min_start_io are never used again; the caller keeps DSSS_BACK samples before *pos_io. */
#define DSSS_BACK 1280u
static size_t demod_dsss_window(wc_ofdm_ctx_t *ctx, const float *sr, const float *si, size_t n,
                                size_t *pos_io, size_t *min_start_io, size_t *need_io, int final, uint64_t base,
                                uint64_t start_ts_us, uint16_t ch_mhz, float cal_db,
                                wc_ofdm_frame_cb cb, void *user) {
    size_t decoded_frames = 0;
    size_t min_start = *min_start_io;
    size_t pos = *pos_io;
    /* Minimum short-preamble 14B MPDU at 11 Mbps = (72 + 24)*20 + ceil(14*160/11) ~ 2124 samples;
     * a window that is not the last one also has to hold the preamble search and the header. */
    const size_t tail = final ? 2100u : 220u * 20u + 48u * 20u + 40u;
    *need_io = 0;

    while (pos + tail <= n) {
        /* 1. Fast coarse energy check over 160 samples (8 us) */
        float raw_e = 0.0f;
        for (size_t i = 0; i < 160u; i += 2u) {
            raw_e += sr[pos + i] * sr[pos + i] + si[pos + i] * si[pos + i];
        }
        raw_e *= 2.0f;
        if (raw_e < 1e-4f) {
            pos += 320u;
            continue;
        }

        /* 2. Fast adjacent 5-MHz channel bleed rejection via 128-sample lag-1 spectral centroid
         *    BEFORE running the 20-phase Barker correlation search!
         *    Unambiguous range [-10, +10] MHz; reject if |f_centroid| > 1.5 MHz (0.47 rad). */
        float r1_r = 0.0f, r1_i = 0.0f;
        size_t cen_len = (pos + 129u < n) ? 128u : (n - pos - 1u);
        for (size_t i = 0; i < cen_len; i++) {
            float x0r = sr[pos + i], x0i = si[pos + i];
            float x1r = sr[pos + i + 1u], x1i = si[pos + i + 1u];
            r1_r += x1r * x0r + x1i * x0i;
            r1_i += x1i * x0r - x1r * x0i;
        }
        if (fabsf(atan2f(r1_i, r1_r)) > 0.47f) {
            pos += 640u;
            continue;
        }

        /* 3. Test all 20 symbol-timing phases tau in 0..19 over 8 symbols (160 samples) */
        int best_tau = 0;
        float best_coh = 0.0f;
        float coh_arr[20];
        for (int tau = 0; tau < 20; tau++) {
            float coh = 0.0f;
            for (int s = 0; s < 8; s++) {
                float zr, zi;
                barker_corr20(sr, si, pos + (size_t)tau + (size_t)s * 20u, &zr, &zi);
                coh += zr * zr + zi * zi;
            }
            coh_arr[tau] = coh;
            if (coh > best_coh) {
                best_coh = coh;
                best_tau = tau;
            }
        }
        if (best_coh < 0.30f * raw_e * g_barker20_norm2) {
            pos += 320u;
            continue;
        }

        /* Sub-sample parabolic timing refinement (within +-0.5 sample) for 11 Mcps CCK */
        float y0 = coh_arr[(best_tau + 19) % 20];
        float y1 = coh_arr[best_tau];
        float y2 = coh_arr[(best_tau + 1) % 20];
        float qdenom = 2.0f * (y0 - 2.0f * y1 + y2);
        float sub_tau = (qdenom < -1e-9f) ? ((y0 - y2) / qdenom) : 0.0f;
        if (sub_tau < -0.5f) sub_tau = -0.5f;
        if (sub_tau > 0.5f)  sub_tau = 0.5f;

        /* 4. Walk Barker symbols from up to 64 symbols before pos to lock SYNC + SFD.
         *    Zero trig calls inside the preamble search loop: plain dr < 0 decodes 1 Mbps DBPSK
         *    SYNC+SFD up to +-200 kHz CFO; fine CFO derotation is computed once on SFD match. */
        size_t back_syms = (pos >= min_start + 1280u) ? 64u : ((pos > min_start) ? ((pos - min_start) / 20u) : 0u);
        size_t sym0 = pos - back_syms * 20u + (size_t)best_tau;
        size_t max_search_syms = 220u; /* covers full 128-bit SYNC + 16-bit SFD + margin */

        float prev_zr = 0.0f, prev_zi = 0.0f;
        barker_corr20(sr, si, sym0, &prev_zr, &prev_zi);
        uint32_t dsc = 0;
        uint32_t sr32 = 0;
        float d2_hist_r[32] = {0}, d2_hist_i[32] = {0};
        float sum_d2_r = 0.0f, sum_d2_i = 0.0f;
        uint32_t d2_idx = 0;
        int matched = 0;

        for (size_t s = 1; s < max_search_syms && sym0 + (s + 1u) * 20u <= n; s++) {
            float zr, zi;
            barker_corr20(sr, si, sym0 + s * 20u, &zr, &zi);
            float dr = zr * prev_zr + zi * prev_zi;
            float di = zi * prev_zr - zr * prev_zi;
            prev_zr = zr;
            prev_zi = zi;

            float d2r = dr * dr - di * di;
            float d2i = 2.0f * dr * di;
            sum_d2_r += d2r - d2_hist_r[d2_idx];
            sum_d2_i += d2i - d2_hist_i[d2_idx];
            d2_hist_r[d2_idx] = d2r;
            d2_hist_i[d2_idx] = d2i;
            d2_idx = (d2_idx + 1u) & 31u;

            uint8_t raw_bit = (dr < 0.0f) ? 1u : 0u;
            uint8_t out_bit = dsss_descramble_bit(&dsc, raw_bit);
            sr32 = (sr32 >> 1) | ((uint32_t)out_bit << 31);

            if (s < 32u) continue;
            int is_long  = (sr32 == 0xf3a0ffffu);
            int is_short = (sr32 == 0x05cf0000u);
            if (!is_long && !is_short) continue;

            float cfo_ang = 0.5f * atan2f(sum_d2_i, sum_d2_r);
            float cfo_c = cosf(cfo_ang), cfo_s = sinf(cfo_ang);

            /* SFD locked! Read 48-bit PLCP header (1 Mbps DBPSK for long, 2 Mbps DQPSK for short) */
            size_t hdr_sym_base = sym0 + (s + 1u) * 20u;
            size_t hdr_syms = is_long ? 48u : 24u;
            if (hdr_sym_base + hdr_syms * 20u > n) break;

            uint8_t hdr_bits[48];
            float h_prev_r = prev_zr, h_prev_i = prev_zi;
            uint32_t h_dsc = dsc;
            for (size_t hs = 0; hs < hdr_syms; hs++) {
                float hzr, hzi;
                barker_corr20(sr, si, hdr_sym_base + hs * 20u, &hzr, &hzi);
                float hdr_dr = hzr * h_prev_r + hzi * h_prev_i;
                float hdr_di = hzi * h_prev_r - hzr * h_prev_i;
                h_prev_r = hzr;
                h_prev_i = hzi;
                float cr = hdr_dr * cfo_c + hdr_di * cfo_s;
                float ci = hdr_di * cfo_c - hdr_dr * cfo_s;
                if (is_long) {
                    hdr_bits[hs] = dsss_descramble_bit(&h_dsc, (cr < 0.0f) ? 1u : 0u);
                } else {
                    uint8_t b0, b1;
                    dsss_slice_dqpsk(cr, ci, &b0, &b1);
                    hdr_bits[2u * hs + 0u] = dsss_descramble_bit(&h_dsc, b0);
                    hdr_bits[2u * hs + 1u] = dsss_descramble_bit(&h_dsc, b1);
                }
            }

            /* Verify IEEE 802.11 Clause 15.2.3.5 / 16.2.3.6 PLCP CCITT CRC-16 */
            uint16_t crc16 = 0xffffu;
            for (int b = 0; b < 32; b++) {
                uint16_t fb = ((uint16_t)hdr_bits[b] ^ (crc16 >> 15)) & 1u;
                crc16 = (uint16_t)((crc16 << 1) ^ (fb ? 0x1021u : 0u));
            }
            crc16 = (uint16_t)(~crc16);
            int crc_ok = 1;
            for (int b = 0; b < 16; b++) {
                if (hdr_bits[32 + b] != ((crc16 >> (15 - b)) & 1u)) { crc_ok = 0; break; }
            }
            if (!crc_ok) continue;

            uint8_t sig_byte = 0;
            for (int b = 0; b < 8; b++) sig_byte |= (uint8_t)(hdr_bits[b] << b);
            uint8_t srv_byte = 0;
            for (int b = 0; b < 8; b++) srv_byte |= (uint8_t)(hdr_bits[8 + b] << b);
            uint16_t len_us = 0;
            for (int b = 0; b < 16; b++) len_us |= (uint16_t)(hdr_bits[16 + b] << b);

            enum { DSSS_1M = 0, DSSS_2M = 1, DSSS_5M5 = 2, DSSS_11M = 3 } dsss_mode;
            uint8_t rate_500k = 0;
            uint16_t psdu_len = 0;
            if (sig_byte == 0x0au && !is_short && (len_us % 8u) == 0u) {
                dsss_mode = DSSS_1M;
                rate_500k = 2u;
                psdu_len = len_us / 8u;
            } else if (sig_byte == 0x14u && (len_us % 4u) == 0u) {
                dsss_mode = DSSS_2M;
                rate_500k = 4u;
                psdu_len = len_us / 4u;
            } else if (sig_byte == 0x37u && (srv_byte & 0x88u) == 0u) {
                dsss_mode = DSSS_5M5;
                rate_500k = 11u;
                psdu_len = (uint16_t)(((uint32_t)len_us * 11u) / 16u);
                if ((((uint32_t)psdu_len * 16u + 10u) / 11u) != (uint32_t)len_us) continue;
            } else if (sig_byte == 0x6eu && (srv_byte & 0x08u) == 0u) {
                dsss_mode = DSSS_11M;
                rate_500k = 22u;
                uint16_t raw_octets = (uint16_t)(((uint32_t)len_us * 11u) / 8u);
                if (srv_byte & 0x80u) {
                    if (raw_octets == 0u) continue;
                    psdu_len = (uint16_t)(raw_octets - 1u);
                } else {
                    psdu_len = raw_octets;
                }
                if ((((uint32_t)psdu_len * 8u + 10u) / 11u) != (uint32_t)len_us) continue;
            } else {
                continue;
            }
            if (psdu_len < 14u || psdu_len > WC_OFDM_MAX_MPDU) continue;

            size_t data_sym_base = hdr_sym_base + hdr_syms * 20u;
            size_t pkt_end = 0;
            double cck_base = (double)data_sym_base + (double)sub_tau;
            if (dsss_mode == DSSS_1M) {
                pkt_end = data_sym_base + (size_t)psdu_len * 8u * 20u;
            } else if (dsss_mode == DSSS_2M) {
                pkt_end = data_sym_base + (size_t)psdu_len * 4u * 20u;
            } else {
                size_t n_cck_syms = (dsss_mode == DSSS_5M5) ? ((size_t)psdu_len * 2u) : (size_t)psdu_len;
                double last_idx = cck_base + ((double)(n_cck_syms - 1u) * 8.0 + 7.5) * (20.0 / 11.0) - 0.5;
                size_t last_need = (size_t)floor(last_idx) + 2u;
                size_t exact_end = (size_t)ceil(cck_base + (double)n_cck_syms * (160.0 / 11.0));
                pkt_end = (last_need > exact_end) ? last_need : exact_end;
            }
            if (ctx->beacons_only && psdu_len < 40u) break;
            const dsss_payload_t pay = { sr, si, data_sym_base, cck_base, rate_500k, cfo_ang, h_prev_r, h_prev_i, h_dsc };
            if (ctx->beacons_only) {
                if (data_sym_base + 400u > n) { /* the first byte is not all here yet */
                    if (final) break;
                    *need_io = pkt_end;
                    goto out;
                }
                demod_dsss_payload(&pay, 1u, ctx->mpdu_buf);
                if (ctx->mpdu_buf[0] != 0x80u && ctx->mpdu_buf[0] != 0x50u) break;
            }
            if (pkt_end > n) {
                if (final) break;
                *need_io = pkt_end;
                goto out;
            }
            demod_dsss_payload(&pay, psdu_len, ctx->mpdu_buf);

            uint32_t calc_crc = wc_ofdm_crc32(ctx->mpdu_buf, (size_t)psdu_len - 4u);
            uint32_t pkt_crc = (uint32_t)ctx->mpdu_buf[psdu_len - 4u]
                             | ((uint32_t)ctx->mpdu_buf[psdu_len - 3u] << 8)
                             | ((uint32_t)ctx->mpdu_buf[psdu_len - 2u] << 16)
                             | ((uint32_t)ctx->mpdu_buf[psdu_len - 1u] << 24);
            const int damaged = calc_crc != pkt_crc;
            if (!damaged || (ctx->beacons_only && beacon_header_ok(ctx->mpdu_buf))) {
                float pwr_acc = 0.0f;
                size_t pwr_base = (hdr_sym_base >= 640u) ? (hdr_sym_base - 640u) : sym0;
                size_t pwr_cnt = hdr_sym_base - pwr_base;
                for (size_t pi = 0; pi < pwr_cnt; pi++) {
                    pwr_acc += sr[pwr_base + pi] * sr[pwr_base + pi]
                             + si[pwr_base + pi] * si[pwr_base + pi];
                }
                float mean_pwr = (pwr_cnt > 0u) ? (pwr_acc / (float)pwr_cnt) : 1e-6f;
                float rssi_f = 10.0f * log10f(mean_pwr > 1e-6f ? mean_pwr : 1e-6f) + cal_db;
                if (rssi_f < -127.0f) rssi_f = -127.0f;
                if (rssi_f > 0.0f) rssi_f = 0.0f;

                wc_ofdm_frame_t frame = { 0 };
                frame.ts_us = start_ts_us + (base + sym0) / 20u;
                frame.channel_mhz = ch_mhz;
                frame.rate_500kbps = rate_500k;
                frame.rssi_dbm = (int8_t)lrintf(rssi_f);
                frame.mpdu_len = damaged ? 24u : psdu_len;
                frame.mpdu = ctx->mpdu_buf;
                frame.header_only = (uint8_t)damaged;
                if (cb) cb(&frame, user);
                decoded_frames++;
                min_start = pkt_end;
                pos = pkt_end;
                matched = 1;
                break;
            }
        }
        if (!matched) {
            /* Already walked 220 symbols (4400 samples) starting at sym0; step ahead 128 us */
            pos += 2560u;
        }
    }

out:
    *pos_io = pos;
    *min_start_io = min_start;
    return decoded_frames;
}

static size_t demod_dsss_20m(wc_ofdm_ctx_t *ctx, const float *sr, const float *si, size_t n,
                             uint64_t start_ts_us, uint16_t ch_mhz, float cal_db,
                             wc_ofdm_frame_cb cb, void *user) {
    size_t pos = 0, min_start = 0, need;
    return demod_dsss_window(ctx, sr, si, n, &pos, &min_start, &need, 1, 0, start_ts_us, ch_mhz, cal_db, cb, user);
}

/* ---- Wideband polyphase channelizer + per-channel OFDM (& 2.4 GHz DSSS) demod ---- */
static int is_valid_2g_channel_mhz(int32_t ch_mhz) {
    if (ch_mhz == 2484) return 1;
    if (ch_mhz < 2412 || ch_mhz > 2472) return 0;
    return ((ch_mhz - 2412) % 5) == 0;
}

/* ---- Streaming 5/6 GHz channelizer --------------------------------------------------------
 * Short chunks keep the wideband samples, the filter output and the demodulator's window in the
 * CPU caches; filtering a whole recording first would move several times its size through RAM.
 * Samples are sorted into the M filter branches once, on input; from there every step works on
 * eight consecutive samples of one branch or channel, which compilers turn into vector code. */
#ifndef CHUNK_BLOCKS
#define CHUNK_BLOCKS 1024u                                 /* 51.2 us of air, a multiple of 8 */
#endif
#define WINDOW_CAP (400u + 800u * 80u + 2u * CHUNK_BLOCKS) /* the longest packet at 6 Mbps */
/* Window stride: consecutive windows start 1 KiB + 64 B apart in cache-set terms, not on top of each other. */
#define WINDOW_STRIDE ((WINDOW_CAP / 4096u + 1u) * 4096u + 272u)
#define PFB_HIST 8u                                        /* >= PFB_TAPS_PER_BRANCH - 1 */
#define ROW (PFB_HIST + CHUNK_BLOCKS)

typedef struct {
    const float *re, *im;     /* either float input ... */
    const uint32_t *words;    /* ... or dense14 words */
    float mean_i, mean_q, q_sign;
    int half_lines;           /* `words` has two samples, then two empty words, in every 16 bytes */
} src_t;

/* Inlined once per M so that every loop has a fixed length. */
static inline __attribute__((always_inline))
void load_branches(const src_t *s, const uint32_t M, size_t at, size_t blocks, float *restrict xr, float *restrict xi) {
    if (!s->words) {
        for (uint32_t p = 0; p < M; p++)
            for (size_t b = 0; b < blocks; b++) {
                xr[p * ROW + PFB_HIST + b] = s->re[at + b * M + p];
                xi[p * ROW + PFB_HIST + b] = s->im[at + b * M + p];
            }
        return;
    }
    const uint32_t *restrict w = s->words + (s->half_lines ? 2u * at : at);
    const float mi = s->mean_i, mq = s->mean_q, sg = s->q_sign;
    for (size_t b = 0; b < blocks; b += 8u) {
        uint32_t t[MAX_CHANNELS][8];
        if (s->half_lines)
            for (uint32_t l = 0; l < 8u; l++)
                for (uint32_t p = 0; p < M; p++) t[p][l] = w[((b + l) * M + (p & ~1u)) * 2u + (p & 1u)];
        else
            for (uint32_t l = 0; l < 8u; l++)
                for (uint32_t p = 0; p < M; p++) t[p][l] = w[(b + l) * M + p];
        for (uint32_t p = 0; p < M; p++) {
            float *r = xr + p * ROW + PFB_HIST + b, *i = xi + p * ROW + PFB_HIST + b;
            for (uint32_t l = 0; l < 8u; l++) {
                r[l] = (float)((int32_t)(t[p][l] << 2) >> 18) - mi;
                i[l] = sg * ((float)((int32_t)(t[p][l] << 18) >> 18) - mq);
            }
        }
    }
}

/* Polyphase filter and M-point FFT for four blocks at a time; `odd` puts the channel centres half a
 * channel (10 MHz) off the recording's centre. */
static inline __attribute__((always_inline))
void channelize(const wc_ofdm_ctx_t *ctx, const float (*taps)[PFB_TAPS_PER_BRANCH], const uint32_t M, const int odd, const float *restrict xr, const float *restrict xi,
                size_t blocks, float *const *dr, float *const *di) {
    /* The shift by half a channel flips its sign every block (chunks start on an even block). */
    uint32_t rev[MAX_CHANNELS], lg = 0;
    float h[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    while ((1u << lg) < M) lg++;
    for (uint32_t p = 0; p < M; p++) {
        rev[p] = 0;
        for (uint32_t b = 0; b < lg; b++) if (p & (1u << b)) rev[p] |= 1u << (lg - 1u - b);
        for (uint32_t t = 0; t < PFB_TAPS_PER_BRANCH; t++) h[p][t] = taps[p][t] * ((odd && (t & 1u)) ? -1.0f : 1.0f);
    }
    static const v4f flip = { 1, -1, 1, -1 };
    for (size_t b = 0; b < blocks; b += 4u) {
        v4f r[MAX_CHANNELS], i[MAX_CHANNELS];
        for (uint32_t p = 0; p < M; p++) {
            const float *pr = xr + p * ROW + PFB_HIST + b, *pi = xi + p * ROW + PFB_HIST + b;
            v4f ar = h[p][0] * v4_load(pr), ai = h[p][0] * v4_load(pi);
            for (uint32_t t = 1; t < PFB_TAPS_PER_BRANCH; t++) {
                ar += h[p][t] * v4_load(pr - t);
                ai += h[p][t] * v4_load(pi - t);
            }
            if (!odd) { r[rev[p]] = ar; i[rev[p]] = ai; continue; }
            const v4f sr = ctx->shift_r[2u * p] * flip, si = ctx->shift_i[2u * p] * flip;
            r[rev[p]] = ar * sr - ai * si;
            i[rev[p]] = ar * si + ai * sr;
        }
        for (uint32_t half = 1; half < M; half <<= 1)
            for (uint32_t g = 0; g < M; g += 2u * half)
                for (uint32_t j = 0; j < half; j++) {
                    v4f vr = r[g + j + half], vi = i[g + j + half], ur = r[g + j], ui = i[g + j];
                    if (j) {
                        const float c = g_tw64_r[j * (32u / half)], s = g_tw64_i[j * (32u / half)];
                        v4f a = vr * c - vi * s;
                        vi = vr * s + vi * c;
                        vr = a;
                    }
                    r[g + j] = ur + vr;
                    i[g + j] = ui + vi;
                    r[g + j + half] = ur - vr;
                    i[g + j + half] = ui - vi;
                }
        for (uint32_t p = 0; p < M; p++) {
            v4_store(dr[p] + b, r[p]);
            v4_store(di[p] + b, i[p]);
        }
    }
}

static __attribute__((noinline)) void channelize_chunk(const wc_ofdm_ctx_t *ctx, const src_t *s, size_t b0, size_t nb,
                                                       float *xr, float *xi, float *const *dr, float *const *di) {
    switch (ctx->n_ch) {
#define CASE(M) case M: load_branches(s, M, b0 * M, nb, xr, xi); channelize(ctx, ctx->pfb_h, M, 1, xr, xi, nb, dr, di); break
    CASE(2u);
    CASE(4u);
    CASE(8u);
    CASE(16u);
#undef CASE
    default: break;
    }
    for (uint32_t p = 0; p < ctx->n_ch; p++) {
        memmove(xr + p * ROW, xr + p * ROW + nb, PFB_HIST * sizeof(*xr));
        memmove(xi + p * ROW, xi + p * ROW + nb, PFB_HIST * sizeof(*xi));
    }
}

/* One channel's place in its demodulator windows. */
typedef struct {
    size_t have, pos, need;           /* OFDM */
    size_t b_have, b_pos, b_min, b_need; /* DSSS */
    uint64_t base, b_base;
} chan_t;

static int alloc_stream(wc_ofdm_ctx_t *ctx, uint32_t windows, uint32_t rows) {
    if (ctx->n_window < windows) {
        free(ctx->window);
        ctx->window = (float *)malloc(2u * windows * WINDOW_STRIDE * sizeof(float));
        ctx->n_window = ctx->window ? windows : 0u;
    }
    if (ctx->n_chunk < rows) {
        free(ctx->chunk);
        ctx->chunk = (float *)calloc(2u * rows * ROW, sizeof(float));
        ctx->n_chunk = ctx->chunk ? rows : 0u;
    }
    return ctx->window && ctx->chunk ? 0 : -1;
}

/* `nb` new samples are in the window: decode what is complete and keep only what is still needed. */
static size_t ofdm_advance(wc_ofdm_ctx_t *ctx, chan_t *c, float *wr, float *wi, size_t nb, int final,
                           uint64_t start_ts_us, uint16_t mhz, float cal_db, wc_ofdm_frame_cb cb, void *user) {
    c->have += nb;
    if (c->have < c->need && !final) return 0;
    size_t got = demod_channel_window(ctx, wr, wi, c->have, &c->pos, &c->need, final,
                                      c->base, start_ts_us, mhz, cal_db, cb, user);
    size_t left = c->have - c->pos;
    memmove(wr, wr + c->pos, left * sizeof(float));
    memmove(wi, wi + c->pos, left * sizeof(float));
    c->base += c->pos;
    c->need = c->need > c->pos ? c->need - c->pos : 0u;
    c->have = left;
    c->pos = 0;
    return got;
}

static size_t process_stream(wc_ofdm_ctx_t *ctx, const src_t *src, size_t n_samp,
                             uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                             wc_ofdm_frame_cb cb, void *user) {
    const uint32_t M = ctx->n_ch;
    size_t n_blocks = n_samp / M / 8u * 8u, total = 0;
    if (n_blocks < 400u || alloc_stream(ctx, M, M)) return 0;
    float *xr = ctx->chunk, *xi = xr + M * ROW;
    chan_t ch[MAX_CHANNELS] = { 0 };
    for (uint32_t p = 0; p < M; p++) {
        memset(xr + p * ROW, 0, PFB_HIST * sizeof(*xr));
        memset(xi + p * ROW, 0, PFB_HIST * sizeof(*xi));
    }

    for (size_t b0 = 0; b0 < n_blocks; b0 += CHUNK_BLOCKS) {
        size_t nb = n_blocks - b0 < CHUNK_BLOCKS ? n_blocks - b0 : CHUNK_BLOCKS;
        int final = b0 + nb == n_blocks;
        float *dr[MAX_CHANNELS], *di[MAX_CHANNELS];
        for (uint32_t k = 0; k < M; k++) {
            dr[k] = ctx->window + 2u * k * WINDOW_STRIDE + ch[k].have;
            di[k] = dr[k] + WINDOW_STRIDE;
        }
        channelize_chunk(ctx, src, b0, nb, xr, xi, dr, di);

        for (uint32_t k = 0; k < M; k++) {
            float *wr = ctx->window + 2u * k * WINDOW_STRIDE, *wi = wr + WINDOW_STRIDE;
            int32_t sk = k < M / 2u ? (int32_t)k : (int32_t)k - (int32_t)M;
            int32_t mhz = (int32_t)center_mhz + sk * 20 + 10;
            if (mhz >= 2400 && mhz <= 7200)
                total += ofdm_advance(ctx, &ch[k], wr, wi, nb, final, start_ts_us, (uint16_t)mhz, cal_db, cb, user);
        }
    }
    return total;
}

/* Rotate branch samples by step * 5 MHz; the pattern repeats every four blocks. */
static void rotate_branches(const float *tr, const float *ti, uint32_t M, uint32_t step, size_t nb,
                            const float *restrict ar, const float *restrict ai, float *restrict xr, float *restrict xi) {
    for (uint32_t p = 0; p < M; p++) {
        float c4[4], s4[4];
        for (uint32_t b = 0; b < 4u; b++) {
            c4[b] = tr[(step * (b * M + p)) & (4u * M - 1u)];
            s4[b] = ti[(step * (b * M + p)) & (4u * M - 1u)];
        }
        const v4f c = v4_load(c4), s = v4_load(s4);
        const float *r = ar + p * ROW + PFB_HIST, *i = ai + p * ROW + PFB_HIST;
        float *yr = xr + p * ROW + PFB_HIST, *yi = xi + p * ROW + PFB_HIST;
        for (size_t b = 0; b < nb; b += 4u) {
            v4f vr = v4_load(r + b), vi = v4_load(i + b);
            v4_store(yr + b, vr * c - vi * s);
            v4_store(yi + b, vr * s + vi * c);
        }
    }
}

static int dsss_append(wc_ofdm_ctx_t *ctx, uint32_t w, chan_t *c, const float *r, const float *i, size_t nb) {
    if (c->b_have + nb > ctx->dsss_cap[w]) {
        size_t cap = 2u * (c->b_have + nb) + 8192u;
        float *n = (float *)malloc(2u * cap * sizeof(float));
        if (!n) return -1;
        if (c->b_have) {
            memcpy(n, ctx->dsss_win[w], c->b_have * sizeof(float));
            memcpy(n + cap, ctx->dsss_win[w] + ctx->dsss_cap[w], c->b_have * sizeof(float));
        }
        free(ctx->dsss_win[w]);
        ctx->dsss_win[w] = n;
        ctx->dsss_cap[w] = cap;
    }
    memcpy(ctx->dsss_win[w] + c->b_have, r, nb * sizeof(float));
    memcpy(ctx->dsss_win[w] + ctx->dsss_cap[w] + c->b_have, i, nb * sizeof(float));
    c->b_have += nb;
    return 0;
}

static size_t dsss_advance(wc_ofdm_ctx_t *ctx, uint32_t w, chan_t *c, int final,
                           uint64_t start_ts_us, uint16_t mhz, float cal_db, wc_ofdm_frame_cb cb, void *user) {
    if (c->b_have < c->b_need && !final) return 0;
    float *r = ctx->dsss_win[w], *i = r + ctx->dsss_cap[w];
    size_t got = demod_dsss_window(ctx, r, i, c->b_have, &c->b_pos, &c->b_min, &c->b_need, final,
                                   c->b_base, start_ts_us, mhz, cal_db, cb, user);
    size_t at = c->b_pos < c->b_have ? c->b_pos : c->b_have, drop = at > DSSS_BACK ? (at - DSSS_BACK) / 20u * 20u : 0u;
    if (drop < 4096u) return got;
    c->b_have -= drop;
    memmove(r, r + drop, c->b_have * sizeof(float));
    memmove(i, i + drop, c->b_have * sizeof(float));
    c->b_pos -= drop;
    c->b_base += drop;
    c->b_min = c->b_min > drop ? c->b_min - drop : 0u;
    c->b_need = c->b_need > drop ? c->b_need - drop : 0u;
    return got;
}

/* 2.4 GHz: the channels are 5 MHz apart, so the filter bank runs four times on rotated samples. */
static size_t process_stream_2g(wc_ofdm_ctx_t *ctx, const src_t *src, const uint32_t M, size_t n_samp,
                                uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                wc_ofdm_frame_cb cb, void *user) {
    size_t n_blocks = n_samp / M / 8u * 8u, total = 0;
    if (n_blocks < 400u || alloc_stream(ctx, 4u * M, 5u * M)) return 0;
    const int own = M == ctx->n_ch;
    const float (*taps)[PFB_TAPS_PER_BRANCH] = own ? (const float (*)[PFB_TAPS_PER_BRANCH])ctx->pfb_h : (const float (*)[PFB_TAPS_PER_BRANCH])ctx->pfb4_h;
    const float *tr = own ? ctx->shift_r : ctx->shift4_r, *ti = own ? ctx->shift_i : ctx->shift4_i;
    float *raw_r = ctx->chunk, *raw_i = raw_r + M * ROW;
    chan_t ch[4 * 4] = { 0 };
    for (uint32_t row = 2u * M; row < 10u * M; row++) memset(ctx->chunk + row * ROW, 0, PFB_HIST * sizeof(float));

    for (size_t b0 = 0; b0 < n_blocks; b0 += CHUNK_BLOCKS) {
        size_t nb = n_blocks - b0 < CHUNK_BLOCKS ? n_blocks - b0 : CHUNK_BLOCKS;
        int final = b0 + nb == n_blocks;
        if (M == 4u) load_branches(src, 4u, b0 * 4u, nb, raw_r, raw_i);
        else load_branches(src, 2u, b0 * 2u, nb, raw_r, raw_i);
        for (uint32_t step = 0; step < 4u; step++) {
            float *xr = ctx->chunk + (2u + 2u * step) * M * ROW, *xi = xr + M * ROW;
            float *dr[MAX_CHANNELS], *di[MAX_CHANNELS];
            for (uint32_t k = 0; k < M; k++) {
                dr[k] = ctx->window + 2u * (step * M + k) * WINDOW_STRIDE + ch[step * M + k].have;
                di[k] = dr[k] + WINDOW_STRIDE;
            }
            rotate_branches(tr, ti, M, step, nb, raw_r, raw_i, xr, xi);
            if (M == 4u) channelize(ctx, taps, 4u, 0, xr, xi, nb, dr, di);
            else channelize(ctx, taps, 2u, 0, xr, xi, nb, dr, di);
            for (uint32_t p = 0; p < M; p++) {
                memmove(xr + p * ROW, xr + p * ROW + nb, PFB_HIST * sizeof(*xr));
                memmove(xi + p * ROW, xi + p * ROW + nb, PFB_HIST * sizeof(*xi));
            }
            for (uint32_t k = 0; k < M; k++) {
                const uint32_t w = step * M + k;
                int32_t sk = k < M / 2u ? (int32_t)k : (int32_t)k - (int32_t)M;
                int32_t mhz = (int32_t)center_mhz + sk * 20 + (int32_t)step * 5;
                if (!is_valid_2g_channel_mhz(mhz)) continue;
                if (dsss_append(ctx, w, &ch[w], dr[k], di[k], nb)) return total;
                float *wr = ctx->window + 2u * w * WINDOW_STRIDE;
                total += ofdm_advance(ctx, &ch[w], wr, wr + WINDOW_STRIDE, nb, final, start_ts_us, (uint16_t)mhz, cal_db, cb, user);
                total += dsss_advance(ctx, w, &ch[w], final, start_ts_us, (uint16_t)mhz, cal_db, cb, user);
            }
        }
    }
    return total;
}

size_t wc_ofdm_process_cf32(wc_ofdm_ctx_t *ctx,
                            const float *re, const float *im, size_t n_samp,
                            uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                            wc_ofdm_frame_cb cb, void *user) {
    if (!ctx || !re || !im || n_samp < 400u) return 0;

    uint32_t M = ctx->n_ch;
    if (M == 1u) {
        size_t got = demod_channel_20m(ctx, re, im, n_samp, start_ts_us, center_mhz, cal_db, cb, user);
        if (center_mhz >= 2412u && center_mhz <= 2484u) {
            got += demod_dsss_20m(ctx, re, im, n_samp, start_ts_us, center_mhz, cal_db, cb, user);
        }
        return got;
    }

    if (center_mhz < 2400u || center_mhz >= 2500u) {
        const src_t src = { .re = re, .im = im };
        return process_stream(ctx, &src, n_samp, start_ts_us, center_mhz, cal_db, cb, user);
    }

    const float *src_r = re;
    const float *src_i = im;
    size_t src_len = n_samp;
    uint32_t Meff = M;

    /* 2.4 GHz spans only 80 MHz (2402..2482 MHz). When sampling at 160 or 320 Msps (M=8 or 16),
     * anti-alias decimate once down to 80 Msps (Meff=4) before running the 4-phase 5 MHz PFB,
     * cutting 2.4 GHz channelizer work by 4x-5x with zero loss of passband fidelity. */
    if (M > 4u) {
        uint32_t D = M / 4u;
        uint32_t Ld = 8u * D;
        if (n_samp <= Ld) return 0;
        size_t n_dec = (n_samp - Ld) / D;
        if (n_dec < 1600u) return 0;
        if (n_dec > ctx->max_dec_len) {
            size_t cap = n_dec + 1024u;
            float *nr = (float *)realloc(ctx->dec_r, cap * sizeof(float));
            float *ni = (float *)realloc(ctx->dec_i, cap * sizeof(float));
            if (!nr || !ni) {
                if (nr) ctx->dec_r = nr;
                if (ni) ctx->dec_i = ni;
                return 0;
            }
            ctx->dec_r = nr;
            ctx->dec_i = ni;
            ctx->max_dec_len = cap;
        }
        const float *hd = ctx->dec2g_h;
        for (size_t o = 0; o < n_dec; o++) {
            size_t base = o * D;
            float ar = 0.0f, ai = 0.0f;
            for (uint32_t l = 0; l < Ld; l++) {
                float h = hd[l];
                ar += re[base + l] * h;
                ai += im[base + l] * h;
            }
            ctx->dec_r[o] = ar;
            ctx->dec_i[o] = ai;
        }
        src_r = ctx->dec_r;
        src_i = ctx->dec_i;
        src_len = n_dec;
        Meff = 4u;
    }

    const src_t src = { .re = src_r, .im = src_i };
    return process_stream_2g(ctx, &src, Meff, src_len, start_ts_us, center_mhz, cal_db, cb, user);
}

size_t wc_ofdm_process_dense14(wc_ofdm_ctx_t *ctx,
                               const uint32_t *words, size_t n_samp,
                               float mean_i, float mean_q, int invert_q,
                               uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                               wc_ofdm_frame_cb cb, void *user) {
    if (!ctx || !words || n_samp < 400u) return 0;
    float q_sign = invert_q ? -1.0f : 1.0f;
    if (ctx->n_ch > 1u && (center_mhz < 2400u || center_mhz >= 2500u)) {
        const src_t src = { .words = words, .mean_i = mean_i, .mean_q = mean_q, .q_sign = q_sign };
        return process_stream(ctx, &src, n_samp, start_ts_us, center_mhz, cal_db, cb, user);
    }
    if (ctx->n_ch == 2u || ctx->n_ch == 4u) {
        const src_t src = { .words = words, .mean_i = mean_i, .mean_q = mean_q, .q_sign = q_sign, .half_lines = ctx->half_lines };
        return process_stream_2g(ctx, &src, ctx->n_ch, n_samp, start_ts_us, center_mhz, cal_db, cb, user);
    }
    if (ensure_pair_cap(&ctx->in_r, &ctx->in_i, &ctx->max_in_len, n_samp) < 0) return 0;
    for (size_t k = 0; k < n_samp; k++) {
        uint32_t w = words[k];
        int32_t qv = (int32_t)(w & 0x3fffu);
        int32_t iv = (int32_t)((w >> 16) & 0x3fffu);
        if (qv >= 8192) qv -= 16384;
        if (iv >= 8192) iv -= 16384;
        ctx->in_r[k] = (float)iv - mean_i;
        ctx->in_i[k] = q_sign * ((float)qv - mean_q);
    }
    return wc_ofdm_process_cf32(ctx, ctx->in_r, ctx->in_i, n_samp,
                                start_ts_us, center_mhz, cal_db, cb, user);
}

/* ---- Dual-chain 2.4 GHz DSSS duplicate suppression (+-4 us matching mpdu_len & crc32) ---- */
#define DSSS_DEDUP_CAP 256u

typedef struct {
    uint64_t ts_us;
    uint16_t mpdu_len;
    uint32_t crc32;
} dsss_seen_t;

typedef struct {
    wc_ofdm_frame_cb cb;
    void *user;
    dsss_seen_t seen[DSSS_DEDUP_CAP];
    size_t n_seen;
    size_t emitted;
} dsss_dedup_ctx_t;

static uint32_t extract_frame_fcs32(const wc_ofdm_frame_t *frame) {
    if (!frame || !frame->mpdu || frame->mpdu_len < 4u) return 0u;
    size_t o = (size_t)frame->mpdu_len - 4u;
    return (uint32_t)frame->mpdu[o]
         | ((uint32_t)frame->mpdu[o + 1u] << 8)
         | ((uint32_t)frame->mpdu[o + 2u] << 16)
         | ((uint32_t)frame->mpdu[o + 3u] << 24);
}

static void on_dsss_chain0(const wc_ofdm_frame_t *frame, void *user) {
    dsss_dedup_ctx_t *dc = (dsss_dedup_ctx_t *)user;
    size_t slot = dc->n_seen % DSSS_DEDUP_CAP;
    dc->seen[slot].ts_us = frame->ts_us;
    dc->seen[slot].mpdu_len = frame->mpdu_len;
    dc->seen[slot].crc32 = extract_frame_fcs32(frame);
    dc->n_seen++;
    dc->emitted++;
    if (dc->cb) dc->cb(frame, dc->user);
}

static void on_dsss_chain1(const wc_ofdm_frame_t *frame, void *user) {
    dsss_dedup_ctx_t *dc = (dsss_dedup_ctx_t *)user;
    uint32_t fcs = extract_frame_fcs32(frame);
    size_t lim = (dc->n_seen < DSSS_DEDUP_CAP) ? dc->n_seen : DSSS_DEDUP_CAP;
    for (size_t i = 0; i < lim; i++) {
        uint64_t t0 = dc->seen[i].ts_us;
        uint64_t dt = (frame->ts_us >= t0) ? (frame->ts_us - t0) : (t0 - frame->ts_us);
        if (dt <= 4ULL && dc->seen[i].mpdu_len == frame->mpdu_len && dc->seen[i].crc32 == fcs) {
            return;
        }
    }
    dc->emitted++;
    if (dc->cb) dc->cb(frame, dc->user);
}

static size_t demod_dsss_20m_2rx(wc_ofdm_ctx_t *ctx,
                                 const float *sr0, const float *si0,
                                 const float *sr1, const float *si1, size_t n,
                                 uint64_t start_ts_us, uint16_t ch_mhz, float cal_db,
                                 wc_ofdm_frame_cb cb, void *user) {
    dsss_dedup_ctx_t dctx;
    dctx.cb = cb;
    dctx.user = user;
    dctx.n_seen = 0;
    dctx.emitted = 0;
    demod_dsss_20m(ctx, sr0, si0, n, start_ts_us, ch_mhz, cal_db, on_dsss_chain0, &dctx);
    demod_dsss_20m(ctx, sr1, si1, n, start_ts_us, ch_mhz, cal_db, on_dsss_chain1, &dctx);
    return dctx.emitted;
}

/* Shared-coefficient lockstep 2-chain polyphase channelizer for a single 5 MHz pass */
static void pfb_channelize_2rx(wc_ofdm_ctx_t *ctx,
                               const float *src0_r, const float *src0_i,
                               const float *src1_r, const float *src1_i,
                               size_t n_blocks, uint32_t Meff, uint32_t step,
                               const float (*use_pfb)[PFB_TAPS_PER_BRANCH],
                               const float *use_shr, const float *use_shi) {
    uint32_t shift_mask = (4u * Meff) - 1u;
    float dl0_r[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    float dl0_i[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    float dl1_r[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    float dl1_i[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
    memset(dl0_r, 0, sizeof(dl0_r)); memset(dl0_i, 0, sizeof(dl0_i));
    memset(dl1_r, 0, sizeof(dl1_r)); memset(dl1_i, 0, sizeof(dl1_i));

    float fft0_r[MAX_CHANNELS], fft0_i[MAX_CHANNELS];
    float fft1_r[MAX_CHANNELS], fft1_i[MAX_CHANNELS];
    uint32_t shift_idx = 0u;

    for (size_t blk = 0; blk < n_blocks; blk++) {
        size_t base = blk * Meff;
        for (uint32_t p = 0; p < Meff; p++) {
            float sr = use_shr[shift_idx];
            float si = use_shi[shift_idx];
            shift_idx = (shift_idx + step) & shift_mask;

            float x0r = src0_r[base + p], x0i = src0_i[base + p];
            float m0r = x0r * sr - x0i * si;
            float m0i = x0r * si + x0i * sr;

            float x1r = src1_r[base + p], x1i = src1_i[base + p];
            float m1r = x1r * sr - x1i * si;
            float m1i = x1r * si + x1i * sr;

            for (int t = PFB_TAPS_PER_BRANCH - 1; t > 0; t--) {
                dl0_r[p][t] = dl0_r[p][t - 1];
                dl0_i[p][t] = dl0_i[p][t - 1];
                dl1_r[p][t] = dl1_r[p][t - 1];
                dl1_i[p][t] = dl1_i[p][t - 1];
            }
            dl0_r[p][0] = m0r; dl0_i[p][0] = m0i;
            dl1_r[p][0] = m1r; dl1_i[p][0] = m1i;

            const float *hp = use_pfb[p];
            float a0r = 0.0f, a0i = 0.0f, a1r = 0.0f, a1i = 0.0f;
            for (int t = 0; t < PFB_TAPS_PER_BRANCH; t++) {
                float h = hp[t];
                a0r += h * dl0_r[p][t]; a0i += h * dl0_i[p][t];
                a1r += h * dl1_r[p][t]; a1i += h * dl1_i[p][t];
            }
            fft0_r[p] = a0r; fft0_i[p] = a0i;
            fft1_r[p] = a1r; fft1_i[p] = a1i;
        }
        if (Meff == 4u) {
            float r0 = fft0_r[0], i0 = fft0_i[0], r1 = fft0_r[1], i1 = fft0_i[1];
            float r2 = fft0_r[2], i2 = fft0_i[2], r3 = fft0_r[3], i3 = fft0_i[3];
            float sr02 = r0 + r2, si02 = i0 + i2, dr02 = r0 - r2, di02 = i0 - i2;
            float sr13 = r1 + r3, si13 = i1 + i3, dr13 = r1 - r3, di13 = i1 - i3;
            ctx->sub_r[0][blk] = sr02 + sr13; ctx->sub_i[0][blk] = si02 + si13;
            ctx->sub_r[1][blk] = dr02 + di13; ctx->sub_i[1][blk] = di02 - dr13;
            ctx->sub_r[2][blk] = sr02 - sr13; ctx->sub_i[2][blk] = si02 - si13;
            ctx->sub_r[3][blk] = dr02 - di13; ctx->sub_i[3][blk] = di02 + dr13;

            r0 = fft1_r[0]; i0 = fft1_i[0]; r1 = fft1_r[1]; i1 = fft1_i[1];
            r2 = fft1_r[2]; i2 = fft1_i[2]; r3 = fft1_r[3]; i3 = fft1_i[3];
            sr02 = r0 + r2; si02 = i0 + i2; dr02 = r0 - r2; di02 = i0 - i2;
            sr13 = r1 + r3; si13 = i1 + i3; dr13 = r1 - r3; di13 = i1 - i3;
            ctx->sub1_r[0][blk] = sr02 + sr13; ctx->sub1_i[0][blk] = si02 + si13;
            ctx->sub1_r[1][blk] = dr02 + di13; ctx->sub1_i[1][blk] = di02 - dr13;
            ctx->sub1_r[2][blk] = sr02 - sr13; ctx->sub1_i[2][blk] = si02 - si13;
            ctx->sub1_r[3][blk] = dr02 - di13; ctx->sub1_i[3][blk] = di02 + dr13;
        } else {
            fft_radix2_small(fft0_r, fft0_i, (int)Meff, 0);
            fft_radix2_small(fft1_r, fft1_i, (int)Meff, 0);
            for (uint32_t k = 0; k < Meff; k++) {
                ctx->sub_r[k][blk] = fft0_r[k];
                ctx->sub_i[k][blk] = fft0_i[k];
                ctx->sub1_r[k][blk] = fft1_r[k];
                ctx->sub1_i[k][blk] = fft1_i[k];
            }
        }
    }
}

size_t wc_ofdm_process_cf32_2rx(wc_ofdm_ctx_t *ctx,
                                const float *re0, const float *im0,
                                const float *re1, const float *im1,
                                size_t n_samp,
                                uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                wc_ofdm_frame_cb cb, void *user) {
    if (!ctx || !re0 || !im0 || n_samp < 400u) return 0;
    if (!re1 || !im1) {
        return wc_ofdm_process_cf32(ctx, re0, im0, n_samp, start_ts_us, center_mhz, cal_db, cb, user);
    }

    uint32_t M = ctx->n_ch;
    if (M == 1u) {
        size_t got = demod_channel_20m_2rx(ctx, re0, im0, re1, im1, n_samp,
                                           start_ts_us, center_mhz, cal_db, cb, user);
        if (center_mhz >= 2412u && center_mhz <= 2484u) {
            got += demod_dsss_20m_2rx(ctx, re0, im0, re1, im1, n_samp,
                                      start_ts_us, center_mhz, cal_db, cb, user);
        }
        return got;
    }

    int is_2g = (center_mhz >= 2400u && center_mhz < 2500u);
    const float *src0_r = re0, *src0_i = im0;
    const float *src1_r = re1, *src1_i = im1;
    size_t src_len = n_samp;
    uint32_t Meff = M;

    if (is_2g && M > 4u) {
        uint32_t D = M / 4u;
        uint32_t Ld = 8u * D;
        if (n_samp <= Ld) return 0;
        size_t n_dec = (n_samp - Ld) / D;
        if (n_dec < 1600u) return 0;
        if (ensure_pair_cap(&ctx->dec_r, &ctx->dec_i, &ctx->max_dec_len, n_dec) < 0 ||
            ensure_pair_cap(&ctx->dec1_r, &ctx->dec1_i, &ctx->max_dec1_len, n_dec) < 0) {
            return 0;
        }
        const float *hd = ctx->dec2g_h;
        for (size_t o = 0; o < n_dec; o++) {
            size_t base = o * D;
            float a0r = 0.0f, a0i = 0.0f, a1r = 0.0f, a1i = 0.0f;
            for (uint32_t l = 0; l < Ld; l++) {
                float h = hd[l];
                a0r += re0[base + l] * h; a0i += im0[base + l] * h;
                a1r += re1[base + l] * h; a1i += im1[base + l] * h;
            }
            ctx->dec_r[o] = a0r;  ctx->dec_i[o] = a0i;
            ctx->dec1_r[o] = a1r; ctx->dec1_i[o] = a1i;
        }
        src0_r = ctx->dec_r;  src0_i = ctx->dec_i;
        src1_r = ctx->dec1_r; src1_i = ctx->dec1_i;
        src_len = n_dec;
        Meff = 4u;
    }

    size_t n_blocks = src_len / Meff;
    if (n_blocks < 400u) return 0;
    if (ensure_sub_cap(ctx, n_blocks) < 0 || ensure_sub1_cap(ctx, n_blocks) < 0) return 0;

    static const uint32_t kSteps5G[1] = { 2u };
    static const uint32_t kSteps2G[4] = { 2u, 3u, 0u, 1u };
    const uint32_t *steps = is_2g ? kSteps2G : kSteps5G;
    int n_passes = is_2g ? 4 : 1;

    const float (*use_pfb)[PFB_TAPS_PER_BRANCH] = (Meff == 4u && M > 4u) ? ctx->pfb4_h : ctx->pfb_h;
    const float *use_shr = (Meff == 4u && M > 4u) ? ctx->shift4_r : ctx->shift_r;
    const float *use_shi = (Meff == 4u && M > 4u) ? ctx->shift4_i : ctx->shift_i;

    size_t total = 0;
    for (int pass = 0; pass < n_passes; pass++) {
        uint32_t step = steps[pass];
        int32_t offset_mhz = (int32_t)(step * 5u);

        pfb_channelize_2rx(ctx, src0_r, src0_i, src1_r, src1_i,
                           n_blocks, Meff, step, use_pfb, use_shr, use_shi);

        float ch_max_pwr[MAX_CHANNELS];
        float global_max_pwr = 0.0f;
        float min_mean_pwr = 1e30f;
        for (uint32_t k = 0; k < Meff; k++) {
            float mp = 0.0f, sum_p = 0.0f;
            size_t cnt_p = 0;
            const float *sr0 = ctx->sub_r[k], *si0 = ctx->sub_i[k];
            const float *sr1 = ctx->sub1_r[k], *si1 = ctx->sub1_i[k];
            for (size_t b = 0; b + 16u <= n_blocks; b += 16u) {
                float p0 = 0.5f * (sr0[b] * sr0[b] + si0[b] * si0[b] +
                                   sr0[b + 8] * sr0[b + 8] + si0[b + 8] * si0[b + 8]);
                float p1 = 0.5f * (sr1[b] * sr1[b] + si1[b] * si1[b] +
                                   sr1[b + 8] * sr1[b + 8] + si1[b + 8] * si1[b + 8]);
                float p = p0 + p1;
                if (p > mp) mp = p;
                sum_p += p;
                cnt_p++;
            }
            ch_max_pwr[k] = mp;
            if (mp > global_max_pwr) global_max_pwr = mp;
            float mean_p = (cnt_p > 0u) ? (sum_p / (float)cnt_p) : 0.0f;
            if (mean_p < min_mean_pwr) min_mean_pwr = mean_p;
        }

        float noise_gate = min_mean_pwr * 3.0f;
        float dyn_floor = global_max_pwr * 1e-6f;
        float min_ch_pwr = (noise_gate > dyn_floor) ? noise_gate : dyn_floor;

        for (uint32_t k = 0; k < Meff; k++) {
            if (ch_max_pwr[k] < min_ch_pwr) continue;
            int32_t signed_k = (k < (Meff / 2u)) ? (int32_t)k : ((int32_t)k - (int32_t)Meff);
            int32_t ch_mhz = (int32_t)center_mhz + signed_k * 20 + offset_mhz;
            if (is_2g) {
                if (!is_valid_2g_channel_mhz(ch_mhz)) continue;
            } else {
                if (ch_mhz < 2400 || ch_mhz > 7200) continue;
            }
            total += demod_channel_20m_2rx(ctx, ctx->sub_r[k], ctx->sub_i[k],
                                           ctx->sub1_r[k], ctx->sub1_i[k], n_blocks,
                                           start_ts_us, (uint16_t)ch_mhz, cal_db, cb, user);
            if (is_2g) {
                total += demod_dsss_20m_2rx(ctx, ctx->sub_r[k], ctx->sub_i[k],
                                            ctx->sub1_r[k], ctx->sub1_i[k], n_blocks,
                                            start_ts_us, (uint16_t)ch_mhz, cal_db, cb, user);
            }
        }
    }

    return total;
}

size_t wc_ofdm_process_dense14_2rx(wc_ofdm_ctx_t *ctx,
                                   const uint32_t *words0, const uint32_t *words1,
                                   size_t n_samp, size_t word_stride,
                                   float mean_i0, float mean_q0,
                                   float mean_i1, float mean_q1,
                                   int invert_q,
                                   uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                   wc_ofdm_frame_cb cb, void *user) {
    if (!ctx || !words0 || n_samp < 400u) return 0;
    size_t stride = (word_stride > 0u) ? word_stride : 1u;
    if (!words1) {
        if (stride == 1u) {
            return wc_ofdm_process_dense14(ctx, words0, n_samp, mean_i0, mean_q0, invert_q,
                                           start_ts_us, center_mhz, cal_db, cb, user);
        }
        if (ensure_pair_cap(&ctx->in_r, &ctx->in_i, &ctx->max_in_len, n_samp) < 0) return 0;
        float q_sign = invert_q ? -1.0f : 1.0f;
        for (size_t k = 0; k < n_samp; k++) {
            uint32_t w = words0[k * stride];
            int32_t qv = (int32_t)(w & 0x3fffu);
            int32_t iv = (int32_t)((w >> 16) & 0x3fffu);
            if (qv >= 8192) qv -= 16384;
            if (iv >= 8192) iv -= 16384;
            ctx->in_r[k] = (float)iv - mean_i0;
            ctx->in_i[k] = q_sign * ((float)qv - mean_q0);
        }
        return wc_ofdm_process_cf32(ctx, ctx->in_r, ctx->in_i, n_samp,
                                    start_ts_us, center_mhz, cal_db, cb, user);
    }
    if (ensure_pair_cap(&ctx->in_r, &ctx->in_i, &ctx->max_in_len, n_samp) < 0 ||
        ensure_pair_cap(&ctx->in1_r, &ctx->in1_i, &ctx->max_in1_len, n_samp) < 0) {
        return 0;
    }
    float q_sign = invert_q ? -1.0f : 1.0f;
    for (size_t k = 0; k < n_samp; k++) {
        uint32_t w0 = words0[k * stride];
        int32_t qv0 = (int32_t)(w0 & 0x3fffu);
        int32_t iv0 = (int32_t)((w0 >> 16) & 0x3fffu);
        if (qv0 >= 8192) qv0 -= 16384;
        if (iv0 >= 8192) iv0 -= 16384;
        ctx->in_r[k] = (float)iv0 - mean_i0;
        ctx->in_i[k] = q_sign * ((float)qv0 - mean_q0);

        uint32_t w1 = words1[k * stride];
        int32_t qv1 = (int32_t)(w1 & 0x3fffu);
        int32_t iv1 = (int32_t)((w1 >> 16) & 0x3fffu);
        if (qv1 >= 8192) qv1 -= 16384;
        if (iv1 >= 8192) iv1 -= 16384;
        ctx->in1_r[k] = (float)iv1 - mean_i1;
        ctx->in1_i[k] = q_sign * ((float)qv1 - mean_q1);
    }
    return wc_ofdm_process_cf32_2rx(ctx, ctx->in_r, ctx->in_i, ctx->in1_r, ctx->in1_i,
                                    n_samp, start_ts_us, center_mhz, cal_db, cb, user);
}

/* Standard 18-byte Radiotap header:
 *   0: version=0, pad=0, len=18 (u16 LE)
 *   4: present = Flags(bit1) | Rate(bit2) | Channel(bit3) | dBm Ant Signal(bit5) = 0x0000002e
 *   8: Flags = 0x10 (FCS at end)
 *   9: Rate (500 kbps units)
 *  10: Channel frequency (u16 LE, MHz)
 *  12: Channel flags (u16 LE: 0x0140 = OFDM | 5GHz/6GHz, or 0x00c0 = OFDM | 2GHz)
 *  14: dBm Antenna Signal (i8)
 *  15..17: 3 bytes pad (align to 18B)
 */
size_t wc_ofdm_build_radiotap(const wc_ofdm_frame_t *frame, uint8_t *out_buf, size_t out_cap) {
    if (!frame || !out_buf || out_cap < 18u + frame->mpdu_len) return 0;
    uint16_t rt_len = 18u;
    uint32_t present = 0x0000002eu;
    uint16_t ch_flags = (frame->channel_mhz < 3000u)
        ? ((frame->rate_500kbps <= 4u || frame->rate_500kbps == 11u || frame->rate_500kbps == 22u)
            ? 0x00a0u /* IEEE80211_CHAN_CCK | IEEE80211_CHAN_2GHZ */
            : 0x00c0u /* IEEE80211_CHAN_OFDM | IEEE80211_CHAN_2GHZ */)
        : 0x0140u;    /* IEEE80211_CHAN_OFDM | IEEE80211_CHAN_5GHZ */

    out_buf[0] = 0;
    out_buf[1] = 0;
    out_buf[2] = (uint8_t)(rt_len & 0xffu);
    out_buf[3] = (uint8_t)(rt_len >> 8);
    out_buf[4] = (uint8_t)(present & 0xffu);
    out_buf[5] = (uint8_t)((present >> 8) & 0xffu);
    out_buf[6] = (uint8_t)((present >> 16) & 0xffu);
    out_buf[7] = (uint8_t)((present >> 24) & 0xffu);
    out_buf[8] = 0x10u; /* IEEE80211_RADIOTAP_F_FCS */
    out_buf[9] = frame->rate_500kbps;
    out_buf[10] = (uint8_t)(frame->channel_mhz & 0xffu);
    out_buf[11] = (uint8_t)(frame->channel_mhz >> 8);
    out_buf[12] = (uint8_t)(ch_flags & 0xffu);
    out_buf[13] = (uint8_t)(ch_flags >> 8);
    out_buf[14] = (uint8_t)frame->rssi_dbm;
    out_buf[15] = 0;
    out_buf[16] = 0;
    out_buf[17] = 0;
    memcpy(out_buf + 18u, frame->mpdu, frame->mpdu_len);
    return 18u + frame->mpdu_len;
}
