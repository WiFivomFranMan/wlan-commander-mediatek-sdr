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

    /* Viterbi traceback buffer: max_bits * 64 bytes (~1.2 MB) */
    uint8_t *vit_tb;
    float *llr_depunc;
    uint8_t *dec_bits;
    uint8_t mpdu_buf[WC_OFDM_MAX_MPDU + 16];
};

static int ensure_sub_cap(wc_ofdm_ctx_t *ctx, size_t need_sub) {
    if (need_sub <= ctx->max_sub_len) return 0;
    size_t cap = need_sub + 1024;
    for (uint32_t c = 0; c < ctx->n_ch; c++) {
        float *nr = (float *)realloc(ctx->sub_r[c], cap * sizeof(float));
        float *ni = (float *)realloc(ctx->sub_i[c], cap * sizeof(float));
        if (!nr || !ni) {
            if (nr) ctx->sub_r[c] = nr;
            if (ni) ctx->sub_i[c] = ni;
            return -1;
        }
        ctx->sub_r[c] = nr;
        ctx->sub_i[c] = ni;
    }
    ctx->max_sub_len = cap;
    return 0;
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
    }
    free(ctx->in_r);
    free(ctx->in_i);
    free(ctx->dec_r);
    free(ctx->dec_i);
    free(ctx->vit_tb);
    free(ctx->llr_depunc);
    free(ctx->dec_bits);
    free(ctx);
}

/* ---- Soft-decision 64-state K=7 Viterbi decoder ----
 * llr[2*i + 0], llr[2*i + 1]: positive = bit 1 more likely, negative = bit 0 more likely,
 * 0.0f = punctured (erasure). Decodes n_bits output bits starting from state 0.
 * If terminated != 0, traces back from state 0 (standard 6-bit zero tail). */
static void viterbi_decode(wc_ofdm_ctx_t *ctx, const float *llr, int n_bits,
                           int terminated, uint8_t *out_bits) {
    float pm[64], pm_next[64];
    const float NEG_INF = -1e30f;
    pm[0] = 0.0f;
    for (int s = 1; s < 64; s++) pm[s] = NEG_INF;

    uint8_t *tb = ctx->vit_tb;
    for (int t = 0; t < n_bits; t++) {
        float l0 = llr[2 * t];
        float l1 = llr[2 * t + 1];
        uint8_t *tb_row = tb + (size_t)t * 64u;

        for (int ns = 0; ns < 64; ns++) {
            int b = ns & 1;
            int ps0 = (ns >> 1);
            int ps1 = ps0 | 32;

            float m0 = pm[ps0];
            if (m0 > -1e20f) {
                float e0 = g_vit_out[ps0][b][0] ? l0 : -l0;
                float e1 = g_vit_out[ps0][b][1] ? l1 : -l1;
                m0 += e0 + e1;
            }
            float m1 = pm[ps1];
            if (m1 > -1e20f) {
                float e0 = g_vit_out[ps1][b][0] ? l0 : -l0;
                float e1 = g_vit_out[ps1][b][1] ? l1 : -l1;
                m1 += e0 + e1;
            }
            if (m0 >= m1) {
                pm_next[ns] = m0;
                tb_row[ns] = (uint8_t)ps0;
            } else {
                pm_next[ns] = m1;
                tb_row[ns] = (uint8_t)ps1;
            }
        }
        memcpy(pm, pm_next, sizeof(pm));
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
        state = tb[(size_t)t * 64u + state];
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

/* ---- Single 20 MHz subchannel Clause 17 OFDM demodulator ---- */
static size_t demod_channel_20m(wc_ofdm_ctx_t *ctx,
                                const float *sr, const float *si, size_t n,
                                uint64_t start_ts_us, uint16_t ch_mhz, float cal_db,
                                wc_ofdm_frame_cb cb, void *user) {
    if (n < 400u) return 0; /* Need at least L-STF(160)+L-LTF(160)+L-SIG(80) */

    size_t decoded_frames = 0;
    size_t pos = 0;

    /* Sliding 16-sample Schmidl-Cox packet detector */
    while (pos + 400u < n) {
        /* Quick coarse power check every 16 samples to skip quiet gaps fast */
        float c_r = 0.0f, c_i = 0.0f, p0 = 0.0f, p1 = 0.0f;
        for (int k = 0; k < 16; k++) {
            float xr = sr[pos + k], xi = si[pos + k];
            float yr = sr[pos + k + 16], yi = si[pos + k + 16];
            /* x[k] * conj(x[k+16]) */
            c_r += xr * yr + xi * yi;
            c_i += xi * yr - xr * yi;
            p0 += xr * xr + xi * xi;
            p1 += yr * yr + yi * yi;
        }
        float denom = p0 * p1;
        if (denom < 1e-6f || (c_r * c_r + c_i * c_i) < 0.55f * denom) {
            pos += 8;
            continue;
        }

        /* Confirm sustained L-STF plateau (at least 3 consecutive 16-sample hits) */
        int hits = 1;
        float sum_cr = c_r, sum_ci = c_i;
        for (int s = 1; s < 5 && pos + (size_t)s * 16u + 32u < n; s++) {
            size_t q = pos + (size_t)s * 16u;
            float tr = 0.0f, ti = 0.0f, tp0 = 0.0f, tp1 = 0.0f;
            for (int k = 0; k < 16; k++) {
                float xr = sr[q + k], xi = si[q + k];
                float yr = sr[q + k + 16], yi = si[q + k + 16];
                tr += xr * yr + xi * yi;
                ti += xi * yr - xr * yi;
                tp0 += xr * xr + xi * xi;
                tp1 += yr * yr + yi * yi;
            }
            if (tp0 * tp1 > 1e-6f && (tr * tr + ti * ti) >= 0.50f * tp0 * tp1) {
                hits++;
                sum_cr += tr;
                sum_ci += ti;
            }
        }
        if (hits < 3) {
            pos += 16;
            continue;
        }

        /* Coarse CFO (rad/sample): C = sum x[k]*conj(x[k+16]) = |x|^2 * exp(-j*16*w)
         * -> w = -atan2(sum_ci, sum_cr) / 16 */
        float cfo_coarse = -atan2f(sum_ci, sum_cr) / 16.0f;

        /* Cross-correlate against 64-sample L-LTF template over search window
         * [pos + 48 .. pos + 240] using incremental phasor rotation (zero inner cosf/sinf). */
        size_t s_begin = pos + 48u;
        size_t s_end   = pos + 240u;
        if (s_end + 128u >= n) break;

        float dc_c = cosf(cfo_coarse), ds_c = sinf(cfo_coarse);
        float best_score = 0.0f;
        size_t best_idx = 0;
        for (size_t idx = s_begin; idx < s_end; idx++) {
            float xr = 0.0f, xi = 0.0f, ep = 0.0f;
            float cs = 1.0f, sn = 0.0f;
            for (int k = 0; k < 64; k++) {
                float dr = sr[idx + k] * cs + si[idx + k] * sn;
                float di = si[idx + k] * cs - sr[idx + k] * sn;
                xr += dr * g_ltf_t_r[k] + di * g_ltf_t_i[k];
                xi += di * g_ltf_t_r[k] - dr * g_ltf_t_i[k];
                ep += dr * dr + di * di;
                float ncs = cs * dc_c - sn * ds_c;
                sn = sn * dc_c + cs * ds_c;
                cs = ncs;
            }
            float score = (ep > 1e-6f) ? ((xr * xr + xi * xi) / ep) : 0.0f;
            if (score > best_score) {
                best_score = score;
                best_idx = idx;
            }
        }

        if (best_score < 0.40f) {
            pos += 32;
            continue;
        }

        /* Check if there is a second L-LTF peak 64 samples earlier vs later */
        size_t ltf1 = best_idx;
        if (best_idx >= 64u) {
            float sc_prev = 0.0f, sc_next = 0.0f;
            for (int dir = 0; dir < 2; dir++) {
                size_t t_idx = (dir == 0) ? (best_idx - 64u) : (best_idx + 64u);
                if (t_idx + 64u >= n) continue;
                float xr = 0.0f, xi = 0.0f, ep = 0.0f;
                float cs = 1.0f, sn = 0.0f;
                for (int k = 0; k < 64; k++) {
                    float dr = sr[t_idx + k] * cs + si[t_idx + k] * sn;
                    float di = si[t_idx + k] * cs - sr[t_idx + k] * sn;
                    xr += dr * g_ltf_t_r[k] + di * g_ltf_t_i[k];
                    xi += di * g_ltf_t_r[k] - dr * g_ltf_t_i[k];
                    ep += dr * dr + di * di;
                    float ncs = cs * dc_c - sn * ds_c;
                    sn = sn * dc_c + cs * ds_c;
                    cs = ncs;
                }
                float sc = (ep > 1e-6f) ? ((xr * xr + xi * xi) / ep) : 0.0f;
                if (dir == 0) sc_prev = sc; else sc_next = sc;
            }
            if (sc_prev > sc_next && sc_prev > 0.25f) {
                ltf1 = best_idx - 64u;
            }
        }
        size_t ltf2 = ltf1 + 64u;
        size_t sig_start = ltf1 + 128u; /* L-SIG starts right after L-LTF2 (16 CP + 64 FFT) */
        if (sig_start + 80u > n) break;

        /* Fine CFO from L-LTF1 vs L-LTF2 (64 samples apart) */
        float fc_r = 0.0f, fc_i = 0.0f, ltf_pwr = 0.0f;
        for (int k = 0; k < 64; k++) {
            float p1a = cfo_coarse * (float)k;
            float p2a = cfo_coarse * (float)(k + 64);
            float c1 = cosf(p1a), s1 = sinf(p1a);
            float c2 = cosf(p2a), s2 = sinf(p2a);
            float r1 = sr[ltf1 + k] * c1 + si[ltf1 + k] * s1;
            float i1 = si[ltf1 + k] * c1 - sr[ltf1 + k] * s1;
            float r2 = sr[ltf2 + k] * c2 + si[ltf2 + k] * s2;
            float i2 = si[ltf2 + k] * c2 - sr[ltf2 + k] * s2;
            /* conj(y1) * y2 -> exp(+j * 64 * cfo_fine) */
            fc_r += r1 * r2 + i1 * i2;
            fc_i += r1 * i2 - i1 * r2;
            ltf_pwr += r1 * r1 + i1 * i1 + r2 * r2 + i2 * i2;
        }
        float cfo = cfo_coarse + atan2f(fc_i, fc_r) / 64.0f;
        float mean_pwr = ltf_pwr / 128.0f;
        float rssi_f = 10.0f * log10f(mean_pwr > 1e-6f ? mean_pwr : 1e-6f) + cal_db;
        if (rssi_f < -127.0f) rssi_f = -127.0f;
        if (rssi_f > 0.0f) rssi_f = 0.0f;

        /* Channel estimate H[k] from average of L-LTF1 and L-LTF2, using the same
         * 2-sample CP backoff (when ltf1 >= 2) as L-SIG/data symbols so any linear
         * phase ramp cancels identically in invH[k]. */
        const size_t backoff = (ltf1 >= 2u) ? 2u : 0u;
        const size_t cp_off = 16u - backoff;
        float f1_r[64], f1_i[64], f2_r[64], f2_i[64];
        for (int k = 0; k < 64; k++) {
            size_t i1 = ltf1 - backoff + (size_t)k;
            size_t i2 = ltf2 - backoff + (size_t)k;
            float a1 = cfo * (float)(i1 - (ltf1 - backoff));
            float a2 = cfo * (float)(i2 - (ltf1 - backoff));
            float c1 = cosf(a1), s1 = sinf(a1);
            float c2 = cosf(a2), s2 = sinf(a2);
            f1_r[k] = sr[i1] * c1 + si[i1] * s1;
            f1_i[k] = si[i1] * c1 - sr[i1] * s1;
            f2_r[k] = sr[i2] * c2 + si[i2] * s2;
            f2_i[k] = si[i2] * c2 - sr[i2] * s2;
        }
        fft64_fwd(f1_r, f1_i);
        fft64_fwd(f2_r, f2_i);

        float invH_r[64], invH_i[64];
        memset(invH_r, 0, sizeof(invH_r));
        memset(invH_i, 0, sizeof(invH_i));
        for (int k = -26; k <= 26; k++) {
            if (k == 0) continue;
            int bin = (k < 0) ? (64 + k) : k;
            float hr = 0.5f * (f1_r[bin] + f2_r[bin]) * (float)kLtfFreq[k + 26];
            float hi = 0.5f * (f1_i[bin] + f2_i[bin]) * (float)kLtfFreq[k + 26];
            float mag2 = hr * hr + hi * hi;
            if (mag2 > 1e-12f) {
                invH_r[bin] =  hr / mag2;
                invH_i[bin] = -hi / mag2;
            }
        }

        /* Decode L-SIG (symbol 0 at sig_start, CP=16, FFT=64) */
        float sym_r[64], sym_i[64];
        for (int k = 0; k < 64; k++) {
            size_t sidx = sig_start + cp_off + (size_t)k;
            float a = cfo * (float)(sidx - (ltf1 - backoff));
            float cs = cosf(a), sn = sinf(a);
            sym_r[k] = sr[sidx] * cs + si[sidx] * sn;
            sym_i[k] = si[sidx] * cs - sr[sidx] * sn;
        }
        fft64_fwd(sym_r, sym_i);

        /* Pilot CPE correction on L-SIG (p_0 = +1) */
        float pe_r = 0.0f, pe_i = 0.0f;
        for (int p = 0; p < 4; p++) {
            int bin = kPilotBins[p];
            float er = sym_r[bin] * invH_r[bin] - sym_i[bin] * invH_i[bin];
            float ei = sym_r[bin] * invH_i[bin] + sym_i[bin] * invH_r[bin];
            float ref = kPilotBase[p] * (float)kPilotPol[0];
            pe_r += er * ref;
            pe_i += ei * ref;
        }
        float cpe = atan2f(pe_i, pe_r);
        float cpe_c = cosf(cpe), cpe_s = sinf(cpe);

        float eq_r[48], eq_i[48], raw_llr[288], deint_llr[288];
        for (int k = 0; k < 48; k++) {
            int bin = kDataBins[k];
            float er = sym_r[bin] * invH_r[bin] - sym_i[bin] * invH_i[bin];
            float ei = sym_r[bin] * invH_i[bin] + sym_i[bin] * invH_r[bin];
            eq_r[k] = er * cpe_c + ei * cpe_s;
            eq_i[k] = ei * cpe_c - er * cpe_s;
        }
        demap_symbol(eq_r, eq_i, 1, raw_llr);
        for (int k = 0; k < 48; k++) deint_llr[k] = raw_llr[g_deint48[k]];

        uint8_t sig_bits[24];
        viterbi_decode(ctx, deint_llr, 24, 1, sig_bits);

        /* Validate L-SIG: rate(4), rsv=0(1), length(12), parity(1), tail=0(6) */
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

        /* Compute number of data OFDM symbols: ceil((16 + 8*psdu_len + 6) / n_dbps) */
        uint32_t total_data_bits = 16u + 8u * (uint32_t)psdu_len + 6u;
        uint32_t n_sym = (total_data_bits + ri->n_dbps - 1u) / ri->n_dbps;
        size_t data_start = sig_start + 80u;
        size_t pkt_end = data_start + (size_t)n_sym * 80u;
        if (pkt_end > n) {
            /* Packet truncated by end of capture buffer */
            pos = ltf1 + 64u;
            continue;
        }

        const uint16_t *deint_map =
            (ri->n_cbps == 48)  ? g_deint48  :
            (ri->n_cbps == 96)  ? g_deint96  :
            (ri->n_cbps == 192) ? g_deint192 : g_deint288;

        /* Demap, deinterleave, and depuncture all n_sym data symbols */
        float dc_f = cosf(cfo), ds_f = sinf(cfo);
        size_t dep_n = 0;
        uint32_t punc_phase = 0;
        for (uint32_t s = 0; s < n_sym; s++) {
            size_t s_base = data_start + (size_t)s * 80u;
            float a0 = cfo * (float)((s_base + cp_off) - (ltf1 - backoff));
            float cs = cosf(a0), sn = sinf(a0);
            for (int k = 0; k < 64; k++) {
                size_t sidx = s_base + cp_off + (size_t)k;
                sym_r[k] = sr[sidx] * cs + si[sidx] * sn;
                sym_i[k] = si[sidx] * cs - sr[sidx] * sn;
                float ncs = cs * dc_f - sn * ds_f;
                sn = sn * dc_f + cs * ds_f;
                cs = ncs;
            }
            fft64_fwd(sym_r, sym_i);

            /* Pilot CPE + linear phase slope (SFO) tracking using p_(s+1 mod 127) */
            float pol = (float)kPilotPol[(s + 1u) % 127u];
            float pneg_r = 0.0f, pneg_i = 0.0f, ppos_r = 0.0f, ppos_i = 0.0f;
            for (int p = 0; p < 4; p++) {
                int bin = kPilotBins[p];
                float er = sym_r[bin] * invH_r[bin] - sym_i[bin] * invH_i[bin];
                float ei = sym_r[bin] * invH_i[bin] + sym_i[bin] * invH_r[bin];
                float ref = kPilotBase[p] * pol;
                if (p < 2) { pneg_r += er * ref; pneg_i += ei * ref; }
                else       { ppos_r += er * ref; ppos_i += ei * ref; }
            }
            cpe = atan2f(pneg_i + ppos_i, pneg_r + ppos_r);
            /* Phase difference between +14 and -14 pilot centers -> slope per subcarrier */
            float cr_r = ppos_r * pneg_r + ppos_i * pneg_i;
            float cr_i = ppos_i * pneg_r - ppos_r * pneg_i;
            float slope = atan2f(cr_i, cr_r) / 28.0f;

            for (int k = 0; k < 48; k++) {
                int bin = kDataBins[k];
                int sc_idx = (bin >= 32) ? (bin - 64) : bin;
                float phi = cpe + slope * (float)sc_idx;
                float pc = cosf(phi), ps = sinf(phi);
                float er = sym_r[bin] * invH_r[bin] - sym_i[bin] * invH_i[bin];
                float ei = sym_r[bin] * invH_i[bin] + sym_i[bin] * invH_r[bin];
                eq_r[k] = er * pc + ei * ps;
                eq_i[k] = ei * pc - er * ps;
            }
            demap_symbol(eq_r, eq_i, ri->n_bpsc, raw_llr);
            for (int k = 0; k < ri->n_cbps; k++) deint_llr[k] = raw_llr[deint_map[k]];

            /* Depuncture into rate-1/2 LLR stream */
            if (ri->code_num == 1 && ri->code_den == 2) {
                for (int k = 0; k < ri->n_cbps && dep_n < MAX_CODED_BITS; k++) {
                    ctx->llr_depunc[dep_n++] = deint_llr[k];
                }
            } else if (ri->code_num == 2 && ri->code_den == 3) {
                /* 3 coded bits -> [c0, c1, c2, 0.0] */
                for (int k = 0; k < ri->n_cbps && dep_n + 2u < MAX_CODED_BITS; k++) {
                    ctx->llr_depunc[dep_n++] = deint_llr[k];
                    punc_phase++;
                    if (punc_phase == 3u) {
                        ctx->llr_depunc[dep_n++] = 0.0f;
                        punc_phase = 0u;
                    }
                }
            } else {
                /* Rate 3/4: 4 coded bits -> [c0, c1, c2, 0.0, 0.0, c3] */
                for (int k = 0; k < ri->n_cbps && dep_n + 3u < MAX_CODED_BITS; k++) {
                    if (punc_phase == 3u) {
                        ctx->llr_depunc[dep_n++] = 0.0f;
                        ctx->llr_depunc[dep_n++] = 0.0f;
                        ctx->llr_depunc[dep_n++] = deint_llr[k];
                        punc_phase = 0u;
                    } else {
                        ctx->llr_depunc[dep_n++] = deint_llr[k];
                        punc_phase++;
                    }
                }
            }
        }

        int n_dec_bits = (int)(dep_n / 2u);
        if (n_dec_bits < (int)total_data_bits || n_dec_bits > MAX_DATA_BITS) {
            pos = ltf1 + 64u;
            continue;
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
            /* All 16 SERVICE bits are 0 in IEEE 802.11a/g */
            pos = ltf1 + 64u;
            continue;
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
        if (calc_crc == pkt_crc) {
            wc_ofdm_frame_t frame;
            frame.ts_us = start_ts_us + (uint64_t)(ltf1 / 20u); /* 20 samples = 1 us */
            frame.channel_mhz = ch_mhz;
            frame.rate_500kbps = ri->rate_500kbps;
            frame.rssi_dbm = (int8_t)lrintf(rssi_f);
            frame.mpdu_len = psdu_len;
            frame.mpdu = ctx->mpdu_buf;
            if (cb) cb(&frame, user);
            decoded_frames++;
            pos = pkt_end;
        } else {
            pos = ltf1 + 64u;
        }
    }

    return decoded_frames;
}

/* ---- Single 20 MHz subchannel IEEE 802.11b Clause 15/16 DSSS (1/2 Mbps) demodulator ---- */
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

static size_t demod_dsss_20m(wc_ofdm_ctx_t *ctx,
                             const float *sr, const float *si, size_t n,
                             uint64_t start_ts_us, uint16_t ch_mhz, float cal_db,
                             wc_ofdm_frame_cb cb, void *user) {
    /* Minimum short-preamble 14B MPDU = (72 + 24 + 14*4) * 20 = 3040 samples at 20 Msps */
    if (n < 3040u) return 0;

    size_t decoded_frames = 0;
    size_t min_start = 0;
    size_t pos = 0;

    while (pos + 2400u < n) {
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
        for (int tau = 0; tau < 20; tau++) {
            float coh = 0.0f;
            for (int s = 0; s < 8; s++) {
                float zr, zi;
                barker_corr20(sr, si, pos + (size_t)tau + (size_t)s * 20u, &zr, &zi);
                coh += zr * zr + zi * zi;
            }
            if (coh > best_coh) {
                best_coh = coh;
                best_tau = tau;
            }
        }
        if (best_coh < 0.30f * raw_e * g_barker20_norm2) {
            pos += 320u;
            continue;
        }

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
                    if (cr >= fabsf(ci))      { b0 = 0u; b1 = 0u; }
                    else if (ci > fabsf(cr))  { b0 = 0u; b1 = 1u; }
                    else if (-cr > fabsf(ci)) { b0 = 1u; b1 = 1u; }
                    else                      { b0 = 1u; b1 = 0u; }
                    hdr_bits[2u * hs + 0u] = dsss_descramble_bit(&h_dsc, b0);
                    hdr_bits[2u * hs + 1u] = dsss_descramble_bit(&h_dsc, b1);
                }
            }

            /* Verify IEEE 802.11 Clause 15.2.3.5 PLCP CCITT CRC-16 */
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
            uint16_t len_us = 0;
            for (int b = 0; b < 16; b++) len_us |= (uint16_t)(hdr_bits[16 + b] << b);

            int is_2m = 0;
            uint16_t psdu_len = 0;
            if (sig_byte == 0x0au && !is_short && (len_us % 8u) == 0u) {
                is_2m = 0;
                psdu_len = len_us / 8u;
            } else if (sig_byte == 0x14u && (len_us % 4u) == 0u) {
                is_2m = 1;
                psdu_len = len_us / 4u;
            } else {
                continue;
            }
            if (psdu_len < 14u || psdu_len > WC_OFDM_MAX_MPDU) continue;

            size_t data_sym_base = hdr_sym_base + hdr_syms * 20u;
            size_t data_syms = is_2m ? ((size_t)psdu_len * 4u) : ((size_t)psdu_len * 8u);
            size_t pkt_end = data_sym_base + data_syms * 20u;
            if (pkt_end > n) break;

            memset(ctx->mpdu_buf, 0, psdu_len);
            if (!is_2m) {
                for (uint16_t bi = 0; bi < psdu_len; bi++) {
                    uint8_t bv = 0;
                    for (int bit = 0; bit < 8; bit++) {
                        size_t ds = (size_t)bi * 8u + (size_t)bit;
                        float dzr, dzi;
                        barker_corr20(sr, si, data_sym_base + ds * 20u, &dzr, &dzi);
                        float ddr = dzr * h_prev_r + dzi * h_prev_i;
                        float ddi = dzi * h_prev_r - dzr * h_prev_i;
                        h_prev_r = dzr; h_prev_i = dzi;
                        float cr = ddr * cfo_c + ddi * cfo_s;
                        uint8_t ob = dsss_descramble_bit(&h_dsc, (cr < 0.0f) ? 1u : 0u);
                        bv |= (uint8_t)(ob << bit);
                    }
                    ctx->mpdu_buf[bi] = bv;
                }
            } else {
                for (uint16_t bi = 0; bi < psdu_len; bi++) {
                    uint8_t bv = 0;
                    for (int q = 0; q < 4; q++) {
                        size_t ds = (size_t)bi * 4u + (size_t)q;
                        float dzr, dzi;
                        barker_corr20(sr, si, data_sym_base + ds * 20u, &dzr, &dzi);
                        float ddr = dzr * h_prev_r + dzi * h_prev_i;
                        float ddi = dzi * h_prev_r - dzr * h_prev_i;
                        h_prev_r = dzr; h_prev_i = dzi;
                        float cr = ddr * cfo_c + ddi * cfo_s;
                        float ci = ddi * cfo_c - ddr * cfo_s;
                        uint8_t b0, b1;
                        if (cr >= fabsf(ci))      { b0 = 0u; b1 = 0u; }
                        else if (ci > fabsf(cr))  { b0 = 0u; b1 = 1u; }
                        else if (-cr > fabsf(ci)) { b0 = 1u; b1 = 1u; }
                        else                      { b0 = 1u; b1 = 0u; }
                        uint8_t ob0 = dsss_descramble_bit(&h_dsc, b0);
                        uint8_t ob1 = dsss_descramble_bit(&h_dsc, b1);
                        bv |= (uint8_t)((ob0 << (2 * q)) | (ob1 << (2 * q + 1)));
                    }
                    ctx->mpdu_buf[bi] = bv;
                }
            }

            uint32_t calc_crc = wc_ofdm_crc32(ctx->mpdu_buf, (size_t)psdu_len - 4u);
            uint32_t pkt_crc = (uint32_t)ctx->mpdu_buf[psdu_len - 4u]
                             | ((uint32_t)ctx->mpdu_buf[psdu_len - 3u] << 8)
                             | ((uint32_t)ctx->mpdu_buf[psdu_len - 2u] << 16)
                             | ((uint32_t)ctx->mpdu_buf[psdu_len - 1u] << 24);
            if (calc_crc == pkt_crc) {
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

                wc_ofdm_frame_t frame;
                frame.ts_us = start_ts_us + (uint64_t)(sym0 / 20u);
                frame.channel_mhz = ch_mhz;
                frame.rate_500kbps = is_2m ? 4u : 2u;
                frame.rssi_dbm = (int8_t)lrintf(rssi_f);
                frame.mpdu_len = psdu_len;
                frame.mpdu = ctx->mpdu_buf;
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

    return decoded_frames;
}

/* ---- Wideband polyphase channelizer + per-channel OFDM (& 2.4 GHz DSSS) demod ---- */
static int is_valid_2g_channel_mhz(int32_t ch_mhz) {
    if (ch_mhz == 2484) return 1;
    if (ch_mhz < 2412 || ch_mhz > 2472) return 0;
    return ((ch_mhz - 2412) % 5) == 0;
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

    int is_2g = (center_mhz >= 2400u && center_mhz < 2500u);
    const float *src_r = re;
    const float *src_i = im;
    size_t src_len = n_samp;
    uint32_t Meff = M;

    /* 2.4 GHz spans only 80 MHz (2402..2482 MHz). When sampling at 160 or 320 Msps (M=8 or 16),
     * anti-alias decimate once down to 80 Msps (Meff=4) before running the 4-phase 5 MHz PFB,
     * cutting 2.4 GHz channelizer work by 4x-5x with zero loss of passband fidelity. */
    if (is_2g && M > 4u) {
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

    size_t n_blocks = src_len / Meff;
    if (n_blocks < 400u) return 0;
    if (ensure_sub_cap(ctx, n_blocks) < 0) return 0;

    static const uint32_t kSteps5G[1] = { 2u };
    static const uint32_t kSteps2G[4] = { 2u, 3u, 0u, 1u };
    const uint32_t *steps = is_2g ? kSteps2G : kSteps5G;
    int n_passes = is_2g ? 4 : 1;

    const float (*use_pfb)[PFB_TAPS_PER_BRANCH] = (Meff == 4u && M > 4u) ? ctx->pfb4_h : ctx->pfb_h;
    const float *use_shr = (Meff == 4u && M > 4u) ? ctx->shift4_r : ctx->shift_r;
    const float *use_shi = (Meff == 4u && M > 4u) ? ctx->shift4_i : ctx->shift_i;

    size_t total = 0;
    uint32_t shift_mask = (4u * Meff) - 1u;

    for (int pass = 0; pass < n_passes; pass++) {
        uint32_t step = steps[pass];
        int32_t offset_mhz = (int32_t)(step * 5u);

        float dl_r[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
        float dl_i[MAX_CHANNELS][PFB_TAPS_PER_BRANCH];
        memset(dl_r, 0, sizeof(dl_r));
        memset(dl_i, 0, sizeof(dl_i));

        float fft_r[MAX_CHANNELS], fft_i[MAX_CHANNELS];
        uint32_t shift_idx = 0u;

        for (size_t blk = 0; blk < n_blocks; blk++) {
            size_t base = blk * Meff;
            for (uint32_t p = 0; p < Meff; p++) {
                float xr = src_r[base + p];
                float xi = src_i[base + p];
                float sr = use_shr[shift_idx];
                float si = use_shi[shift_idx];
                shift_idx = (shift_idx + step) & shift_mask;
                float mr = xr * sr - xi * si;
                float mi = xr * si + xi * sr;

                for (int t = PFB_TAPS_PER_BRANCH - 1; t > 0; t--) {
                    dl_r[p][t] = dl_r[p][t - 1];
                    dl_i[p][t] = dl_i[p][t - 1];
                }
                dl_r[p][0] = mr;
                dl_i[p][0] = mi;

                const float *hp = use_pfb[p];
                float ar = 0.0f, ai = 0.0f;
                for (int t = 0; t < PFB_TAPS_PER_BRANCH; t++) {
                    ar += hp[t] * dl_r[p][t];
                    ai += hp[t] * dl_i[p][t];
                }
                fft_r[p] = ar;
                fft_i[p] = ai;
            }
            if (Meff == 4u) {
                /* Zero-multiplication 4-point forward DFT */
                float r0 = fft_r[0], i0 = fft_i[0];
                float r1 = fft_r[1], i1 = fft_i[1];
                float r2 = fft_r[2], i2 = fft_i[2];
                float r3 = fft_r[3], i3 = fft_i[3];
                float sr02 = r0 + r2, si02 = i0 + i2;
                float dr02 = r0 - r2, di02 = i0 - i2;
                float sr13 = r1 + r3, si13 = i1 + i3;
                float dr13 = r1 - r3, di13 = i1 - i3;
                ctx->sub_r[0][blk] = sr02 + sr13; ctx->sub_i[0][blk] = si02 + si13;
                ctx->sub_r[1][blk] = dr02 + di13; ctx->sub_i[1][blk] = di02 - dr13;
                ctx->sub_r[2][blk] = sr02 - sr13; ctx->sub_i[2][blk] = si02 - si13;
                ctx->sub_r[3][blk] = dr02 - di13; ctx->sub_i[3][blk] = di02 + dr13;
            } else {
                fft_radix2_small(fft_r, fft_i, (int)Meff, 0);
                for (uint32_t k = 0; k < Meff; k++) {
                    ctx->sub_r[k][blk] = fft_r[k];
                    ctx->sub_i[k][blk] = fft_i[k];
                }
            }
        }

        float ch_max_pwr[MAX_CHANNELS];
        float global_max_pwr = 0.0f;
        float min_mean_pwr = 1e30f;
        for (uint32_t k = 0; k < Meff; k++) {
            float mp = 0.0f, sum_p = 0.0f;
            size_t cnt_p = 0;
            const float *sr = ctx->sub_r[k], *si = ctx->sub_i[k];
            for (size_t b = 0; b + 16u <= n_blocks; b += 16u) {
                float p = 0.5f * (sr[b] * sr[b] + si[b] * si[b] + sr[b + 8] * sr[b + 8] + si[b + 8] * si[b + 8]);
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
            total += demod_channel_20m(ctx, ctx->sub_r[k], ctx->sub_i[k], n_blocks,
                                       start_ts_us, (uint16_t)ch_mhz, cal_db, cb, user);
            if (is_2g) {
                total += demod_dsss_20m(ctx, ctx->sub_r[k], ctx->sub_i[k], n_blocks,
                                        start_ts_us, (uint16_t)ch_mhz, cal_db, cb, user);
            }
        }
    }

    return total;
}

size_t wc_ofdm_process_dense14(wc_ofdm_ctx_t *ctx,
                               const uint32_t *words, size_t n_samp,
                               float mean_i, float mean_q, int invert_q,
                               uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                               wc_ofdm_frame_cb cb, void *user) {
    if (!ctx || !words || n_samp < 400u) return 0;
    if (n_samp > ctx->max_in_len) {
        size_t cap = n_samp + 1024;
        float *nr = (float *)realloc(ctx->in_r, cap * sizeof(float));
        float *ni = (float *)realloc(ctx->in_i, cap * sizeof(float));
        if (!nr || !ni) {
            if (nr) ctx->in_r = nr;
            if (ni) ctx->in_i = ni;
            return 0;
        }
        ctx->in_r = nr;
        ctx->in_i = ni;
        ctx->max_in_len = cap;
    }
    float q_sign = invert_q ? -1.0f : 1.0f;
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
