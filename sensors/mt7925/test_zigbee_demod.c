/* SPDX-License-Identifier: MIT
 * Unit test for wc_zigbee_demod: synthesizes IEEE 802.15.4-2015 Clause 12
 * (2.4 GHz O-QPSK half-sine DSSS) frames across channels 11..26 at
 * 20, 40, 80, and 160 Msps (cf32 and DenseRaw14) and verifies multi-channel
 * decode, CFO/AWGN tolerance, ITU-T CRC-16 rejection, MAC header parsing,
 * deduplication, and API guards.
 */
#include "wc_zigbee_demod.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static uint64_t g_rng = 0x9E3779B97F4A7C15ULL;

static uint64_t xorshift64(void) {
    uint64_t x = g_rng;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    g_rng = x;
    return x * 0x2545F4914F6CDD1DULL;
}

static float rand_uniform(void) {
    return (float)((double)(xorshift64() >> 11) * (1.0 / 9007199254740992.0));
}

static void add_awgn(float *re, float *im, size_t n, float sigma) {
    for (size_t i = 0; i < n; i += 2u) {
        float u1 = rand_uniform();
        float u2 = rand_uniform();
        if (u1 < 1e-7f) u1 = 1e-7f;
        float mag = sigma * sqrtf(-2.0f * logf(u1));
        float ang = 2.0f * (float)M_PI * u2;
        re[i] += mag * cosf(ang);
        im[i] += mag * sinf(ang);
        if (i + 1u < n) {
            float u3 = rand_uniform();
            float u4 = rand_uniform();
            if (u3 < 1e-7f) u3 = 1e-7f;
            float mag2 = sigma * sqrtf(-2.0f * logf(u3));
            float ang2 = 2.0f * (float)M_PI * u4;
            re[i + 1u] += mag2 * cosf(ang2);
            im[i + 1u] += mag2 * sinf(ang2);
        }
    }
}

/* IEEE 802.15.4-2015 Table 12-1 32-chip sequences (bit 31 = c_0 .. bit 0 = c_31) */
static const uint32_t kTestTable12_1[16] = {
    0xD9C3522Eu, 0xED9C3522u, 0x2ED9C352u, 0x22ED9C35u,
    0x522ED9C3u, 0x3522ED9Cu, 0xC3522ED9u, 0x9C3522EDu,
    0x8C96077Bu, 0xB8C96077u, 0x7B8C9607u, 0x77B8C960u,
    0x077B8C96u, 0x6077B8C9u, 0x96077B8Cu, 0xC96077B8u
};

/* Independent non-reflected MSB-first CCITT reference converted to IEEE 802.15.4 bit order */
static uint16_t ref_itu_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0x0000u;
    for (size_t i = 0; i < len; i++) {
        uint8_t b = data[i];
        for (int k = 0; k < 8; k++) {
            uint16_t in_bit = (uint16_t)((b >> k) & 1u);
            uint16_t top = (crc >> 15) & 1u;
            crc = (uint16_t)(crc << 1);
            if (top ^ in_bit) crc ^= 0x1021u;
        }
    }
    /* Reflect 16-bit register back to LSB-first FCS byte layout */
    uint16_t rev = 0u;
    for (int k = 0; k < 16; k++) {
        if ((crc >> k) & 1u) rev |= (uint16_t)(1u << (15 - k));
    }
    return rev;
}

/* Modulate an IEEE 802.15.4-2015 Clause 12.2.3 half-sine O-QPSK packet
 * (SHR 00 00 00 00 A7 + PHR + MPDU including 2-byte FCS) onto re/im at rate_msps,
 * shifted to rf_offset_mhz + cfo_hz, starting at start_us with static phase phi0.
 * Optionally flips 1 bit at corrupt_mpdu_byte / corrupt_bit before modulation. */
static void modulate_zigbee_packet(float *re, float *im, size_t n_samp,
                                   uint32_t rate_msps, double rf_offset_mhz,
                                   double cfo_hz, double phi0,
                                   const uint8_t *mpdu_no_fcs, size_t body_len,
                                   double start_us, float amp,
                                   int corrupt_byte, int corrupt_bit) {
    assert(body_len >= 3u && body_len <= 125u);
    size_t mpdu_len = body_len + 2u;
    uint8_t ppdu[6 + 127];
    ppdu[0] = 0x00u;
    ppdu[1] = 0x00u;
    ppdu[2] = 0x00u;
    ppdu[3] = 0x00u;
    ppdu[4] = WC_ZIGBEE_SFD;
    ppdu[5] = (uint8_t)(mpdu_len & 0x7Fu);
    memcpy(&ppdu[6], mpdu_no_fcs, body_len);

    uint16_t fcs = wc_zigbee_crc16(mpdu_no_fcs, body_len);
    ppdu[6u + body_len] = (uint8_t)(fcs & 0xFFu);
    ppdu[6u + body_len + 1u] = (uint8_t)((fcs >> 8) & 0xFFu);

    if (corrupt_byte >= 0 && (size_t)corrupt_byte < mpdu_len) {
        ppdu[6u + (size_t)corrupt_byte] ^= (uint8_t)(1u << (corrupt_bit & 7));
    }

    size_t n_octets = 6u + mpdu_len;
    size_t n_chips = n_octets * 64u;
    int8_t chips[133u * 64u];
    assert(n_chips <= sizeof(chips));

    size_t cp = 0u;
    for (size_t o = 0; o < n_octets; o++) {
        uint8_t syms[2];
        syms[0] = ppdu[o] & 0x0Fu;
        syms[1] = (ppdu[o] >> 4) & 0x0Fu;
        for (size_t s = 0; s < 2u; s++) {
            uint32_t seq = kTestTable12_1[syms[s]];
            for (size_t k = 0; k < 32u; k++) {
                chips[cp++] = ((seq >> (31u - k)) & 1u) ? 1 : -1;
            }
        }
    }

    /* Half-sine O-QPSK:
     *   Even chips c_{2m}   on I over [2m*Tc, (2m+2)*Tc]
     *   Odd  chips c_{2m+1} on Q over [(2m+1)*Tc, (2m+3)*Tc]
     * where Tc = 0.5 us (2.0 Mcps). */
    const double Tc_us = 0.5;
    const double f_shift_hz = rf_offset_mhz * 1e6 + cfo_hz;
    long long s0 = llround((start_us - 1.0) * (double)rate_msps);
    long long s1 = llround((start_us + (double)(n_chips + 2u) * Tc_us + 1.0) * (double)rate_msps);
    if (s0 < 0) s0 = 0;
    if ((size_t)s1 > n_samp) s1 = (long long)n_samp;

    for (long long s = s0; s < s1; s++) {
        double t_us = (double)s / (double)rate_msps - start_us;
        double u = t_us / Tc_us; /* time in chips */
        if (u <= 0.0 || u >= (double)(n_chips + 2u)) continue;

        double i_val = 0.0;
        double q_val = 0.0;
        long k_base = (long)floor(u) - 2L;
        long k_even = (k_base < 0L) ? 0L : (k_base & ~1L);
        for (long k = k_even; k <= k_even + 4L && (size_t)k < n_chips; k += 2L) {
            double tau = u - (double)k;
            if (tau > 0.0 && tau < 2.0) {
                i_val += (double)chips[k] * sin(0.5 * M_PI * tau);
            }
        }
        long k_odd = (k_base < 1L) ? 1L : (k_base | 1L);
        for (long k = k_odd; k <= k_odd + 4L && (size_t)k < n_chips; k += 2L) {
            double tau = u - (double)k;
            if (tau > 0.0 && tau < 2.0) {
                q_val += (double)chips[k] * sin(0.5 * M_PI * tau);
            }
        }

        double ang = phi0 + 2.0 * M_PI * f_shift_hz * (t_us * 1e-6);
        double ca = cos(ang);
        double sa = sin(ang);
        re[s] += amp * (float)(i_val * ca - q_val * sa);
        im[s] += amp * (float)(i_val * sa + q_val * ca);
    }
}

typedef struct {
    wc_zigbee_pkt_t pkts[32];
    size_t count;
} pkt_log_t;

static void collect_cb(const wc_zigbee_pkt_t *pkt, void *user) {
    pkt_log_t *log = (pkt_log_t *)user;
    if (log->count < 32u) {
        log->pkts[log->count++] = *pkt;
    }
}

static size_t build_data_short(uint8_t *buf, uint8_t seq, uint16_t dst_pan,
                               uint16_t dst_short, uint16_t src_short,
                               const uint8_t *payload, size_t plen) {
    /* FCF: Data (1), PAN ID comp (0x0040), Dst Short (0x0800), Src Short (0x8000) -> 0x8841 */
    buf[0] = 0x41u;
    buf[1] = 0x88u;
    buf[2] = seq;
    buf[3] = (uint8_t)(dst_pan & 0xFFu);
    buf[4] = (uint8_t)((dst_pan >> 8) & 0xFFu);
    buf[5] = (uint8_t)(dst_short & 0xFFu);
    buf[6] = (uint8_t)((dst_short >> 8) & 0xFFu);
    buf[7] = (uint8_t)(src_short & 0xFFu);
    buf[8] = (uint8_t)((src_short >> 8) & 0xFFu);
    if (plen > 0u && payload) memcpy(&buf[9], payload, plen);
    return 9u + plen;
}

static size_t build_data_ext(uint8_t *buf, uint8_t seq,
                             uint16_t dst_pan, const uint8_t dst_ext_msb[8],
                             uint16_t src_pan, const uint8_t src_ext_msb[8],
                             const uint8_t *payload, size_t plen) {
    /* FCF: Data (1), no PAN comp, Dst Ext (0x0C00), Src Ext (0xC000) -> 0xCC01 */
    buf[0] = 0x01u;
    buf[1] = 0xCCu;
    buf[2] = seq;
    buf[3] = (uint8_t)(dst_pan & 0xFFu);
    buf[4] = (uint8_t)((dst_pan >> 8) & 0xFFu);
    for (size_t i = 0; i < 8u; i++) buf[5u + i] = dst_ext_msb[7u - i];
    buf[13] = (uint8_t)(src_pan & 0xFFu);
    buf[14] = (uint8_t)((src_pan >> 8) & 0xFFu);
    for (size_t i = 0; i < 8u; i++) buf[15u + i] = src_ext_msb[7u - i];
    if (plen > 0u && payload) memcpy(&buf[23], payload, plen);
    return 23u + plen;
}

static void test_crc16_and_annex_vectors(void) {
    /* IEEE 802.15.4 §7.2.10 standard ACK frame: FCF=0x0002, seq=0x01 */
    const uint8_t ack_body[3] = { 0x02u, 0x00u, 0x01u };
    uint16_t c_ack = wc_zigbee_crc16(ack_body, sizeof(ack_body));
    assert(c_ack == ref_itu_crc16(ack_body, sizeof(ack_body)));
    uint8_t ack_full[5] = { 0x02u, 0x00u, 0x01u, (uint8_t)(c_ack & 0xFFu), (uint8_t)(c_ack >> 8) };
    assert(wc_zigbee_crc16(ack_full, sizeof(ack_full)) == 0x0000u);

    /* IEEE 802.15.4-2006/2015 Annex-style Data frame exercising all 16 symbols 0x0..0xF */
    uint8_t all_syms[20];
    all_syms[0] = 0x41u;
    all_syms[1] = 0x88u;
    all_syms[2] = 0x5Au;
    all_syms[3] = 0xCDu;
    all_syms[4] = 0xABu;
    all_syms[5] = 0xFFu;
    all_syms[6] = 0xFFu;
    all_syms[7] = 0x01u;
    all_syms[8] = 0x00u;
    for (size_t i = 0; i < 8u; i++) {
        all_syms[9u + i] = (uint8_t)((i * 2u) | ((i * 2u + 1u) << 4));
    }
    uint16_t c_vec = wc_zigbee_crc16(all_syms, 17u);
    assert(c_vec == ref_itu_crc16(all_syms, 17u));
    all_syms[17] = (uint8_t)(c_vec & 0xFFu);
    all_syms[18] = (uint8_t)(c_vec >> 8);
    assert(wc_zigbee_crc16(all_syms, 19u) == 0x0000u);

    /* Verify IEEE 802.15.4-2015 Table 12-1 symmetry (sym 8..15 invert odd chips of sym 0..7) */
    for (size_t s = 0; s < 8u; s++) {
        assert((kTestTable12_1[s] ^ 0x55555555u) == kTestTable12_1[s + 8u]);
    }
    printf("PASS: test_crc16_and_annex_vectors\n");
}

/* The window the FFT program uses holds all 16 channels. */
static void test_80m_every_channel(void) {
    const uint32_t rate = 80u;
    const uint16_t center = 2442u;
    const size_t n_samp = rate * 1700u;
    const uint8_t pay[4] = { 1u, 2u, 3u, 4u };
    for (unsigned ch = 11u; ch <= 26u; ch++) {
        float *re = (float *)calloc(n_samp, sizeof(float));
        float *im = (float *)calloc(n_samp, sizeof(float));
        assert(re && im);
        uint8_t body[32];
        size_t blen = build_data_short(body, (uint8_t)ch, 0x1234u, 0x2000u, 0x3000u, pay, sizeof(pay));
        for (int k = -1; k <= 1; k += 2) /* the largest carrier errors the standard allows */
            modulate_zigbee_packet(re, im, n_samp, rate, 2405.0 + 5.0 * (ch - 11u) - center, k * 40e3, 0.4,
                                   body, blen, k < 0 ? 60.0 : 900.0, 0.5f, -1, 0);
        /* Without any noise a packet's faint skirts decode on other channels as well. */
        uint32_t lfsr = 0xACE1u + ch;
        for (size_t i = 0; i < 2u * n_samp; i++) {
            lfsr = lfsr * 1664525u + 1013904223u;
            (i < n_samp ? re : im)[i % n_samp] += 0.02f * ((float)(lfsr >> 16) / 32768.0f - 1.0f);
        }
        wc_zigbee_ctx_t *ctx = wc_zigbee_create(rate);
        assert(ctx != NULL);
        pkt_log_t log = {0};
        size_t n = wc_zigbee_process_cf32(ctx, re, im, n_samp, 0ULL, center, -80.0f, collect_cb, &log);
        assert(n == 2u && log.pkts[0].channel == ch && log.pkts[1].channel == ch);
        wc_zigbee_destroy(ctx);
        free(re);
        free(im);
    }
    printf("PASS: test_80m_every_channel\n");
}

static void test_80m_5ch_simultaneous(void) {
    const uint32_t rate = 80u;
    const uint16_t center = 2442u;
    const size_t n_samp = rate * 1800u; /* 1800 us */
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    assert(re && im);

    const uint8_t chs[5] = { 11u, 15u, 20u, 25u, 26u };
    const uint16_t mhz[5] = { 2405u, 2425u, 2450u, 2475u, 2480u };
    const uint8_t pay[4] = { 0x10u, 0x32u, 0x54u, 0x76u };

    for (size_t i = 0; i < 5u; i++) {
        uint8_t body[32];
        size_t blen = build_data_short(body, (uint8_t)(10u + i), 0x1234u,
                                       (uint16_t)(0x2000u + i), (uint16_t)(0x3000u + i),
                                       pay, sizeof(pay));
        modulate_zigbee_packet(re, im, n_samp, rate, (double)mhz[i] - (double)center,
                               0.0, 0.3 * (double)i, body, blen,
                               100.0 + (double)i * 80.0 + 0.125 * (double)i,
                               0.7f, -1, 0);
    }

    wc_zigbee_ctx_t *ctx = wc_zigbee_create(rate);
    assert(ctx != NULL);
    pkt_log_t log = {0};
    size_t n = wc_zigbee_process_cf32(ctx, re, im, n_samp, 1000000ULL, center, -80.0f, collect_cb, &log);
    assert(n == 5u && log.count == 5u);

    for (size_t i = 0; i < 5u; i++) {
        assert(log.pkts[i].channel == chs[i]);
        assert(log.pkts[i].channel_mhz == mhz[i]);
        assert(log.pkts[i].frame_type == WC_ZIGBEE_FTYPE_DATA);
        assert(log.pkts[i].has_seq && log.pkts[i].seq_num == (uint8_t)(10u + i));
        assert(log.pkts[i].has_dst_pan && log.pkts[i].dst_pan_id == 0x1234u);
        assert(log.pkts[i].dst_addr_mode == WC_ZIGBEE_ADDR_SHORT);
        assert(log.pkts[i].dst_addr[0] == 0x20u && log.pkts[i].dst_addr[1] == (uint8_t)i);
        assert(log.pkts[i].src_addr_mode == WC_ZIGBEE_ADDR_SHORT);
        assert(log.pkts[i].src_addr[0] == 0x30u && log.pkts[i].src_addr[1] == (uint8_t)i);
        assert(log.pkts[i].mpdu_len == 15u);
        assert(fabsf(log.pkts[i].pwr_dbfs - (-3.10f)) < 1.0f);
    }

    wc_zigbee_destroy(ctx);
    free(re);
    free(im);
    printf("PASS: test_80m_5ch_simultaneous\n");
}

static void test_20m_40m_160m_and_span_guard(void) {
    const uint8_t pay[6] = { 0xDEu, 0xADu, 0xBEu, 0xEFu, 0xCAu, 0xFEu };
    uint8_t body[32];

    /* 1. 20 Msps @ 2425 MHz: ch 14 (2420), ch 15 (2425), ch 16 (2430) */
    {
        const uint32_t rate = 20u;
        const size_t n_samp = rate * 1500u;
        float *re = (float *)calloc(n_samp, sizeof(float));
        float *im = (float *)calloc(n_samp, sizeof(float));
        assert(re && im);
        size_t bl14 = build_data_short(body, 1u, 0x1111u, 0x0001u, 0x0002u, pay, 4u);
        modulate_zigbee_packet(re, im, n_samp, rate, -5.0, 0.0, 1.57, body, bl14, 100.0, 0.8f, -1, 0);
        size_t bl15 = build_data_short(body, 2u, 0x1111u, 0x0003u, 0x0004u, pay, 4u);
        modulate_zigbee_packet(re, im, n_samp, rate, 0.0, 0.0, -1.57, body, bl15, 250.0, 0.8f, -1, 0);
        size_t bl16 = build_data_short(body, 3u, 0x1111u, 0x0005u, 0x0006u, pay, 4u);
        modulate_zigbee_packet(re, im, n_samp, rate, +5.0, 0.0, 3.14, body, bl16, 400.0, 0.8f, -1, 0);

        wc_zigbee_ctx_t *ctx = wc_zigbee_create(rate);
        assert(ctx);
        pkt_log_t log = {0};
        size_t n = wc_zigbee_process_cf32(ctx, re, im, n_samp, 0ULL, 2425u, -80.0f, collect_cb, &log);
        assert(n == 3u);
        assert(log.pkts[0].channel == 14u && log.pkts[0].seq_num == 1u);
        assert(log.pkts[1].channel == 15u && log.pkts[1].seq_num == 2u);
        assert(log.pkts[2].channel == 16u && log.pkts[2].seq_num == 3u);
        wc_zigbee_destroy(ctx);
        free(re);
        free(im);
    }

    /* 2. 40 Msps @ 2460 MHz: ch 19 (2445), ch 25 (2475) inside +-18.5 MHz;
     * ch 26 (2480, +20 MHz) excluded by |f_ch - center| <= rate/2 - 1.5 */
    {
        const uint32_t rate = 40u;
        const size_t n_samp = rate * 1500u;
        float *re = (float *)calloc(n_samp, sizeof(float));
        float *im = (float *)calloc(n_samp, sizeof(float));
        assert(re && im);
        size_t bl19 = build_data_short(body, 19u, 0x2222u, 0xFFFFu, 0x0019u, pay, 6u);
        modulate_zigbee_packet(re, im, n_samp, rate, 2445.0 - 2460.0, 0.0, 0.0, body, bl19, 80.0, 0.9f, -1, 0);
        size_t bl25 = build_data_short(body, 25u, 0x2222u, 0xFFFFu, 0x0025u, pay, 6u);
        modulate_zigbee_packet(re, im, n_samp, rate, 2475.0 - 2460.0, 0.0, 0.5, body, bl25, 160.0, 0.9f, -1, 0);
        size_t bl26 = build_data_short(body, 26u, 0x2222u, 0xFFFFu, 0x0026u, pay, 6u);
        modulate_zigbee_packet(re, im, n_samp, rate, 2480.0 - 2460.0, 0.0, 0.0, body, bl26, 240.0, 0.9f, -1, 0);

        wc_zigbee_ctx_t *ctx = wc_zigbee_create(rate);
        assert(ctx);
        pkt_log_t log = {0};
        size_t n = wc_zigbee_process_cf32(ctx, re, im, n_samp, 0ULL, 2460u, -80.0f, collect_cb, &log);
        assert(n == 2u);
        assert(log.pkts[0].channel == 19u && log.pkts[1].channel == 25u);
        wc_zigbee_destroy(ctx);
        free(re);
        free(im);
    }

    /* 3. 160 Msps @ 2442 MHz: ch 11 (2405), ch 15 (2425), ch 20 (2450), ch 25 (2475), ch 26 (2480) */
    {
        const uint32_t rate = 160u;
        const uint16_t center = 2442u;
        const size_t n_samp = rate * 1500u;
        float *re = (float *)calloc(n_samp, sizeof(float));
        float *im = (float *)calloc(n_samp, sizeof(float));
        assert(re && im);
        const uint16_t mhz[5] = { 2405u, 2425u, 2450u, 2475u, 2480u };
        const uint8_t chs[5] = { 11u, 15u, 20u, 25u, 26u };
        for (size_t i = 0; i < 5u; i++) {
            size_t bl = build_data_short(body, (uint8_t)(50u + i), 0x4444u, 0xAAAAu, (uint16_t)(0x0100u + i), pay, 5u);
            modulate_zigbee_packet(re, im, n_samp, rate, (double)mhz[i] - (double)center,
                                   0.0, 0.4 * (double)i, body, bl, 120.0 + 30.0 * (double)i, 0.6f, -1, 0);
        }
        wc_zigbee_ctx_t *ctx = wc_zigbee_create(rate);
        assert(ctx);
        pkt_log_t log = {0};
        size_t n = wc_zigbee_process_cf32(ctx, re, im, n_samp, 5000ULL, center, -88.0f, collect_cb, &log);
        assert(n == 5u);
        for (size_t i = 0; i < 5u; i++) {
            assert(log.pkts[i].channel == chs[i]);
            assert(log.pkts[i].seq_num == (uint8_t)(50u + i));
        }
        wc_zigbee_destroy(ctx);
        free(re);
        free(im);
    }

    printf("PASS: test_20m_40m_160m_and_span_guard\n");
}

static void test_dense14_invert_q_and_ext_addr(void) {
    const uint32_t rate = 40u;
    const uint16_t center = 2472u;
    const size_t n_samp = rate * 1800u;
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    uint32_t *words = (uint32_t *)calloc(n_samp, sizeof(uint32_t));
    assert(re && im && words);

    const uint8_t dst_ext[8] = { 0x00u, 0x12u, 0x4Bu, 0x00u, 0x01u, 0x02u, 0x03u, 0x04u };
    const uint8_t src_ext[8] = { 0x02u, 0xAAu, 0xBBu, 0xCCu, 0xDDu, 0xEEu, 0xFFu, 0x11u };
    const uint8_t pay[4] = { 0x12u, 0x34u, 0x56u, 0x78u };
    uint8_t body[64];
    size_t blen = build_data_ext(body, 0x77u, 0xBEEFu, dst_ext, 0xCAFEu, src_ext, pay, sizeof(pay));

    /* Ch 21 (2455 MHz) and Ch 26 (2480 MHz) inside 2472 +- 18.5 MHz */
    modulate_zigbee_packet(re, im, n_samp, rate, 2455.0 - center, 0.0, 0.0, body, blen, 100.0, 1000.0f, -1, 0);
    modulate_zigbee_packet(re, im, n_samp, rate, 2480.0 - center, 0.0, 1.1, body, blen, 180.0, 1000.0f, -1, 0);

    const float mean_i = 105.0f;
    const float mean_q = -63.0f;
    for (size_t k = 0; k < n_samp; k++) {
        int32_t iv = (int32_t)llround((double)(re[k] + mean_i));
        int32_t qv = (int32_t)llround((double)(im[k] + mean_q));
        words[k] = (((uint32_t)iv & 0x3FFFu) << 16) | ((uint32_t)qv & 0x3FFFu);
    }

    wc_zigbee_ctx_t *ctx = wc_zigbee_create(rate);
    assert(ctx);
    pkt_log_t log = {0};
    size_t n = wc_zigbee_process_dense14(ctx, words, n_samp, mean_i, mean_q, 0,
                                         10000ULL, center, -88.0f, collect_cb, &log);
    assert(n == 2u);
    assert(log.pkts[0].channel == 21u && log.pkts[1].channel == 26u);
    assert(log.pkts[0].has_dst_pan && log.pkts[0].dst_pan_id == 0xBEEFu);
    assert(log.pkts[0].has_src_pan && log.pkts[0].src_pan_id == 0xCAFEu);
    assert(log.pkts[0].dst_addr_mode == WC_ZIGBEE_ADDR_EXT);
    assert(log.pkts[0].src_addr_mode == WC_ZIGBEE_ADDR_EXT);
    assert(memcmp(log.pkts[0].dst_addr, dst_ext, 8u) == 0);
    assert(memcmp(log.pkts[0].src_addr, src_ext, 8u) == 0);
    assert(log.pkts[0].mpdu_len == (uint8_t)(blen + 2u));

    /* Hardware-inverted Q (qv = -im + mean_q) */
    for (size_t k = 0; k < n_samp; k++) {
        int32_t iv = (int32_t)llround((double)(re[k] + mean_i));
        int32_t qv = (int32_t)llround((double)(-im[k] + mean_q));
        words[k] = (((uint32_t)iv & 0x3FFFu) << 16) | ((uint32_t)qv & 0x3FFFu);
    }
    pkt_log_t log_bad = {0};
    assert(wc_zigbee_process_dense14(ctx, words, n_samp, mean_i, mean_q, 0,
                                     10000ULL, center, -88.0f, collect_cb, &log_bad) == 0u);

    pkt_log_t log_inv = {0};
    size_t n_inv = wc_zigbee_process_dense14(ctx, words, n_samp, mean_i, mean_q, 1,
                                             10000ULL, center, -88.0f, collect_cb, &log_inv);
    assert(n_inv == 2u);
    assert(memcmp(log_inv.pkts[0].dst_addr, dst_ext, 8u) == 0);
    assert(memcmp(log_inv.pkts[1].src_addr, src_ext, 8u) == 0);

    wc_zigbee_destroy(ctx);
    free(re);
    free(im);
    free(words);
    printf("PASS: test_dense14_invert_q_and_ext_addr\n");
}

static void test_awgn_cfo_and_max_len_frame(void) {
    const uint32_t rate = 80u;
    const uint16_t center = 2442u;
    const size_t n_samp = rate * 5500u; /* 5.5 ms for max 127-byte frame (~4.25 ms) */
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    assert(re && im);

    uint8_t max_body[125];
    uint8_t max_pay[116];
    for (size_t i = 0; i < sizeof(max_pay); i++) max_pay[i] = (uint8_t)(i * 7u + 3u);
    size_t mlen = build_data_short(max_body, 0x99u, 0x1337u, 0x0001u, 0x0002u, max_pay, sizeof(max_pay));
    assert(mlen == 125u); /* + 2 FCS = 127 bytes max MPDU */

    uint8_t ack_body[3] = { 0x02u, 0x00u, 0x42u };
    uint8_t sec_body[3] = { 0x0Au, 0x00u, 0x42u }; /* the same with the Security Enabled bit */

    /* +/-40 kHz CFO across channels + rotated phases + AWGN */
    modulate_zigbee_packet(re, im, n_samp, rate, 2405.0 - center, +40000.0, 1.57, max_body, mlen, 200.0, 1.0f, -1, 0);
    modulate_zigbee_packet(re, im, n_samp, rate, 2450.0 - center, -40000.0, -1.57, ack_body, 3u, 300.0, 1.0f, -1, 0);
    modulate_zigbee_packet(re, im, n_samp, rate, 2480.0 - center, +40000.0, 3.14, sec_body, 3u, 400.0, 1.0f, -1, 0);

    /* Wideband AWGN across 80 MHz: sigma = 1.6 -> noise pwr 5.12 across 80 MHz -> ~0.128 in 2 MHz -> ~9 dB SNR */
    add_awgn(re, im, n_samp, 1.6f);

    wc_zigbee_ctx_t *ctx = wc_zigbee_create(rate);
    assert(ctx);
    pkt_log_t log = {0};
    size_t n = wc_zigbee_process_cf32(ctx, re, im, n_samp, 0ULL, center, -80.0f, collect_cb, &log);
    assert(n == 3u);
    assert(log.pkts[0].channel == 11u && log.pkts[0].mpdu_len == 127u && log.pkts[0].seq_num == 0x99u);
    assert(log.pkts[1].channel == 20u && log.pkts[1].frame_type == WC_ZIGBEE_FTYPE_ACK && log.pkts[1].seq_num == 0x42u);
    assert(log.pkts[1].has_dst_pan == 0u && log.pkts[1].has_src_pan == 0u);
    assert(log.pkts[2].channel == 26u && log.pkts[2].seq_num == 0x42u);
    assert(log.pkts[1].secured == 0u && log.pkts[2].secured == 1u && log.pkts[2].frame_type == WC_ZIGBEE_FTYPE_ACK);

    wc_zigbee_destroy(ctx);
    free(re);
    free(im);
    printf("PASS: test_awgn_cfo_and_max_len_frame\n");
}

static void test_crc_rejection_and_api_guards(void) {
    assert(wc_zigbee_create(10u) == NULL);
    assert(wc_zigbee_create(320u) == NULL);
    wc_zigbee_destroy(NULL);

    const uint32_t rate = 20u;
    const size_t n_samp = rate * 2500u;
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    assert(re && im);

    const uint8_t pay[4] = { 0x01u, 0x02u, 0x03u, 0x04u };
    uint8_t body[32];
    size_t blen = build_data_short(body, 0x22u, 0x5555u, 0x1111u, 0x2222u, pay, sizeof(pay));

    wc_zigbee_ctx_t *ctx = wc_zigbee_create(rate);
    assert(ctx);

    /* Single-bit corruption in FCF, payload, and FCS must produce 0 packets */
    int corrupt_idx[4] = { 0, 5, (int)blen - 1, (int)blen + 1 };
    for (int c = 0; c < 4; c++) {
        memset(re, 0, n_samp * sizeof(float));
        memset(im, 0, n_samp * sizeof(float));
        modulate_zigbee_packet(re, im, n_samp, rate, 0.0, 0.0, 0.0, body, blen, 100.0, 1.0f, corrupt_idx[c], 2);
        pkt_log_t log = {0};
        assert(wc_zigbee_process_cf32(ctx, re, im, n_samp, 0ULL, 2425u, -80.0f, collect_cb, &log) == 0u);
    }

    /* Pure AWGN must produce 0 false positives */
    memset(re, 0, n_samp * sizeof(float));
    memset(im, 0, n_samp * sizeof(float));
    add_awgn(re, im, n_samp, 1.0f);
    pkt_log_t log_noise = {0};
    assert(wc_zigbee_process_cf32(ctx, re, im, n_samp, 0ULL, 2425u, -80.0f, collect_cb, &log_noise) == 0u);

    /* Back-to-back identical packets on same channel (packet duration ~672 us) */
    memset(re, 0, n_samp * sizeof(float));
    memset(im, 0, n_samp * sizeof(float));
    modulate_zigbee_packet(re, im, n_samp, rate, 0.0, 0.0, 0.2, body, blen, 100.0, 0.9f, -1, 0);
    modulate_zigbee_packet(re, im, n_samp, rate, 0.0, 0.0, 0.8, body, blen, 1100.0, 0.9f, -1, 0);

    assert(wc_zigbee_process_cf32(NULL, re, im, n_samp, 0ULL, 2425u, 0.0f, collect_cb, NULL) == 0u);
    assert(wc_zigbee_process_cf32(ctx, re, im, 100u, 0ULL, 2425u, 0.0f, collect_cb, NULL) == 0u);
    assert(wc_zigbee_process_dense14(ctx, NULL, n_samp, 0.0f, 0.0f, 0, 0ULL, 2425u, 0.0f, collect_cb, NULL) == 0u);

    pkt_log_t log_b2b = {0};
    size_t n_b2b = wc_zigbee_process_cf32(ctx, re, im, n_samp, 2000ULL, 2425u, -70.0f, collect_cb, &log_b2b);
    assert(n_b2b == 2u);
    assert(log_b2b.pkts[1].ts_us - log_b2b.pkts[0].ts_us >= 995ULL);
    assert(log_b2b.pkts[1].ts_us - log_b2b.pkts[0].ts_us <= 1005ULL);

    wc_zigbee_destroy(ctx);
    free(re);
    free(im);
    printf("PASS: test_crc_rejection_and_api_guards\n");
}

int main(void) {
    test_crc16_and_annex_vectors();
    test_80m_every_channel();
    test_80m_5ch_simultaneous();
    test_20m_40m_160m_and_span_guard();
    test_dense14_invert_q_and_ext_addr();
    test_awgn_cfo_and_max_len_frame();
    test_crc_rejection_and_api_guards();
    printf("ALL ZIGBEE DEMOD TESTS PASSED\n");
    return 0;
}
