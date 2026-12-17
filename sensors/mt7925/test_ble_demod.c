/* SPDX-License-Identifier: MIT
 * Unit test for wc_ble_demod: synthesizes Bluetooth Core Spec compliant BLE 1M
 * (LE 1M PHY, BT=0.5 h=0.5 GFSK) advertising packets on channels 37, 38, and 39
 * at 20, 40, 80, and 160 Msps (cf32 and DenseRaw14) and verifies multi-channel
 * decode, CFO/AWGN tolerance, CRC rejection, AD parsing, and deduplication.
 */
#include "wc_ble_demod.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* Deterministic PRNG (xorshift64*) for reproducible noise/tests */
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

static uint8_t rev8(uint8_t x) {
    x = (uint8_t)(((x & 0xF0u) >> 4) | ((x & 0x0Fu) << 4));
    x = (uint8_t)(((x & 0xCCu) >> 2) | ((x & 0x33u) << 2));
    x = (uint8_t)(((x & 0xAAu) >> 1) | ((x & 0x55u) << 1));
    return x;
}

/* Independent bit-reversed BLE CRC-24 reference (0xAAAAAA / 0xDA6000) */
static void ref_ble_crc24_bytes(const uint8_t *pdu, size_t len, uint8_t out[3]) {
    uint32_t crc = 0xAAAAAAu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)pdu[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1u) crc = (crc >> 1) ^ 0xDA6000u;
            else          crc >>= 1;
        }
    }
    out[0] = (uint8_t)(crc & 0xFFu);
    out[1] = (uint8_t)((crc >> 8) & 0xFFu);
    out[2] = (uint8_t)((crc >> 16) & 0xFFu);
}

/* Build an advertising PDU (header + AdvA + optional AD structures) */
static size_t build_adv_pdu(uint8_t *pdu,
                            uint8_t pdu_type, uint8_t tx_add,
                            const uint8_t adva_msb[6],
                            const char *name, int name_complete,
                            int has_mfg, uint16_t company_id,
                            const uint8_t *mfg, size_t mfg_len,
                            int has_txp, int8_t tx_power) {
    size_t pos = 2u;
    /* AdvA is transmitted LSB-first on air */
    for (size_t i = 0; i < 6u; i++) {
        pdu[pos++] = adva_msb[5u - i];
    }
    if (name && name[0]) {
        size_t nlen = strlen(name);
        assert(pos + 2u + nlen <= 39u);
        pdu[pos++] = (uint8_t)(1u + nlen);
        pdu[pos++] = name_complete ? 0x09u : 0x08u;
        memcpy(&pdu[pos], name, nlen);
        pos += nlen;
    }
    if (has_mfg) {
        assert(pos + 4u + mfg_len <= 39u);
        pdu[pos++] = (uint8_t)(3u + mfg_len);
        pdu[pos++] = 0xFFu;
        pdu[pos++] = (uint8_t)(company_id & 0xFFu);
        pdu[pos++] = (uint8_t)((company_id >> 8) & 0xFFu);
        if (mfg_len > 0u && mfg) {
            memcpy(&pdu[pos], mfg, mfg_len);
            pos += mfg_len;
        }
    }
    if (has_txp) {
        assert(pos + 3u <= 39u);
        pdu[pos++] = 2u;
        pdu[pos++] = 0x0Au;
        pdu[pos++] = (uint8_t)tx_power;
    }
    uint8_t payload_len = (uint8_t)(pos - 2u);
    pdu[0] = (uint8_t)((pdu_type & 0x0Fu) | ((tx_add & 1u) << 6));
    pdu[1] = payload_len;
    return pos;
}

/* Modulate a BLE 1M GFSK packet (BT=0.5, h=0.5) onto re/im at rate_msps,
 * shifted to rf_offset_mhz + cfo_hz, starting at start_us.
 * Optionally flips 1 bit at corrupt_byte_idx/corrupt_bit_idx after whitening. */
static void modulate_ble_packet(float *re, float *im, size_t n_samp,
                                uint32_t rate_msps, double rf_offset_mhz, double cfo_hz,
                                uint8_t channel, const uint8_t *pdu, size_t pdu_len,
                                double start_us, float amp,
                                int corrupt_byte, int corrupt_bit) {
    uint8_t air_bytes[300];
    assert(pdu_len + 3u <= sizeof(air_bytes));
    memcpy(air_bytes, pdu, pdu_len);

    uint32_t crc = wc_ble_crc24(pdu, pdu_len);
    air_bytes[pdu_len + 0u] = rev8((uint8_t)((crc >> 16) & 0xFFu));
    air_bytes[pdu_len + 1u] = rev8((uint8_t)((crc >> 8) & 0xFFu));
    air_bytes[pdu_len + 2u] = rev8((uint8_t)(crc & 0xFFu));

    wc_ble_whiten(air_bytes, pdu_len + 3u, channel);

    if (corrupt_byte >= 0 && (size_t)corrupt_byte < pdu_len + 3u) {
        air_bytes[corrupt_byte] ^= (uint8_t)(1u << (corrupt_bit & 7));
    }

    size_t n_bits = 8u + 32u + (pdu_len + 3u) * 8u;
    int8_t bits[3000];
    assert(n_bits <= sizeof(bits));

    /* Preamble for AA 0x8E89BED6 (LSB=0) is 01010101 in TX order */
    for (size_t i = 0; i < 8u; i++) {
        bits[i] = (i & 1u) ? 1 : -1;
    }
    for (size_t i = 0; i < 32u; i++) {
        bits[8u + i] = ((WC_BLE_ADV_AA >> i) & 1u) ? 1 : -1;
    }
    for (size_t by = 0; by < pdu_len + 3u; by++) {
        for (size_t b = 0; b < 8u; b++) {
            bits[40u + by * 8u + b] = ((air_bytes[by] >> b) & 1u) ? 1 : -1;
        }
    }

    const double fs = (double)rate_msps * 1e6;
    const double dt = 1.0 / fs;
    const double T = 1e-6; /* 1 us per symbol */
    const double bt = 0.5;
    const double alpha = M_PI * bt * sqrt(2.0 / log(2.0)); /* ~2.6682 */
    const double f_dev = 0.25 / T; /* h = 0.5 -> +/-250 kHz */
    const double f_shift = rf_offset_mhz * 1e6 + cfo_hz;

    long long s0 = llround((start_us - 2.0) * (double)rate_msps);
    long long s1 = llround((start_us + (double)n_bits + 2.0) * (double)rate_msps);
    if (s0 < 0) s0 = 0;
    if ((size_t)s1 > n_samp) s1 = (long long)n_samp;

    double phase = 0.0;
    for (long long s = s0; s < s1; s++) {
        double t_us = (double)s / (double)rate_msps - start_us;
        int k_center = (int)floor(t_us);
        double f_mod = 0.0;
        for (int k = k_center - 2; k <= k_center + 2; k++) {
            if (k < 0 || (size_t)k >= n_bits) continue;
            double tau = t_us - ((double)k + 0.5);
            double p = 0.5 * (erf(alpha * (tau + 0.5)) - erf(alpha * (tau - 0.5)));
            f_mod += (double)bits[k] * f_dev * p;
        }
        phase += 2.0 * M_PI * (f_mod + f_shift) * dt;
        re[s] += amp * (float)cos(phase);
        im[s] += amp * (float)sin(phase);
    }
}

typedef struct {
    wc_ble_pkt_t pkts[32];
    size_t count;
} pkt_log_t;

static void collect_cb(const wc_ble_pkt_t *pkt, void *user) {
    pkt_log_t *log = (pkt_log_t *)user;
    if (log->count < 32u) {
        log->pkts[log->count++] = *pkt;
    }
}

static void test_crc_and_whitening(void) {
    uint8_t pdu[39];
    const uint8_t mac[6] = { 0x02u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u };
    const uint8_t mfg[3] = { 0xAAu, 0xBBu, 0xCCu };
    size_t len = build_adv_pdu(pdu, WC_BLE_PDU_ADV_IND, 1u, mac,
                               "TestDev", 1, 1, 0x1234u, mfg, 3u, 1, -7);
    uint32_t crc = wc_ble_crc24(pdu, len);
    uint8_t ref[3];
    ref_ble_crc24_bytes(pdu, len, ref);
    assert(ref[0] == rev8((uint8_t)((crc >> 16) & 0xFFu)));
    assert(ref[1] == rev8((uint8_t)((crc >> 8) & 0xFFu)));
    assert(ref[2] == rev8((uint8_t)(crc & 0xFFu)));

    /* Whitening on channel 37 starts with 0x8D byte */
    uint8_t zero = 0u;
    wc_ble_whiten(&zero, 1u, 37u);
    assert(zero == 0x8Du);

    /* Involution check */
    uint8_t copy[39];
    memcpy(copy, pdu, len);
    wc_ble_whiten(copy, len, 38u);
    wc_ble_whiten(copy, len, 38u);
    assert(memcmp(copy, pdu, len) == 0);
    printf("PASS: test_crc_and_whitening\n");
}

static void test_80m_3ch_simultaneous(void) {
    const uint32_t rate = 80u;
    const uint16_t center = 2442u;
    const size_t n_samp = rate * 1000u; /* 1000 us = 80,000 samples */
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    assert(re && im);

    const uint8_t mac37[6] = { 0x02u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u };
    const uint8_t mac38[6] = { 0xC0u, 0xDEu, 0xFAu, 0xCEu, 0x00u, 0x38u };
    const uint8_t mac39[6] = { 0xD2u, 0xAAu, 0xBBu, 0xCCu, 0xDDu, 0x39u };
    const uint8_t mfg37[2] = { 0x01u, 0x02u };
    const uint8_t mfg39[2] = { 0xCAu, 0xFEu };

    uint8_t pdu37[39], pdu38[39], pdu39[39];
    size_t l37 = build_adv_pdu(pdu37, WC_BLE_PDU_ADV_IND, 0u, mac37,
                               "Beacon37", 1, 1, 0x1234u, mfg37, 2u, 1, -4);
    size_t l38 = build_adv_pdu(pdu38, WC_BLE_PDU_ADV_NONCONN_IND, 1u, mac38,
                               "Node38", 0, 0, 0u, NULL, 0u, 1, 2);
    size_t l39 = build_adv_pdu(pdu39, WC_BLE_PDU_ADV_IND, 1u, mac39,
                               "Sensor39", 1, 1, 0x5678u, mfg39, 2u, 1, -12);

    modulate_ble_packet(re, im, n_samp, rate, 2402.0 - center, 0.0, 37u, pdu37, l37, 100.0, 0.5f, -1, 0);
    modulate_ble_packet(re, im, n_samp, rate, 2426.0 - center, 0.0, 38u, pdu38, l38, 150.0, 0.25f, -1, 0);
    modulate_ble_packet(re, im, n_samp, rate, 2480.0 - center, 0.0, 39u, pdu39, l39, 200.0, 1.0f, -1, 0);

    wc_ble_ctx_t *ctx = wc_ble_create(rate);
    assert(ctx != NULL);

    pkt_log_t log = {0};
    size_t n = wc_ble_process_cf32(ctx, re, im, n_samp, 1000000ULL, center, -80.0f, collect_cb, &log);
    assert(n == 3u && log.count == 3u);

    /* Ch 37 */
    assert(log.pkts[0].channel == 37u && log.pkts[0].channel_mhz == 2402u);
    assert(log.pkts[0].pdu_type == WC_BLE_PDU_ADV_IND && log.pkts[0].tx_add == 0u);
    assert(memcmp(log.pkts[0].adva, mac37, 6u) == 0);
    assert(log.pkts[0].has_name && log.pkts[0].name_complete && strcmp(log.pkts[0].name, "Beacon37") == 0);
    assert(log.pkts[0].has_company_id && log.pkts[0].company_id == 0x1234u && log.pkts[0].mfg_len == 2u);
    assert(log.pkts[0].has_tx_power && log.pkts[0].tx_power_dbm == -4);
    assert(fabsf(log.pkts[0].pwr_dbfs - (-6.02f)) < 0.8f);
    assert(log.pkts[0].ts_us >= 1000098ULL && log.pkts[0].ts_us <= 1000102ULL);

    /* Ch 38 */
    assert(log.pkts[1].channel == 38u && log.pkts[1].channel_mhz == 2426u);
    assert(log.pkts[1].pdu_type == WC_BLE_PDU_ADV_NONCONN_IND && log.pkts[1].tx_add == 1u);
    assert(memcmp(log.pkts[1].adva, mac38, 6u) == 0);
    assert(log.pkts[1].has_name && !log.pkts[1].name_complete && strcmp(log.pkts[1].name, "Node38") == 0);
    assert(!log.pkts[1].has_company_id);
    assert(log.pkts[1].has_tx_power && log.pkts[1].tx_power_dbm == 2);
    assert(fabsf(log.pkts[1].pwr_dbfs - (-12.04f)) < 0.8f);

    /* Ch 39 */
    assert(log.pkts[2].channel == 39u && log.pkts[2].channel_mhz == 2480u);
    assert(log.pkts[2].pdu_type == WC_BLE_PDU_ADV_IND && log.pkts[2].tx_add == 1u);
    assert(memcmp(log.pkts[2].adva, mac39, 6u) == 0);
    assert(log.pkts[2].has_name && strcmp(log.pkts[2].name, "Sensor39") == 0);
    assert(log.pkts[2].has_company_id && log.pkts[2].company_id == 0x5678u);
    assert(log.pkts[2].has_tx_power && log.pkts[2].tx_power_dbm == -12);
    assert(fabsf(log.pkts[2].pwr_dbfs - 0.0f) < 0.8f);
    assert(log.pkts[2].rssi_dbm == -80);

    wc_ble_destroy(ctx);
    free(re);
    free(im);
    printf("PASS: test_80m_3ch_simultaneous\n");
}

static void test_20m_and_40m_and_160m(void) {
    /* 1. Single-channel 20 Msps @ 2402 MHz (ch 37) */
    {
        const uint32_t rate = 20u;
        const size_t n_samp = rate * 700u;
        float *re = (float *)calloc(n_samp, sizeof(float));
        float *im = (float *)calloc(n_samp, sizeof(float));
        assert(re && im);
        const uint8_t mac[6] = { 0x02u, 0xAAu, 0xBBu, 0xCCu, 0xDDu, 0x01u };
        uint8_t pdu[39];
        size_t len = build_adv_pdu(pdu, WC_BLE_PDU_ADV_IND, 0u, mac, "Ch37_20M", 1, 0, 0u, NULL, 0u, 0, 0);
        modulate_ble_packet(re, im, n_samp, rate, 0.0, 0.0, 37u, pdu, len, 80.0, 0.8f, -1, 0);

        wc_ble_ctx_t *ctx = wc_ble_create(rate);
        assert(ctx);
        pkt_log_t log = {0};
        size_t n = wc_ble_process_cf32(ctx, re, im, n_samp, 0ULL, 2402u, -70.0f, collect_cb, &log);
        assert(n == 1u && log.pkts[0].channel == 37u);
        assert(strcmp(log.pkts[0].name, "Ch37_20M") == 0);
        wc_ble_destroy(ctx);
        free(re);
        free(im);
    }

    /* 2. Dual-channel 40 Msps @ 2412 MHz (ch 37 @ -10 MHz, ch 38 @ +14 MHz) */
    {
        const uint32_t rate = 40u;
        const uint16_t center = 2412u;
        const size_t n_samp = rate * 800u;
        float *re = (float *)calloc(n_samp, sizeof(float));
        float *im = (float *)calloc(n_samp, sizeof(float));
        assert(re && im);
        const uint8_t m37[6] = { 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x37u };
        const uint8_t m38[6] = { 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x38u };
        uint8_t p37[39], p38[39];
        size_t l37 = build_adv_pdu(p37, WC_BLE_PDU_ADV_IND, 0u, m37, "Dual37", 1, 0, 0u, NULL, 0u, 0, 0);
        size_t l38 = build_adv_pdu(p38, WC_BLE_PDU_ADV_NONCONN_IND, 1u, m38, "Dual38", 1, 0, 0u, NULL, 0u, 0, 0);
        modulate_ble_packet(re, im, n_samp, rate, 2402.0 - center, 0.0, 37u, p37, l37, 60.0, 0.7f, -1, 0);
        modulate_ble_packet(re, im, n_samp, rate, 2426.0 - center, 0.0, 38u, p38, l38, 120.0, 0.7f, -1, 0);

        wc_ble_ctx_t *ctx = wc_ble_create(rate);
        assert(ctx);
        pkt_log_t log = {0};
        size_t n = wc_ble_process_cf32(ctx, re, im, n_samp, 0ULL, center, -70.0f, collect_cb, &log);
        assert(n == 2u);
        assert(log.pkts[0].channel == 37u && strcmp(log.pkts[0].name, "Dual37") == 0);
        assert(log.pkts[1].channel == 38u && strcmp(log.pkts[1].name, "Dual38") == 0);
        wc_ble_destroy(ctx);
        free(re);
        free(im);
    }

    /* 3. Wideband 160 Msps @ 2442 MHz (ch 37 + 38 + 39) */
    {
        const uint32_t rate = 160u;
        const uint16_t center = 2442u;
        const size_t n_samp = rate * 700u;
        float *re = (float *)calloc(n_samp, sizeof(float));
        float *im = (float *)calloc(n_samp, sizeof(float));
        assert(re && im);
        const uint8_t m[6] = { 0xDEu, 0xADu, 0xBEu, 0xEFu, 0x01u, 0x60u };
        uint8_t p[39];
        size_t l = build_adv_pdu(p, WC_BLE_PDU_ADV_IND, 1u, m, "Wide160", 1, 1, 0xBEEFu, NULL, 0u, 1, -5);
        modulate_ble_packet(re, im, n_samp, rate, 2402.0 - center, 0.0, 37u, p, l, 90.0, 0.6f, -1, 0);
        modulate_ble_packet(re, im, n_samp, rate, 2426.0 - center, 0.0, 38u, p, l, 90.0, 0.6f, -1, 0);
        modulate_ble_packet(re, im, n_samp, rate, 2480.0 - center, 0.0, 39u, p, l, 90.0, 0.6f, -1, 0);

        wc_ble_ctx_t *ctx = wc_ble_create(rate);
        assert(ctx);
        pkt_log_t log = {0};
        size_t n = wc_ble_process_cf32(ctx, re, im, n_samp, 0ULL, center, -88.0f, collect_cb, &log);
        assert(n == 3u);
        assert(log.pkts[0].channel == 37u && log.pkts[1].channel == 38u && log.pkts[2].channel == 39u);
        wc_ble_destroy(ctx);
        free(re);
        free(im);
    }

    printf("PASS: test_20m_and_40m_and_160m\n");
}

static void test_dense14_roundtrip_and_invert_q(void) {
    const uint32_t rate = 40u;
    const uint16_t center = 2412u;
    const size_t n_samp = rate * 700u;
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    uint32_t *words = (uint32_t *)calloc(n_samp, sizeof(uint32_t));
    assert(re && im && words);

    const uint8_t mac[6] = { 0x02u, 0xCAu, 0xFEu, 0xBAu, 0xBEu, 0x14u };
    uint8_t pdu[39];
    size_t len = build_adv_pdu(pdu, WC_BLE_PDU_ADV_IND, 1u, mac, "Dense14", 1, 1, 0x004Cu, NULL, 0u, 1, -8);

    modulate_ble_packet(re, im, n_samp, rate, 2402.0 - center, 0.0, 37u, pdu, len, 100.0, 1000.0f, -1, 0);
    modulate_ble_packet(re, im, n_samp, rate, 2426.0 - center, 0.0, 38u, pdu, len, 140.0, 1000.0f, -1, 0);

    const float mean_i = 123.0f;
    const float mean_q = -87.0f;

    /* Pack DenseRaw14 with normal Q */
    for (size_t k = 0; k < n_samp; k++) {
        int32_t iv = (int32_t)llround((double)(re[k] + mean_i));
        int32_t qv = (int32_t)llround((double)(im[k] + mean_q));
        words[k] = (((uint32_t)iv & 0x3FFFu) << 16) | ((uint32_t)qv & 0x3FFFu);
    }

    wc_ble_ctx_t *ctx = wc_ble_create(rate);
    assert(ctx);
    pkt_log_t log = {0};
    size_t n = wc_ble_process_dense14(ctx, words, n_samp, mean_i, mean_q, 0,
                                      5000ULL, center, -88.0f, collect_cb, &log);
    assert(n == 2u);
    assert(log.pkts[0].channel == 37u && log.pkts[1].channel == 38u);
    assert(log.pkts[0].company_id == 0x004Cu && strcmp(log.pkts[0].name, "Dense14") == 0);

    /* Now pack DenseRaw14 with hardware-inverted Q (qv = -im + mean_q) */
    for (size_t k = 0; k < n_samp; k++) {
        int32_t iv = (int32_t)llround((double)(re[k] + mean_i));
        int32_t qv = (int32_t)llround((double)(-im[k] + mean_q));
        words[k] = (((uint32_t)iv & 0x3FFFu) << 16) | ((uint32_t)qv & 0x3FFFu);
    }

    /* Without invert_q=1, spectrally inverted signal must NOT decode */
    pkt_log_t log_bad = {0};
    size_t n_bad = wc_ble_process_dense14(ctx, words, n_samp, mean_i, mean_q, 0,
                                          5000ULL, center, -88.0f, collect_cb, &log_bad);
    assert(n_bad == 0u);

    /* With invert_q=1, both channels must decode cleanly */
    pkt_log_t log_inv = {0};
    size_t n_inv = wc_ble_process_dense14(ctx, words, n_samp, mean_i, mean_q, 1,
                                          5000ULL, center, -88.0f, collect_cb, &log_inv);
    assert(n_inv == 2u);
    assert(log_inv.pkts[0].channel == 37u && log_inv.pkts[1].channel == 38u);
    assert(memcmp(log_inv.pkts[0].adva, mac, 6u) == 0);

    wc_ble_destroy(ctx);
    free(re);
    free(im);
    free(words);
    printf("PASS: test_dense14_roundtrip_and_invert_q\n");
}

static void test_awgn_and_cfo_tolerance(void) {
    const uint32_t rate = 80u;
    const uint16_t center = 2442u;
    const size_t n_samp = rate * 1000u;
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    assert(re && im);

    const uint8_t mac[6] = { 0x02u, 0x77u, 0x88u, 0x99u, 0xAAu, 0xBBu };
    uint8_t pdu[39];
    size_t len = build_adv_pdu(pdu, WC_BLE_PDU_ADV_IND, 1u, mac,
                               "CfoAwgnNode", 1, 1, 0x0059u, NULL, 0u, 1, -6);

    /* +/-40 kHz CFO across the 3 channels */
    modulate_ble_packet(re, im, n_samp, rate, 2402.0 - center, +40000.0, 37u, pdu, len, 80.0, 1.0f, -1, 0);
    modulate_ble_packet(re, im, n_samp, rate, 2426.0 - center, -40000.0, 38u, pdu, len, 120.0, 1.0f, -1, 0);
    modulate_ble_packet(re, im, n_samp, rate, 2480.0 - center, +40000.0, 39u, pdu, len, 160.0, 1.0f, -1, 0);

    /* Add wideband AWGN across 80 MHz:
     * With signal amplitude = 1.0 (pwr = 1.0) and wideband sigma = 1.414 (total noise pwr = 4.0 across 80 MHz):
     * In 1 MHz BLE bandwidth, noise power is 4.0 / 80 = 0.05 -> in-band SNR = 1.0 / 0.05 = 20 (~13 dB)! */
    add_awgn(re, im, n_samp, 1.414f);

    wc_ble_ctx_t *ctx = wc_ble_create(rate);
    assert(ctx);
    pkt_log_t log = {0};
    size_t n = wc_ble_process_cf32(ctx, re, im, n_samp, 0ULL, center, -80.0f, collect_cb, &log);
    assert(n == 3u);
    for (size_t i = 0; i < 3u; i++) {
        assert(strcmp(log.pkts[i].name, "CfoAwgnNode") == 0);
        assert(log.pkts[i].company_id == 0x0059u);
        assert(log.pkts[i].tx_power_dbm == -6);
    }

    /* Also verify +/-60 kHz CFO at 20 Msps with AWGN */
    memset(re, 0, n_samp * sizeof(float));
    memset(im, 0, n_samp * sizeof(float));
    size_t n20 = 20u * 700u;
    modulate_ble_packet(re, im, n20, 20u, 0.0, -60000.0, 37u, pdu, len, 100.0, 1.0f, -1, 0);
    add_awgn(re, im, n20, 0.6f);
    wc_ble_ctx_t *ctx20 = wc_ble_create(20u);
    assert(ctx20);
    pkt_log_t log20 = {0};
    size_t n_60k = wc_ble_process_cf32(ctx20, re, im, n20, 0ULL, 2402u, -80.0f, collect_cb, &log20);
    assert(n_60k == 1u && strcmp(log20.pkts[0].name, "CfoAwgnNode") == 0);

    wc_ble_destroy(ctx20);
    wc_ble_destroy(ctx);
    free(re);
    free(im);
    printf("PASS: test_awgn_and_cfo_tolerance\n");
}

static void test_crc_corruption_rejection(void) {
    const uint32_t rate = 20u;
    const size_t n_samp = rate * 700u;
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    assert(re && im);

    const uint8_t mac[6] = { 0x02u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u };
    uint8_t pdu[39];
    size_t len = build_adv_pdu(pdu, WC_BLE_PDU_ADV_IND, 0u, mac, "CorruptMe", 1, 0, 0u, NULL, 0u, 0, 0);

    wc_ble_ctx_t *ctx = wc_ble_create(rate);
    assert(ctx);

    /* Corrupt 1 bit in header, AdvA, payload, and CRC bytes across 4 runs */
    int corrupt_bytes[4] = { 0, 4, (int)len - 1, (int)len + 1 };
    for (int c = 0; c < 4; c++) {
        memset(re, 0, n_samp * sizeof(float));
        memset(im, 0, n_samp * sizeof(float));
        modulate_ble_packet(re, im, n_samp, rate, 0.0, 0.0, 37u, pdu, len,
                            80.0, 1.0f, corrupt_bytes[c], 3);
        pkt_log_t log = {0};
        size_t n = wc_ble_process_cf32(ctx, re, im, n_samp, 0ULL, 2402u, -70.0f, collect_cb, &log);
        assert(n == 0u);
    }

    /* Also verify pure AWGN produces 0 false positives */
    memset(re, 0, n_samp * sizeof(float));
    memset(im, 0, n_samp * sizeof(float));
    add_awgn(re, im, n_samp, 1.0f);
    pkt_log_t log_noise = {0};
    size_t n_noise = wc_ble_process_cf32(ctx, re, im, n_samp, 0ULL, 2402u, -70.0f, collect_cb, &log_noise);
    assert(n_noise == 0u);

    wc_ble_destroy(ctx);
    free(re);
    free(im);
    printf("PASS: test_crc_corruption_rejection\n");
}

static void test_back_to_back_and_api_guards(void) {
    assert(wc_ble_create(10u) == NULL);
    assert(wc_ble_create(320u) == NULL);
    wc_ble_destroy(NULL);

    const uint32_t rate = 20u;
    const size_t n_samp = rate * 1000u;
    float *re = (float *)calloc(n_samp, sizeof(float));
    float *im = (float *)calloc(n_samp, sizeof(float));
    assert(re && im);

    const uint8_t mac[6] = { 0x02u, 0x99u, 0x88u, 0x77u, 0x66u, 0x55u };
    uint8_t pdu[39];
    size_t len = build_adv_pdu(pdu, WC_BLE_PDU_ADV_NONCONN_IND, 1u, mac, "Back2Back", 1, 0, 0u, NULL, 0u, 0, 0);

    /* Place two identical packets 350 us apart (packet duration ~224 us) */
    modulate_ble_packet(re, im, n_samp, rate, 0.0, 0.0, 37u, pdu, len, 60.0, 0.9f, -1, 0);
    modulate_ble_packet(re, im, n_samp, rate, 0.0, 0.0, 37u, pdu, len, 410.0, 0.9f, -1, 0);

    wc_ble_ctx_t *ctx = wc_ble_create(rate);
    assert(ctx);

    assert(wc_ble_process_cf32(NULL, re, im, n_samp, 0ULL, 2402u, 0.0f, collect_cb, NULL) == 0u);
    assert(wc_ble_process_cf32(ctx, re, im, 100u, 0ULL, 2402u, 0.0f, collect_cb, NULL) == 0u);
    assert(wc_ble_process_dense14(ctx, NULL, n_samp, 0.0f, 0.0f, 0, 0ULL, 2402u, 0.0f, collect_cb, NULL) == 0u);

    pkt_log_t log = {0};
    size_t n = wc_ble_process_cf32(ctx, re, im, n_samp, 1000ULL, 2402u, -60.0f, collect_cb, &log);
    assert(n == 2u);
    assert(log.pkts[1].ts_us - log.pkts[0].ts_us >= 345ULL);
    assert(log.pkts[1].ts_us - log.pkts[0].ts_us <= 355ULL);

    wc_ble_destroy(ctx);
    free(re);
    free(im);
    printf("PASS: test_back_to_back_and_api_guards\n");
}

int main(void) {
    test_crc_and_whitening();
    test_80m_3ch_simultaneous();
    test_20m_and_40m_and_160m();
    test_dense14_roundtrip_and_invert_q();
    test_awgn_and_cfo_tolerance();
    test_crc_corruption_rejection();
    test_back_to_back_and_api_guards();
    printf("ALL BLE DEMOD TESTS PASSED\n");
    return 0;
}
