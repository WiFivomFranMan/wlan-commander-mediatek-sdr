/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 WLAN Commander Authors
 *
 * Unit tests for MT7921AU BirriaSDR RF upgrades:
 *  1. LPF gain codes 0..13 clamping and 2.4 / 5 GHz calibrated gain tables (59 / 53 dB)
 *  2. Channel-filtered mode 0x14 register setup, 1.25 MHz offset math, and 20 MSps
 *     32-point offset rotator + 27-tap halfband decimation (CW + blocker rejection)
 *  3. Two-chain coherent sample de-interleaving (bs_decode_iq_dual / bs_decode_iq_lane)
 *     and Linux usbfs transfer-depth calculation (bs_usb_depth_limit)
 */
#include "birriasdr.h"
#include "internal.h"
#include "usb_stream.h"
#include "chips/mt7921.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define CHECK(cond)                                                               \
    do {                                                                          \
        if (!(cond)) {                                                            \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            return 1;                                                             \
        }                                                                         \
    } while (0)

/* ---------------- Mock Register I/O for Mode 0x14 Verification ---------------- */
struct mock_reg_io {
    uint32_t ad440;
    uint32_t ad448;
    uint32_t b8;
    bool wrote_ad440;
    bool wrote_ad448;
};

static int mock_read32(void *ctx, enum bs_space space, uint32_t addr, uint32_t *val)
{
    struct mock_reg_io *m = (struct mock_reg_io *)ctx;
    (void)space;
    if (addr == MT_MAILBOX + 76u) {
        *val = 0u;
    } else if (addr == 0x7c004000u) {
        *val = 0u;
    } else if (addr == 0x7c004010u || addr == 0x7c004050u) {
        *val = 0u;
    } else if (addr == 0x7c004018u || addr == 0x7c004058u) {
        *val = 0x79728a10u; /* MT7972 analog ID */
    } else if (addr == 0x800210b8u) {
        *val = m->b8;
    } else if (addr == 0x830ad440u) {
        *val = m->ad440;
    } else if (addr == 0x830ad448u) {
        *val = m->ad448;
    } else {
        *val = 0u;
    }
    return 0;
}

static int mock_write32(void *ctx, enum bs_space space, uint32_t addr, uint32_t val)
{
    struct mock_reg_io *m = (struct mock_reg_io *)ctx;
    (void)space;
    if (addr == 0x800210b8u) {
        m->b8 = val;
    } else if (addr == 0x830ad440u) {
        m->ad440 = val;
        m->wrote_ad440 = true;
    } else if (addr == 0x830ad448u) {
        m->ad448 = val;
        m->wrote_ad448 = true;
    }
    return 0;
}

/* ---------------- Test 1: LPF 0..13 Gain Clamping & Mapping ---------------- */
static int test_lpf_gain_codes_and_tables(void)
{
    birriasdr_dev_t dev;
    memset(&dev, 0, sizeof(dev));
    atomic_init(&dev.run_state, BS_IDLE);
    atomic_init(&dev.frequency, UINT64_C(2442000000));
    CHECK(pthread_mutex_init(&dev.control_mutex, NULL) == 0);
    dev.backend = &bs_mt7921_backend;
    dev.rate = 40000000u;

    struct birriasdr_gain_table t2g, t5g;
    CHECK(birriasdr_get_gain_table(&dev, &t2g) == 0);
    CHECK(t2g.lna_count == 6 && t2g.lpf_count == 14 && t2g.digital_count == 13);
    CHECK(t2g.lpf[8] == 40 && t2g.lpf[9] == 60 && t2g.lpf[10] == 80);
    CHECK(t2g.lpf[11] == 100 && t2g.lpf[12] == 120 && t2g.lpf[13] == 170);
    CHECK(t2g.lna[5] + t2g.lpf[13] + t2g.digital[12] == 590); /* 59.0 dB */

    CHECK(birriasdr_set_tuner_gain_mode(&dev, 1) == 0);
    for (uint8_t lpf = 0; lpf <= 13; ++lpf) {
        struct birriasdr_gain g = {5, lpf, 0};
        CHECK(birriasdr_set_gain_codes(&dev, &g) == 0);
        struct birriasdr_gain got = {0};
        int manual = 0;
        CHECK(birriasdr_get_gain_codes(&dev, &got, &manual) == 0);
        CHECK(manual == 1 && got.lpf == lpf);
    }
    struct birriasdr_gain bad14 = {5, 14, 0};
    struct birriasdr_gain bad15 = {5, 15, 0};
    CHECK(birriasdr_set_gain_codes(&dev, &bad14) == BIRRIASDR_ERROR_INVALID);
    CHECK(birriasdr_set_gain_codes(&dev, &bad15) == BIRRIASDR_ERROR_INVALID);

    struct birriasdr_gain mapped = {0};
    CHECK(birriasdr_tuner_gain_codes(&dev, 590, &mapped) == 0);
    CHECK(mapped.lna == 5 && mapped.lpf == 13 && mapped.digital == 12);
    CHECK(birriasdr_tuner_gain_codes(&dev, 470, &mapped) == 0);
    CHECK(mapped.lna == 5 && mapped.lpf == 13 && mapped.digital == 0);

    CHECK(birriasdr_set_center_freq(&dev, UINT64_C(5785000000)) == 0);
    CHECK(birriasdr_get_gain_table(&dev, &t5g) == 0);
    CHECK(t5g.lna[5] + t5g.lpf[13] + t5g.digital[12] == 530); /* 53.0 dB */
    CHECK(birriasdr_tuner_gain_codes(&dev, 530, &mapped) == 0);
    CHECK(mapped.lna == 5 && mapped.lpf == 13 && mapped.digital == 12);

    CHECK(pthread_mutex_destroy(&dev.control_mutex) == 0);
    printf("PASS test_lpf_gain_codes_and_tables (2.4G max=59dB, 5G max=53dB, lpf=0..13)\n");
    return 0;
}

/* ---------------- Test 2: Mode 0x14 + 1.25 MHz Turn + 27-Tap Halfband ---------------- */
static const int16_t kTurnCos[32] = {
    32767, 32137, 30273, 27245, 23170, 18204, 12539, 6393,
    0, -6393, -12539, -18204, -23170, -27245, -30273, -32137,
    -32767, -32137, -30273, -27245, -23170, -18204, -12539, -6393,
    0, 6393, 12539, 18204, 23170, 27245, 30273, 32137
};
static const int16_t kTurnSin[32] = {
    0, 6393, 12539, 18204, 23170, 27245, 30273, 32137,
    32767, 32137, 30273, 27245, 23170, 18204, 12539, 6393,
    0, -6393, -12539, -18204, -23170, -27245, -30273, -32137,
    -32767, -32137, -30273, -27245, -23170, -18204, -12539, -6393
};

static int test_channel_filter_0x14_and_halfband(void)
{
    birriasdr_dev_t dev;
    struct mock_reg_io io;
    memset(&dev, 0, sizeof(dev));
    memset(&io, 0, sizeof(io));
    atomic_init(&dev.run_state, BS_IDLE);
    atomic_init(&dev.frequency, UINT64_C(5180000000));
    atomic_init(&dev.lane, 0u);
    CHECK(pthread_mutex_init(&dev.control_mutex, NULL) == 0);

    dev.backend = &bs_mt7921_backend;
    dev.channel_filter = true;
    dev.host_burst = 3;
    dev.rate = 20000000u;
    dev.io = (struct bs_io){&io, mock_read32, mock_write32};

    CHECK(birriasdr_get_channel_filter_active(&dev) == 1);
    CHECK(bs_lanes(&dev));
    CHECK(bs_native_rate(&dev) == 40000000u);
    CHECK(bs_filter_offset(&dev) == 1250000u);
    CHECK(bs_host_halvings(&dev) == 1u);
    CHECK(birriasdr_get_full_scale(&dev) == 32768u);
    CHECK(mt_tap_nibble(&dev, 0) == 0u && mt_tap_nibble(&dev, 1) == 0u);

    CHECK(mt_configure_capture(&dev) == 0);
    CHECK(io.wrote_ad440 && (io.ad440 & 0xffu) == 0x14u);
    CHECK(io.wrote_ad448 && (io.ad448 & 0x0fffffffu) == 0x010c1000u);
    CHECK((io.b8 & 0x20000u) == 0u); /* packer disabled for dense 2-chain format */

    /* Offset tuning math: 2.4 GHz and 5/6 GHz plans at freq + 1.25 MHz */
    struct mt_2g_tuning plan2g, plan5g;
    CHECK(mt_plan_2g(UINT64_C(2437000000) + 1250000u, MT_RF_FRACTION_BITS, &plan2g) == 0);
    double nom2g = (double)plan2g.nominal_hz_num / (double)plan2g.nominal_hz_den;
    CHECK(fabs(nom2g - 2438250000.0) < 50.0);

    CHECK(mt_plan_5g(UINT64_C(5180000000) + 1250000u, MT_RF_FRACTION_BITS, &plan5g) == 0);
    double nom5g = (double)plan5g.nominal_hz_num / (double)plan5g.nominal_hz_den;
    CHECK(fabs(nom5g - 5181250000.0) < 50.0);

    /* Synthetic 40 MSps baseband:
     *   - Desired signal at f_req sits at -1.25 MHz (-1/32 * 40 MSps) in HW baseband
     *   - Out-of-band blocker at +12.75 MHz in HW baseband (+14.0 MHz after +1.25 MHz turn,
     *     which is 0.35 * 40 MSps in the 27-tap halfband stopband and folds to -6.0 MHz at 20 MSps)
     */
    enum { N40 = 65536, PKT = 1024 };
    int16_t *in40 = (int16_t *)malloc((size_t)N40 * 2u * sizeof(int16_t));
    int16_t *out20 = (int16_t *)malloc((size_t)(N40 / 2) * 2u * sizeof(int16_t));
    CHECK(in40 && out20);

    const double amp_sig = 1000.0;
    const double amp_blk = 4000.0;
    for (int n = 0; n < N40; ++n) {
        double ang_s = -2.0 * M_PI * (1.0 / 32.0) * (double)n;
        double ang_b = +2.0 * M_PI * (0.35 - 1.0 / 32.0) * (double)n;
        double re = amp_sig * cos(ang_s) + amp_blk * cos(ang_b);
        double im = amp_sig * sin(ang_s) + amp_blk * sin(ang_b);
        in40[2 * n] = (int16_t)llround(re);
        in40[2 * n + 1] = (int16_t)llround(im);
    }

    /* Apply exact 32-point +1.25 MHz rotator (step = 1 at 40 MSps) */
    for (int n = 0; n < N40; ++n) {
        int ph = n & 31;
        int32_t i = in40[2 * n];
        int32_t q = in40[2 * n + 1];
        int32_t c = kTurnCos[ph];
        int32_t s = kTurnSin[ph];
        in40[2 * n] = (int16_t)((i * c - q * s + 16384) >> 15);
        in40[2 * n + 1] = (int16_t)((i * s + q * c + 16384) >> 15);
    }

    struct bs_decimator dec;
    bs_decimator_reset(&dec, 1u, true);
    size_t produced = 0;
    for (int at = 0; at < N40; at += PKT) {
        produced += bs_decimate(&dec, in40 + 2 * at, PKT, out20 + 2 * produced);
    }
    CHECK(produced == N40 / 2);

    /* Measure DFT amplitude at DC (desired tone, 4x full-scale gain) and -0.30*Fs_20 (aliased blocker).
     * Use M = 16000 settled samples starting at index 4000 so -0.30 * 16000 = -4800 is an exact integer bin.
     */
    const int eval_start = 4000;
    const int eval_len = 16000;
    double dc_re = 0.0, dc_im = 0.0;
    double blk_re = 0.0, blk_im = 0.0;
    for (int k = 0; k < eval_len; ++k) {
        double x = (double)out20[2 * (eval_start + k)];
        double y = (double)out20[2 * (eval_start + k) + 1];
        dc_re += x;
        dc_im += y;
        double ang = +2.0 * M_PI * 0.30 * (double)k; /* probe -0.30*Fs_20 */
        double cs = cos(ang), sn = sin(ang);
        blk_re += x * cs - y * sn;
        blk_im += x * sn + y * cs;
    }
    double sig_out_amp = hypot(dc_re, dc_im) / (double)eval_len;
    double blk_out_amp = hypot(blk_re, blk_im) / (double)eval_len;
    double blk_rej_db = 20.0 * log10((4.0 * amp_blk) / (blk_out_amp > 1e-6 ? blk_out_amp : 1e-6));

    CHECK(fabs(sig_out_amp - 4.0 * amp_sig) < 4.0 * amp_sig * 0.01);
    CHECK(blk_rej_db >= 50.0);

    free(in40);
    free(out20);
    CHECK(pthread_mutex_destroy(&dev.control_mutex) == 0);
    printf("PASS test_channel_filter_0x14_and_halfband (sig=%.1f/4000.0, blocker_rej=%.1f dB >= 50 dB)\n",
           sig_out_amp, blk_rej_db);
    return 0;
}

/* ---------------- Test 3: 2-Chain De-interleaving & usbfs Limit ---------------- */
static void put_qi_raw14(uint8_t *dst4, int16_t i_val, int16_t q_val)
{
    uint32_t w = (((uint32_t)i_val & 0x3fffu) << 16) | ((uint32_t)q_val & 0x3fffu);
    bs_put_le32(dst4, w);
}

static int test_dual_chain_and_usbfs_limit(void)
{
    /* Full 8192-byte payload (2048 32-bit words -> 1024 samples per chain) */
    uint8_t raw[BS_PAYLOAD_BYTES];
    int16_t ch0[BS_PACKET_SAMPLES]; /* 1024 complex pairs = 2048 int16 */
    int16_t ch1[BS_PACKET_SAMPLES];
    int16_t lane0[BS_PACKET_SAMPLES], lane1[BS_PACKET_SAMPLES];

    for (size_t n = 0; n < BS_PACKET_SAMPLES; n += 4) {
        size_t s = n / 2; /* sample index in each chain (0..1022 step 2) */
        int16_t i0a = (int16_t)((int)(s % 16384) - 8192);
        int16_t q0a = (int16_t)(8191 - (int)(s % 16384));
        int16_t i0b = (int16_t)((int)((s + 1) % 8000) - 4000);
        int16_t q0b = (int16_t)(-(int)((s + 1) % 4000));

        int16_t i1a = (int16_t)(100 + (int)(s % 2000));
        int16_t q1a = (int16_t)(-200 - (int)(s % 2000));
        int16_t i1b = (s == 0) ? -8192 : (int16_t)((int)(s % 500));
        int16_t q1b = (s == 0) ? 8191 : (int16_t)(-(int)(s % 500));

        put_qi_raw14(raw + (n + 0) * 4, i0a, q0a);
        put_qi_raw14(raw + (n + 1) * 4, i1a, q1a);
        put_qi_raw14(raw + (n + 2) * 4, i0b, q0b);
        put_qi_raw14(raw + (n + 3) * 4, i1b, q1b);
    }

    CHECK(bs_decode_iq_dual(raw, ch0, ch1, BS_PACKET_SAMPLES) == 0);
    CHECK(bs_decode_iq_lane(raw, lane0, BS_PACKET_SAMPLES, 0) == 0);
    CHECK(bs_decode_iq_lane(raw, lane1, BS_PACKET_SAMPLES, 1) == 0);
    CHECK(memcmp(ch0, lane0, sizeof(ch0)) == 0);
    CHECK(memcmp(ch1, lane1, sizeof(ch1)) == 0);

    CHECK(ch0[0] == -8192 && ch0[1] == 8191);
    CHECK(ch1[0] == 100 && ch1[1] == -200);
    CHECK(ch1[2] == -8192 && ch1[3] == 8191);

    /* Reserved bit corruption in Chain 1 must fail both dual and lane-0 decode */
    raw[7] |= 0x40u;
    CHECK(bs_decode_iq_dual(raw, ch0, ch1, BS_PACKET_SAMPLES) == BIRRIASDR_ERROR_PROTOCOL);
    CHECK(bs_decode_iq_lane(raw, lane0, BS_PACKET_SAMPLES, 0) == BIRRIASDR_ERROR_PROTOCOL);

    /* USB 128-byte aligned frame + 128 KiB aggregate sizing + usbfs memory depth limits */
    CHECK(BS_HEADER_BYTES == 128u);
    CHECK(BS_USB_BYTES == 139264u);
    CHECK(bs_usb_depth_limit(0u) == UINT_MAX);
    CHECK(bs_usb_depth_limit(16u) == 119u);
    CHECK(bs_usb_depth_limit(32u) == 239u);
    CHECK(bs_usb_depth_limit(64u) == 478u);

    printf("PASS test_dual_chain_and_usbfs_limit (1024*2ch verified, usbfs 16MiB->119 transfers)\n");
    return 0;
}

int main(void)
{
    if (test_lpf_gain_codes_and_tables()) return 1;
    if (test_channel_filter_0x14_and_halfband()) return 1;
    if (test_dual_chain_and_usbfs_limit()) return 1;
    printf("ALL MT7921 RF UPGRADE TESTS PASSED\n");
    return 0;
}
