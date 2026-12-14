/* SPDX-License-Identifier: MIT
 * Cross-decoder parity test: synthesizes a deterministic IEEE 802.11a/g Beacon
 * IQ buffer (BSSID 02:00:00:00:00:01, SSID "KIT-TEST-BEACON", ch 36 / 5180 MHz
 * inside an 80 Msps capture centered at 5210 MHz) and verifies that BOTH:
 *   1. wc_ofdm_demod (sensors/mt7925/wc_ofdm_demod.c)
 *   2. wideband_ofdm_core (sensors/mt7921/wideband_ofdm_core.h, used by wideband_ofdm_rx)
 * decode the exact same quantized 14-bit IQ waveform to the identical MPDU,
 * SSID, BSSID, and channel with zero false decodes on neighboring subchannels.
 */
#include "wc_mux_v2.h"
#include "wc_ofdm_demod.h"
#include "wideband_ofdm_core.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const uint8_t kExpectedMac[6] = { 0x02u, 0x00u, 0x00u, 0x00u, 0x00u, 0x01u };
static const char kExpectedSsid[] = "KIT-TEST-BEACON";
static const uint16_t kCenterMhz = 5210u;
static const uint16_t kExpectedChanMhz = 5180u; /* Channel 36 (-30 MHz from 5210 MHz) */
static const uint8_t kExpectedChanNum = 36u;

static void synth_conv_encode_1_2(const uint8_t *in_bits, int n_in, uint8_t *out_c) {
    int state = 0;
    for (int i = 0; i < n_in; ++i) {
        int u = (state << 1) | (in_bits[i] & 1);
        out_c[2 * i + 0] = (uint8_t)__builtin_parity((unsigned)(u & 0x6d));
        out_c[2 * i + 1] = (uint8_t)__builtin_parity((unsigned)(u & 0x4f));
        state = u & 0x3f;
    }
}

static void synth_interleave_bpsk(const uint8_t *in, uint8_t *out) {
    const int n_cbps = 48;
    for (int k = 0; k < n_cbps; ++k) {
        int i = (n_cbps / 16) * (k % 16) + (k / 16);
        out[i] = in[k];
    }
}

static size_t build_test_beacon_mpdu(uint8_t *buf, size_t cap) {
    assert(cap >= 128u);
    size_t n = 0;
    /* Frame Control: Management / Beacon (0x0080) */
    buf[n++] = 0x80u; buf[n++] = 0x00u;
    buf[n++] = 0x00u; buf[n++] = 0x00u; /* Duration */
    /* DA = broadcast */
    for (int i = 0; i < 6; ++i) buf[n++] = 0xffu;
    /* SA = locally administered test MAC 02:00:00:00:00:01 */
    memcpy(buf + n, kExpectedMac, 6u); n += 6u;
    /* BSSID = 02:00:00:00:00:01 */
    memcpy(buf + n, kExpectedMac, 6u); n += 6u;
    /* Sequence control */
    buf[n++] = 0x10u; buf[n++] = 0x00u;
    /* Fixed params: 8B timestamp + 2B beacon interval (100 TU) + 2B capability */
    memset(buf + n, 0, 8u); n += 8u;
    buf[n++] = 0x64u; buf[n++] = 0x00u;
    buf[n++] = 0x01u; buf[n++] = 0x04u;
    /* Tag 0: SSID = "KIT-TEST-BEACON" */
    size_t slen = strlen(kExpectedSsid);
    buf[n++] = 0x00u;
    buf[n++] = (uint8_t)slen;
    memcpy(buf + n, kExpectedSsid, slen); n += slen;
    /* Tag 1: Supported Rates (6, 9, 12, 18, 24, 36, 48, 54 Mbps) */
    buf[n++] = 0x01u; buf[n++] = 0x08u;
    buf[n++] = 0x8cu; buf[n++] = 0x12u; buf[n++] = 0x98u; buf[n++] = 0x24u;
    buf[n++] = 0xb0u; buf[n++] = 0x48u; buf[n++] = 0x60u; buf[n++] = 0x6cu;
    /* Tag 3: DS Parameter Set (channel 36) */
    buf[n++] = 0x03u; buf[n++] = 0x01u; buf[n++] = kExpectedChanNum;

    /* IEEE 802.11 FCS CRC-32: verify both implementations agree */
    uint32_t crc_a = wc_ofdm_crc32(buf, n);
    uint32_t crc_b = crc32_ieee(buf, n);
    assert(crc_a == crc_b);
    buf[n++] = (uint8_t)(crc_a & 0xffu);
    buf[n++] = (uint8_t)((crc_a >> 8) & 0xffu);
    buf[n++] = (uint8_t)((crc_a >> 16) & 0xffu);
    buf[n++] = (uint8_t)((crc_a >> 24) & 0xffu);
    return n;
}

static size_t synth_6mbps_20m(const uint8_t *mpdu, size_t mlen, cpx_t **out_pkt) {
    /* 6 Mbps: BPSK, R=1/2, N_DBPS=24, N_CBPS=48, r4=0x0b */
    const uint8_t r4 = 0x0bu;
    const int n_dbps = 24;
    const int n_cbps = 48;
    int n_dbits = 16 + (int)mlen * 8 + 6;
    int n_syms = (n_dbits + n_dbps - 1) / n_dbps;
    int n_total_bits = n_syms * n_dbps;

    uint8_t *raw_bits = (uint8_t *)calloc((size_t)n_total_bits, 1u);
    uint8_t *scr_bits = (uint8_t *)calloc((size_t)n_total_bits, 1u);
    uint8_t *conv_bits = (uint8_t *)calloc((size_t)(2 * n_total_bits), 1u);
    assert(raw_bits && scr_bits && conv_bits);

    for (size_t b = 0; b < mlen; ++b) {
        for (int k = 0; k < 8; ++k) {
            raw_bits[16u + b * 8u + (size_t)k] = (uint8_t)((mpdu[b] >> k) & 1u);
        }
    }
    uint8_t sc = 0x5du;
    for (int i = 0; i < n_total_bits; ++i) {
        uint8_t fb = (uint8_t)(((sc >> 6) ^ (sc >> 3)) & 1u);
        sc = (uint8_t)(((sc << 1) | fb) & 0x7fu);
        scr_bits[i] = raw_bits[i] ^ fb;
    }
    for (int i = 16 + (int)mlen * 8; i < 16 + (int)mlen * 8 + 6; ++i) {
        scr_bits[i] = 0u;
    }
    synth_conv_encode_1_2(scr_bits, n_total_bits, conv_bits);

    size_t pkt_len = (size_t)(320 + (1 + n_syms) * 80);
    cpx_t *pkt = (cpx_t *)calloc(pkt_len, sizeof(cpx_t));
    assert(pkt != NULL);

    /* L-STF (160 samples) */
    cpx_t stf_freq[64], stf_t[64];
    memset(stf_freq, 0, sizeof(stf_freq));
    static const int stf_sc[12] = { -24,-20,-16,-12,-8,-4,4,8,12,16,20,24 };
    static const float stf_val[12] = { 1,-1,1,-1,-1,1,-1,-1,1,1,1,1 };
    float stf_scale = sqrtf(13.0f / 6.0f);
    for (int i = 0; i < 12; ++i) {
        int b = (stf_sc[i] + 64) & 63;
        stf_freq[b].re = stf_val[i] * stf_scale;
        stf_freq[b].im = stf_val[i] * stf_scale;
    }
    fft64(stf_freq, stf_t, true);
    for (int i = 0; i < 160; ++i) pkt[i] = stf_t[i & 63];

    /* L-LTF (32 CP + 64 + 64) */
    for (int i = 0; i < 32; ++i) pkt[160 + i] = g_ltf_time[32 + i];
    for (int i = 0; i < 64; ++i) pkt[192 + i] = g_ltf_time[i];
    for (int i = 0; i < 64; ++i) pkt[256 + i] = g_ltf_time[i];

    /* L-SIG (80 samples) */
    uint8_t lsig[24], lsig_c[48], lsig_i[48];
    memset(lsig, 0, sizeof(lsig));
    for (int i = 0; i < 4; ++i) lsig[i] = (uint8_t)((r4 >> i) & 1u);
    for (int i = 0; i < 12; ++i) lsig[5 + i] = (uint8_t)((mlen >> i) & 1u);
    uint8_t par = 0u;
    for (int i = 0; i < 17; ++i) par ^= lsig[i];
    lsig[17] = par;
    synth_conv_encode_1_2(lsig, 24, lsig_c);
    synth_interleave_bpsk(lsig_c, lsig_i);

    cpx_t fd[64], td[64];
    memset(fd, 0, sizeof(fd));
    for (int i = 0; i < 48; ++i) fd[g_data_bins[i]].re = lsig_i[i] ? 1.0f : -1.0f;
    for (int pi = 0; pi < 4; ++pi) {
        fd[(g_pilot_sc[pi] + 64) & 63].re = g_pilot_base[pi] * g_pilot_pol[0];
    }
    fft64(fd, td, true);
    for (int i = 0; i < 16; ++i) pkt[320 + i] = td[48 + i];
    for (int i = 0; i < 64; ++i) pkt[336 + i] = td[i];

    /* DATA symbols */
    for (int s = 0; s < n_syms; ++s) {
        uint8_t ilv[48];
        synth_interleave_bpsk(conv_bits + s * n_cbps, ilv);
        memset(fd, 0, sizeof(fd));
        for (int i = 0; i < 48; ++i) fd[g_data_bins[i]].re = ilv[i] ? 1.0f : -1.0f;
        float pol = g_pilot_pol[(s + 1) % 127];
        for (int pi = 0; pi < 4; ++pi) {
            fd[(g_pilot_sc[pi] + 64) & 63].re = g_pilot_base[pi] * pol;
        }
        fft64(fd, td, true);
        size_t base = 320u + (size_t)(1 + s) * 80u;
        for (int i = 0; i < 16; ++i) pkt[base + (size_t)i] = td[48 + i];
        for (int i = 0; i < 64; ++i) pkt[base + 16u + (size_t)i] = td[i];
    }

    free(raw_bits);
    free(scr_bits);
    free(conv_bits);
    *out_pkt = pkt;
    return pkt_len;
}

typedef struct {
    int count;
    uint16_t channel_mhz;
    uint8_t rate_500kbps;
    uint16_t mpdu_len;
    uint8_t mpdu[WC_OFDM_MAX_MPDU];
} decoded_capture_t;

static void on_mt7925_frame(const wc_ofdm_frame_t *f, void *user) {
    decoded_capture_t *cap = (decoded_capture_t *)user;
    if (cap->count == 0) {
        cap->channel_mhz = f->channel_mhz;
        cap->rate_500kbps = f->rate_500kbps;
        cap->mpdu_len = f->mpdu_len;
        memcpy(cap->mpdu, f->mpdu, f->mpdu_len);
    }
    cap->count++;
}

static void verify_beacon_fields(const char *decoder_name,
                                 const decoded_capture_t *cap,
                                 const uint8_t *expected_mpdu,
                                 size_t expected_len) {
    assert(cap->count == 1);
    assert(cap->channel_mhz == kExpectedChanMhz);
    assert(cap->rate_500kbps == 12u); /* 6 Mbps */
    assert(cap->mpdu_len == expected_len);
    assert(memcmp(cap->mpdu, expected_mpdu, expected_len) == 0);

    /* Parse SA, BSSID, SSID IE, and DS Parameter Set IE directly from decoded MPDU */
    assert(cap->mpdu[0] == 0x80u && cap->mpdu[1] == 0x00u);
    assert(memcmp(cap->mpdu + 10, kExpectedMac, 6u) == 0);
    assert(memcmp(cap->mpdu + 16, kExpectedMac, 6u) == 0);

    size_t pos = 36u; /* 24B MAC hdr + 12B fixed beacon body */
    int found_ssid = 0;
    int found_ds = 0;
    char ssid_buf[33];
    memset(ssid_buf, 0, sizeof(ssid_buf));
    uint8_t ds_chan = 0u;

    while (pos + 2u <= (size_t)cap->mpdu_len - 4u) {
        uint8_t tag = cap->mpdu[pos];
        uint8_t len = cap->mpdu[pos + 1u];
        assert(pos + 2u + len <= (size_t)cap->mpdu_len - 4u);
        if (tag == 0x00u && len <= 32u) {
            memcpy(ssid_buf, cap->mpdu + pos + 2u, len);
            ssid_buf[len] = '\0';
            found_ssid = 1;
        } else if (tag == 0x03u && len == 1u) {
            ds_chan = cap->mpdu[pos + 2u];
            found_ds = 1;
        }
        pos += 2u + len;
    }
    assert(found_ssid && strcmp(ssid_buf, kExpectedSsid) == 0);
    assert(found_ds && ds_chan == kExpectedChanNum);

    printf("  [%s] OK: ch=%u (%u MHz) rate=%.1f Mbps BSSID=%02x:%02x:%02x:%02x:%02x:%02x SSID=\"%s\" (%u B)\n",
           decoder_name, ds_chan, cap->channel_mhz, cap->rate_500kbps * 0.5f,
           cap->mpdu[16], cap->mpdu[17], cap->mpdu[18],
           cap->mpdu[19], cap->mpdu[20], cap->mpdu[21],
           ssid_buf, cap->mpdu_len);
}

int main(void) {
    wifi_tables_init();
    viterbi_init();

    uint8_t expected_mpdu[128];
    size_t expected_len = build_test_beacon_mpdu(expected_mpdu, sizeof(expected_mpdu));

    cpx_t *pkt20 = NULL;
    size_t pkt20_len = synth_6mbps_20m(expected_mpdu, expected_len, &pkt20);

    /* Upsample 4x (20 -> 80 Msps) and mix to -30 MHz (5180 MHz inside 5210 MHz LO) */
    const size_t n_80 = 40000u; /* 0.5 ms @ 80 Msps */
    cpx_t *comp = (cpx_t *)calloc(n_80, sizeof(cpx_t));
    assert(comp != NULL);

    const size_t start80 = 4000u;
    const double df = -30.0 / 80.0;
    for (size_t i = 0; i < pkt20_len * 4u && start80 + i < n_80; ++i) {
        cpx_t val = { 0.0f, 0.0f };
        int center = (int)(i / 4u);
        int phase = (int)(i & 3u);
        for (int k = -4; k <= 4; ++k) {
            int idx20 = center + k;
            if (idx20 < 0 || (size_t)idx20 >= pkt20_len) continue;
            double x = (double)phase * 0.25 - (double)k;
            double sc = (fabs(x) < 1e-9) ? 1.0 : sin(M_PI * x) / (M_PI * x);
            double w = 0.54 + 0.46 * cos(M_PI * x / 4.5);
            float coeff = (float)(sc * w);
            val.re += pkt20[idx20].re * coeff;
            val.im += pkt20[idx20].im * coeff;
        }
        double ang = 2.0 * M_PI * df * (double)(start80 + i);
        cpx_t rot = { (float)cos(ang), (float)sin(ang) };
        cpx_t sh = cmul(val, rot);
        comp[start80 + i].re = sh.re * 0.45f;
        comp[start80 + i].im = sh.im * 0.45f;
    }
    free(pkt20);

    /* Deterministic light AWGN + 14-bit quantization shared identically by both decoders */
    int16_t *sc16 = (int16_t *)malloc(n_80 * 2u * sizeof(int16_t));
    uint32_t *dense14 = (uint32_t *)malloc(n_80 * sizeof(uint32_t));
    assert(sc16 && dense14);

    uint32_t rng = 0x12345678u;
    for (size_t i = 0; i < n_80; ++i) {
        rng = rng * 1664525u + 1013904223u;
        float ni = ((float)(int32_t)(rng >> 16) / 32768.0f - 1.0f) * 3.0f;
        rng = rng * 1664525u + 1013904223u;
        float nq = ((float)(int32_t)(rng >> 16) / 32768.0f - 1.0f) * 3.0f;

        int32_t iv = (int32_t)lrintf(comp[i].re * 8192.0f + ni);
        int32_t qv = (int32_t)lrintf(comp[i].im * 8192.0f + nq);
        if (iv > 8191) iv = 8191;
        if (iv < -8192) iv = -8192;
        if (qv > 8191) qv = 8191;
        if (qv < -8192) qv = -8192;

        sc16[2u * i] = (int16_t)iv;
        sc16[2u * i + 1u] = (int16_t)qv;
        dense14[i] = (((uint32_t)iv & 0x3fffu) << 16) | ((uint32_t)qv & 0x3fffu);
    }
    free(comp);

    /* 1. Decode with sensors/mt7925 wc_ofdm_demod (DenseRaw14 input) */
    decoded_capture_t cap_mt7925;
    memset(&cap_mt7925, 0, sizeof(cap_mt7925));
    wc_ofdm_ctx_t *demod = wc_ofdm_create(80u);
    assert(demod != NULL);
    size_t n_mt7925 = wc_ofdm_process_dense14(
        demod, dense14, n_80, 0.0f, 0.0f, 0,
        1000000ULL, kCenterMhz, -90.0f, on_mt7925_frame, &cap_mt7925);
    wc_ofdm_destroy(demod);
    assert(n_mt7925 == 1u);

    /* 2. Decode with sensors/mt7921 wideband_ofdm_core (Sc16 input -> WC-Mux Type 1 stream) */
    FILE *mux_fp = tmpfile();
    assert(mux_fp != NULL);
    pcap_writer_t pw;
    memset(&pw, 0, sizeof(pw));
    pcap_enable_mux(&pw, mux_fp, false);

    cpx_t *ch[4] = { NULL, NULL, NULL, NULL };
    size_t clen = 0u;
    channelize_iq(sc16, n_80, 4, ch, &clen);
    const uint16_t freqs[4] = { 5180u, 5200u, 5220u, 5240u };
    uint32_t total_mt7921 = 0u;
    for (int c = 0; c < 4; ++c) {
        chan_stats_t st;
        memset(&st, 0, sizeof(st));
        decode_20mhz_channel(ch[c], clen, freqs[c], &pw, &st, false);
        total_mt7921 += st.crc_ok;
        free(ch[c]);
    }
    assert(total_mt7921 == 1u);
    pcap_flush(&pw);

    /* Read back WC-Mux Type 1 record emitted by wideband_ofdm_core and validate framing */
    assert(fseek(mux_fp, 0, SEEK_END) == 0);
    long mux_size = ftell(mux_fp);
    assert(mux_size > (long)(WC_MUX_HDR_LEN + WC_MUX_FRAME_META_LEN + 16u));
    rewind(mux_fp);
    uint8_t *mux_buf = (uint8_t *)malloc((size_t)mux_size);
    assert(mux_buf != NULL);
    assert(fread(mux_buf, 1u, (size_t)mux_size, mux_fp) == (size_t)mux_size);
    fclose(mux_fp);
    pcap_close(&pw);

    wc_mux_record_info_t rinfo;
    char err[128];
    assert(wc_mux_validate_record(mux_buf, (size_t)mux_size, 1, &rinfo, err, sizeof(err)) == WC_MUX_OK);
    assert(rinfo.type == WC_MUX_TYPE_FRAME && rinfo.total_len == (size_t)mux_size);

    decoded_capture_t cap_mt7921;
    memset(&cap_mt7921, 0, sizeof(cap_mt7921));
    cap_mt7921.count = 1;
    cap_mt7921.channel_mhz = wc_mux_get_u16_le(mux_buf + WC_MUX_HDR_LEN + 8u);
    const uint8_t *rt = mux_buf + WC_MUX_HDR_LEN + WC_MUX_FRAME_META_LEN;
    uint16_t rt_len = wc_mux_get_u16_le(rt + 2u);
    assert(rt_len == 16u);
    cap_mt7921.rate_500kbps = rt[9];
    cap_mt7921.mpdu_len = (uint16_t)(rinfo.payload_len - WC_MUX_FRAME_META_LEN - rt_len);
    memcpy(cap_mt7921.mpdu, rt + rt_len, cap_mt7921.mpdu_len);

    free(mux_buf);
    free(sc16);
    free(dense14);

    puts("Cross-decoder synthetic IEEE 802.11a/g beacon parity check:");
    verify_beacon_fields("mt7925/wc_ofdm_demod", &cap_mt7925, expected_mpdu, expected_len);
    verify_beacon_fields("mt7921/wideband_ofdm_rx", &cap_mt7921, expected_mpdu, expected_len);
    assert(cap_mt7925.mpdu_len == cap_mt7921.mpdu_len);
    assert(memcmp(cap_mt7925.mpdu, cap_mt7921.mpdu, cap_mt7925.mpdu_len) == 0);
    puts("CROSS_DECODER_PARITY_PASSED");
    return 0;
}
