/* SPDX-License-Identifier: MIT
 * Unit tests for WC-Mux v1/v2 wire framing (Types 1..7) and normative v2 refusal vectors.
 */
#include "wc_mux_v2.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void test_type1_frame(void) {
    uint8_t buf[WC_MUX_HDR_LEN + WC_MUX_FRAME_META_LEN + 32];
    size_t hlen = wc_mux_build_frame_hdr(buf, 0x0102030405060708ULL, 5180u, 32u);
    assert(hlen == 17u);
    memset(buf + hlen, 0x80, 32u);

    assert(buf[0] == 'W' && buf[1] == 'C' && buf[2] == WC_MUX_TYPE_FRAME);
    assert(wc_mux_get_u32_le(buf + 3) == 42u);
    assert(wc_mux_get_u64_le(buf + 7) == 0x0102030405060708ULL);
    assert(wc_mux_get_u16_le(buf + 15) == 5180u);

    wc_mux_record_info_t info;
    char err[128];
    assert(wc_mux_validate_record(buf, sizeof(buf), 1, &info, err, sizeof(err)) == WC_MUX_OK);
    assert(info.type == WC_MUX_TYPE_FRAME && info.payload_len == 42u && info.total_len == 49u);

    /* Refusal: TYPE_FRAME payload_len < 10 */
    uint8_t bad[WC_MUX_HDR_LEN + 9];
    wc_mux_write_hdr(bad, WC_MUX_TYPE_FRAME, 9u);
    assert(wc_mux_validate_record(bad, sizeof(bad), 1, NULL, err, sizeof(err)) == WC_MUX_ERR_BAD_PAYLOAD_LEN);
}

static void test_type2_fft(void) {
    const uint16_t nfft = 1024u;
    size_t total = WC_MUX_HDR_LEN + WC_MUX_FFT_META_LEN + (size_t)nfft * 4u;
    uint8_t *buf = (uint8_t *)calloc(1, total);
    assert(buf != NULL);

    size_t hlen = wc_mux_build_fft_hdr(buf, 123456789ULL, 5250u, 160u, nfft);
    assert(hlen == 21u);
    wc_mux_put_u16_le(buf + 21, (uint16_t)(int16_t)-950);

    wc_mux_record_info_t info;
    char err[128];
    assert(wc_mux_validate_record(buf, total, 1, &info, err, sizeof(err)) == WC_MUX_OK);
    assert(info.type == WC_MUX_TYPE_FFT && info.payload_len == 14u + 1024u * 4u);

    /* Refusal: nfft == 0 and nfft > 4096 */
    wc_mux_put_u16_le(buf + 19, 0u);
    assert(wc_mux_validate_record(buf, total, 1, NULL, err, sizeof(err)) == WC_MUX_ERR_BAD_FFT_POINTS);
    wc_mux_put_u16_le(buf + 19, 4097u);
    assert(wc_mux_validate_record(buf, total, 1, NULL, err, sizeof(err)) == WC_MUX_ERR_BAD_FFT_POINTS);

    /* Refusal: mismatched payload_len */
    wc_mux_put_u16_le(buf + 19, 512u);
    assert(wc_mux_validate_record(buf, total, 1, NULL, err, sizeof(err)) == WC_MUX_ERR_BAD_PAYLOAD_LEN);

    free(buf);
}

static void test_type3_stats(void) {
    uint8_t buf[WC_MUX_HDR_LEN + WC_MUX_STATS_LEN];
    size_t n = wc_mux_build_stats(buf, 987654u);
    assert(n == 27u);
    assert(buf[0] == 'W' && buf[1] == 'C' && buf[2] == WC_MUX_TYPE_STATS);
    assert(wc_mux_get_u32_le(buf + 3) == 20u);
    assert(wc_mux_get_u32_le(buf + 23) == 987654u);

    wc_mux_record_info_t info;
    char err[128];
    assert(wc_mux_validate_record(buf, sizeof(buf), 1, &info, err, sizeof(err)) == WC_MUX_OK);
    assert(info.type == WC_MUX_TYPE_STATS && info.total_len == 27u);

    /* Refusal: TYPE_STATS payload_len < 20 */
    uint8_t bad[WC_MUX_HDR_LEN + 19];
    wc_mux_write_hdr(bad, WC_MUX_TYPE_STATS, 19u);
    assert(wc_mux_validate_record(bad, sizeof(bad), 1, NULL, err, sizeof(err)) == WC_MUX_ERR_BAD_PAYLOAD_LEN);
}

static void test_type4_iq(void) {
    /* Test all 4 IqFormats: Sc16(1), Pack28(2), DenseRaw14(3), Sc8(4) */
    const uint32_t samples = 10u;
    const uint32_t expected[5] = { 0u, 40u, 56u, 40u, 20u };
    char err[128];

    for (uint8_t fmt = 1u; fmt <= 4u; ++fmt) {
        size_t total = WC_MUX_HDR_LEN + WC_MUX_IQ_META_LEN + expected[fmt];
        uint8_t *buf = (uint8_t *)calloc(1, total);
        assert(buf != NULL);
        size_t hlen = wc_mux_build_iq_hdr(
            buf, 55555ULL, 5180u, 40u, 7u, fmt,
            (uint8_t)(WC_MUX_IQ_FLAG_HOP_START | WC_MUX_IQ_FLAG_SQUELCHED_BURST),
            0, samples);
        assert(hlen == 31u);
        wc_mux_record_info_t info;
        assert(wc_mux_validate_record(buf, total, 1, &info, err, sizeof(err)) == WC_MUX_OK);
        assert(info.type == WC_MUX_TYPE_IQ && info.payload_len == 24u + expected[fmt]);

        /* Refusal: reserved flag bit set in strict v2 mode */
        buf[24] |= 0x08u;
        assert(wc_mux_validate_record(buf, total, 1, NULL, err, sizeof(err)) == WC_MUX_ERR_BAD_IQ_FLAGS);
        assert(wc_mux_validate_record(buf, total, 0, NULL, err, sizeof(err)) == WC_MUX_OK);
        free(buf);
    }

    /* Refusal: invalid IqFormat (0 or 5) */
    uint8_t bad_fmt[WC_MUX_HDR_LEN + WC_MUX_IQ_META_LEN];
    memset(bad_fmt, 0, sizeof(bad_fmt));
    wc_mux_write_hdr(bad_fmt, WC_MUX_TYPE_IQ, WC_MUX_IQ_META_LEN);
    bad_fmt[23] = 5u;
    assert(wc_mux_validate_record(bad_fmt, sizeof(bad_fmt), 1, NULL, err, sizeof(err)) == WC_MUX_ERR_BAD_IQ_FORMAT);
}

static void test_type5_hello(void) {
    static const uint16_t rates[] = { 20u, 40u, 80u, 160u };
    static const uint8_t fmts[] = { WC_MUX_IQ_FMT_DENSE_RAW14 };
    static const char *const bands[] = { "2.4", "5", "6" };

    wc_mux_hello_t h;
    memset(&h, 0, sizeof(h));
    h.session_token = "WLC_MT7925_SDR_SESSION_V1";
    h.chip_id = "0x7925";
    h.capability_id = "mt7925e-pcie-gen2";
    h.transport = "pcie-gen2";
    h.supported_rates_msps = rates;
    h.num_rates = 4u;
    h.usable_span_mhz = 160u;
    h.supported_iq_formats = fmts;
    h.num_iq_formats = 1u;
    h.bands_ghz = bands;
    h.num_bands = 3u;
    h.gain_control = "firmware_agc";
    h.calibration_status = "uncalibrated";

    uint8_t buf[1024];
    size_t n = wc_mux_build_hello(buf, sizeof(buf), &h);
    assert(n > WC_MUX_HDR_LEN);
    assert(buf[0] == 'W' && buf[1] == 'C' && buf[2] == WC_MUX_TYPE_HELLO);
    assert(wc_mux_get_u32_le(buf + 3) == (uint32_t)(n - WC_MUX_HDR_LEN));

    const char *json = (const char *)(buf + WC_MUX_HDR_LEN);
    assert(strstr(json, "\"protocol\":\"wc-mux\"") != NULL);
    assert(strstr(json, "\"version\":2") != NULL);
    assert(strstr(json, "\"session_token\":\"WLC_MT7925_SDR_SESSION_V1\"") != NULL);
    assert(strstr(json, "\"chip_id\":\"0x7925\"") != NULL);
    assert(strstr(json, "\"capability_id\":\"mt7925e-pcie-gen2\"") != NULL);
    assert(strstr(json, "\"transport\":\"pcie-gen2\"") != NULL);
    assert(strstr(json, "\"supported_rates_msps\":[20,40,80,160]") != NULL);
    assert(strstr(json, "\"usable_span_mhz\":160") != NULL);
    assert(strstr(json, "\"supported_iq_formats\":[3]") != NULL);
    assert(strstr(json, "\"bands_ghz\":[\"2.4\",\"5\",\"6\"]") != NULL);
    assert(strstr(json, "\"gain_control\":\"firmware_agc\"") != NULL);
    assert(strstr(json, "\"calibration_status\":\"uncalibrated\"") != NULL);

    wc_mux_record_info_t info;
    char err[128];
    assert(wc_mux_validate_record(buf, n, 1, &info, err, sizeof(err)) == WC_MUX_OK);
    assert(info.type == WC_MUX_TYPE_HELLO && info.total_len == n);

    /* Refusal: wrong protocol */
    const char *bad_proto = "{\"protocol\":\"other\",\"version\":2}";
    uint8_t rbuf[128];
    wc_mux_write_hdr(rbuf, WC_MUX_TYPE_HELLO, (uint32_t)strlen(bad_proto));
    memcpy(rbuf + WC_MUX_HDR_LEN, bad_proto, strlen(bad_proto));
    assert(wc_mux_validate_record(rbuf, WC_MUX_HDR_LEN + strlen(bad_proto), 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_BAD_HELLO_PROTOCOL);

    /* Refusal: unsupported version */
    const char *bad_ver = "{\"protocol\":\"wc-mux\",\"version\":99}";
    wc_mux_write_hdr(rbuf, WC_MUX_TYPE_HELLO, (uint32_t)strlen(bad_ver));
    memcpy(rbuf + WC_MUX_HDR_LEN, bad_ver, strlen(bad_ver));
    assert(wc_mux_validate_record(rbuf, WC_MUX_HDR_LEN + strlen(bad_ver), 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_UNSUPPORTED_VERSION);
}

static void test_type6_hop_meta(void) {
    wc_mux_hop_meta_t m;
    memset(&m, 0, sizeof(m));
    m.hop_seq = 42u;
    m.hop_ts_us = 1234567890ULL;
    m.sample_ts_us = 1234568100ULL;
    m.center_mhz = 5180u;
    m.sample_rate_msps = 40u;
    m.usable_span_mhz = 40u;
    m.dc_notch_bins = 7u;
    m.nfft = 1024u;
    m.agc_enabled = 0;
    m.gain_held = 1;
    m.lna_idx = 1;
    m.lpf_idx = 4;
    m.digital_gain = 0;
    m.restore_mismatch = 0u;
    m.level_unit = "dbfs";
    m.calibration_id = NULL;

    uint8_t buf[1024];
    size_t n = wc_mux_build_hop_meta(buf, sizeof(buf), &m);
    assert(n > WC_MUX_HDR_LEN);
    assert(buf[0] == 'W' && buf[1] == 'C' && buf[2] == WC_MUX_TYPE_HOP_META);

    const char *json = (const char *)(buf + WC_MUX_HDR_LEN);
    assert(strstr(json, "\"hop_seq\":42") != NULL);
    assert(strstr(json, "\"center_mhz\":5180") != NULL);
    assert(strstr(json, "\"held\":true") != NULL);
    assert(strstr(json, "\"level_unit\":\"dbfs\"") != NULL);
    assert(strstr(json, "\"calibration_id\":null") != NULL);

    wc_mux_record_info_t info;
    char err[128];
    assert(wc_mux_validate_record(buf, n, 1, &info, err, sizeof(err)) == WC_MUX_OK);
    assert(info.type == WC_MUX_TYPE_HOP_META && info.total_len == n);

    /* Refusal: dbm_cal without calibration_id must be rejected by builder AND validator */
    m.level_unit = "dbm_cal";
    m.calibration_id = NULL;
    assert(wc_mux_build_hop_meta(buf, sizeof(buf), &m) == 0u);

    const char *bad_cal = "{\"hop_seq\":1,\"level_unit\":\"dbm_cal\",\"calibration_id\":null}";
    uint8_t rbuf[128];
    wc_mux_write_hdr(rbuf, WC_MUX_TYPE_HOP_META, (uint32_t)strlen(bad_cal));
    memcpy(rbuf + WC_MUX_HDR_LEN, bad_cal, strlen(bad_cal));
    assert(wc_mux_validate_record(rbuf, WC_MUX_HDR_LEN + strlen(bad_cal), 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_BAD_HOP_META);

    /* Allowed when calibration_id is present */
    m.calibration_id = "mt7925u-5g-measured-2026";
    n = wc_mux_build_hop_meta(buf, sizeof(buf), &m);
    assert(n > WC_MUX_HDR_LEN);
    assert(wc_mux_validate_record(buf, n, 1, NULL, err, sizeof(err)) == WC_MUX_OK);
}

static void test_type7_event(void) {
    const char *events[] = {
        "{\"kind\":\"ble\",\"ts_us\":123456,\"ch\":37,\"mhz\":2402,\"pdu\":0,\"addr\":\"02:11:22:33:44:55\",\"random\":true,\"rssi_dbm\":-62,\"name\":\"Tag\",\"mfg_id\":76}",
        "{\"kind\":\"zigbee\",\"ts_us\":987654,\"ch\":15,\"mhz\":2425,\"type\":1,\"seq\":42,\"dst_pan\":4660,\"src_addr\":\"aabb\",\"dst_addr\":\"0001020304050607\",\"len\":25,\"rssi_dbm\":-71}",
        "{\"kind\":\"csi\",\"ts_us\":555000,\"mhz\":5250,\"chains\":2,\"snr_db\":24.50,\"k_db\":12.25,\"rms_ns\":35.50,\"los\":true,\"aoa_deg\":-15.50,\"aoa_conf\":0.9250}"
    };
    uint8_t buf[512];
    char err[128];
    wc_mux_record_info_t info;

    for (size_t i = 0; i < sizeof(events) / sizeof(events[0]); ++i) {
        size_t jlen = strlen(events[i]);
        size_t n = wc_mux_build_event(buf, sizeof(buf), events[i], jlen);
        assert(n == WC_MUX_HDR_LEN + jlen);
        assert(buf[0] == 'W' && buf[1] == 'C' && buf[2] == WC_MUX_TYPE_EVENT);
        assert(wc_mux_get_u32_le(buf + 3) == (uint32_t)jlen);
        assert(memcmp(buf + WC_MUX_HDR_LEN, events[i], jlen) == 0);
        assert(wc_mux_validate_record(buf, n, 1, &info, err, sizeof(err)) == WC_MUX_OK);
        assert(info.type == WC_MUX_TYPE_EVENT && info.payload_len == (uint32_t)jlen && info.total_len == n);
    }

    /* Refusal: trailing newline in builder and validator */
    const char *with_nl = "{\"kind\":\"ble\"}\n";
    assert(wc_mux_build_event(buf, sizeof(buf), with_nl, strlen(with_nl)) == 0u);
    wc_mux_write_hdr(buf, WC_MUX_TYPE_EVENT, (uint32_t)strlen(with_nl));
    memcpy(buf + WC_MUX_HDR_LEN, with_nl, strlen(with_nl));
    assert(wc_mux_validate_record(buf, WC_MUX_HDR_LEN + strlen(with_nl), 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_BAD_EVENT);

    /* Refusal: embedded newline */
    const char *embedded_nl = "{\"kind\":\"ble\"\n}";
    assert(wc_mux_build_event(buf, sizeof(buf), embedded_nl, strlen(embedded_nl)) == 0u);
    wc_mux_write_hdr(buf, WC_MUX_TYPE_EVENT, (uint32_t)strlen(embedded_nl));
    memcpy(buf + WC_MUX_HDR_LEN, embedded_nl, strlen(embedded_nl));
    assert(wc_mux_validate_record(buf, WC_MUX_HDR_LEN + strlen(embedded_nl), 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_BAD_EVENT);

    /* Refusal: empty or non-JSON-object payload */
    wc_mux_write_hdr(buf, WC_MUX_TYPE_EVENT, 0u);
    assert(wc_mux_validate_record(buf, WC_MUX_HDR_LEN, 1, NULL, err, sizeof(err)) == WC_MUX_ERR_BAD_EVENT);

    const char *not_obj = "[1,2,3]";
    wc_mux_write_hdr(buf, WC_MUX_TYPE_EVENT, (uint32_t)strlen(not_obj));
    memcpy(buf + WC_MUX_HDR_LEN, not_obj, strlen(not_obj));
    assert(wc_mux_validate_record(buf, WC_MUX_HDR_LEN + strlen(not_obj), 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_BAD_EVENT);
}

static void test_framing_refusals(void) {
    char err[128];
    uint8_t buf[32];

    /* Unknown types 0, 8, 99, 255 MUST be refused explicitly */
    const uint8_t bad_types[] = { 0u, 8u, 99u, 255u };
    for (size_t i = 0; i < sizeof(bad_types); ++i) {
        wc_mux_write_hdr(buf, bad_types[i], 0u);
        assert(wc_mux_validate_record(buf, WC_MUX_HDR_LEN, 1, NULL, err, sizeof(err))
               == WC_MUX_ERR_UNKNOWN_TYPE);
        assert(strlen(err) > 0u);
    }

    /* Bad magic */
    memset(buf, 0, sizeof(buf));
    buf[0] = 'X'; buf[1] = 'Y'; buf[2] = WC_MUX_TYPE_STATS;
    assert(wc_mux_validate_record(buf, sizeof(buf), 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_BAD_MAGIC);

    /* Oversized non-IQ payload (> 256 KiB) */
    wc_mux_write_hdr(buf, WC_MUX_TYPE_HELLO, WC_MUX_MAX_PAYLOAD + 1u);
    assert(wc_mux_validate_record(buf, WC_MUX_HDR_LEN, 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_PAYLOAD_TOO_LARGE);

    /* Oversized IQ payload (> 16 MiB) */
    wc_mux_write_hdr(buf, WC_MUX_TYPE_IQ, WC_MUX_MAX_IQ_PAYLOAD + 1u);
    assert(wc_mux_validate_record(buf, WC_MUX_HDR_LEN, 1, NULL, err, sizeof(err))
           == WC_MUX_ERR_PAYLOAD_TOO_LARGE);
}

int main(void) {
    test_type1_frame();
    test_type2_fft();
    test_type3_stats();
    test_type4_iq();
    test_type5_hello();
    test_type6_hop_meta();
    test_type7_event();
    test_framing_refusals();
    puts("WC-mux v2 wire framing + refusal tests PASSED (Types 1..7 + all refusal vectors)");
    return 0;
}
