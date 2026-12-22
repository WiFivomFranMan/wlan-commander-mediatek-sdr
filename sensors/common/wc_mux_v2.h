/* SPDX-License-Identifier: MIT
 * WC-Mux v1/v2 binary wire framing, Type 5 (TYPE_HELLO) / Type 6 (TYPE_HOP_META)
 * JSON serializers, and normative v2 validator matching spec/wc-mux.md.
 */
#ifndef WC_MUX_V2_H
#define WC_MUX_V2_H

#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define WC_MUX_MAGIC_0 0x57u /* 'W' */
#define WC_MUX_MAGIC_1 0x43u /* 'C' */
#define WC_MUX_HDR_LEN 7u
#define WC_MUX_VERSION_V2 2u

#define WC_MUX_TYPE_FRAME    1u
#define WC_MUX_TYPE_FFT      2u
#define WC_MUX_TYPE_STATS    3u
#define WC_MUX_TYPE_IQ       4u
#define WC_MUX_TYPE_HELLO    5u
#define WC_MUX_TYPE_HOP_META 6u
#define WC_MUX_TYPE_EVENT    7u

#define WC_MUX_MAX_PAYLOAD    262144u   /* 256 KiB for non-IQ records */
#define WC_MUX_MAX_IQ_PAYLOAD 16777216u /* 16 MiB for TYPE_IQ */
#define WC_MUX_MAX_FFT_POINTS 4096u

#define WC_MUX_IQ_FMT_SC16        1u
#define WC_MUX_IQ_FMT_PACK28      2u
#define WC_MUX_IQ_FMT_DENSE_RAW14 3u
#define WC_MUX_IQ_FMT_SC8         4u

#define WC_MUX_IQ_FLAG_HOP_START       0x01u
#define WC_MUX_IQ_FLAG_SQUELCHED_BURST 0x02u
#define WC_MUX_IQ_FLAG_LEVELS_DBM_CAL  0x04u
#define WC_MUX_IQ_FLAG_RESERVED_MASK   0xF8u

#define WC_MUX_FRAME_META_LEN 10u
#define WC_MUX_FFT_META_LEN   14u
#define WC_MUX_STATS_LEN      20u
#define WC_MUX_IQ_META_LEN    24u

typedef enum {
    WC_MUX_OK = 0,
    WC_MUX_ERR_TRUNCATED = -1,
    WC_MUX_ERR_BAD_MAGIC = -2,
    WC_MUX_ERR_UNKNOWN_TYPE = -3,
    WC_MUX_ERR_PAYLOAD_TOO_LARGE = -4,
    WC_MUX_ERR_BAD_PAYLOAD_LEN = -5,
    WC_MUX_ERR_BAD_FFT_POINTS = -6,
    WC_MUX_ERR_BAD_IQ_FORMAT = -7,
    WC_MUX_ERR_BAD_IQ_FLAGS = -8,
    WC_MUX_ERR_BAD_HELLO_PROTOCOL = -9,
    WC_MUX_ERR_UNSUPPORTED_VERSION = -10,
    WC_MUX_ERR_BAD_HOP_META = -11,
    WC_MUX_ERR_BAD_EVENT = -12
} wc_mux_status_t;

typedef struct {
    const char *session_token;
    const char *chip_id;
    const char *capability_id;
    const char *transport;
    const char *firmware_sha256; /* optional; omitted if NULL or empty */
    const uint16_t *supported_rates_msps;
    size_t num_rates;
    uint16_t usable_span_mhz;
    const uint8_t *supported_iq_formats;
    size_t num_iq_formats;
    const char *const *bands_ghz;
    size_t num_bands;
    const char *gain_control;
    const char *calibration_status; /* "uncalibrated", "estimated", or "measured" */
} wc_mux_hello_t;

typedef struct {
    uint64_t hop_seq;
    uint64_t hop_ts_us;
    uint64_t sample_ts_us;
    uint16_t center_mhz;
    uint16_t sample_rate_msps;
    uint16_t usable_span_mhz;
    uint16_t dc_notch_bins;
    uint16_t nfft;
    int agc_enabled;
    int gain_held;
    int32_t lna_idx;
    int32_t lpf_idx;
    int32_t digital_gain;
    uint32_t restore_mismatch;
    const char *level_unit;     /* NULL -> "dbfs"; "dbm_cal" requires calibration_id != NULL */
    const char *calibration_id; /* NULL -> JSON null */
} wc_mux_hop_meta_t;

typedef struct {
    uint8_t type;
    uint32_t payload_len;
    size_t total_len;
} wc_mux_record_info_t;

static inline void wc_mux_put_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v & 0xffu);
    dst[1] = (uint8_t)((v >> 8) & 0xffu);
}

static inline void wc_mux_put_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xffu);
    dst[1] = (uint8_t)((v >> 8) & 0xffu);
    dst[2] = (uint8_t)((v >> 16) & 0xffu);
    dst[3] = (uint8_t)((v >> 24) & 0xffu);
}

static inline void wc_mux_put_u64_le(uint8_t *dst, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        dst[i] = (uint8_t)((v >> (8 * i)) & 0xffu);
    }
}

static inline uint16_t wc_mux_get_u16_le(const uint8_t *src) {
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

static inline uint32_t wc_mux_get_u32_le(const uint8_t *src) {
    return (uint32_t)src[0] |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static inline uint64_t wc_mux_get_u64_le(const uint8_t *src) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= ((uint64_t)src[i]) << (8 * i);
    }
    return v;
}

static inline void wc_mux_write_hdr(uint8_t out[WC_MUX_HDR_LEN], uint8_t type, uint32_t payload_len) {
    out[0] = WC_MUX_MAGIC_0;
    out[1] = WC_MUX_MAGIC_1;
    out[2] = type;
    wc_mux_put_u32_le(out + 3, payload_len);
}

static inline int wc_mux_iq_expected_bytes(uint8_t fmt, uint32_t sample_count, uint64_t *out_bytes) {
    if (!out_bytes) return -1;
    switch (fmt) {
        case WC_MUX_IQ_FMT_SC16:
        case WC_MUX_IQ_FMT_DENSE_RAW14:
            *out_bytes = (uint64_t)sample_count * 4ULL;
            return 0;
        case WC_MUX_IQ_FMT_PACK28:
            *out_bytes = (((uint64_t)sample_count + 7ULL) / 8ULL) * 28ULL;
            return 0;
        case WC_MUX_IQ_FMT_SC8:
            *out_bytes = (uint64_t)sample_count * 2ULL;
            return 0;
        default:
            return -1;
    }
}

static inline size_t wc_mux_build_frame_hdr(uint8_t out[WC_MUX_HDR_LEN + WC_MUX_FRAME_META_LEN],
                                            uint64_t ts_us, uint16_t freq_mhz, uint32_t frame_len) {
    uint32_t plen = WC_MUX_FRAME_META_LEN + frame_len;
    wc_mux_write_hdr(out, WC_MUX_TYPE_FRAME, plen);
    wc_mux_put_u64_le(out + 7, ts_us);
    wc_mux_put_u16_le(out + 15, freq_mhz);
    return WC_MUX_HDR_LEN + WC_MUX_FRAME_META_LEN;
}

static inline size_t wc_mux_build_fft_hdr(uint8_t out[WC_MUX_HDR_LEN + WC_MUX_FFT_META_LEN],
                                          uint64_t ts_us, uint16_t center_mhz,
                                          uint16_t rate_msps, uint16_t nfft) {
    if (nfft == 0u || nfft > WC_MUX_MAX_FFT_POINTS) return 0u;
    uint32_t plen = WC_MUX_FFT_META_LEN + (uint32_t)nfft * 4u;
    wc_mux_write_hdr(out, WC_MUX_TYPE_FFT, plen);
    wc_mux_put_u64_le(out + 7, ts_us);
    wc_mux_put_u16_le(out + 15, center_mhz);
    wc_mux_put_u16_le(out + 17, rate_msps);
    wc_mux_put_u16_le(out + 19, nfft);
    return WC_MUX_HDR_LEN + WC_MUX_FFT_META_LEN;
}

static inline size_t wc_mux_build_stats(uint8_t out[WC_MUX_HDR_LEN + WC_MUX_STATS_LEN],
                                        uint32_t bytes_per_sec) {
    memset(out, 0, WC_MUX_HDR_LEN + WC_MUX_STATS_LEN);
    wc_mux_write_hdr(out, WC_MUX_TYPE_STATS, WC_MUX_STATS_LEN);
    wc_mux_put_u32_le(out + WC_MUX_HDR_LEN + 16u, bytes_per_sec);
    return WC_MUX_HDR_LEN + WC_MUX_STATS_LEN;
}

static inline size_t wc_mux_build_iq_hdr(uint8_t out[WC_MUX_HDR_LEN + WC_MUX_IQ_META_LEN],
                                         uint64_t ts_us, uint16_t center_mhz,
                                         uint16_t rate_msps, uint32_t seq,
                                         uint8_t format, uint8_t flags,
                                         int16_t cal_offset_tenths_db, uint32_t sample_count) {
    uint64_t sample_bytes = 0;
    if (wc_mux_iq_expected_bytes(format, sample_count, &sample_bytes) != 0) return 0u;
    if (sample_bytes + WC_MUX_IQ_META_LEN > WC_MUX_MAX_IQ_PAYLOAD) return 0u;
    uint32_t plen = (uint32_t)(WC_MUX_IQ_META_LEN + sample_bytes);
    wc_mux_write_hdr(out, WC_MUX_TYPE_IQ, plen);
    wc_mux_put_u64_le(out + 7, ts_us);
    wc_mux_put_u16_le(out + 15, center_mhz);
    wc_mux_put_u16_le(out + 17, rate_msps);
    wc_mux_put_u32_le(out + 19, seq);
    out[23] = format;
    out[24] = flags;
    wc_mux_put_u16_le(out + 25, (uint16_t)cal_offset_tenths_db);
    wc_mux_put_u32_le(out + 27, sample_count);
    return WC_MUX_HDR_LEN + WC_MUX_IQ_META_LEN;
}

static inline int wc_mux_append_str(char *dst, size_t cap, size_t *pos, const char *s) {
    size_t n = strlen(s);
    if (*pos + n >= cap) return -1;
    memcpy(dst + *pos, s, n);
    *pos += n;
    dst[*pos] = '\0';
    return 0;
}

static inline int wc_mux_append_json_quoted(char *dst, size_t cap, size_t *pos, const char *s) {
    if (wc_mux_append_str(dst, cap, pos, "\"") != 0) return -1;
    for (const char *p = s ? s : ""; *p; ++p) {
        unsigned char ch = (unsigned char)*p;
        if (ch == '"' || ch == '\\') {
            if (*pos + 2 >= cap) return -1;
            dst[(*pos)++] = '\\';
            dst[(*pos)++] = (char)ch;
            dst[*pos] = '\0';
        } else if (ch < 0x20u) {
            int w = snprintf(dst + *pos, cap - *pos, "\\u%04x", (unsigned)ch);
            if (w < 0 || *pos + (size_t)w >= cap) return -1;
            *pos += (size_t)w;
        } else {
            if (*pos + 1 >= cap) return -1;
            dst[(*pos)++] = (char)ch;
            dst[*pos] = '\0';
        }
    }
    return wc_mux_append_str(dst, cap, pos, "\"");
}

static inline size_t wc_mux_build_hello(uint8_t *out, size_t out_cap, const wc_mux_hello_t *h) {
    if (!out || !h || out_cap <= WC_MUX_HDR_LEN + 2u) return 0u;
    if (!h->session_token || !h->chip_id || !h->capability_id || !h->transport ||
        !h->gain_control || !h->calibration_status) {
        return 0u;
    }

    char *json = (char *)(out + WC_MUX_HDR_LEN);
    size_t cap = out_cap - WC_MUX_HDR_LEN;
    size_t pos = 0;
    int w;

    if (wc_mux_append_str(json, cap, &pos, "{\"protocol\":\"wc-mux\",\"version\":2,\"session_token\":") != 0) return 0u;
    if (wc_mux_append_json_quoted(json, cap, &pos, h->session_token) != 0) return 0u;
    if (wc_mux_append_str(json, cap, &pos, ",\"chip_id\":") != 0) return 0u;
    if (wc_mux_append_json_quoted(json, cap, &pos, h->chip_id) != 0) return 0u;
    if (wc_mux_append_str(json, cap, &pos, ",\"capability_id\":") != 0) return 0u;
    if (wc_mux_append_json_quoted(json, cap, &pos, h->capability_id) != 0) return 0u;
    if (wc_mux_append_str(json, cap, &pos, ",\"transport\":") != 0) return 0u;
    if (wc_mux_append_json_quoted(json, cap, &pos, h->transport) != 0) return 0u;

    if (h->firmware_sha256 && h->firmware_sha256[0]) {
        if (wc_mux_append_str(json, cap, &pos, ",\"firmware_sha256\":") != 0) return 0u;
        if (wc_mux_append_json_quoted(json, cap, &pos, h->firmware_sha256) != 0) return 0u;
    }

    if (wc_mux_append_str(json, cap, &pos, ",\"supported_rates_msps\":[") != 0) return 0u;
    for (size_t i = 0; i < h->num_rates; ++i) {
        w = snprintf(json + pos, cap - pos, "%s%u", i ? "," : "", (unsigned)h->supported_rates_msps[i]);
        if (w < 0 || pos + (size_t)w >= cap) return 0u;
        pos += (size_t)w;
    }
    w = snprintf(json + pos, cap - pos, "],\"usable_span_mhz\":%u,\"supported_iq_formats\":[",
                 (unsigned)h->usable_span_mhz);
    if (w < 0 || pos + (size_t)w >= cap) return 0u;
    pos += (size_t)w;

    for (size_t i = 0; i < h->num_iq_formats; ++i) {
        w = snprintf(json + pos, cap - pos, "%s%u", i ? "," : "", (unsigned)h->supported_iq_formats[i]);
        if (w < 0 || pos + (size_t)w >= cap) return 0u;
        pos += (size_t)w;
    }
    if (wc_mux_append_str(json, cap, &pos, "],\"bands_ghz\":[") != 0) return 0u;
    for (size_t i = 0; i < h->num_bands; ++i) {
        if (i && wc_mux_append_str(json, cap, &pos, ",") != 0) return 0u;
        if (wc_mux_append_json_quoted(json, cap, &pos, h->bands_ghz[i]) != 0) return 0u;
    }
    if (wc_mux_append_str(json, cap, &pos, "],\"gain_control\":") != 0) return 0u;
    if (wc_mux_append_json_quoted(json, cap, &pos, h->gain_control) != 0) return 0u;
    if (wc_mux_append_str(json, cap, &pos, ",\"calibration_status\":") != 0) return 0u;
    if (wc_mux_append_json_quoted(json, cap, &pos, h->calibration_status) != 0) return 0u;
    if (wc_mux_append_str(json, cap, &pos, "}") != 0) return 0u;

    if (pos > WC_MUX_MAX_PAYLOAD) return 0u;
    wc_mux_write_hdr(out, WC_MUX_TYPE_HELLO, (uint32_t)pos);
    return WC_MUX_HDR_LEN + pos;
}

static inline size_t wc_mux_build_hop_meta(uint8_t *out, size_t out_cap, const wc_mux_hop_meta_t *m) {
    if (!out || !m || out_cap <= WC_MUX_HDR_LEN + 2u) return 0u;
    const char *unit = (m->level_unit && m->level_unit[0]) ? m->level_unit : "dbfs";
    /* Normative spec rule: dbm_cal is only permitted when calibration_id is present. */
    if (!strcmp(unit, "dbm_cal") && (!m->calibration_id || !m->calibration_id[0])) {
        return 0u;
    }

    char *json = (char *)(out + WC_MUX_HDR_LEN);
    size_t cap = out_cap - WC_MUX_HDR_LEN;
    size_t pos = 0;
    int w = snprintf(
        json, cap,
        "{\"hop_seq\":%" PRIu64 ",\"hop_ts_us\":%" PRIu64 ",\"sample_ts_us\":%" PRIu64
        ",\"center_mhz\":%u,\"sample_rate_msps\":%u,\"usable_span_mhz\":%u"
        ",\"dc_notch_bins\":%u,\"nfft\":%u,\"gain\":{\"agc_enabled\":%s,\"held\":%s"
        ",\"lna_idx\":%" PRId32 ",\"lpf_idx\":%" PRId32 ",\"digital_gain\":%" PRId32
        ",\"restore_mismatch\":%" PRIu32 "},\"level_unit\":",
        m->hop_seq, m->hop_ts_us, m->sample_ts_us,
        (unsigned)m->center_mhz, (unsigned)m->sample_rate_msps, (unsigned)m->usable_span_mhz,
        (unsigned)m->dc_notch_bins, (unsigned)m->nfft,
        m->agc_enabled ? "true" : "false", m->gain_held ? "true" : "false",
        m->lna_idx, m->lpf_idx, m->digital_gain, m->restore_mismatch);
    if (w < 0 || (size_t)w >= cap) return 0u;
    pos = (size_t)w;

    if (wc_mux_append_json_quoted(json, cap, &pos, unit) != 0) return 0u;
    if (wc_mux_append_str(json, cap, &pos, ",\"calibration_id\":") != 0) return 0u;
    if (m->calibration_id && m->calibration_id[0]) {
        if (wc_mux_append_json_quoted(json, cap, &pos, m->calibration_id) != 0) return 0u;
    } else {
        if (wc_mux_append_str(json, cap, &pos, "null") != 0) return 0u;
    }
    if (wc_mux_append_str(json, cap, &pos, "}") != 0) return 0u;

    if (pos > WC_MUX_MAX_PAYLOAD) return 0u;
    wc_mux_write_hdr(out, WC_MUX_TYPE_HOP_META, (uint32_t)pos);
    return WC_MUX_HDR_LEN + pos;
}

static inline size_t wc_mux_build_event(uint8_t *out, size_t out_cap, const char *json, size_t json_len) {
    if (!out || !json || json_len < 2u || json_len > WC_MUX_MAX_PAYLOAD) return 0u;
    if (out_cap < WC_MUX_HDR_LEN + json_len) return 0u;
    if (json[0] != '{' || json[json_len - 1u] != '}') return 0u;
    if (memchr(json, '\n', json_len) != NULL || memchr(json, '\r', json_len) != NULL) return 0u;
    wc_mux_write_hdr(out, WC_MUX_TYPE_EVENT, (uint32_t)json_len);
    memcpy(out + WC_MUX_HDR_LEN, json, json_len);
    return WC_MUX_HDR_LEN + json_len;
}

static inline void wc_mux_set_err(char *err_buf, size_t err_cap, const char *msg) {
    if (err_buf && err_cap > 0u) {
        snprintf(err_buf, err_cap, "%s", msg);
    }
}

static inline int wc_mux_mem_contains(const uint8_t *hay, size_t hay_len, const char *needle) {
    size_t nlen = strlen(needle);
    if (nlen == 0u || nlen > hay_len) return 0;
    for (size_t i = 0; i + nlen <= hay_len; ++i) {
        if (memcmp(hay + i, needle, nlen) == 0) return 1;
    }
    return 0;
}

/* Normative WC-Mux record validator covering Types 1..7 and v2 refusal rules. */
static inline wc_mux_status_t wc_mux_validate_record(const uint8_t *buf, size_t buf_len,
                                                     int strict_v2,
                                                     wc_mux_record_info_t *out,
                                                     char *err_buf, size_t err_cap) {
    if (err_buf && err_cap > 0u) err_buf[0] = '\0';
    if (!buf || buf_len < WC_MUX_HDR_LEN) {
        wc_mux_set_err(err_buf, err_cap, "truncated wc-mux header (<7 bytes)");
        return WC_MUX_ERR_TRUNCATED;
    }
    if (buf[0] != WC_MUX_MAGIC_0 || buf[1] != WC_MUX_MAGIC_1) {
        wc_mux_set_err(err_buf, err_cap, "invalid wc-mux magic (expected 'WC')");
        return WC_MUX_ERR_BAD_MAGIC;
    }
    uint8_t type = buf[2];
    uint32_t plen = wc_mux_get_u32_le(buf + 3);
    if (type < WC_MUX_TYPE_FRAME || type > WC_MUX_TYPE_EVENT) {
        if (err_buf && err_cap > 0u) {
            snprintf(err_buf, err_cap, "refused unknown wc-mux message type %u", (unsigned)type);
        }
        return WC_MUX_ERR_UNKNOWN_TYPE;
    }
    uint32_t max_len = (type == WC_MUX_TYPE_IQ) ? WC_MUX_MAX_IQ_PAYLOAD : WC_MUX_MAX_PAYLOAD;
    if (plen > max_len) {
        if (err_buf && err_cap > 0u) {
            snprintf(err_buf, err_cap, "payload_len %u exceeds limit %u for type %u",
                     (unsigned)plen, (unsigned)max_len, (unsigned)type);
        }
        return WC_MUX_ERR_PAYLOAD_TOO_LARGE;
    }
    if (buf_len < WC_MUX_HDR_LEN + (size_t)plen) {
        wc_mux_set_err(err_buf, err_cap, "truncated wc-mux payload");
        return WC_MUX_ERR_TRUNCATED;
    }

    const uint8_t *payload = buf + WC_MUX_HDR_LEN;
    switch (type) {
        case WC_MUX_TYPE_FRAME:
            if (plen < WC_MUX_FRAME_META_LEN) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_FRAME payload_len < 10");
                return WC_MUX_ERR_BAD_PAYLOAD_LEN;
            }
            break;
        case WC_MUX_TYPE_FFT: {
            if (plen < WC_MUX_FFT_META_LEN) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_FFT payload_len < 14");
                return WC_MUX_ERR_BAD_PAYLOAD_LEN;
            }
            uint16_t nfft = wc_mux_get_u16_le(payload + 12);
            if (nfft == 0u || nfft > WC_MUX_MAX_FFT_POINTS) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_FFT nfft out of range 1..4096");
                return WC_MUX_ERR_BAD_FFT_POINTS;
            }
            if (plen != WC_MUX_FFT_META_LEN + (uint32_t)nfft * 4u) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_FFT payload_len != 14 + 4*nfft");
                return WC_MUX_ERR_BAD_PAYLOAD_LEN;
            }
            break;
        }
        case WC_MUX_TYPE_STATS:
            if (plen < WC_MUX_STATS_LEN) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_STATS payload_len < 20");
                return WC_MUX_ERR_BAD_PAYLOAD_LEN;
            }
            break;
        case WC_MUX_TYPE_IQ: {
            if (plen < WC_MUX_IQ_META_LEN) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_IQ payload_len < 24");
                return WC_MUX_ERR_BAD_PAYLOAD_LEN;
            }
            uint8_t fmt = payload[16];
            uint8_t flags = payload[17];
            uint32_t scnt = wc_mux_get_u32_le(payload + 20);
            uint64_t exp_bytes = 0;
            if (wc_mux_iq_expected_bytes(fmt, scnt, &exp_bytes) != 0) {
                if (err_buf && err_cap > 0u) {
                    snprintf(err_buf, err_cap, "refused unsupported TYPE_IQ format %u", (unsigned)fmt);
                }
                return WC_MUX_ERR_BAD_IQ_FORMAT;
            }
            if (strict_v2 && (flags & WC_MUX_IQ_FLAG_RESERVED_MASK) != 0u) {
                if (err_buf && err_cap > 0u) {
                    snprintf(err_buf, err_cap, "refused non-zero reserved TYPE_IQ flags 0x%02x", (unsigned)flags);
                }
                return WC_MUX_ERR_BAD_IQ_FLAGS;
            }
            if ((uint64_t)plen != (uint64_t)WC_MUX_IQ_META_LEN + exp_bytes) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_IQ payload_len mismatch for format/sample_count");
                return WC_MUX_ERR_BAD_PAYLOAD_LEN;
            }
            break;
        }
        case WC_MUX_TYPE_HELLO:
            if (plen < 2u || payload[0] != '{' || payload[plen - 1u] != '}') {
                wc_mux_set_err(err_buf, err_cap, "TYPE_HELLO payload is not a JSON object");
                return WC_MUX_ERR_BAD_HELLO_PROTOCOL;
            }
            if (!wc_mux_mem_contains(payload, plen, "\"protocol\":\"wc-mux\"")) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_HELLO protocol mismatch (expected wc-mux)");
                return WC_MUX_ERR_BAD_HELLO_PROTOCOL;
            }
            if (!wc_mux_mem_contains(payload, plen, "\"version\":2")) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_HELLO unsupported version (expected 2)");
                return WC_MUX_ERR_UNSUPPORTED_VERSION;
            }
            break;
        case WC_MUX_TYPE_HOP_META:
            if (plen < 2u || payload[0] != '{' || payload[plen - 1u] != '}') {
                wc_mux_set_err(err_buf, err_cap, "TYPE_HOP_META payload is not a JSON object");
                return WC_MUX_ERR_BAD_HOP_META;
            }
            if (wc_mux_mem_contains(payload, plen, "\"level_unit\":\"dbm_cal\"") &&
                wc_mux_mem_contains(payload, plen, "\"calibration_id\":null")) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_HOP_META dbm_cal requires non-null calibration_id");
                return WC_MUX_ERR_BAD_HOP_META;
            }
            break;
        case WC_MUX_TYPE_EVENT:
            if (plen < 2u || payload[0] != '{' || payload[plen - 1u] != '}') {
                wc_mux_set_err(err_buf, err_cap, "TYPE_EVENT payload is not a JSON object");
                return WC_MUX_ERR_BAD_EVENT;
            }
            if (memchr(payload, '\n', plen) != NULL || memchr(payload, '\r', plen) != NULL) {
                wc_mux_set_err(err_buf, err_cap, "TYPE_EVENT payload must be a single-line JSON object without newlines");
                return WC_MUX_ERR_BAD_EVENT;
            }
            break;
        default:
            return WC_MUX_ERR_UNKNOWN_TYPE;
    }

    if (out) {
        out->type = type;
        out->payload_len = plen;
        out->total_len = WC_MUX_HDR_LEN + (size_t)plen;
    }
    return WC_MUX_OK;
}

#endif /* WC_MUX_V2_H */
