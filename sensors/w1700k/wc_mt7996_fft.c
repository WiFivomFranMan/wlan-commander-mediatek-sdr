/* Clean-room ARM64 40/80/160/320 MHz 14-bit IQ FFT & calibrated "WC" Binary Mux
 * streamer for W1700K (MediaTek MT7996 via /dev/w1700k-sdr).
 *
 * Wire format uses the standard "WC" binary mux wire format:
 *   Header (7B): "WC" (2B) | type (u8) | len (u32 LE)
 *   Type 2 FFT:  ts_us (u64) | center_mhz (u16) | rate_msps (u16) | nfft (u16)
 *                | max ([i16; nfft] tenths of dB) | avg ([i16; nfft] tenths of dB)
 *   Type 3 Stats: 16B reserved | bytes_per_sec (u32)
 *
 * MT7996 14-bit IQ word layout (w1700k-sdr include/hw/mt7996/iq_format.h):
 *   I in [29:16], Q in [13:0] (signed 14-bit two's complement), spare bits
 *   [31:30] and [15:14] are 0 (0xc000c000). Baseband I + jQ at +f is RF LO + f
 *   (no spectral inversion).
 */
#define _GNU_SOURCE
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#include "w1700k_sdr.h"
#include "wc_mux_v2.h"
#include "wc_ofdm_demod.h"
#ifndef WC_OFDM_SEPARATE_TU
#include "wc_ofdm_demod.c"
#endif

#define NFFT_1024 1024
#define NFFT_2048 2048
#define MAX_HOPS  32

/* WM status block & radio commands (firmware/wm/wm.h, firmware/radio/radio_cmd.h) */
#define WM_STATUS          0x0090F300u
#define WM_MAGIC           0x4D57574Fu /* 'OWWM' */
#define WM_STATE_RUNNING   1u
#define WM_STATE_TRAPPED   2u
#define WM_STATUS_WORDS    40u

#define WM_IDX_MAGIC       0u
#define WM_IDX_VERSION     1u
#define WM_IDX_BEATS       2u
#define WM_IDX_STATE       3u
#define WM_IDX_TRAP_CAUSE  12u
#define WM_IDX_TRAP_EPC    13u
#define WM_IDX_TRAP_TVAL   14u
#define WM_IDX_TRAPS       15u
#define WM_IDX_RADIO_EE    24u
#define WM_IDX_RADIO_REQ   25u
#define WM_IDX_RADIO_ACK   26u
#define WM_IDX_RADIO_OP    27u
#define WM_IDX_RADIO_RES   32u
#define WM_IDX_RADIO_FCODE 33u
#define WM_IDX_RADIO_FARG  34u
#define WM_IDX_RADIO_FAILS 35u
#define WM_IDX_RADIO_US    36u
#define WM_IDX_RADIO_STATE 37u

#define RADIO_OP_BRINGUP   3u
#define RADIO_OP_SETUP     4u
#define RADIO_OP_CAPTURE   6u
#define RADIO_OP_SELECT    7u
#define RADIO_OP_STREAM    8u
#define RADIO_OP_RATE      9u

#define RADIO_PACKING_RAW      0u
#define RADIO_STREAM_PATHS_ONE 1u

#define RADIO_STATE_UP         (1u << 16)
#define RADIO_STATE_CHAN(b)    (1u << (20 + (b)))
#define RADIO_STATE_CAPTURE(b) (1u << (24 + (b)))

/* Control mailbox (firmware/stream/ctl.h) */
#define CTL_BASE     0x0090F400u
#define CTL_REQ      (CTL_BASE + 0x00u)
#define CTL_COUNT    (CTL_BASE + 0x0Cu)
#define CTL_CLEANUP  (CTL_BASE + 0x20u)
#define CTL_OPS      (CTL_BASE + 0x40u)
#define CTL_RES      (CTL_BASE + 0x840u)
#define RF_BLOCK     (CTL_BASE + 0xA40u)
#define CTL_STATE_N  12u
#define CTL_MAX_OPS  128u

#define OP_W32       1u
#define OP_R32       3u
#define OP_RF        11u

#define RF_TUNE      1u
#define RF_GAIN      2u
#define RF_FILTER    3u
#define RF_LOCKS     6u
#define RF_BAND      7u
#define RF_UNLOCKED  8u

/* Stream producer mailbox (firmware/stream/layout.h) */
#define GO_ADDR      0x0090F008u
#define GO_MAGIC     0x474F474Fu
#define STOP_MAGIC   0x504F5453u

#define EEPROM_BYTES 7680u

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }
static void on_usr1(int s) { (void)s; }

/* ---- FFT & DSP ---- */
static float wr1k[NFFT_1024 / 2], wi1k[NFFT_1024 / 2], hann1k[NFFT_1024];
static float wr2k[NFFT_2048 / 2], wi2k[NFFT_2048 / 2], hann2k[NFFT_2048];

static void fft_init(void) {
    for (int i = 0; i < NFFT_1024; i++)
        hann1k[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (NFFT_1024 - 1));
    for (int i = 0; i < NFFT_1024 / 2; i++) {
        float ang = -2.0f * (float)M_PI * i / NFFT_1024;
        wr1k[i] = cosf(ang);
        wi1k[i] = sinf(ang);
    }
    for (int i = 0; i < NFFT_2048; i++)
        hann2k[i] = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * i / (NFFT_2048 - 1));
    for (int i = 0; i < NFFT_2048 / 2; i++) {
        float ang = -2.0f * (float)M_PI * i / NFFT_2048;
        wr2k[i] = cosf(ang);
        wi2k[i] = sinf(ang);
    }
}

static void fft_radix2(float *re, float *im, int n, const float *tw_r, const float *tw_i) {
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        int half = len >> 1;
        int step = n / len;
        for (int i = 0; i < n; i += len) {
            for (int j = 0; j < half; j++) {
                float c = tw_r[j * step], s = tw_i[j * step];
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

static void fft1024(float *re, float *im) { fft_radix2(re, im, NFFT_1024, wr1k, wi1k); }
static void fft2048(float *re, float *im) { fft_radix2(re, im, NFFT_2048, wr2k, wi2k); }

/* MT7996 packed 14-bit IQ word: I in [29:16], Q in [13:0], spare bits [31:30],[15:14] == 0.
 * Baseband I + jQ at +f is RF LO + f (no spectral inversion). */
static int prepare_iq_n(const uint32_t *raw, float *re, float *im, int nfft, const float *win) {
    float sum_i = 0.0f, sum_q = 0.0f;
    for (int k = 0; k < nfft; k++) {
        uint32_t w = raw[k];
        if (w & 0xc000c000u) return -1;
        int32_t qv = (int32_t)(w & 0x3fffu);
        int32_t iv = (int32_t)((w >> 16) & 0x3fffu);
        if (qv >= 8192) qv -= 16384;
        if (iv >= 8192) iv -= 16384;
        re[k] = (float)iv;
        im[k] = (float)qv;
        sum_i += re[k];
        sum_q += im[k];
    }
    float mean_i = sum_i / (float)nfft;
    float mean_q = sum_q / (float)nfft;
    for (int k = 0; k < nfft; k++) {
        re[k] = (re[k] - mean_i) * win[k];
        im[k] = (im[k] - mean_q) * win[k];
    }
    return 0;
}

static float median4(float a, float b, float c, float d) {
    float v[4] = { a, b, c, d };
    for (int i = 0; i < 3; i++) {
        for (int j = i + 1; j < 4; j++) {
            if (v[j] < v[i]) { float t = v[i]; v[i] = v[j]; v[j] = t; }
        }
    }
    return 0.5f * (v[1] + v[2]);
}

static void apply_dc_notch_n(float *db, int nfft) {
    int mid = nfft / 2;
    float dc_l = median4(db[mid - 7], db[mid - 6], db[mid - 5], db[mid - 4]);
    float dc_r = median4(db[mid + 4], db[mid + 5], db[mid + 6], db[mid + 7]);
    for (int k = 0; k < 7; k++) {
        float t = (float)(k + 1) / 8.0f;
        db[mid - 3 + k] = (1.0f - t) * dc_l + t * dc_r;
    }
}

static double now_s(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static uint64_t wall_us(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000000ULL + (uint64_t)tv.tv_usec;
}

static void read_cpu(uint64_t *idle, uint64_t *total) {
    *idle = *total = 0;
    FILE *f = fopen("/proc/stat", "r");
    uint64_t v[10] = {0};
    if (f) {
        if (fscanf(f, "cpu %" SCNu64 " %" SCNu64 " %" SCNu64 " %" SCNu64
                      " %" SCNu64 " %" SCNu64 " %" SCNu64 " %" SCNu64,
                   &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]) >= 5) {
            *idle = v[3] + v[4];
            *total = v[0]+v[1]+v[2]+v[3]+v[4]+v[5]+v[6]+v[7];
        }
        fclose(f);
    }
}

static int write_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    while (len > 0) {
        ssize_t n = write(fd, p, len);
        if (n <= 0) return -1;
        p += n;
        len -= (size_t)n;
    }
    return 0;
}

static int16_t to_tenths(float db) {
    float scaled = db * 10.0f;
    if (scaled > 32767.0f) return 32767;
    if (scaled < -32768.0f) return -32768;
    return (int16_t)lrintf(scaled);
}

/* Baseline dBm calibration offset (156.25 kHz RBW). */
static float default_cal_db(uint16_t mhz) {
    if (mhz < 3000) return -88.0f;
    if (mhz < 5900) return -95.0f;
    return -97.0f;
}

static int band_for_mhz(uint16_t mhz) {
    if (mhz >= 2070 && mhz <= 2750) return 0;
    if (mhz >= 4640 && mhz <= 5895) return 1;
    if (mhz >= 5896 && mhz <= 7500) return 2;
    return -1;
}

static uint32_t rate_code_for_msps(uint16_t msps) {
    switch (msps) {
        case 40:  return 0;
        case 80:  return 1;
        case 160: return 2;
        case 320: return 3;
        default:  return 2;
    }
}

struct mt7996_demod_emit {
    int mux;
    int *write_err;
    uint64_t *bytes_sent;
    uint64_t *frames_decoded;
    uint8_t pkt_buf[7 + 10 + 18 + WC_OFDM_MAX_MPDU];
};

static void on_mt7996_demod_frame(const wc_ofdm_frame_t *frame, void *user) {
    struct mt7996_demod_emit *dc = (struct mt7996_demod_emit *)user;
    if (*(dc->write_err)) return;
    (*(dc->frames_decoded))++;
    if (!dc->mux) return;
    size_t rt_len = wc_ofdm_build_radiotap(frame, dc->pkt_buf + 17, sizeof(dc->pkt_buf) - 17);
    if (rt_len == 0) return;
    uint32_t plen = (uint32_t)(10u + rt_len);
    dc->pkt_buf[0] = 0x57; dc->pkt_buf[1] = 0x43; dc->pkt_buf[2] = 1;
    memcpy(dc->pkt_buf + 3, &plen, 4);
    memcpy(dc->pkt_buf + 7, &frame->ts_us, 8);
    memcpy(dc->pkt_buf + 15, &frame->channel_mhz, 2);
    if (write_all(STDOUT_FILENO, dc->pkt_buf, 7u + plen) < 0) {
        *(dc->write_err) = 1;
        g_stop = 1;
    } else {
        *(dc->bytes_sent) += 7u + plen;
    }
}

static int parse_hops(const char *spec, uint16_t *hops, int max_hops) {
    static const uint16_t k2g[] = { 2442 };
    static const uint16_t k5g[] = { 5250, 5570, 5775 };
    static const uint16_t k6g[] = { 6025, 6185, 6345, 6505, 6665, 6825, 6985 };
    static const uint16_t k6g320[] = { 6085, 6405, 6725, 6965 };
    static const uint16_t k5g6g[] = { 5250, 5570, 5775, 6025, 6185, 6345, 6505, 6665, 6825, 6985 };
    static const uint16_t ktri[] = { 2442, 5250, 5570, 5775, 6025, 6185, 6345, 6505, 6665, 6825, 6985 };
    static const uint16_t ktri320[] = { 2442, 5250, 5570, 5775, 6085, 6405, 6725, 6965 };
    if (!strcmp(spec, "2g") || !strcmp(spec, "2.4g")) { memcpy(hops, k2g, sizeof(k2g)); return (int)(sizeof(k2g)/2); }
    if (!strcmp(spec, "5g")) { memcpy(hops, k5g, sizeof(k5g)); return (int)(sizeof(k5g)/2); }
    if (!strcmp(spec, "6g")) { memcpy(hops, k6g, sizeof(k6g)); return (int)(sizeof(k6g)/2); }
    if (!strcmp(spec, "6g320")) { memcpy(hops, k6g320, sizeof(k6g320)); return (int)(sizeof(k6g320)/2); }
    if (!strcmp(spec, "5g6g") || !strcmp(spec, "dual")) { memcpy(hops, k5g6g, sizeof(k5g6g)); return (int)(sizeof(k5g6g)/2); }
    if (!strcmp(spec, "tri") || !strcmp(spec, "triband") || !strcmp(spec, "all")) { memcpy(hops, ktri, sizeof(ktri)); return (int)(sizeof(ktri)/2); }
    if (!strcmp(spec, "tri320")) { memcpy(hops, ktri320, sizeof(ktri320)); return (int)(sizeof(ktri320)/2); }
    int n = 0;
    const char *p = spec;
    while (*p && n < max_hops) {
        char *end = NULL;
        long v = strtol(p, &end, 10);
        if (end == p || v < 2070 || v > 7500) return -1;
        hops[n++] = (uint16_t)v;
        if (*end == ',') p = end + 1;
        else if (*end == '\0') break;
        else return -1;
    }
    return n;
}

/* ---- WC Binary Mux serialization helpers ---- */
static size_t build_wc_fft_pkt(uint8_t *pkt, uint64_t ts_us, uint16_t center_mhz,
                               uint16_t rate_msps, uint16_t nfft,
                               const float *max_db, const float *avg_db) {
    uint32_t plen = 14u + (uint32_t)nfft * 4u;
    pkt[0] = 0x57; pkt[1] = 0x43; pkt[2] = 2;
    memcpy(pkt + 3, &plen, 4);
    memcpy(pkt + 7, &ts_us, 8);
    memcpy(pkt + 15, &center_mhz, 2);
    memcpy(pkt + 17, &rate_msps, 2);
    memcpy(pkt + 19, &nfft, 2);
    for (uint16_t j = 0; j < nfft; j++) {
        int16_t pk = to_tenths(max_db[j]);
        int16_t av = to_tenths(avg_db[j]);
        memcpy(pkt + 21 + j * 2, &pk, 2);
        memcpy(pkt + 21 + nfft * 2 + j * 2, &av, 2);
    }
    return 7u + plen;
}

static size_t build_wc_stats_pkt(uint8_t *sp, uint32_t bytes_per_sec) {
    memset(sp, 0, 7 + 20);
    uint32_t slen = 20u;
    sp[0] = 0x57; sp[1] = 0x43; sp[2] = 3;
    memcpy(sp + 3, &slen, 4);
    memcpy(sp + 7 + 16, &bytes_per_sec, 4);
    return 7u + 20u;
}

static int emit_mt7996_mux_v2_hello(int fd, uint16_t usable_span_mhz,
                                    const char *session_token, uint64_t *bytes_sent) {
    static const uint16_t kRates[] = { 40u, 80u, 160u, 320u };
    static const uint8_t kIqFmts[] = { WC_MUX_IQ_FMT_DENSE_RAW14 };
    static const char *const kBands[] = { "2.4", "5", "6" };

    wc_mux_hello_t h;
    memset(&h, 0, sizeof(h));
    h.session_token = (session_token && session_token[0]) ? session_token : "WLC_MT7996_SDR_SESSION_V1";
    h.chip_id = "0x7990";
    h.capability_id = "mt7996-w1700k-pcie-ondevice";
    h.transport = "pcie-ap-internal";
    h.supported_rates_msps = kRates;
    h.num_rates = sizeof(kRates) / sizeof(kRates[0]);
    h.usable_span_mhz = usable_span_mhz;
    h.supported_iq_formats = kIqFmts;
    h.num_iq_formats = sizeof(kIqFmts) / sizeof(kIqFmts[0]);
    h.bands_ghz = kBands;
    h.num_bands = sizeof(kBands) / sizeof(kBands[0]);
    h.gain_control = "mt7996_rf_cmd";
    h.calibration_status = "uncalibrated";

    uint8_t buf[1024];
    size_t n = wc_mux_build_hello(buf, sizeof(buf), &h);
    if (n == 0u || write_all(fd, buf, n) < 0) return -1;
    if (bytes_sent) *bytes_sent += n;
    return 0;
}

static int emit_mt7996_mux_v2_hop_meta(int fd, uint64_t hop_seq, uint64_t hop_ts_us,
                                       uint64_t sample_ts_us, uint16_t center_mhz,
                                       uint16_t rate_msps, uint16_t nfft,
                                       uint64_t *bytes_sent) {
    wc_mux_hop_meta_t m;
    memset(&m, 0, sizeof(m));
    m.hop_seq = hop_seq;
    m.hop_ts_us = hop_ts_us;
    m.sample_ts_us = sample_ts_us;
    m.center_mhz = center_mhz;
    m.sample_rate_msps = rate_msps;
    m.usable_span_mhz = rate_msps;
    m.dc_notch_bins = 7u;
    m.nfft = nfft;
    m.agc_enabled = 1;
    m.gain_held = 0;
    m.level_unit = "dbfs";
    m.calibration_id = NULL;

    uint8_t buf[512];
    size_t n = wc_mux_build_hop_meta(buf, sizeof(buf), &m);
    if (n == 0u || write_all(fd, buf, n) < 0) return -1;
    if (bytes_sent) *bytes_sent += n;
    return 0;
}

/* ---- /dev/w1700k-sdr low-level ioctl & mailbox helpers ---- */
static int sdr_ctl(int fd, const uint32_t *addrs, const uint32_t *vals, uint32_t nwrite,
                   uint32_t read_addr, uint32_t nread, uint32_t *out_read, uint32_t timeout_ms) {
    struct w1700k_sdr_ctl c;
    memset(&c, 0, sizeof(c));
    if (nwrite > W1700K_SDR_CTL_MAX || nread > W1700K_SDR_CTL_MAX) return -EINVAL;
    c.count = nwrite;
    for (uint32_t i = 0; i < nwrite; i++) {
        c.address[i] = addrs[i];
        c.value[i] = vals[i];
    }
    c.read_address = read_addr;
    c.read_count = nread;
    c.timeout_ms = timeout_ms ? timeout_ms : 2000;
    if (ioctl(fd, W1700K_SDR_CTL, &c) < 0) return -errno;
    if (c.result != 0) return (int)c.result;
    if (nread && out_read) memcpy(out_read, c.read, nread * sizeof(uint32_t));
    return 0;
}

static int wm_read_status(int fd, uint32_t st[WM_STATUS_WORDS]) {
    return sdr_ctl(fd, NULL, NULL, 0, WM_STATUS, WM_STATUS_WORDS, st, 2000);
}

static int wm_wait_running(int fd, double timeout_s) {
    double deadline = now_s() + timeout_s;
    uint32_t st[WM_STATUS_WORDS] = {0};
    int have_first = 0;
    uint32_t first_beats = 0;
    while (now_s() < deadline) {
        if (wm_read_status(fd, st) == 0) {
            if (st[WM_IDX_MAGIC] == WM_MAGIC && st[WM_IDX_STATE] == WM_STATE_TRAPPED) {
                fprintf(stderr, "WM trapped: cause=0x%x epc=0x%08x tval=0x%08x\n",
                        st[WM_IDX_TRAP_CAUSE], st[WM_IDX_TRAP_EPC], st[WM_IDX_TRAP_TVAL]);
                return -EFAULT;
            }
            if (st[WM_IDX_MAGIC] == WM_MAGIC && st[WM_IDX_STATE] == WM_STATE_RUNNING) {
                if (have_first && st[WM_IDX_BEATS] != first_beats) return 0;
                first_beats = st[WM_IDX_BEATS];
                have_first = 1;
            }
        }
        usleep(30000);
    }
    return -ETIMEDOUT;
}

struct ctl_op { uint32_t op, a, b, c; };

static int ctl_run_ops(int fd, const struct ctl_op *ops, uint32_t nops,
                       uint32_t *results, double timeout_s) {
    if (nops == 0 || nops > CTL_MAX_OPS) return -EINVAL;
    uint32_t st[CTL_STATE_N] = {0};
    if (sdr_ctl(fd, NULL, NULL, 0, CTL_REQ, CTL_STATE_N, st, 2000) != 0) return -EIO;
    if (st[0] != st[1]) {
        fprintf(stderr, "ctl mailbox busy (req=%u ack=%u)\n", st[0], st[1]);
        return -EBUSY;
    }

    /* Write ops in chunks of up to 16 ops (64 words = W1700K_SDR_CTL_MAX) */
    uint32_t addrs[W1700K_SDR_CTL_MAX], vals[W1700K_SDR_CTL_MAX];
    for (uint32_t i = 0; i < nops; ) {
        uint32_t batch = nops - i;
        if (batch > 16) batch = 16;
        uint32_t nw = 0;
        for (uint32_t k = 0; k < batch; k++) {
            uint32_t base = CTL_OPS + 16u * (i + k);
            addrs[nw] = base + 0;  vals[nw] = ops[i + k].op; nw++;
            addrs[nw] = base + 4;  vals[nw] = ops[i + k].a;  nw++;
            addrs[nw] = base + 8;  vals[nw] = ops[i + k].b;  nw++;
            addrs[nw] = base + 12; vals[nw] = ops[i + k].c;  nw++;
        }
        int rc = sdr_ctl(fd, addrs, vals, nw, 0, 0, NULL, 2000);
        if (rc != 0) return rc;
        i += batch;
    }

    uint32_t req = st[0] + 1u;
    if (req == 0) req = 1;
    uint32_t post_a[3] = { CTL_COUNT, CTL_CLEANUP, CTL_REQ };
    uint32_t post_v[3] = { nops, 0, req };
    int rc = sdr_ctl(fd, post_a, post_v, 3, 0, 0, NULL, 2000);
    if (rc != 0) return rc;

    double deadline = now_s() + timeout_s;
    for (;;) {
        rc = sdr_ctl(fd, NULL, NULL, 0, CTL_REQ, CTL_STATE_N, st, 2000);
        if (rc != 0) return rc;
        if (st[1] == req) break;
        if (now_s() > deadline) return -ETIMEDOUT;
        usleep(1000);
    }
    if (st[2] != 0) {
        fprintf(stderr, "ctl program failed: status=0x%x\n", st[2]);
        return -EIO;
    }
    if (results) {
        for (uint32_t i = 0; i < nops; ) {
            uint32_t batch = nops - i;
            if (batch > W1700K_SDR_CTL_MAX) batch = W1700K_SDR_CTL_MAX;
            rc = sdr_ctl(fd, NULL, NULL, 0, CTL_RES + 4u * i, batch, results + i, 2000);
            if (rc != 0) return rc;
            i += batch;
        }
    }
    return 0;
}

static int rf_cmd(int fd, uint32_t cmd, uint32_t band, uint32_t b, uint32_t c,
                  uint32_t *rf_res_out) {
    struct ctl_op op = { OP_RF, cmd | (band << 8), b, c };
    uint32_t res = 0;
    int rc = ctl_run_ops(fd, &op, 1, &res, 3.0);
    if (rc != 0) return rc;
    if (rf_res_out) *rf_res_out = res;
    if (cmd == RF_TUNE && res == RF_UNLOCKED) {
        fprintf(stderr, "RF_TUNE band %u: VCO unlocked!\n", band);
        return -EIO;
    }
    return 0;
}

static int wm_radio_post(int fd, uint32_t op, uint32_t a0, uint32_t a1,
                         uint32_t a2, uint32_t a3, uint32_t *req_out) {
    uint32_t st[WM_STATUS_WORDS] = {0};
    int rc = wm_read_status(fd, st);
    if (rc != 0) return rc;
    if (st[WM_IDX_RADIO_REQ] != st[WM_IDX_RADIO_ACK]) {
        fprintf(stderr, "WM radio command already running (req=%u ack=%u)\n",
                st[WM_IDX_RADIO_REQ], st[WM_IDX_RADIO_ACK]);
        return -EBUSY;
    }
    uint32_t req = st[WM_IDX_RADIO_REQ] + 1u;
    if (req == 0) req = 1;
    uint32_t addrs[6] = {
        WM_STATUS + 4u * (WM_IDX_RADIO_OP + 0),
        WM_STATUS + 4u * (WM_IDX_RADIO_OP + 1),
        WM_STATUS + 4u * (WM_IDX_RADIO_OP + 2),
        WM_STATUS + 4u * (WM_IDX_RADIO_OP + 3),
        WM_STATUS + 4u * (WM_IDX_RADIO_OP + 4),
        WM_STATUS + 4u * WM_IDX_RADIO_REQ,
    };
    uint32_t vals[6] = { op, a0, a1, a2, a3, req };
    rc = sdr_ctl(fd, addrs, vals, 6, 0, 0, NULL, 2000);
    if (rc != 0) return rc;
    if (req_out) *req_out = req;
    return 0;
}

static int wm_radio_wait(int fd, uint32_t req, const char *name, double timeout_s,
                         uint32_t *res_out) {
    double deadline = now_s() + timeout_s;
    uint32_t st[WM_STATUS_WORDS] = {0};
    for (;;) {
        int rc = wm_read_status(fd, st);
        if (rc != 0) return rc;
        if (st[WM_IDX_RADIO_ACK] == req) {
            if (res_out) *res_out = st[WM_IDX_RADIO_RES];
            return 0;
        }
        if (st[WM_IDX_STATE] != WM_STATE_RUNNING) {
            fprintf(stderr, "WM trapped during radio %s: cause=0x%x epc=0x%08x\n",
                    name, st[WM_IDX_TRAP_CAUSE], st[WM_IDX_TRAP_EPC]);
            return -EFAULT;
        }
        if (now_s() > deadline) {
            fprintf(stderr, "WM radio %s timed out after %.1fs\n", name, timeout_s);
            return -ETIMEDOUT;
        }
        usleep(20000);
    }
}

static int wm_radio(int fd, uint32_t op, uint32_t a0, uint32_t a1,
                    uint32_t a2, uint32_t a3, const char *name, double timeout_s) {
    uint32_t req = 0, res = 0;
    int rc = wm_radio_post(fd, op, a0, a1, a2, a3, &req);
    if (rc != 0) return rc;
    rc = wm_radio_wait(fd, req, name, timeout_s, &res);
    if (rc != 0) return rc;
    if (res != 0) {
        uint32_t st[WM_STATUS_WORDS] = {0};
        wm_read_status(fd, st);
        fprintf(stderr, "WM radio %s failed: res=%u fail_code=%u fail_arg=0x%x fails=%u\n",
                name, res, st[WM_IDX_RADIO_FCODE], st[WM_IDX_RADIO_FARG], st[WM_IDX_RADIO_FAILS]);
        return -EIO;
    }
    return 0;
}

static int download_file(int fd, const char *path, uint32_t ram_type) {
    int f = open(path, O_RDONLY);
    if (f < 0) { perror(path); return -errno; }
    struct stat st;
    if (fstat(f, &st) < 0 || st.st_size <= 0) { close(f); return -EINVAL; }
    uint8_t *buf = (uint8_t *)malloc((size_t)st.st_size);
    if (!buf) { close(f); return -ENOMEM; }
    ssize_t got = read(f, buf, (size_t)st.st_size);
    close(f);
    if (got != st.st_size) { free(buf); return -EIO; }

    struct w1700k_sdr_download dl;
    memset(&dl, 0, sizeof(dl));
    dl.image = (uint64_t)(uintptr_t)buf;
    dl.bytes = (uint32_t)st.st_size;
    dl.ram_type = ram_type;
    int rc = ioctl(fd, W1700K_SDR_DOWNLOAD, &dl);
    free(buf);
    if (rc < 0 || dl.result != 0) {
        fprintf(stderr, "download %s failed: rc=%d errno=%d result=%d phase=%u\n",
                path, rc, errno, dl.result, dl.phase);
        return -EIO;
    }
    return 0;
}

static int load_firmware_set(int fd, const char *fw_dir) {
    char p[512];
    if (ioctl(fd, W1700K_SDR_ACQUIRE_HOST, 0UL) < 0) { perror("ACQUIRE_HOST"); return -errno; }
    struct w1700k_sdr_reset rst;
    memset(&rst, 0, sizeof(rst));
    if (ioctl(fd, W1700K_SDR_RESET_MT, &rst) < 0) { perror("RESET_MT"); return -errno; }
    if (ioctl(fd, W1700K_SDR_ACQUIRE_HOST, 0UL) < 0) { perror("ACQUIRE_HOST after reset"); return -errno; }

    snprintf(p, sizeof(p), "%s/w1700k_rom_patch.bin", fw_dir);
    if (download_file(fd, p, W1700K_SDR_RAM_WM) != 0) return -EIO;
    snprintf(p, sizeof(p), "%s/w1700k_wm.bin", fw_dir);
    if (download_file(fd, p, W1700K_SDR_RAM_WM) != 0) return -EIO;
    snprintf(p, sizeof(p), "%s/w1700k_dsp.bin", fw_dir);
    if (download_file(fd, p, W1700K_SDR_RAM_DSP) != 0) return -EIO;
    snprintf(p, sizeof(p), "%s/w1700k_wa.bin", fw_dir);
    if (download_file(fd, p, W1700K_SDR_RAM_WA) != 0) return -EIO;

    return wm_wait_running(fd, 5.0);
}

static int load_eeprom_readonly(int fd, const char *eeprom_path) {
    /* Strictly READ-ONLY open of /dev/ubi0_2 (or EEPROM file), first 7,680 bytes */
    int ef = open(eeprom_path, O_RDONLY);
    if (ef < 0) { perror(eeprom_path); return -errno; }
    uint8_t ee[EEPROM_BYTES];
    size_t got = 0;
    while (got < EEPROM_BYTES) {
        ssize_t n = read(ef, ee + got, EEPROM_BYTES - got);
        if (n <= 0) break;
        got += (size_t)n;
    }
    close(ef);
    if (got != EEPROM_BYTES) {
        fprintf(stderr, "EEPROM read short: %zu / %u bytes from %s\n", got, EEPROM_BYTES, eeprom_path);
        return -EIO;
    }
    if (ee[0] != 0x90 || ee[1] != 0x79) {
        fprintf(stderr, "EEPROM magic mismatch (got %02x %02x, expected 90 79)\n", ee[0], ee[1]);
        return -EINVAL;
    }

    uint32_t st[WM_STATUS_WORDS] = {0};
    if (wm_read_status(fd, st) != 0) return -EIO;
    uint32_t base = st[WM_IDX_RADIO_EE];
    if (!base) { fprintf(stderr, "WM_RADIO_EE pointer is 0\n"); return -EIO; }

    /* Write 1920 u32 words via CTL W32 batches of 64 ops */
    uint32_t nwords = EEPROM_BYTES / 4u;
    struct ctl_op ops[64];
    for (uint32_t i = 0; i < nwords; ) {
        uint32_t batch = nwords - i;
        if (batch > 64) batch = 64;
        for (uint32_t k = 0; k < batch; k++) {
            uint32_t w;
            memcpy(&w, ee + 4u * (i + k), 4);
            ops[k].op = OP_W32;
            ops[k].a = base + 4u * (i + k);
            ops[k].b = w;
            ops[k].c = 0;
        }
        int rc = ctl_run_ops(fd, ops, batch, NULL, 5.0);
        if (rc != 0) return rc;
        i += batch;
    }

    /* Spot-check first and last words read back from WM_RADIO_EE */
    struct ctl_op chk[2] = {
        { OP_R32, base, 0, 0 },
        { OP_R32, base + EEPROM_BYTES - 4u, 0, 0 },
    };
    uint32_t rb[2] = {0, 0};
    if (ctl_run_ops(fd, chk, 2, rb, 2.0) != 0) return -EIO;
    uint32_t w0 = 0, wlast = 0;
    memcpy(&w0, ee, 4);
    memcpy(&wlast, ee + EEPROM_BYTES - 4u, 4);
    if (rb[0] != w0 || rb[1] != wlast) {
        fprintf(stderr, "EEPROM verify mismatch: got 0x%08x/0x%08x expected 0x%08x/0x%08x\n",
                rb[0], rb[1], w0, wlast);
        return -EIO;
    }
    return 0;
}

static int ensure_radio_up(int fd, const char *fw_dir, const char *eeprom_path, int verbose) {
    if (ioctl(fd, W1700K_SDR_ACQUIRE_HOST, 0UL) < 0) {
        perror("W1700K_SDR_ACQUIRE_HOST");
        return -errno;
    }
    uint32_t st[WM_STATUS_WORDS] = {0};
    int wm_ok = (wm_read_status(fd, st) == 0 &&
                 st[WM_IDX_MAGIC] == WM_MAGIC &&
                 st[WM_IDX_STATE] == WM_STATE_RUNNING);
    if (!wm_ok) {
        if (verbose) fprintf(stderr, "[w1700k] downloading firmware set from %s...\n", fw_dir);
        int rc = load_firmware_set(fd, fw_dir);
        if (rc != 0) return rc;
        if (wm_read_status(fd, st) != 0) return -EIO;
    }
    if (!(st[WM_IDX_RADIO_STATE] & RADIO_STATE_UP)) {
        if (verbose) fprintf(stderr, "[w1700k] loading 7680B EEPROM (read-only) from %s...\n", eeprom_path);
        int rc = load_eeprom_readonly(fd, eeprom_path);
        if (rc != 0) return rc;
        if (verbose) fprintf(stderr, "[w1700k] running cold RF BRINGUP...\n");
        rc = wm_radio(fd, RADIO_OP_BRINGUP, 0, 0, 0, 0, "bringup", 60.0);
        if (rc != 0) return rc;
        if (wm_read_status(fd, st) == 0 && verbose) {
            fprintf(stderr, "[w1700k] RF BRINGUP ok in %.1f ms (state=0x%08x)\n",
                    st[WM_IDX_RADIO_US] / 1000.0, st[WM_IDX_RADIO_STATE]);
        }
    }
    return 0;
}

static int configure_band(int fd, int band, uint16_t mhz, uint16_t rate_msps) {
    uint64_t lo_hz = (uint64_t)mhz * 1000000ULL;
    uint32_t rcode = rate_code_for_msps(rate_msps);
    if (rf_cmd(fd, RF_FILTER, (uint32_t)band, (uint32_t)rate_msps, 0, NULL) != 0) return -EIO;
    if (wm_radio(fd, RADIO_OP_SETUP, (uint32_t)band,
                 (uint32_t)(lo_hz & 0xFFFFFFFFu),
                 (uint32_t)(lo_hz >> 32), rcode, "setup", 20.0) != 0) return -EIO;
    if (wm_radio(fd, RADIO_OP_CAPTURE, (uint32_t)band, rcode, 0, 0, "capture", 10.0) != 0) return -EIO;
    return 0;
}

/* ---- Background STREAM_RX pump thread ---- */
struct pump_ctx {
    int stream_fd;
    uint32_t timeout_ms;
    struct w1700k_sdr_stream_rx srx;
    int ioctl_rc;
    int ioctl_errno;
    volatile int finished;
};

static void *pump_thread_fn(void *arg) {
    struct pump_ctx *ctx = (struct pump_ctx *)arg;
    memset(&ctx->srx, 0, sizeof(ctx->srx));
    ctx->srx.timeout_ms = ctx->timeout_ms;
    ctx->srx.idle_ms = 500;
    ctx->srx.go_address = GO_ADDR;
    ctx->srx.go_value = GO_MAGIC;
    ctx->srx.stop_address = GO_ADDR;
    ctx->srx.stop_value = STOP_MAGIC;
    ctx->ioctl_rc = ioctl(ctx->stream_fd, W1700K_SDR_STREAM_RX, &ctx->srx);
    ctx->ioctl_errno = (ctx->ioctl_rc < 0) ? errno : 0;
    ctx->finished = 1;
    return NULL;
}


/* ---- Contiguous mmap ring reader + fast integer block-power squelch for IQ Wi-Fi demod ---- */
#define DEMOD_MAX_SCAN_SLICES  16384u  /* 104.8 ms @ 320 Msps (out of 131072 ring slices) */
#define DEMOD_MIN_SCAN_SLICES    128u  /* 0.82 ms @ 320 Msps minimum batch unless flushing */
#define DEMOD_MAX_BURST_SLICES  1536u  /* 9.83 ms @ 320 Msps (3,145,728 words = 12 MiB) */
#define DEMOD_PAD_SLICES          10u  /* 64.0 us pre/post padding @ 320 Msps */
#define DEMOD_MERGE_GAP_SLICES    16u  /* 102.4 us merge gap across SIFS / preambles */
#define DEMOD_MIN_HOT_SLICES       2u  /* >= 12.8 us @ 320 Msps (20 us L-STF/L-LTF/L-SIG spans >=3 slices) */

struct demod_ring_scratch {
    uint32_t *buf;
    size_t    buf_cap_words;
    uint32_t  sl_pwr[DEMOD_MAX_SCAN_SLICES];
    uint8_t   sl_valid[DEMOD_MAX_SCAN_SLICES];
    uint64_t  bursts_processed;
    uint64_t  slices_scanned;
};

static inline uint32_t pwr_to_log_bin(uint32_t p) {
    if (p <= 1u) return 0u;
    uint32_t e = 31u - (uint32_t)__builtin_clz(p);
    uint32_t m = (e >= 2u) ? ((p >> (e - 2u)) & 3u) : 0u;
    uint32_t bin = (e << 2) | m;
    return (bin < 127u) ? bin : 127u;
}

static inline uint32_t log_bin_to_pwr(uint32_t bin) {
    uint32_t e = bin >> 2;
    uint32_t m = bin & 3u;
    if (e < 2u) return 1u << e;
    return (4u + m) << (e - 2u);
}

static void drain_ring_demod(wc_ofdm_ctx_t *demod,
                             struct demod_ring_scratch *sc,
                             const struct w1700k_sdr_stream_ring *ring,
                             const uint8_t *slices_base,
                             const struct w1700k_sdr_stream_rx *geom,
                             uint64_t *demod_seq,
                             uint16_t span_mhz,
                             uint16_t cur_mhz,
                             float hop_cal,
                             int mux,
                             int *demod_write_err,
                             uint64_t *bytes_sent,
                             uint64_t *frames_decoded,
                             int force_flush,
                             double stop_deadline_s) {
    if (!demod || !sc || !sc->buf || *demod_write_err) return;

    uint64_t end_seq = __atomic_load_n(&ring->completed, __ATOMIC_ACQUIRE);
    if (end_seq <= *demod_seq) return;
    if (end_seq - *demod_seq > DEMOD_MAX_SCAN_SLICES) {
        *demod_seq = end_seq - DEMOD_MAX_SCAN_SLICES;
    }
    uint32_t n_sl = (uint32_t)(end_seq - *demod_seq);
    if (!force_flush && n_sl < DEMOD_MIN_SCAN_SLICES) return;
    if (n_sl < 4u) {
        if (force_flush) *demod_seq = end_seq;
        return;
    }

    uint64_t now_ts_us = wall_us();
    uint64_t win_dur_us = ((uint64_t)n_sl * (uint64_t)(geom->slice_bytes / 4u)) / (uint64_t)span_mhz;
    uint64_t win_start_us = (now_ts_us > win_dur_us) ? (now_ts_us - win_dur_us) : now_ts_us;

    /* 1. Estimate DC offset from up to 8 valid slices across the window */
    int64_t sum_i = 0, sum_q = 0;
    uint32_t dc_cnt = 0;
    uint32_t dc_step = (n_sl > 8u) ? (n_sl / 8u) : 1u;
    for (uint32_t u = 0; u < n_sl && dc_cnt < 256u; u += dc_step) {
        uint32_t idx = (uint32_t)((*demod_seq + u) % geom->slices);
        uint32_t slen = (ring->ctrl[idx] >> 16) & 0x3fffu;
        if (slen < 4096u) continue;
        const uint32_t *sp = (const uint32_t *)(slices_base + (size_t)idx * (size_t)geom->slice_bytes);
        uint32_t nw = slen / 4u;
        for (uint32_t k = 0; k < nw; k += 64u) {
            uint32_t w = sp[k];
            if (w & 0xc000c000u) continue;
            int32_t qv = (int32_t)(w & 0x3fffu), iv = (int32_t)((w >> 16) & 0x3fffu);
            if (qv >= 8192) qv -= 16384;
            if (iv >= 8192) iv -= 16384;
            sum_i += iv; sum_q += qv; dc_cnt++;
        }
    }
    int32_t mi = dc_cnt ? (int32_t)(sum_i / (int64_t)dc_cnt) : 0;
    int32_t mq = dc_cnt ? (int32_t)(sum_q / (int64_t)dc_cnt) : 0;
    float mean_i = (float)mi, mean_q = (float)mq;

    /* 2. Fast in-place integer power scan across all n_sl slices */
    uint32_t hist[128] = {0};
    uint32_t valid_cnt = 0;
    for (uint32_t u = 0; u < n_sl; u++) {
        uint32_t idx = (uint32_t)((*demod_seq + u) % geom->slices);
        uint32_t slen = (ring->ctrl[idx] >> 16) & 0x3fffu;
        if (slen < 4096u) {
            sc->sl_valid[u] = 0;
            sc->sl_pwr[u] = 0;
            continue;
        }
        const uint32_t *sp = (const uint32_t *)(slices_base + (size_t)idx * (size_t)geom->slice_bytes);
        if (sp[0] & 0xc000c000u) {
            sc->sl_valid[u] = 0;
            sc->sl_pwr[u] = 0;
            continue;
        }
        sc->sl_valid[u] = 1;
        uint32_t nw = slen / 4u;
        uint64_t p_acc = 0;
        uint32_t samples = 0;
        for (uint32_t k = 0; k < nw; k += 32u) {
            uint32_t w = sp[k];
            int32_t qv = (int32_t)(w & 0x3fffu), iv = (int32_t)((w >> 16) & 0x3fffu);
            if (qv >= 8192) qv -= 16384;
            if (iv >= 8192) iv -= 16384;
            int32_t di = iv - mi, dq = qv - mq;
            p_acc += (uint64_t)(di * di + dq * dq);
            samples++;
        }
        uint32_t pwr = samples ? (uint32_t)(p_acc / samples) : 0u;
        sc->sl_pwr[u] = pwr;
        hist[pwr_to_log_bin(pwr)]++;
        valid_cnt++;
    }
    sc->slices_scanned += valid_cnt;
    if (valid_cnt < 4u) {
        *demod_seq = end_seq;
        return;
    }

    /* 25th-percentile noise floor */
    uint32_t target = valid_cnt / 4u;
    uint32_t acc = 0, p25_bin = 0;
    for (uint32_t b = 0; b < 128u; b++) {
        acc += hist[b];
        if (acc >= target) { p25_bin = b; break; }
    }
    uint32_t noise_pwr = log_bin_to_pwr(p25_bin);
    /* +4.0 dB burst trigger (2.5x noise power) so weak subchannel bursts inside 320 MHz trigger cleanly */
    uint32_t thresh_pwr = noise_pwr * 2u + (noise_pwr >> 1) + 8u;

    uint64_t next_seq = end_seq;
    uint32_t u = 0;
    while (u < n_sl && !(*demod_write_err)) {
        if (g_stop || (stop_deadline_s > 0.0 && now_s() >= stop_deadline_s)) {
            next_seq = end_seq;
            break;
        }
        if (!sc->sl_valid[u] || sc->sl_pwr[u] <= thresh_pwr) {
            u++;
            continue;
        }
        uint32_t u0 = u, u1 = u + 1u, last_hot = u, hot_cnt = 1u;
        uint32_t gap_valid = 0u;
        while (u1 < n_sl) {
            if (!sc->sl_valid[u1]) {
                u1++;
                continue;
            }
            if (sc->sl_pwr[u1] > thresh_pwr) {
                last_hot = u1;
                hot_cnt++;
                gap_valid = 0u;
            } else {
                gap_valid++;
                if (gap_valid > DEMOD_MERGE_GAP_SLICES) break;
            }
            u1++;
        }
        u = u1;
        if (hot_cnt < DEMOD_MIN_HOT_SLICES) continue;

        uint32_t pad0 = (u0 > DEMOD_PAD_SLICES) ? (u0 - DEMOD_PAD_SLICES) : 0u;
        uint32_t pad1 = (last_hot + 1u + DEMOD_PAD_SLICES < n_sl) ? (last_hot + 1u + DEMOD_PAD_SLICES) : n_sl;

        /* If an active RF burst touches the very end of our window and we are not force-flushing
         * before a frequency hop, defer this unfinished burst to the next drain cycle so it is
         * never split across two buffers (unless the burst already exceeds half the scan limit). */
        if (!force_flush && (last_hot + DEMOD_PAD_SLICES >= n_sl) && (pad0 > 0u) &&
            ((n_sl - pad0) < (DEMOD_MAX_SCAN_SLICES / 2u))) {
            next_seq = *demod_seq + pad0;
            break;
        }

        /* Process [pad0 .. pad1) in chunks of up to DEMOD_MAX_BURST_SLICES with 32-slice overlap */
        uint32_t seg = pad0;
        while (seg < pad1 && !(*demod_write_err)) {
            if (g_stop || (stop_deadline_s > 0.0 && now_s() >= stop_deadline_s)) break;
            uint32_t seg_end = seg + DEMOD_MAX_BURST_SLICES;
            if (seg_end > pad1) seg_end = pad1;

            size_t demod_len = 0;
            for (uint32_t v = seg; v < seg_end; v++) {
                if (!sc->sl_valid[v]) continue;
                uint32_t idx = (uint32_t)((*demod_seq + v) % geom->slices);
                uint32_t slen = (ring->ctrl[idx] >> 16) & 0x3fffu;
                size_t ws = slen / 4u;
                if (demod_len + ws > sc->buf_cap_words) break;
                const uint32_t *sp = (const uint32_t *)(slices_base + (size_t)idx * (size_t)geom->slice_bytes);
                memcpy(sc->buf + demod_len, sp, ws * 4u);
                demod_len += ws;
            }

            if (demod_len >= 400u * (span_mhz / 20u)) {
                uint64_t b_off_us = ((uint64_t)seg * (uint64_t)(geom->slice_bytes / 4u)) / (uint64_t)span_mhz;
                struct mt7996_demod_emit dctx;
                dctx.mux = mux;
                dctx.write_err = demod_write_err;
                dctx.bytes_sent = bytes_sent;
                dctx.frames_decoded = frames_decoded;
                wc_ofdm_process_dense14(demod, sc->buf, demod_len,
                                        mean_i, mean_q, 0,
                                        win_start_us + b_off_us, cur_mhz, hop_cal,
                                        on_mt7996_demod_frame, &dctx);
                sc->bursts_processed++;
            }

            if (seg_end >= pad1) break;
            seg = (seg_end > 32u) ? (seg_end - 32u) : seg_end;
        }
    }

    *demod_seq = next_seq;
}

/* ---- Selftest ---- */
static int selftest(void) {
    uint32_t raw1k[NFFT_1024] = {0};
    float re1k[NFFT_1024], im1k[NFFT_1024];
    fft_init();

    /* 1. Zero input must produce zero spectrum */
    for (int k = 0; k < NFFT_1024; k++) re1k[k] = im1k[k] = 999.0f;
    if (prepare_iq_n(raw1k, re1k, im1k, NFFT_1024, hann1k) != 0) return 1;
    fft1024(re1k, im1k);
    for (int k = 0; k < NFFT_1024; k++)
        if (re1k[k] != 0.0f || im1k[k] != 0.0f) return 2;

    /* 2. Synthetic 1024-pt positive-frequency tone at bin +128 (I in [29:16], Q in [13:0], non-inverted) */
    for (int k = 0; k < NFFT_1024; k++) {
        float angle = 2.0f * (float)M_PI * 128 * k / NFFT_1024;
        int32_t iv = (int32_t)lrintf(2000.0f * cosf(angle));
        int32_t qv = (int32_t)lrintf(2000.0f * sinf(angle));
        raw1k[k] = (((uint32_t)iv & 0x3fffu) << 16) | ((uint32_t)qv & 0x3fffu);
    }
    if (prepare_iq_n(raw1k, re1k, im1k, NFFT_1024, hann1k) != 0) return 3;
    fft1024(re1k, im1k);
    int peak1k = 0;
    for (int k = 1; k < NFFT_1024; k++)
        if (hypotf(re1k[k], im1k[k]) > hypotf(re1k[peak1k], im1k[peak1k])) peak1k = k;
    if (peak1k != 128) return 4;

    /* 3. Spare-bit corruption check */
    raw1k[0] |= 0x80000000u;
    if (prepare_iq_n(raw1k, re1k, im1k, NFFT_1024, hann1k) == 0) return 5;

    /* 4. Synthetic 2048-pt tone at bin +256 (320 Msps mode, 156.25 kHz RBW) */
    uint32_t raw2k[NFFT_2048] = {0};
    float re2k[NFFT_2048], im2k[NFFT_2048], db2k[NFFT_2048];
    for (int k = 0; k < NFFT_2048; k++) {
        float angle = 2.0f * (float)M_PI * 256 * k / NFFT_2048;
        int32_t iv = (int32_t)lrintf(2000.0f * cosf(angle));
        int32_t qv = (int32_t)lrintf(2000.0f * sinf(angle));
        raw2k[k] = (((uint32_t)iv & 0x3fffu) << 16) | ((uint32_t)qv & 0x3fffu);
    }
    if (prepare_iq_n(raw2k, re2k, im2k, NFFT_2048, hann2k) != 0) return 6;
    fft2048(re2k, im2k);
    int peak2k = 0;
    for (int k = 1; k < NFFT_2048; k++)
        if (hypotf(re2k[k], im2k[k]) > hypotf(re2k[peak2k], im2k[peak2k])) peak2k = k;
    if (peak2k != 256) return 7;

    /* 5. DC notch check (2048-pt) */
    for (int k = 0; k < NFFT_2048; k++) db2k[k] = -95.0f;
    for (int k = 1021; k <= 1027; k++) db2k[k] = -40.0f;
    apply_dc_notch_n(db2k, NFFT_2048);
    for (int k = 1021; k <= 1027; k++)
        if (fabsf(db2k[k] - (-95.0f)) > 0.1f) return 8;

    /* 6. Hop parsing */
    uint16_t test_hops[MAX_HOPS];
    if (parse_hops("6g320", test_hops, MAX_HOPS) != 4 || test_hops[0] != 6105) return 9;
    if (parse_hops("tri320", test_hops, MAX_HOPS) != 8 || test_hops[4] != 6105) return 10;

    /* 7. WC Binary Mux Type 2 FFT + Type 3 Stats packet wire-format check */
    uint8_t pkt[7 + 14 + NFFT_2048 * 4];
    size_t n2 = build_wc_fft_pkt(pkt, 123456789ULL, 6105, 320, NFFT_2048, db2k, db2k);
    if (n2 != 7 + 14 + NFFT_2048 * 4) return 11;
    uint32_t plen = 0; uint16_t cmhz = 0, rmsps = 0, nf = 0; int16_t b0 = 0;
    memcpy(&plen, pkt + 3, 4);
    memcpy(&cmhz, pkt + 15, 2);
    memcpy(&rmsps, pkt + 17, 2);
    memcpy(&nf, pkt + 19, 2);
    memcpy(&b0, pkt + 21, 2);
    if (pkt[0] != 'W' || pkt[1] != 'C' || pkt[2] != 2 || plen != 14 + NFFT_2048 * 4) return 12;
    if (cmhz != 6105 || rmsps != 320 || nf != NFFT_2048 || b0 != -950) return 13;

    uint8_t sp[7 + 20];
    size_t n3 = build_wc_stats_pkt(sp, 987654u);
    uint32_t slen = 0, bps = 0;
    memcpy(&slen, sp + 3, 4);
    memcpy(&bps, sp + 7 + 16, 4);
    if (n3 != 27 || sp[0] != 'W' || sp[1] != 'C' || sp[2] != 3 || slen != 20 || bps != 987654u) return 14;

    puts("MT7996 W1700K DSP selftest passed (zero input, tone 1024/2048, spare-bits, DC notch, sweeps, WC Type 2/3 mux)");
    return 0;
}

int main(int argc, char **argv) {
    if (argc == 2 && !strcmp(argv[1], "--selftest")) return selftest();
    if (argc == 2 && !strcmp(argv[1], "--protocol")) {
        puts("WLC_MT7996_SDR_SESSION_V1");
        return 0;
    }

    const char *dev_path = "/dev/w1700k-sdr";
    const char *fw_dir = "/usr/local/lib/wc-mt7996-sdr/firmware";
    const char *eeprom_path = "/dev/ubi0_2";
    double dur = 3.0;
    int mux = 0;
    int mux_v2 = 0;
    int raw_db = 0;
    int iq_demod = 0;
    int init_only = 0;
    int do_reset = 0;
    double dwell_ms = -1.0;
    uint16_t center_mhz = 5250;
    uint16_t span_mhz = 160;
    int frames_per_hop = 0;
    double target_fps = 0.0;
    float cal_offset = NAN;
    const char *session_token = NULL;
    uint16_t hops[MAX_HOPS];
    int n_hops = 0;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--mux-stdout")) mux = 1;
        else if (!strcmp(argv[i], "--mux-v2")) mux_v2 = 1;
        else if (!strcmp(argv[i], "--raw-db")) raw_db = 1;
        else if (!strcmp(argv[i], "--iq-demod") || !strcmp(argv[i], "--iq-scan")) iq_demod = 1;
        else if (!strcmp(argv[i], "--squelch-db") && i + 1 < argc) { (void)atof(argv[++i]); }
        else if (!strcmp(argv[i], "--init-only")) init_only = 1;
        else if (!strcmp(argv[i], "--reset")) do_reset = 1;
        else if (!strcmp(argv[i], "--dwell-ms") && i + 1 < argc) dwell_ms = atof(argv[++i]);
        else if (!strcmp(argv[i], "--device") && i + 1 < argc) dev_path = argv[++i];
        else if (!strcmp(argv[i], "--fw-dir") && i + 1 < argc) fw_dir = argv[++i];
        else if (!strcmp(argv[i], "--eeprom") && i + 1 < argc) eeprom_path = argv[++i];
        else if (!strcmp(argv[i], "--session") && i + 1 < argc) {
            const char *token = argv[++i];
            if (strlen(token) != 32) return 2;
            for (int k = 0; k < 32; k++) if (!isxdigit((unsigned char)token[k])) return 2;
            session_token = token;
        }
        else if (!strcmp(argv[i], "--center") && i + 1 < argc) center_mhz = (uint16_t)atoi(argv[++i]);
        else if ((!strcmp(argv[i], "--span") || !strcmp(argv[i], "--rate")) && i + 1 < argc) span_mhz = (uint16_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) {
            frames_per_hop = atoi(argv[++i]);
            if (frames_per_hop < 1 || frames_per_hop > 256) { fprintf(stderr, "invalid --frames\n"); return 2; }
        }
        else if ((!strcmp(argv[i], "--sweep") || !strcmp(argv[i], "--hops") || !strcmp(argv[i], "--centers")) && i + 1 < argc) {
            n_hops = parse_hops(argv[++i], hops, MAX_HOPS);
            if (n_hops <= 0) { fprintf(stderr, "invalid sweep/hops spec\n"); return 2; }
        }
        else if (!strcmp(argv[i], "--fps") && i + 1 < argc) target_fps = atof(argv[++i]);
        else if ((!strcmp(argv[i], "--duration") || !strcmp(argv[i], "--dur")) && i + 1 < argc) dur = atof(argv[++i]);
        else if (!strcmp(argv[i], "--cal-db") && i + 1 < argc) cal_offset = (float)atof(argv[++i]);
        else if (argv[i][0] != '-') dur = atof(argv[i]);
    }

    if (span_mhz != 40 && span_mhz != 80 && span_mhz != 160 && span_mhz != 320) {
        fprintf(stderr, "invalid --span/--rate %u (supported: 40, 80, 160, 320)\n", span_mhz);
        return 2;
    }
    if (n_hops == 0) { hops[0] = center_mhz; n_hops = 1; }
    if (frames_per_hop == 0) frames_per_hop = iq_demod ? 4 : ((n_hops > 1) ? 8 : 1);
    if (dwell_ms < 0.0) dwell_ms = (iq_demod && n_hops > 1) ? 105.0 : 0.0;
    if (iq_demod && target_fps <= 0.0) target_fps = 40.0;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGPIPE, &sa, NULL);
    sa.sa_handler = on_usr1;
    sigaction(SIGUSR1, &sa, NULL);

    int ctl_fd = open(dev_path, do_reset ? (O_RDONLY | O_CLOEXEC) : O_RDWR);
    if (ctl_fd < 0) { perror(dev_path); return 1; }
    if (flock(ctl_fd, LOCK_EX | LOCK_NB) != 0) {
        perror("W1700K SDR device already owned");
        close(ctl_fd);
        return 1;
    }
    if (do_reset) {
        (void)ioctl(ctl_fd, W1700K_SDR_ACQUIRE_HOST, 0UL);
        struct w1700k_sdr_reset rst;
        memset(&rst, 0, sizeof(rst));
        int rc = ioctl(ctl_fd, W1700K_SDR_RESET_MT, &rst);
        int err = (rc < 0) ? errno : 0;
        if (rc == 0) {
            usleep(50000);
            (void)ioctl(ctl_fd, W1700K_SDR_ACQUIRE_HOST, 0UL);
        }
        close(ctl_fd);
        if (rc < 0) {
            fprintf(stderr, "W1700K_SDR_RESET_MT failed: %s (%d)\n", strerror(err), err);
            return 1;
        }
        printf("{\"op\":\"reset\",\"was_dma_exposed\":%u,\"rings_released\":%u,\"stop_observe\":%d,\"fw_state_after\":\"0x%08x\",\"owner_after\":\"0x%08x\"}\n",
               rst.was_dma_exposed, rst.rings_released, rst.stop_observe, rst.fw_state_after, rst.owner_after);
        return 0;
    }

    struct w1700k_sdr_info info;
    memset(&info, 0, sizeof(info));
    if (ioctl(ctl_fd, W1700K_SDR_GET_INFO, &info) < 0) {
        perror("W1700K_SDR_GET_INFO");
        close(ctl_fd);
        return 1;
    }
    if (info.abi_version != W1700K_SDR_ABI_VERSION) {
        fprintf(stderr, "ABI mismatch: driver=%u expected=%u\n", info.abi_version, W1700K_SDR_ABI_VERSION);
        close(ctl_fd);
        return 1;
    }

    if (ensure_radio_up(ctl_fd, fw_dir, eeprom_path, !mux) != 0) {
        close(ctl_fd);
        return 1;
    }

    if (init_only) {
        static const uint16_t def_mhz[3] = { 2442, 5250, 6105 };
        for (int b = 0; b < 3; b++) {
            if (configure_band(ctl_fd, b, def_mhz[b], span_mhz) != 0) {
                fprintf(stderr, "configure band %d failed\n", b);
                close(ctl_fd);
                return 1;
            }
        }
        if (wm_radio(ctl_fd, RADIO_OP_SELECT, 1, 0, 0, 0, "select", 5.0) != 0) {
            close(ctl_fd);
            return 1;
        }
        puts("MT7996 W1700K radio initialized (firmware + EEPROM + BRINGUP + 3 bands ready)");
        close(ctl_fd);
        return 0;
    }

    /* Configure every band referenced by hops[] */
    int band_used[3] = {0, 0, 0};
    uint16_t band_init_mhz[3] = { 2442, 5250, 6105 };
    for (int i = 0; i < n_hops; i++) {
        int b = band_for_mhz(hops[i]);
        if (b < 0) {
            fprintf(stderr, "hop %u MHz out of range\n", hops[i]);
            close(ctl_fd);
            return 2;
        }
        if (!band_used[b]) {
            band_used[b] = 1;
            band_init_mhz[b] = hops[i];
        }
    }
    for (int b = 0; b < 3; b++) {
        if (!band_used[b]) continue;
        if (configure_band(ctl_fd, b, band_init_mhz[b], span_mhz) != 0) {
            fprintf(stderr, "configure band %d @ %u MHz (%u Msps) failed\n", b, band_init_mhz[b], span_mhz);
            close(ctl_fd);
            return 1;
        }
    }
    int cur_band = band_for_mhz(hops[0]);
    uint16_t band_cur_mhz[3] = { band_init_mhz[0], band_init_mhz[1], band_init_mhz[2] };
    if (wm_radio(ctl_fd, RADIO_OP_SELECT, (uint32_t)cur_band, 0, 0, 0, "select", 5.0) != 0) {
        close(ctl_fd);
        return 1;
    }

    /* Open second fd for STREAM_RX + mmap ring */
    int stream_fd = open(dev_path, O_RDWR);
    if (stream_fd < 0) { perror("open stream_fd"); close(ctl_fd); return 1; }

    struct w1700k_sdr_stream_rx geom;
    memset(&geom, 0, sizeof(geom));
    if (ioctl(stream_fd, W1700K_SDR_STREAM_RX, &geom) < 0) {
        perror("W1700K_SDR_STREAM_RX geom");
        close(stream_fd); close(ctl_fd);
        return 1;
    }
    size_t ring_bytes = (size_t)geom.header_bytes + (size_t)geom.slices * (size_t)geom.slice_bytes;
    void *ring_map = mmap(NULL, ring_bytes, PROT_READ, MAP_SHARED, stream_fd, 0);
    if (ring_map == MAP_FAILED) {
        perror("mmap /dev/w1700k-sdr");
        close(stream_fd); close(ctl_fd);
        return 1;
    }
    const struct w1700k_sdr_stream_ring *ring = (const struct w1700k_sdr_stream_ring *)ring_map;
    const uint8_t *slices_base = (const uint8_t *)ring_map + geom.header_bytes;

    /* Post RADIO_OP_STREAM (producer waits for GO_MAGIC) */
    uint32_t stream_req = 0;
    if (wm_radio_post(ctl_fd, RADIO_OP_STREAM, RADIO_PACKING_RAW, RADIO_STREAM_PATHS_ONE, 0, 0, &stream_req) != 0) {
        munmap(ring_map, ring_bytes);
        close(stream_fd); close(ctl_fd);
        return 1;
    }

    /* Launch pump thread */
    struct pump_ctx pctx;
    memset(&pctx, 0, sizeof(pctx));
    pctx.stream_fd = stream_fd;
    pctx.timeout_ms = (dur > 0.0) ? (uint32_t)((dur + 5.0) * 1000.0) : W1700K_SDR_STREAM_TIMEOUT_MAX;
    if (pctx.timeout_ms > W1700K_SDR_STREAM_TIMEOUT_MAX) pctx.timeout_ms = W1700K_SDR_STREAM_TIMEOUT_MAX;
    pthread_t pump_tid;
    if (pthread_create(&pump_tid, NULL, pump_thread_fn, &pctx) != 0) {
        perror("pthread_create pump");
        munmap(ring_map, ring_bytes);
        close(stream_fd); close(ctl_fd);
        return 1;
    }

    /* Wait for first completions to arrive */
    uint64_t last_seq = __atomic_load_n(&ring->completed, __ATOMIC_ACQUIRE);
    double wait_end = now_s() + 3.0;
    while (!g_stop && !pctx.finished && now_s() < wait_end) {
        uint64_t cur = __atomic_load_n(&ring->completed, __ATOMIC_ACQUIRE);
        if (cur > last_seq + 2) { last_seq = cur; break; }
        usleep(1000);
    }

    fft_init();
    int cur_nfft = (span_mhz >= 320) ? NFFT_2048 : NFFT_1024;
    const float *cur_win = (cur_nfft == NFFT_2048) ? hann2k : hann1k;

    uint32_t raw[NFFT_2048];
    float re[NFFT_2048], im[NFFT_2048], cur_db[NFFT_2048], hop_max_db[NFFT_2048], hop_sum_db[NFFT_2048];
    static float avg_db[MAX_HOPS][NFFT_2048];
    int has_avg[MAX_HOPS] = {0};
    uint8_t pkt[7 + 14 + NFFT_2048 * 4];

    uint64_t i0, t0, i1, t1;
    read_cpu(&i0, &t0);
    double s0 = now_s(), last_stats = s0;
    int frames = 0, sweeps = 0, bad14 = 0, failed = 0;
    uint64_t bytes_sent = 0, frames_decoded = 0;
    uint64_t hop_seq = 0;
    wc_ofdm_ctx_t *demod = iq_demod ? wc_ofdm_create(span_mhz) : NULL;
    struct demod_ring_scratch *dsc = demod ? (struct demod_ring_scratch *)calloc(1, sizeof(*dsc)) : NULL;
    if (dsc) {
        dsc->buf_cap_words = (size_t)DEMOD_MAX_BURST_SLICES * (size_t)(geom.slice_bytes / 4u);
        dsc->buf = (uint32_t *)malloc(dsc->buf_cap_words * sizeof(uint32_t));
        if (!dsc->buf) { free(dsc); dsc = NULL; }
    }
    if (demod && !dsc) { wc_ofdm_destroy(demod); demod = NULL; }
    int demod_write_err = 0;
    uint64_t demod_seq = last_seq;
    double hop_enter_s = s0;
    float peak_db = -999.0f;
    float floor_db_sum = 0.0f;
    int floor_db_cnt = 0;
    int hop_idx = 0;

    if (mux && mux_v2) {
        if (emit_mt7996_mux_v2_hello(STDOUT_FILENO, span_mhz, session_token, &bytes_sent) < 0) {
            failed = 1;
        }
    }

    while (!failed && !g_stop && !pctx.finished && (dur <= 0.0 || (now_s() - s0) < dur)) {
        double ft0 = now_s();
        uint16_t cur_mhz = hops[hop_idx];
        uint64_t hop_ts_us = wall_us();
        int target_band = band_for_mhz(cur_mhz);
        float hop_cal = isnan(cal_offset) ? (raw_db ? 0.0f : default_cal_db(cur_mhz)) : cal_offset;

        int retuned = 0;
        if (target_band != cur_band) {
            if (rf_cmd(ctl_fd, RF_BAND, (uint32_t)target_band, 0, 0, NULL) != 0) {
                failed = 1; break;
            }
            cur_band = target_band;
            retuned = 1;
        }
        if (band_cur_mhz[cur_band] != cur_mhz) {
            uint64_t lo_hz = (uint64_t)cur_mhz * 1000000ULL;
            if (rf_cmd(ctl_fd, RF_TUNE, (uint32_t)cur_band,
                       (uint32_t)(lo_hz & 0xFFFFFFFFu), (uint32_t)(lo_hz >> 32), NULL) != 0) {
                failed = 1; break;
            }
            band_cur_mhz[cur_band] = cur_mhz;
            retuned = 1;
        }
        if (retuned) {
            /* Discard transient slices after mid-stream retune/band-switch */
            uint64_t mark = __atomic_load_n(&ring->completed, __ATOMIC_ACQUIRE) + 16u;
            double dl = now_s() + 0.5;
            while (!g_stop && !pctx.finished && now_s() < dl) {
                uint64_t c = __atomic_load_n(&ring->completed, __ATOMIC_ACQUIRE);
                if (c >= mark) { last_seq = c; break; }
                usleep(200);
            }
            demod_seq = last_seq;
            hop_enter_s = now_s();
            hop_ts_us = wall_us();
        }

        for (int j = 0; j < cur_nfft; j++) { hop_max_db[j] = -999.0f; hop_sum_db[j] = 0.0f; }

        int got_f = 0;
        for (int f = 0; f < frames_per_hop && !g_stop && !pctx.finished; f++) {
            double dl = now_s() + 1.0;
            uint64_t cur_seq = last_seq;
            while (!g_stop && !pctx.finished && now_s() < dl) {
                cur_seq = __atomic_load_n(&ring->completed, __ATOMIC_ACQUIRE);
                if (cur_seq > last_seq) break;
                usleep(200);
            }
            if (cur_seq <= last_seq) { failed = 1; break; }
            last_seq = cur_seq;
            uint32_t idx = (uint32_t)((cur_seq - 1) % geom.slices);
            uint32_t ctrl = ring->ctrl[idx];
            uint32_t slen = (ctrl >> 16) & 0x3fffu;
            if (slen < (uint32_t)(cur_nfft * 4)) continue;

            const uint32_t *slice_ptr = (const uint32_t *)(slices_base + (size_t)idx * (size_t)geom.slice_bytes);
            memcpy(raw, slice_ptr, (size_t)cur_nfft * 4u);
            if (prepare_iq_n(raw, re, im, cur_nfft, cur_win) != 0) { bad14++; continue; }
            if (cur_nfft == NFFT_2048) fft2048(re, im);
            else fft1024(re, im);

            for (int j = 0; j < cur_nfft; j++) {
                int sj = (j + cur_nfft / 2) & (cur_nfft - 1);
                float mag = sqrtf(re[sj] * re[sj] + im[sj] * im[sj]) / (float)cur_nfft;
                cur_db[j] = 20.0f * log10f(mag > 1e-6f ? mag : 1e-6f) + hop_cal;
            }
            apply_dc_notch_n(cur_db, cur_nfft);
            for (int j = 0; j < cur_nfft; j++) {
                if (cur_db[j] > hop_max_db[j]) hop_max_db[j] = cur_db[j];
                hop_sum_db[j] += cur_db[j];
            }
            got_f++;
        }
        if (failed || got_f == 0) break;

        if (!has_avg[hop_idx]) {
            for (int j = 0; j < cur_nfft; j++) avg_db[hop_idx][j] = hop_sum_db[j] / (float)got_f;
            has_avg[hop_idx] = 1;
        } else {
            for (int j = 0; j < cur_nfft; j++)
                avg_db[hop_idx][j] = 0.85f * avg_db[hop_idx][j] + 0.15f * (hop_sum_db[j] / (float)got_f);
        }
        for (int j = 0; j < cur_nfft; j++) {
            if (hop_max_db[j] > peak_db) peak_db = hop_max_db[j];
            floor_db_sum += avg_db[hop_idx][j];
            floor_db_cnt++;
        }

        if (mux) {
            uint64_t sample_ts_us = wall_us();
            if (mux_v2) {
                if (emit_mt7996_mux_v2_hop_meta(STDOUT_FILENO, ++hop_seq, hop_ts_us, sample_ts_us,
                                                cur_mhz, span_mhz, (uint16_t)cur_nfft,
                                                &bytes_sent) < 0) {
                    break;
                }
            }
            size_t nbytes = build_wc_fft_pkt(pkt, sample_ts_us, cur_mhz, span_mhz,
                                             (uint16_t)cur_nfft, hop_max_db, avg_db[hop_idx]);
            if (write_all(STDOUT_FILENO, pkt, nbytes) < 0) break;
            bytes_sent += nbytes;

            double nm = now_s();
            if (nm - last_stats >= 1.0) {
                last_stats = nm;
                uint8_t sp[7 + 20];
                uint32_t bps = (uint32_t)(bytes_sent / ((nm - s0) > 0.001 ? (nm - s0) : 0.001));
                size_t sn = build_wc_stats_pkt(sp, bps);
                if (write_all(STDOUT_FILENO, sp, sn) < 0) break;
            }
        }
        frames++;

        if (target_fps > 0.0) {
            double want = 1.0 / target_fps;
            double spent = now_s() - ft0;
            if (spent < want) usleep((useconds_t)((want - spent) * 1e6));
        }

        int ready_to_hop = (n_hops <= 1) || (dwell_ms <= 0.0) ||
                           (((now_s() - hop_enter_s) * 1000.0) >= dwell_ms);
        if (demod && dsc) {
            drain_ring_demod(demod, dsc, ring, slices_base, &geom, &demod_seq,
                             span_mhz, cur_mhz, hop_cal, mux,
                             &demod_write_err, &bytes_sent, &frames_decoded,
                             (n_hops > 1 && ready_to_hop) ? 1 : 0,
                             (n_hops > 1 && dwell_ms > 0.0)
                                 ? (hop_enter_s + (dwell_ms / 1000.0) * 1.4)
                                 : (now_s() + 0.065));
            if (demod_write_err) break;
        }

        if (n_hops > 1 && ready_to_hop) {
            hop_idx++;
            if (hop_idx >= n_hops) { hop_idx = 0; sweeps++; }
            hop_enter_s = now_s();
        }
    }

    if (demod && dsc && !demod_write_err && !failed) {
        uint16_t cur_mhz = hops[hop_idx];
        float hop_cal = isnan(cal_offset) ? (raw_db ? 0.0f : default_cal_db(cur_mhz)) : cal_offset;
        drain_ring_demod(demod, dsc, ring, slices_base, &geom, &demod_seq,
                         span_mhz, cur_mhz, hop_cal, mux,
                         &demod_write_err, &bytes_sent, &frames_decoded, 1,
                         (dur > 0.0) ? (s0 + dur + 0.35) : (now_s() + 0.25));
    }

    if (demod) {
        fprintf(stderr, "MT7996 iq-demod (%u Msps): frames_decoded=%llu bursts=%llu slices_scanned=%llu\n",
                span_mhz, (unsigned long long)frames_decoded,
                (unsigned long long)(dsc ? dsc->bursts_processed : 0),
                (unsigned long long)(dsc ? dsc->slices_scanned : 0));
        wc_ofdm_destroy(demod);
    }
    if (dsc) {
        free(dsc->buf);
        free(dsc);
    }

    /* Stop pump thread cleanly (causes kernel driver to write STOP_MAGIC and drain) */
    if (!pctx.finished) pthread_kill(pump_tid, SIGUSR1);
    pthread_join(pump_tid, NULL);

    /* Wait for WM RADIO_OP_STREAM to finish and release capture route */
    uint32_t stream_res = 0;
    wm_radio_wait(ctl_fd, stream_req, "stream", 6.0, &stream_res);

    double dt = now_s() - s0;
    read_cpu(&i1, &t1);
    double cpu_pct = 100.0 * (1.0 - (double)(i1 - i0) / (double)(t1 - t0 ? t1 - t0 : 1));
    float avg_floor = floor_db_cnt ? (floor_db_sum / (float)floor_db_cnt) : -999.0f;

    if (n_hops > 1) {
        fprintf(mux ? stderr : stdout,
                "MT7996 %dx%uMHz (NFFT=%d, N=%d) sweep: %d hops (%d sweeps) in %.2fs = %.2f sweeps/s | bufs=%llu bad14=%d | peak=%.1f avg=%.1f %s | CPU=%.2f%%\n",
                n_hops, span_mhz, cur_nfft, frames_per_hop, frames, sweeps, dt,
                sweeps / (dt > 0.001 ? dt : 0.001),
                (unsigned long long)pctx.srx.buffers, bad14, peak_db, avg_floor,
                raw_db ? "dB" : "dBm", cpu_pct);
    } else {
        fprintf(mux ? stderr : stdout,
                "MT7996 %uMHz@%uMHz (NFFT=%d, N=%d): %d frames in %.2fs = %.1f FFTs/sec | bufs=%llu bad14=%d | peak=%.1f avg=%.1f %s | CPU=%.2f%%\n",
                span_mhz, hops[0], cur_nfft, frames_per_hop, frames, dt,
                frames / (dt > 0.001 ? dt : 0.001),
                (unsigned long long)pctx.srx.buffers, bad14, peak_db, avg_floor,
                raw_db ? "dB" : "dBm", cpu_pct);
    }

    munmap(ring_map, ring_bytes);
    close(stream_fd);
    close(ctl_fd);
    return failed;
}
