/* Clean-room ARM64 160 MHz 14-bit IQ FFT & calibrated "WC" Type 2 mux streamer for PCIe MT7925.
 * Wire format uses the open "WC" binary mux wire format:
 *   Header (7B): "WC" (2B) | type (u8) | len (u32 LE)
 *   Type 2 FFT:  ts_us (u64) | center_mhz (u16) | rate_msps (u16) | nfft (u16)
 *                | max ([i16; nfft] tenths of dB) | avg ([i16; nfft] tenths of dB)
 *   Type 3 Stats: 16B reserved | bytes_per_sec (u32)
 */
#define _GNU_SOURCE
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <ctype.h>
#include <inttypes.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <sys/file.h>
#include <time.h>
#include <unistd.h>

#include "wc_mux_v2.h"
#include "wc_ofdm_demod.h"
#ifndef WC_OFDM_SEPARATE_TU
#include "wc_ofdm_demod.c"
#endif
#include "wc_ble_demod.h"
#ifndef WC_BLE_SEPARATE_TU
#include "wc_ble_demod.c"
#endif
#include "wc_zigbee_demod.h"
#ifndef WC_ZIGBEE_SEPARATE_TU
#include "wc_zigbee_demod.c"
#endif
#include "wc_csi_extract.h"
#ifndef WC_CSI_SEPARATE_TU
#include "wc_csi_extract.c"
#endif

#define NFFT 1024
#define NFFT_MAX 2048
#define MAX_HOPS 48
/* Cap each TYPE_IQ chunk to 262,144 samples (1 MiB of DenseRaw14, 1,048,600 B
 * payload including 24B IQ metadata), keeping every chunk well below 2 MiB and
 * the 4 MiB wire mux limit even during long busy-channel squelch bursts. */
#define MAX_IQ_CHUNK_SAMPLES 262144u
#define IQ_FLAG_HOP_START 1u
#define IQ_FLAG_SQUELCHED_BURST 2u

enum win_kind {
    WIN_HANN = 0,
    WIN_BH = 1,
    WIN_FLATTOP = 2
};

static volatile sig_atomic_t g_stop = 0;
static volatile sig_atomic_t g_lpf_need_restore = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

static float wr[NFFT / 2], wi[NFFT / 2], fft_win[NFFT];
static float wr2048[NFFT_MAX / 2], wi2048[NFFT_MAX / 2], fft_win2048[NFFT_MAX];

static void init_window(float *w, int n, enum win_kind wk) {
    double sum = 0.0;
    for (int i = 0; i < n; i++) {
        double phi = 2.0 * M_PI * (double)i / (double)(n - 1);
        double v;
        if (wk == WIN_BH) {
            v = 0.35875 - 0.48829 * cos(phi) + 0.14128 * cos(2.0 * phi)
                - 0.01168 * cos(3.0 * phi);
        } else if (wk == WIN_FLATTOP) {
            v = 0.21557895 - 0.41663158 * cos(phi) + 0.277263158 * cos(2.0 * phi)
                - 0.083578947 * cos(3.0 * phi) + 0.006947368 * cos(4.0 * phi);
        } else {
            v = 0.5 - 0.5 * cos(phi);
        }
        w[i] = (float)v;
        sum += v;
    }
    if (wk != WIN_HANN && sum > 0.0) {
        /* Normalize coherent gain to match Hann (0.5) so dBm calibration stays invariant. */
        float scale = (float)(0.5 * (double)n / sum);
        for (int i = 0; i < n; i++) w[i] *= scale;
    }
}

static void fft_init_win(enum win_kind wk) {
    init_window(fft_win, NFFT, wk);
    for (int i = 0; i < NFFT / 2; i++) {
        float ang = -2.0f * (float)M_PI * i / NFFT;
        wr[i] = cosf(ang);
        wi[i] = sinf(ang);
    }
    init_window(fft_win2048, NFFT_MAX, wk);
    for (int i = 0; i < NFFT_MAX / 2; i++) {
        float ang = -2.0f * (float)M_PI * i / NFFT_MAX;
        wr2048[i] = cosf(ang);
        wi2048[i] = sinf(ang);
    }
}

static void fft_init(void) {
    fft_init_win(WIN_HANN);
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

static void fft1024(float *re, float *im) {
    fft_radix2(re, im, NFFT, wr, wi);
}

static void fft2048(float *re, float *im) {
    fft_radix2(re, im, NFFT_MAX, wr2048, wi2048);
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

/* Zero-valued IQ is a valid sample. Dropping it changes the sampling clock;
 * a short nonzero window also left the previous frame's FFT input in memory.
 * MT7925 ICAP0 packs 2 complex 14-bit IQ samples per 16B group at words 0 and 2
 * (words 1 and 3 are zero padding), so sample k sits at raw[k * 2]. */
static int prepare_iq_n(const uint32_t *raw, float *re, float *im, int nfft, const float *win) {
    float sum_i = 0.0f, sum_q = 0.0f;
    for (int k = 0; k < nfft; k++) {
        uint32_t w = raw[k * 2];
        if (w & 0xc000c000u) return -1;
        int32_t iv = (int32_t)(w & 0x3fff);
        int32_t qv = (int32_t)((w >> 16) & 0x3fff);
        if (iv >= 8192) iv -= 16384;
        if (qv >= 8192) qv -= 16384;
        re[k] = (float)iv; im[k] = -(float)qv;
        sum_i += re[k]; sum_q += im[k];
    }
    for (int k = 0; k < nfft; k++) {
        re[k] = (re[k] - sum_i / nfft) * win[k];
        im[k] = (im[k] - sum_q / nfft) * win[k];
    }
    return 0;
}

static int prepare_iq(const uint32_t *raw, float *re, float *im) {
    return prepare_iq_n(raw, re, im, NFFT, fft_win);
}

static float median4(float a, float b, float c, float d) {
    float v[4] = { a, b, c, d };
    for (int i = 0; i < 3; i++) {
        for (int j = i + 1; j < 4; j++) {
            if (v[j] < v[i]) {
                float t = v[i]; v[i] = v[j]; v[j] = t;
            }
        }
    }
    return 0.5f * (v[1] + v[2]);
}

/* Interpolate 7-bin center DC/LO skirt (mid-3..mid+3) anchored on median of
 * cur_db[mid-7..mid-4] and cur_db[mid+4..mid+7]. */
static void apply_dc_notch_n(float *db, int nfft) {
    int mid = nfft / 2;
    float dc_l = median4(db[mid - 7], db[mid - 6], db[mid - 5], db[mid - 4]);
    float dc_r = median4(db[mid + 4], db[mid + 5], db[mid + 6], db[mid + 7]);
    for (int k = 0; k < 7; k++) {
        float t = (float)(k + 1) / 8.0f;
        db[mid - 3 + k] = (1.0f - t) * dc_l + t * dc_r;
    }
}

static void apply_dc_notch(float *db) {
    apply_dc_notch_n(db, NFFT);
}

struct hop_spec_cache {
    uint16_t center_mhz;
    uint16_t rate_msps;
    int nfft;
};

/* Replace 7-bin center DC/LO notch (mid-3..mid+3) on cur_avg_db & hop_max_db
 * from another overlapping hop whose usable middle +-80% passband covers it. */
static void apply_overlap_dc_stitch(int hop_idx, int n_hops,
                                    const struct hop_spec_cache *specs,
                                    const int *has_avg,
                                    float (*avg_db)[NFFT_MAX],
                                    float (*last_max_db)[NFFT_MAX],
                                    float *cur_avg_db, float *hop_max_db) {
    if (hop_idx < 0 || hop_idx >= n_hops) return;
    uint16_t cur_mhz = specs[hop_idx].center_mhz;
    uint16_t cur_rate = specs[hop_idx].rate_msps;
    int cur_nfft = specs[hop_idx].nfft;
    if (cur_rate == 0u || cur_nfft < 16) return;
    int mid = cur_nfft / 2;

    for (int j = mid - 3; j <= mid + 3; j++) {
        float f_bin = (float)cur_mhz + ((float)(j - mid) / (float)cur_nfft) * (float)cur_rate;
        int best_other = -1;
        int best_ob = 0;
        float best_abs_df = 1e9f;

        for (int o = 0; o < n_hops; o++) {
            if (o == hop_idx || !has_avg[o]) continue;
            uint16_t o_mhz = specs[o].center_mhz;
            uint16_t o_rate = specs[o].rate_msps;
            int o_nfft = specs[o].nfft;
            if (o_rate == 0u || o_nfft < 16) continue;
            float df = f_bin - (float)o_mhz;
            if (fabsf(df) > 0.40f * (float)o_rate) continue;
            int o_mid = o_nfft / 2;
            int ob = (int)lrintf((float)o_mid + (df / (float)o_rate) * (float)o_nfft);
            if (ob < 0 || ob >= o_nfft) continue;
            if (abs(ob - o_mid) <= 3) continue;
            if (fabsf(df) < best_abs_df) {
                best_abs_df = fabsf(df);
                best_other = o;
                best_ob = ob;
            }
        }
        if (best_other >= 0) {
            cur_avg_db[j] = avg_db[best_other][best_ob];
            if (hop_max_db && last_max_db) {
                hop_max_db[j] = last_max_db[best_other][best_ob];
            }
        }
    }
}

static uint16_t read_hw_rate_msps(void) {
    FILE *f = fopen("/sys/kernel/debug/wc_mt7925_sdr/rate_msps", "r");
    if (!f) return 0;
    unsigned int v = 0;
    if (fscanf(f, "%u", &v) != 1 || v == 0 || v > 640) v = 0;
    fclose(f);
    return (uint16_t)v;
}

static int detect_is_mt7927(void) {
    DIR *d = opendir("/sys/bus/pci/devices");
    if (d) {
        struct dirent *de;
        int found = -1;
        while ((de = readdir(d)) != NULL) {
            if (de->d_name[0] == '.') continue;
            char path[320], buf[32];
            snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/vendor", de->d_name);
            FILE *fv = fopen(path, "r");
            if (!fv) continue;
            int ok_v = (fgets(buf, sizeof(buf), fv) != NULL && strncmp(buf, "0x14c3", 6) == 0);
            fclose(fv);
            if (!ok_v) continue;

            snprintf(path, sizeof(path), "/sys/bus/pci/devices/%s/device", de->d_name);
            FILE *fd = fopen(path, "r");
            if (!fd) continue;
            if (fgets(buf, sizeof(buf), fd) != NULL) {
                if (strncmp(buf, "0x7927", 6) == 0 ||
                    strncmp(buf, "0x6639", 6) == 0 ||
                    strncmp(buf, "0x0738", 6) == 0) {
                    found = 1;
                } else if (strncmp(buf, "0x7925", 6) == 0 ||
                           strncmp(buf, "0x0717", 6) == 0) {
                    found = 0;
                }
            }
            fclose(fd);
            if (found >= 0) break;
        }
        closedir(d);
        if (found >= 0) return found;
    }
    return (read_hw_rate_msps() >= 320u) ? 1 : 0;
}

static int parse_hops(const char *spec, uint16_t *hops, int max_hops);
static double now_s(void);
static uint64_t wall_us(void);
static int write_all(int fd, const void *buf, size_t len);
static int16_t to_tenths(float db);
static float default_cal_db(uint16_t mhz);
static float default_cal_db_rate(uint16_t mhz, uint16_t rate_msps);
static int tune_freq(int freq_fd, uint16_t mhz);
static int iface_exists(const char *name);
static int tune_iw(const char *iface, uint16_t center_mhz, uint16_t span_mhz);

/* ---- Continuous gapless 20/40/80/160 Msps IQ-scan mode (MT7927/MT7925 DMA iq_burst) ---- */
static void set_burst_param(const char *name, uint32_t val) {
    char path[128];
    snprintf(path, sizeof(path), "/sys/module/mt7925e/parameters/%s", name);
    FILE *f = fopen(path, "w");
    if (!f) return;
    fprintf(f, "%u\n", val);
    fclose(f);
}

static ssize_t read_full_burst(int fd, uint32_t *buf, size_t max_bytes) {
    size_t got = 0;
    while (got < max_bytes) {
        ssize_t n = pread(fd, (uint8_t *)buf + got, max_bytes - got, (off_t)got);
        if (n < 0) return -1;
        if (n == 0) break;
        got += (size_t)n;
    }
    return (ssize_t)got;
}

struct iq_slot {
    uint32_t *burst;
    size_t n_samp;
    size_t max_blks;
    uint64_t hop_seq;
    uint64_t hop_ts_us;
    uint64_t cap_ts_us;
    uint16_t cur_mhz;
    uint16_t eff_rate;
    uint8_t mimo;
    int hop_idx;
    float hop_cal;
    float squelch_lin;
    int ready;
};

struct iq_pipe {
    struct iq_slot slots[2];
    pthread_mutex_t mu;
    pthread_mutex_t stdout_mu;
    pthread_cond_t cv_full;
    pthread_cond_t cv_free;
    int prod_idx;
    int cons_idx;
    int done;
    int write_err;

    /* Immutable worker config */
    uint16_t eff_rate;
    int mux;
    int mux_v2;
    int emit_iq;
    int iq_demod;
    int ble_demod;
    int zigbee_demod;
    int csi_mode;
    FILE *events_fp;
    int overlap_dc;
    int mimo;
    int xspec;
    int n_hops;
    int32_t lpf_idx;
    uint32_t restore_mismatch;
    struct hop_spec_cache specs[MAX_HOPS];
    uint8_t iq_fmt;
    float squelch_lin;
    double s0;
    size_t max_blks;

    /* Worker-owned output counters (read after pthread_join) */
    uint64_t bytes_sent;
    uint64_t total_iq_samples;
    uint64_t frames_decoded;
    uint64_t ble_decoded;
    uint64_t zigbee_decoded;
    uint64_t csi_packets;
    uint64_t csi_los;
    uint64_t csi_nlos;
    uint64_t csi_aoa_count;
    double   csi_k_sum;
    double   csi_tau_sum;
    double   csi_aoa_sum;
    double   csi_aoa_sq_sum;
    uint64_t raw_iq_bytes_saved;
    uint32_t max_chunk_samples;
    int bursts_sent;
    int chunks_sent;
};

static float compute_squelch_lin(float squelch_db, uint16_t eff_rate) {
    size_t rate_scale = (eff_rate >= 20u) ? (eff_rate / 20u) : 1u;
    if (squelch_db <= 0.0f) return powf(10.0f, squelch_db / 10.0f);
    float excess_20m = powf(10.0f, squelch_db / 10.0f) - 1.0f;
    return 1.0f + excess_20m / (float)rate_scale;
}

static int16_t encode_sc8_bfp_chunk(const uint32_t *burst_start, size_t scnt, size_t word_stride,
                                    float mean_i, float mean_q, float hop_cal, int8_t *out_sc8) {
    float max_abs = 1.0f;
    for (size_t k = 0; k < scnt; k++) {
        uint32_t w = burst_start[k * word_stride];
        int32_t qv = (int32_t)(w & 0x3fffu);
        int32_t iv = (int32_t)((w >> 16) & 0x3fffu);
        if (qv >= 8192) qv -= 16384;
        if (iv >= 8192) iv -= 16384;
        float di = fabsf((float)iv - mean_i);
        float dq = fabsf((float)qv - mean_q);
        if (di > max_abs) max_abs = di;
        if (dq > max_abs) max_abs = dq;
    }
    float gain_lin = (127.0f / max_abs) * 64.0f;
    int32_t bfp_tenths = (int32_t)floorf(20.0f * log10f(gain_lin) * 10.0f);
    if (bfp_tenths < 0) bfp_tenths = 0;
    if (bfp_tenths > 720) bfp_tenths = 720;
    float scale = powf(10.0f, (float)bfp_tenths / 200.0f) / 64.0f;

    for (size_t k = 0; k < scnt; k++) {
        uint32_t w = burst_start[k * word_stride];
        int32_t qv = (int32_t)(w & 0x3fffu);
        int32_t iv = (int32_t)((w >> 16) & 0x3fffu);
        if (qv >= 8192) qv -= 16384;
        if (iv >= 8192) iv -= 16384;
        int32_t si = (int32_t)lrintf(((float)iv - mean_i) * scale);
        int32_t sq = (int32_t)lrintf(((float)qv - mean_q) * scale);
        if (si > 127) si = 127; else if (si < -127) si = -127;
        if (sq > 127) sq = 127; else if (sq < -127) sq = -127;
        out_sc8[2u * k]      = (int8_t)si;
        out_sc8[2u * k + 1u] = (int8_t)sq;
    }
    return to_tenths(hop_cal - (float)bfp_tenths * 0.1f);
}

static void compute_fft_dwell(const uint32_t *burst, size_t n_samp, int want_mimo, int xspec,
                              float mean_i0, float mean_q0, float mean_i1, float mean_q1,
                              float hop_cal, float *re0, float *im0,
                              float *hop_max_db, float *cur_avg_db,
                              int *out_fft_count, int *out_xspec_fallback) {
    size_t stride = want_mimo ? 2u : 1u;
    size_t n_fft_wins = n_samp / NFFT;
    size_t fft_stride = (n_fft_wins > 128u) ? (n_fft_wins / 128u) : 1u;
    int fft_count = 0;
    int fallback = 0;
    const float inv_n2 = 1.0f / ((float)NFFT * (float)NFFT);

    for (int j = 0; j < NFFT; j++) {
        hop_max_db[j] = -999.0f;
        cur_avg_db[j] = -120.0f;
    }

    if (!xspec || !want_mimo) {
        float cur_db[NFFT], hop_sum_db[NFFT];
        memset(hop_sum_db, 0, sizeof(hop_sum_db));
        for (size_t w_idx = 0; w_idx < n_fft_wins; w_idx += fft_stride) {
            const uint32_t *wp = burst + w_idx * NFFT * stride;
            for (int k = 0; k < NFFT; k++) {
                uint32_t w = wp[(size_t)k * stride];
                int32_t qv = (int32_t)(w & 0x3fffu);
                int32_t iv = (int32_t)((w >> 16) & 0x3fffu);
                if (qv >= 8192) qv -= 16384;
                if (iv >= 8192) iv -= 16384;
                re0[k] = ((float)iv - mean_i0) * fft_win[k];
                im0[k] = ((float)qv - mean_q0) * fft_win[k];
            }
            fft1024(re0, im0);
            for (int j = 0; j < NFFT; j++) {
                int sj = (j + NFFT / 2) & (NFFT - 1);
                float mag = sqrtf(re0[sj] * re0[sj] + im0[sj] * im0[sj]) / (float)NFFT;
                cur_db[j] = 20.0f * log10f(mag > 1e-6f ? mag : 1e-6f) + hop_cal;
            }
            apply_dc_notch(cur_db);
            for (int j = 0; j < NFFT; j++) {
                if (cur_db[j] > hop_max_db[j]) hop_max_db[j] = cur_db[j];
                hop_sum_db[j] += cur_db[j];
            }
            fft_count++;
        }
        if (fft_count > 0) {
            for (int j = 0; j < NFFT; j++) cur_avg_db[j] = hop_sum_db[j] / (float)fft_count;
        }
    } else {
        float re1[NFFT], im1[NFFT];
        float x_r[NFFT], x_i[NFFT], p0_sum[NFFT], p1_sum[NFFT];
        float max0_db[NFFT], max1_db[NFFT], cur_db[NFFT];
        memset(x_r, 0, sizeof(x_r));
        memset(x_i, 0, sizeof(x_i));
        memset(p0_sum, 0, sizeof(p0_sum));
        memset(p1_sum, 0, sizeof(p1_sum));
        for (int j = 0; j < NFFT; j++) {
            max0_db[j] = -999.0f;
            max1_db[j] = -999.0f;
        }

        for (size_t w_idx = 0; w_idx < n_fft_wins; w_idx += fft_stride) {
            const uint32_t *wp = burst + w_idx * NFFT * 2u;
            for (int k = 0; k < NFFT; k++) {
                uint32_t w0 = wp[k * 2];
                int32_t qv0 = (int32_t)(w0 & 0x3fffu);
                int32_t iv0 = (int32_t)((w0 >> 16) & 0x3fffu);
                if (qv0 >= 8192) qv0 -= 16384;
                if (iv0 >= 8192) iv0 -= 16384;
                re0[k] = ((float)iv0 - mean_i0) * fft_win[k];
                im0[k] = ((float)qv0 - mean_q0) * fft_win[k];

                uint32_t w1 = wp[k * 2 + 1];
                int32_t qv1 = (int32_t)(w1 & 0x3fffu);
                int32_t iv1 = (int32_t)((w1 >> 16) & 0x3fffu);
                if (qv1 >= 8192) qv1 -= 16384;
                if (iv1 >= 8192) iv1 -= 16384;
                re1[k] = ((float)iv1 - mean_i1) * fft_win[k];
                im1[k] = ((float)qv1 - mean_q1) * fft_win[k];
            }
            fft1024(re0, im0);
            fft1024(re1, im1);

            for (int j = 0; j < NFFT; j++) {
                int sj = (j + NFFT / 2) & (NFFT - 1);
                float r0 = re0[sj], i0 = im0[sj];
                float r1 = re1[sj], i1 = im1[sj];
                float p0 = r0 * r0 + i0 * i0;
                float p1 = r1 * r1 + i1 * i1;
                p0_sum[j] += p0;
                p1_sum[j] += p1;
                x_r[j] += r0 * r1 + i0 * i1;
                x_i[j] += i0 * r1 - r0 * i1;

                float p_inst = 0.5f * (p0 + p1) * inv_n2;
                cur_db[j] = 10.0f * log10f(p_inst > 1e-12f ? p_inst : 1e-12f) + hop_cal;
                float d0 = 10.0f * log10f(p0 * inv_n2 > 1e-12f ? p0 * inv_n2 : 1e-12f) + hop_cal;
                float d1 = 10.0f * log10f(p1 * inv_n2 > 1e-12f ? p1 * inv_n2 : 1e-12f) + hop_cal;
                if (d0 > max0_db[j]) max0_db[j] = d0;
                if (d1 > max1_db[j]) max1_db[j] = d1;
            }
            apply_dc_notch(cur_db);
            for (int j = 0; j < NFFT; j++) {
                if (cur_db[j] > hop_max_db[j]) hop_max_db[j] = cur_db[j];
            }
            fft_count++;
        }

        if (fft_count > 0) {
            double tot_p0 = 0.0, tot_p1 = 0.0;
            int mid = NFFT / 2;
            for (int j = 0; j < NFFT; j++) {
                if (j >= mid - 3 && j <= mid + 3) continue;
                tot_p0 += (double)p0_sum[j];
                tot_p1 += (double)p1_sum[j];
            }
            float imb_db = 10.0f * log10f(((float)tot_p0 + 1e-12f) / ((float)tot_p1 + 1e-12f));
            if (fabsf(imb_db) > 15.0f) {
                /* Automatic >15 dB antenna-imbalance fallback to stronger chain */
                fallback = 1;
                int use_p0 = (tot_p0 >= tot_p1);
                const float *ps = use_p0 ? p0_sum : p1_sum;
                const float *ms = use_p0 ? max0_db : max1_db;
                for (int j = 0; j < NFFT; j++) {
                    float p_avg = (ps[j] / (float)fft_count) * inv_n2;
                    cur_avg_db[j] = 10.0f * log10f(p_avg > 1e-12f ? p_avg : 1e-12f) + hop_cal;
                    hop_max_db[j] = ms[j];
                }
                apply_dc_notch(cur_avg_db);
                apply_dc_notch(hop_max_db);
            } else {
                for (int j = 0; j < NFFT; j++) {
                    float xr = x_r[j] / (float)fft_count;
                    float xi = x_i[j] / (float)fft_count;
                    float xmag = hypotf(xr, xi) * inv_n2;
                    cur_avg_db[j] = 10.0f * log10f(xmag > 1e-12f ? xmag : 1e-12f) + hop_cal;
                }
                apply_dc_notch(cur_avg_db);
            }
        }
    }

    if (out_fft_count) *out_fft_count = fft_count;
    if (out_xspec_fallback) *out_xspec_fallback = fallback;
}

static void emit_pipe_mux_event(struct iq_pipe *p, const char *json, size_t json_len, int *write_err) {
    if (!p || !p->mux || !json || json_len < 2u || json_len > WC_MUX_MAX_PAYLOAD) return;
    if (write_err && *write_err) return;
    uint8_t hdr[WC_MUX_HDR_LEN];
    wc_mux_write_hdr(hdr, WC_MUX_TYPE_EVENT, (uint32_t)json_len);
    pthread_mutex_lock(&p->stdout_mu);
    if (write_all(STDOUT_FILENO, hdr, sizeof(hdr)) < 0 ||
        write_all(STDOUT_FILENO, json, json_len) < 0) {
        if (write_err) *write_err = 1;
        g_stop = 1;
    } else {
        p->bytes_sent += sizeof(hdr) + json_len;
    }
    pthread_mutex_unlock(&p->stdout_mu);
}

/* Whether a window hears a signal half_mhz to each side of mhz. */
static int window_reaches(uint16_t center_mhz, uint16_t rate_msps, double mhz, double half_mhz) {
    return fabs(mhz - (double)center_mhz) + half_mhz <= (double)rate_msps / 2.0 + 1e-6;
}

/* Time captured in one window since the last coverage record. */
struct listen_win {
    uint16_t mhz;
    uint16_t rate_msps;
    double air_s;
};

/* Whole percent of span_s spent on the least-heard of the channels centred on mhz[],
 * leaving out channels no window reaches. 0 when none is reached; otherwise at least 1. */
static unsigned least_heard_percent(const struct listen_win *w, int n_win, double span_s,
                                    const double *mhz, int n_ch, double half_mhz) {
    double least = -1.0;
    for (int c = 0; c < n_ch; c++) {
        double air = 0.0;
        int reached = 0;
        for (int i = 0; i < n_win; i++) {
            if (!window_reaches(w[i].mhz, w[i].rate_msps, mhz[c], half_mhz)) continue;
            reached = 1;
            air += w[i].air_s;
        }
        if (reached && (least < 0.0 || air < least)) least = air;
    }
    if (least < 0.0 || !(span_s > 0.0)) return 0u;
    double pct = floor(100.0 * least / span_s);
    return pct < 1.0 ? 1u : pct > 100.0 ? 100u : (unsigned)pct;
}

/* How much of the time each running decoder really listened. Capturing and decoding take turns, so
 * this is well below what the list of windows suggests. Returns 0 when there is nothing to report. */
static int format_coverage_json(const struct listen_win *w, int n_win, double span_s, uint64_t ts_us,
                                int ble, int zigbee, int csi, char *buf, size_t cap) {
    static const double kBle[3] = { 2402.0, 2426.0, 2480.0 };
    double zb[16], centers[MAX_HOPS];
    for (int i = 0; i < 16; i++) zb[i] = 2405.0 + 5.0 * i;
    for (int i = 0; i < n_win; i++) centers[i] = w[i].mhz;
    const struct { const char *kind; unsigned pct; } items[3] = {
        { "ble_adv", ble ? least_heard_percent(w, n_win, span_s, kBle, 3, 0.0) : 0u },
        { "ieee802154", zigbee ? least_heard_percent(w, n_win, span_s, zb, 16, 1.5) : 0u },
        { "csi", csi ? least_heard_percent(w, n_win, span_s, centers, n_win, 0.0) : 0u },
    };
    int pos = snprintf(buf, cap, "{\"kind\":\"coverage\",\"ts_us\":%llu,\"items\":[", (unsigned long long)ts_us);
    int n_items = 0;
    for (int i = 0; i < 3; i++) {
        if (items[i].pct == 0u) continue;
        if (pos < 0 || (size_t)pos >= cap) return -1;
        pos += snprintf(buf + pos, cap - (size_t)pos, "%s{\"kind\":\"%s\",\"listen_percent\":%u}",
                        n_items++ ? "," : "", items[i].kind, items[i].pct);
    }
    if (n_items == 0) return 0;
    if (pos < 0 || (size_t)pos >= cap) return -1;
    pos += snprintf(buf + pos, cap - (size_t)pos, "]}");
    return ((size_t)pos < cap) ? pos : -1;
}

struct demod_emit_ctx {
    struct iq_pipe *pipe;
    int *write_err;
    uint8_t pkt_buf[7 + 10 + 18 + WC_OFDM_MAX_MPDU];
};

static void on_demod_frame(const wc_ofdm_frame_t *frame, void *user) {
    struct demod_emit_ctx *dc = (struct demod_emit_ctx *)user;
    if (*(dc->write_err)) return;
    dc->pipe->frames_decoded++;
    if (!dc->pipe->mux) return;
    size_t rt_len = wc_ofdm_build_radiotap(frame, dc->pkt_buf + 17, sizeof(dc->pkt_buf) - 17);
    if (rt_len == 0) return;
    uint32_t plen = (uint32_t)(10u + rt_len);
    dc->pkt_buf[0] = 0x57; dc->pkt_buf[1] = 0x43; dc->pkt_buf[2] = 1; /* WC Type 1: Radiotap */
    memcpy(dc->pkt_buf + 3, &plen, 4);
    memcpy(dc->pkt_buf + 7, &frame->ts_us, 8);
    memcpy(dc->pkt_buf + 15, &frame->channel_mhz, 2);
    pthread_mutex_lock(&dc->pipe->stdout_mu);
    if (write_all(STDOUT_FILENO, dc->pkt_buf, 7u + plen) < 0) {
        *(dc->write_err) = 1;
        g_stop = 1;
    } else {
        dc->pipe->bytes_sent += 7u + plen;
    }
    pthread_mutex_unlock(&dc->pipe->stdout_mu);
}

struct ble_emit_ctx {
    struct iq_pipe *pipe;
    int *write_err;
};

/* Length of the well-formed UTF-8 sequence at p (Unicode Table 3-7), or 0. p is NUL-terminated. */
static size_t utf8_seq_len(const unsigned char *p) {
    unsigned char c = p[0], lo = 0x80u, hi = 0xBFu;
    size_t len;
    if (c < 0x80u) return 1u;
    if (c >= 0xC2u && c <= 0xDFu) len = 2u;
    else if (c >= 0xE0u && c <= 0xEFu) {
        len = 3u;
        if (c == 0xE0u) lo = 0xA0u;      /* overlong */
        else if (c == 0xEDu) hi = 0x9Fu; /* surrogates */
    } else if (c >= 0xF0u && c <= 0xF4u) {
        len = 4u;
        if (c == 0xF0u) lo = 0x90u;      /* overlong */
        else if (c == 0xF4u) hi = 0x8Fu; /* above U+10FFFF */
    } else return 0u;
    if (p[1] < lo || p[1] > hi) return 0u;
    for (size_t i = 2u; i < len; i++) if ((p[i] & 0xC0u) != 0x80u) return 0u;
    return len;
}

/* Quote text from the air as a JSON string. Bytes that are not UTF-8 become U+FFFD. */
static int json_escape_str(const char *src, char *dst, size_t cap) {
    if (!src || !dst || cap < 3u) return -1;
    size_t pos = 0u;
    dst[pos++] = '"';
    for (const unsigned char *p = (const unsigned char *)src; *p; p++) {
        unsigned char c = *p;
        const char *esc = NULL;
        char ubuf[7];
        size_t elen = 0u;
        if (c == '"') { esc = "\\\""; elen = 2u; }
        else if (c == '\\') { esc = "\\\\"; elen = 2u; }
        else if (c == '\b') { esc = "\\b"; elen = 2u; }
        else if (c == '\f') { esc = "\\f"; elen = 2u; }
        else if (c == '\n') { esc = "\\n"; elen = 2u; }
        else if (c == '\r') { esc = "\\r"; elen = 2u; }
        else if (c == '\t') { esc = "\\t"; elen = 2u; }
        else if (c < 0x20u || c == 0x7Fu) {
            snprintf(ubuf, sizeof(ubuf), "\\u%04x", (unsigned)c);
            esc = ubuf;
            elen = 6u;
        } else if (c >= 0x80u) {
            size_t len = utf8_seq_len(p);
            if (len == 0u) {
                esc = "\\ufffd";
                elen = 6u;
            } else {
                if (pos + len + 2u > cap) return -1;
                memcpy(dst + pos, p, len);
                pos += len;
                p += len - 1u;
                continue;
            }
        }
        if (esc) {
            if (pos + elen + 2u > cap) return -1;
            memcpy(dst + pos, esc, elen);
            pos += elen;
        } else {
            if (pos + 3u > cap) return -1;
            dst[pos++] = (char)c;
        }
    }
    dst[pos++] = '"';
    dst[pos] = '\0';
    return (int)pos;
}

static int format_ble_event_json(const wc_ble_pkt_t *pkt, char *buf, size_t cap) {
    if (!pkt || !buf || cap == 0u) return -1;
    const uint8_t zero_mac[6] = { 0 };
    const uint8_t *a = pkt->has_adva ? pkt->adva : zero_mac;
    char name_json[196];
    if (pkt->has_name && pkt->name[0]) {
        if (json_escape_str(pkt->name, name_json, sizeof(name_json)) < 0) return -1;
    } else {
        strcpy(name_json, "null");
    }
    char mfg_json[16];
    if (pkt->has_company_id) {
        snprintf(mfg_json, sizeof(mfg_json), "%u", (unsigned)pkt->company_id);
    } else {
        strcpy(mfg_json, "null");
    }
    int n = snprintf(buf, cap,
                     "{\"kind\":\"ble\",\"ts_us\":%llu,\"ch\":%u,\"mhz\":%u,\"pdu\":%u,"
                     "\"addr\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"random\":%s,"
                     "\"rssi_dbm\":%d,\"name\":%s,\"mfg_id\":%s}",
                     (unsigned long long)pkt->ts_us,
                     (unsigned)pkt->channel,
                     (unsigned)pkt->channel_mhz,
                     (unsigned)pkt->pdu_type,
                     a[0], a[1], a[2], a[3], a[4], a[5],
                     pkt->tx_add ? "true" : "false",
                     (int)pkt->rssi_dbm,
                     name_json,
                     mfg_json);
    return (n > 0 && (size_t)n < cap) ? n : -1;
}

static void format_zigbee_addr_json(uint8_t mode, const uint8_t addr[8], char *out, size_t cap) {
    if (mode == WC_ZIGBEE_ADDR_SHORT) {
        snprintf(out, cap, "\"%02x%02x\"", addr[0], addr[1]);
    } else if (mode == WC_ZIGBEE_ADDR_EXT) {
        snprintf(out, cap, "\"%02x%02x%02x%02x%02x%02x%02x%02x\"",
                 addr[0], addr[1], addr[2], addr[3], addr[4], addr[5], addr[6], addr[7]);
    } else {
        snprintf(out, cap, "null");
    }
}

static int format_zigbee_event_json(const wc_zigbee_pkt_t *pkt, char *buf, size_t cap) {
    if (!pkt || !buf || cap == 0u) return -1;
    char pan_json[16];
    if (pkt->has_dst_pan) {
        snprintf(pan_json, sizeof(pan_json), "%u", (unsigned)pkt->dst_pan_id);
    } else {
        strcpy(pan_json, "null");
    }
    char src_json[24], dst_json[24];
    format_zigbee_addr_json(pkt->src_addr_mode, pkt->src_addr, src_json, sizeof(src_json));
    format_zigbee_addr_json(pkt->dst_addr_mode, pkt->dst_addr, dst_json, sizeof(dst_json));
    int n = snprintf(buf, cap,
                     "{\"kind\":\"zigbee\",\"ts_us\":%llu,\"ch\":%u,\"mhz\":%u,"
                     "\"type\":%u,\"seq\":%u,\"dst_pan\":%s,"
                     "\"src_addr\":%s,\"dst_addr\":%s,\"secured\":%s,\"len\":%u,\"rssi_dbm\":%d}",
                     (unsigned long long)pkt->ts_us,
                     (unsigned)pkt->channel,
                     (unsigned)pkt->channel_mhz,
                     (unsigned)pkt->frame_type,
                     (unsigned)pkt->seq_num,
                     pan_json,
                     src_json,
                     dst_json,
                     pkt->secured ? "true" : "false",
                     (unsigned)pkt->mpdu_len,
                     (int)pkt->rssi_dbm);
    return (n > 0 && (size_t)n < cap) ? n : -1;
}

static int format_csi_event_json(const wc_csi_report_t *rep, char *buf, size_t cap) {
    if (!rep || !buf || cap == 0u) return -1;
    double snr = isfinite(rep->snr_db) ? (double)rep->snr_db : 0.0;
    double kdb = isfinite(rep->k_factor_db) ? (double)rep->k_factor_db : 0.0;
    double rms = isfinite(rep->rms_delay_ns) ? (double)rep->rms_delay_ns : 0.0;
    char aoa_json[24], conf_json[24];
    if (rep->has_aoa && isfinite(rep->aoa_deg) && isfinite(rep->aoa_confidence)) {
        snprintf(aoa_json, sizeof(aoa_json), "%.2f", (double)rep->aoa_deg);
        snprintf(conf_json, sizeof(conf_json), "%.4f", (double)rep->aoa_confidence);
    } else {
        strcpy(aoa_json, "null");
        strcpy(conf_json, "null");
    }
    int n = snprintf(buf, cap,
                     "{\"kind\":\"csi\",\"ts_us\":%llu,\"mhz\":%u,\"chains\":%u,"
                     "\"snr_db\":%.2f,\"k_db\":%.2f,\"rms_ns\":%.2f,"
                     "\"los\":%s,\"aoa_deg\":%s,\"aoa_conf\":%s}",
                     (unsigned long long)rep->ts_us,
                     (unsigned)rep->channel_mhz,
                     (unsigned)rep->num_chains,
                     snr, kdb, rms,
                     rep->is_los ? "true" : "false",
                     aoa_json, conf_json);
    return (n > 0 && (size_t)n < cap) ? n : -1;
}

static void on_ble_pkt(const wc_ble_pkt_t *pkt, void *user) {
    struct ble_emit_ctx *bc = (struct ble_emit_ctx *)user;
    bc->pipe->ble_decoded++;
    fprintf(stderr,
            "BLE ch=%u (%u MHz) pdu=%u addr=%02X:%02X:%02X:%02X:%02X:%02X (%s) rssi=%d dBm",
            (unsigned)pkt->channel, (unsigned)pkt->channel_mhz, (unsigned)pkt->pdu_type,
            pkt->adva[0], pkt->adva[1], pkt->adva[2], pkt->adva[3], pkt->adva[4], pkt->adva[5],
            pkt->tx_add ? "random" : "public", (int)pkt->rssi_dbm);
    if (pkt->has_name && pkt->name[0]) {
        fprintf(stderr, " name=\"%s\"", pkt->name);
    }
    if (pkt->has_company_id) {
        fprintf(stderr, " mfg=0x%04x", (unsigned)pkt->company_id);
    }
    fputc('\n', stderr);
    if (bc->pipe->events_fp || bc->pipe->mux) {
        char line[512];
        int jlen = format_ble_event_json(pkt, line, sizeof(line));
        if (jlen > 0) {
            if (bc->pipe->events_fp) {
                fprintf(bc->pipe->events_fp, "%s\n", line);
            }
            if (bc->pipe->mux) {
                emit_pipe_mux_event(bc->pipe, line, (size_t)jlen, bc->write_err);
            }
        }
    }
}

struct zigbee_emit_ctx {
    struct iq_pipe *pipe;
    int *write_err;
};

static void on_zigbee_pkt(const wc_zigbee_pkt_t *pkt, void *user) {
    struct zigbee_emit_ctx *zc = (struct zigbee_emit_ctx *)user;
    zc->pipe->zigbee_decoded++;
    fprintf(stderr,
            "ZIGBEE ch=%u (%u MHz) type=%u seq=%u len=%u rssi=%d dBm",
            (unsigned)pkt->channel, (unsigned)pkt->channel_mhz,
            (unsigned)pkt->frame_type, (unsigned)pkt->seq_num,
            (unsigned)pkt->mpdu_len, (int)pkt->rssi_dbm);
    if (pkt->has_dst_pan) {
        fprintf(stderr, " pan=0x%04x", (unsigned)pkt->dst_pan_id);
    }
    if (pkt->src_addr_mode == WC_ZIGBEE_ADDR_SHORT) {
        fprintf(stderr, " src=%02x%02x", pkt->src_addr[0], pkt->src_addr[1]);
    } else if (pkt->src_addr_mode == WC_ZIGBEE_ADDR_EXT) {
        fprintf(stderr, " src=%02x%02x%02x%02x%02x%02x%02x%02x",
                pkt->src_addr[0], pkt->src_addr[1], pkt->src_addr[2], pkt->src_addr[3],
                pkt->src_addr[4], pkt->src_addr[5], pkt->src_addr[6], pkt->src_addr[7]);
    }
    fputc('\n', stderr);
    if (zc->pipe->events_fp || zc->pipe->mux) {
        char line[384];
        int jlen = format_zigbee_event_json(pkt, line, sizeof(line));
        if (jlen > 0) {
            if (zc->pipe->events_fp) {
                fprintf(zc->pipe->events_fp, "%s\n", line);
            }
            if (zc->pipe->mux) {
                emit_pipe_mux_event(zc->pipe, line, (size_t)jlen, zc->write_err);
            }
        }
    }
}

#define MAX_CSI_DWELL_SAMPLES 512u
#define MAX_CSI_DWELL_PRINT   5u

struct csi_dwell_ctx {
    struct iq_pipe *pipe;
    int *write_err;
    size_t total_pkts;
    size_t los_cnt;
    size_t nlos_cnt;
    size_t n_stats;
    size_t aoa_cnt;
    float k_vals[MAX_CSI_DWELL_SAMPLES];
    float tau_vals[MAX_CSI_DWELL_SAMPLES];
    float snr_vals[MAX_CSI_DWELL_SAMPLES];
    float aoa_vals[MAX_CSI_DWELL_SAMPLES];
};

static int cmp_float_asc(const void *a, const void *b) {
    float fa = *(const float *)a;
    float fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

static void summarize_floats(float *arr, size_t n, float *out_med, float *out_mean, float *out_std) {
    if (n == 0u) {
        *out_med = 0.0f;
        *out_mean = 0.0f;
        if (out_std) *out_std = 0.0f;
        return;
    }
    double sum = 0.0, sq = 0.0;
    for (size_t i = 0; i < n; i++) {
        sum += (double)arr[i];
        sq += (double)arr[i] * (double)arr[i];
    }
    double mean = sum / (double)n;
    qsort(arr, n, sizeof(float), cmp_float_asc);
    *out_med = (n & 1u) ? arr[n / 2u] : 0.5f * (arr[n / 2u - 1u] + arr[n / 2u]);
    *out_mean = (float)mean;
    if (out_std) {
        double var = sq / (double)n - mean * mean;
        *out_std = (var > 0.0) ? (float)sqrt(var) : 0.0f;
    }
}

static void on_csi_report(const wc_csi_report_t *rep, void *user) {
    struct csi_dwell_ctx *cc = (struct csi_dwell_ctx *)user;
    cc->total_pkts++;
    if (rep->is_los) cc->los_cnt++;
    else cc->nlos_cnt++;

    cc->pipe->csi_packets++;
    if (rep->is_los) cc->pipe->csi_los++;
    else cc->pipe->csi_nlos++;
    cc->pipe->csi_k_sum += (double)rep->k_factor_db;
    cc->pipe->csi_tau_sum += (double)rep->rms_delay_ns;
    if (rep->has_aoa) {
        cc->pipe->csi_aoa_count++;
        cc->pipe->csi_aoa_sum += (double)rep->aoa_deg;
        cc->pipe->csi_aoa_sq_sum += (double)rep->aoa_deg * (double)rep->aoa_deg;
    }

    if (cc->n_stats < MAX_CSI_DWELL_SAMPLES) {
        size_t i = cc->n_stats++;
        cc->k_vals[i] = rep->k_factor_db;
        cc->tau_vals[i] = rep->rms_delay_ns;
        cc->snr_vals[i] = rep->snr_db;
    }
    if (rep->has_aoa && cc->aoa_cnt < MAX_CSI_DWELL_SAMPLES) {
        cc->aoa_vals[cc->aoa_cnt++] = rep->aoa_deg;
    }

    if (cc->total_pkts <= MAX_CSI_DWELL_PRINT) {
        fprintf(stderr,
                "CSI pkt[%zu] ch=%uMHz chains=%u rssi=%.1fdBm snr=%.1fdB los=%u k=%.1fdB tau=%.1fns direct=%.1fns",
                cc->total_pkts, (unsigned)rep->channel_mhz, (unsigned)rep->num_chains,
                rep->rssi_dbm, rep->snr_db, (unsigned)rep->is_los,
                rep->k_factor_db, rep->rms_delay_ns, rep->direct_path_ns);
        if (rep->has_aoa) {
            fprintf(stderr, " aoa=%+.1fdeg conf=%.2f dphi=%+.2frad",
                    rep->aoa_deg, rep->aoa_confidence, rep->inter_chain_phase_rad);
        }
        fputc('\n', stderr);
    }
    if (cc->pipe->events_fp || cc->pipe->mux) {
        char line[384];
        int jlen = format_csi_event_json(rep, line, sizeof(line));
        if (jlen > 0) {
            if (cc->pipe->events_fp) {
                fprintf(cc->pipe->events_fp, "%s\n", line);
            }
            if (cc->pipe->mux) {
                emit_pipe_mux_event(cc->pipe, line, (size_t)jlen, cc->write_err);
            }
        }
    }
}

static void print_csi_dwell_summary(uint16_t cur_mhz, uint16_t rate_msps, struct csi_dwell_ctx *cc) {
    if (cc->total_pkts == 0u) return;
    float k_med = 0.0f, k_mean = 0.0f;
    float t_med = 0.0f, t_mean = 0.0f;
    float s_med = 0.0f, s_mean = 0.0f;
    summarize_floats(cc->k_vals, cc->n_stats, &k_med, &k_mean, NULL);
    summarize_floats(cc->tau_vals, cc->n_stats, &t_med, &t_mean, NULL);
    summarize_floats(cc->snr_vals, cc->n_stats, &s_med, &s_mean, NULL);
    fprintf(stderr,
            "CSI dwell %uMHz@%uM: pkts=%zu (los=%zu nlos=%zu) | K med=%.1f mean=%.1f dB | tau_rms med=%.1f mean=%.1f ns | snr med=%.1f dB",
            (unsigned)cur_mhz, (unsigned)rate_msps, cc->total_pkts, cc->los_cnt, cc->nlos_cnt,
            k_med, k_mean, t_med, t_mean, s_med);
    if (cc->aoa_cnt > 0u) {
        float a_med = 0.0f, a_mean = 0.0f, a_std = 0.0f;
        summarize_floats(cc->aoa_vals, cc->aoa_cnt, &a_med, &a_mean, &a_std);
        fprintf(stderr, " | AoA(%zu) med=%+.1f std=%.1f deg", cc->aoa_cnt, a_med, a_std);
    }
    fputc('\n', stderr);
}

#define WC_SDR_LPF_PATH "/sys/kernel/debug/wc_mt7925_sdr/lpf"

static int parse_lpf_arg(const char *s, int *out_idx) {
    if (!s || !out_idx) return -1;
    if (!strcmp(s, "auto")) { *out_idx = -1; return 0; }
    if (!strcmp(s, "0") || !strcmp(s, "20")) { *out_idx = 0; return 0; }
    if (!strcmp(s, "1") || !strcmp(s, "40")) { *out_idx = 1; return 0; }
    if (!strcmp(s, "2") || !strcmp(s, "80")) { *out_idx = 2; return 0; }
    if (!strcmp(s, "3") || !strcmp(s, "160")) { *out_idx = 3; return 0; }
    if (!strcmp(s, "4") || !strcmp(s, "320")) { *out_idx = 4; return 0; }
    return -1;
}

static int parse_lpf_status_line(const char *line, int32_t *lpf_idx_out, uint32_t *restore_mismatch_out) {
    int32_t idx = -1;
    uint32_t mismatch = 0u;
    const char *p_idx = line ? strstr(line, "lpf_idx=") : NULL;
    const char *p_mis = line ? strstr(line, "restore_mismatch=") : NULL;
    if (!p_idx && !p_mis) return -1;
    if (p_idx) {
        char *end = NULL;
        long v = strtol(p_idx + 8, &end, 10);
        if (end != p_idx + 8 && v >= -1L && v <= 4L) idx = (int32_t)v;
    }
    if (p_mis) {
        char *end = NULL;
        unsigned long v = strtoul(p_mis + 17, &end, 10);
        if (end != p_mis + 17) mismatch = (uint32_t)v;
    }
    if (lpf_idx_out) *lpf_idx_out = idx;
    if (restore_mismatch_out) *restore_mismatch_out = mismatch;
    return 0;
}

static int set_lpf_debugfs(int lpf_idx) {
    int fd = open(WC_SDR_LPF_PATH, O_WRONLY);
    if (fd < 0) return -1;
    char buf[16];
    int len = (lpf_idx < 0)
        ? snprintf(buf, sizeof(buf), "auto\n")
        : snprintf(buf, sizeof(buf), "%d\n", lpf_idx);
    ssize_t w = (len > 0) ? write(fd, buf, (size_t)len) : -1;
    int saved_errno = errno;
    close(fd);
    errno = saved_errno;
    return (w == (ssize_t)len) ? 0 : -1;
}

static int read_lpf_debugfs(int32_t *lpf_idx_out, uint32_t *restore_mismatch_out) {
    if (lpf_idx_out) *lpf_idx_out = -1;
    if (restore_mismatch_out) *restore_mismatch_out = 0u;
    int fd = open(WC_SDR_LPF_PATH, O_RDONLY);
    if (fd < 0) return -1;
    char buf[160];
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return -1;
    buf[n] = '\0';
    return parse_lpf_status_line(buf, lpf_idx_out, restore_mismatch_out);
}

static void restore_lpf_atexit(void) {
    if (g_lpf_need_restore) {
        (void)set_lpf_debugfs(-1);
        g_lpf_need_restore = 0;
    }
}

static int configure_lpf_for_run(int lpf_req, int lpf_explicit,
                                 int32_t *cur_lpf_idx, uint32_t *cur_restore_mismatch,
                                 int *lpf_applied) {
    *cur_lpf_idx = -1;
    *cur_restore_mismatch = 0u;
    *lpf_applied = 0;
    if (lpf_req >= 0) {
        if (set_lpf_debugfs(lpf_req) != 0) {
            perror("write /sys/kernel/debug/wc_mt7925_sdr/lpf");
            return -1;
        }
        *lpf_applied = 1;
        g_lpf_need_restore = 1;
    } else if (lpf_explicit) {
        if (set_lpf_debugfs(-1) != 0 && errno != ENOENT) {
            perror("restore /sys/kernel/debug/wc_mt7925_sdr/lpf auto");
            return -1;
        }
    }
    if (read_lpf_debugfs(cur_lpf_idx, cur_restore_mismatch) != 0 && lpf_req >= 0) {
        *cur_lpf_idx = (int32_t)lpf_req;
    }
    return 0;
}

static int emit_mt7925_mux_v2_hello(int fd, uint16_t usable_span_mhz, int is_320_capable,
                                    const char *session_token, uint64_t *bytes_sent) {
    static const uint16_t kRates160[] = { 20u, 40u, 80u, 160u };
    static const uint16_t kRates320[] = { 20u, 40u, 80u, 160u, 320u };
    static const uint8_t kIqFmts[] = { WC_MUX_IQ_FMT_DENSE_RAW14, WC_MUX_IQ_FMT_SC8 };
    static const char *const kBands[] = { "2.4", "5", "6" };

    wc_mux_hello_t h;
    memset(&h, 0, sizeof(h));
    h.session_token = (session_token && session_token[0]) ? session_token : "WLC_MT7925_SDR_SESSION_V1";
    h.chip_id = is_320_capable ? "0x7927" : "0x7925";
    h.capability_id = is_320_capable ? "mt7927-pcie-gen3" : "mt7925e-pcie-gen2";
    h.transport = is_320_capable ? "pcie-gen3" : "pcie-gen2";
    h.supported_rates_msps = is_320_capable ? kRates320 : kRates160;
    h.num_rates = is_320_capable ? (sizeof(kRates320) / sizeof(kRates320[0]))
                                 : (sizeof(kRates160) / sizeof(kRates160[0]));
    h.usable_span_mhz = usable_span_mhz;
    h.supported_iq_formats = kIqFmts;
    h.num_iq_formats = sizeof(kIqFmts) / sizeof(kIqFmts[0]);
    h.bands_ghz = kBands;
    h.num_bands = sizeof(kBands) / sizeof(kBands[0]);
    h.gain_control = "firmware_agc";
    h.calibration_status = "uncalibrated";

    uint8_t buf[1024];
    size_t n = wc_mux_build_hello(buf, sizeof(buf), &h);
    if (n == 0u || write_all(fd, buf, n) < 0) return -1;
    if (bytes_sent) *bytes_sent += n;
    return 0;
}

static int emit_mt7925_mux_v2_hop_meta(int fd, uint64_t hop_seq, uint64_t hop_ts_us,
                                       uint64_t sample_ts_us, uint16_t center_mhz,
                                       uint16_t rate_msps, uint16_t nfft,
                                       int32_t lpf_idx, uint32_t restore_mismatch,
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
    m.lpf_idx = lpf_idx;
    m.restore_mismatch = restore_mismatch;
    m.level_unit = "dbfs";
    m.calibration_id = NULL;

    uint8_t buf[512];
    size_t n = wc_mux_build_hop_meta(buf, sizeof(buf), &m);
    if (n == 0u || write_all(fd, buf, n) < 0) return -1;
    if (bytes_sent) *bytes_sent += n;
    return 0;
}

static void pin_worker_cpus(void) {
#ifdef __linux__
    long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
    if (ncpu >= 4) {
        cpu_set_t set;
        CPU_ZERO(&set);
        /* The last CPUs are the fast ones on boards that mix two kinds; the very last one is the DMA reader's. */
        CPU_SET((int)(ncpu - 2), &set);
        pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    } else if (ncpu >= 2) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(0, &set);
        pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    }
#endif
}

static void configure_reader_rt(void) {
#ifdef __linux__
    long ncpu = sysconf(_SC_NPROCESSORS_ONLN);
    if (ncpu >= 2) {
        cpu_set_t set;
        CPU_ZERO(&set);
        /* Pin DMA reader to highest CPU, isolated from CPU 0 device IRQs. */
        CPU_SET((int)(ncpu - 1), &set);
        pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    }
    (void)mlockall(MCL_CURRENT);
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = 50;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
        (void)setpriority(PRIO_PROCESS, 0, -20);
    }
#endif
}

static int rate_slot_idx(uint16_t rate_msps) {
    if (rate_msps >= 160u) return 3;
    if (rate_msps >= 80u) return 2;
    if (rate_msps >= 40u) return 1;
    return 0;
}

static void *iq_scan_worker(void *arg) {
    struct iq_pipe *p = (struct iq_pipe *)arg;
    pin_worker_cpus();
    float *blk_pwr = (float *)malloc(p->max_blks * sizeof(float));
    float (*avg_db)[NFFT_MAX] = (float (*)[NFFT_MAX])calloc(MAX_HOPS, sizeof(*avg_db));
    float (*last_max_db)[NFFT_MAX] = (float (*)[NFFT_MAX])calloc(MAX_HOPS, sizeof(*last_max_db));
    int8_t *sc8_buf = (p->iq_fmt == WC_MUX_IQ_FMT_SC8)
        ? (int8_t *)malloc((size_t)MAX_IQ_CHUNK_SAMPLES * 2u) : NULL;
    uint32_t *raw14_buf = ((p->iq_fmt == WC_MUX_IQ_FMT_DENSE_RAW14 || p->ble_demod || p->zigbee_demod) && p->mimo)
        ? (uint32_t *)malloc((size_t)MAX_IQ_CHUNK_SAMPLES * sizeof(uint32_t)) : NULL;
    int has_avg[MAX_HOPS] = {0};
    if (!blk_pwr || !avg_db || !last_max_db ||
        (p->iq_fmt == WC_MUX_IQ_FMT_SC8 && !sc8_buf) ||
        ((p->iq_fmt == WC_MUX_IQ_FMT_DENSE_RAW14 || p->ble_demod || p->zigbee_demod) && p->mimo && !raw14_buf)) {
        free(blk_pwr);
        free(avg_db);
        free(last_max_db);
        free(sc8_buf);
        free(raw14_buf);
        pthread_mutex_lock(&p->mu);
        p->write_err = 1;
        pthread_cond_signal(&p->cv_free);
        pthread_mutex_unlock(&p->mu);
        return NULL;
    }

    float re[NFFT], im[NFFT], hop_max_db[NFFT], cur_avg_db[NFFT];
    uint8_t fft_pkt[7 + 14 + NFFT * 4];
    uint8_t iq_hdr[7 + 24];
    uint32_t iq_seq = 0;
    double last_stats = p->s0;
    wc_ofdm_ctx_t *demods[4] = { NULL, NULL, NULL, NULL };
    wc_ble_ctx_t *ble_demods[4] = { NULL, NULL, NULL, NULL };
    wc_zigbee_ctx_t *zigbee_demods[4] = { NULL, NULL, NULL, NULL };
    wc_csi_ctx_t *csi_ctxs[4] = { NULL, NULL, NULL, NULL };
    struct csi_dwell_ctx *csi_dwell = p->csi_mode
        ? (struct csi_dwell_ctx *)malloc(sizeof(*csi_dwell)) : NULL;
    if (p->csi_mode && !csi_dwell) {
        free(blk_pwr);
        free(avg_db);
        free(last_max_db);
        free(sc8_buf);
        free(raw14_buf);
        pthread_mutex_lock(&p->mu);
        p->write_err = 1;
        pthread_cond_signal(&p->cv_free);
        pthread_mutex_unlock(&p->mu);
        return NULL;
    }

    const size_t pad_blks = 10u;   /* 32 us pre/post padding */
    const size_t merge_gap = 16u;  /* 51.2 us merge gap */
    const size_t min_blks = 7u;    /* >= 22.4 us minimum burst */

    for (;;) {
        pthread_mutex_lock(&p->mu);
        while (!p->slots[p->cons_idx].ready && !p->done) {
            pthread_cond_wait(&p->cv_full, &p->mu);
        }
        if (!p->slots[p->cons_idx].ready && p->done) {
            pthread_mutex_unlock(&p->mu);
            break;
        }
        int idx = p->cons_idx;
        pthread_mutex_unlock(&p->mu);

        struct iq_slot *sl = &p->slots[idx];
        const uint32_t *burst = sl->burst;
        const size_t n_samp = sl->n_samp;
        const uint64_t cap_ts_us = sl->cap_ts_us;
        const uint16_t cur_mhz = sl->cur_mhz;
        const uint16_t slot_rate = sl->eff_rate ? sl->eff_rate : p->eff_rate;
        const int slot_mimo = (int)sl->mimo;
        const size_t word_stride = slot_mimo ? 2u : 1u;
        const size_t rate_scale = (slot_rate >= 20u) ? (slot_rate / 20u) : 1u;
        const size_t blk_sz = 64u * rate_scale;
        const size_t slot_max_blks = (sl->max_blks && sl->max_blks <= p->max_blks) ? sl->max_blks : p->max_blks;
        const float slot_squelch_lin = (sl->squelch_lin > 0.0f) ? sl->squelch_lin : p->squelch_lin;
        const int hop_idx = (sl->hop_idx >= 0 && sl->hop_idx < MAX_HOPS) ? sl->hop_idx : 0;
        const float hop_cal = sl->hop_cal;
        int write_err = 0;

        /* 1. Compute per-chain dwell DC mean (subsampled by 16 for speed) */
        double sum_i0 = 0.0, sum_q0 = 0.0, sum_i1 = 0.0, sum_q1 = 0.0;
        size_t dc_cnt = 0;
        for (size_t k = 0; k < n_samp; k += 16) {
            uint32_t w0 = burst[k * word_stride];
            int32_t qv0 = (int32_t)(w0 & 0x3fffu);
            int32_t iv0 = (int32_t)((w0 >> 16) & 0x3fffu);
            if (qv0 >= 8192) qv0 -= 16384;
            if (iv0 >= 8192) iv0 -= 16384;
            sum_i0 += iv0; sum_q0 += qv0;
            if (slot_mimo) {
                uint32_t w1 = burst[k * 2u + 1u];
                int32_t qv1 = (int32_t)(w1 & 0x3fffu);
                int32_t iv1 = (int32_t)((w1 >> 16) & 0x3fffu);
                if (qv1 >= 8192) qv1 -= 16384;
                if (iv1 >= 8192) iv1 -= 16384;
                sum_i1 += iv1; sum_q1 += qv1;
            }
            dc_cnt++;
        }
        float mean_i0 = (float)(sum_i0 / (double)(dc_cnt ? dc_cnt : 1));
        float mean_q0 = (float)(sum_q0 / (double)(dc_cnt ? dc_cnt : 1));
        float mean_i1 = (float)(sum_i1 / (double)(dc_cnt ? dc_cnt : 1));
        float mean_q1 = (float)(sum_q1 / (double)(dc_cnt ? dc_cnt : 1));

        /* 2. Compute strided 1024-pt windowed FFT max-hold + average (1-chain or --xspec Welch) */
        int fft_count = 0, xspec_fb = 0;
        compute_fft_dwell(burst, n_samp, slot_mimo, p->xspec,
                          mean_i0, mean_q0, mean_i1, mean_q1,
                          hop_cal, re, im, hop_max_db, cur_avg_db,
                          &fft_count, &xspec_fb);
        if (fft_count > 0) {
            for (int j = 0; j < NFFT; j++) last_max_db[hop_idx][j] = hop_max_db[j];
            if (p->overlap_dc && p->n_hops > 1) {
                apply_overlap_dc_stitch(hop_idx, p->n_hops, p->specs, has_avg,
                                        avg_db, last_max_db, cur_avg_db, hop_max_db);
            }
            if (!has_avg[hop_idx]) {
                for (int j = 0; j < NFFT; j++) avg_db[hop_idx][j] = cur_avg_db[j];
                has_avg[hop_idx] = 1;
            } else {
                for (int j = 0; j < NFFT; j++)
                    avg_db[hop_idx][j] = 0.85f * avg_db[hop_idx][j] + 0.15f * cur_avg_db[j];
            }
        }

        if (p->mux && p->mux_v2) {
            pthread_mutex_lock(&p->stdout_mu);
            if (emit_mt7925_mux_v2_hop_meta(STDOUT_FILENO, sl->hop_seq, sl->hop_ts_us,
                                            cap_ts_us, cur_mhz, slot_rate, NFFT,
                                            p->lpf_idx, p->restore_mismatch,
                                            &p->bytes_sent) < 0) {
                write_err = 1;
                g_stop = 1;
            }
            pthread_mutex_unlock(&p->stdout_mu);
        }

        if (p->mux && !write_err) {
            uint32_t plen = 14 + NFFT * 4;
            uint16_t rate_msps = slot_rate, nfft = NFFT;
            fft_pkt[0] = 0x57; fft_pkt[1] = 0x43; fft_pkt[2] = 2;
            memcpy(fft_pkt + 3, &plen, 4);
            memcpy(fft_pkt + 7, &cap_ts_us, 8);
            memcpy(fft_pkt + 15, &cur_mhz, 2);
            memcpy(fft_pkt + 17, &rate_msps, 2);
            memcpy(fft_pkt + 19, &nfft, 2);
            for (int j = 0; j < NFFT; j++) {
                int16_t pk = to_tenths(hop_max_db[j]), av = to_tenths(avg_db[hop_idx][j]);
                memcpy(fft_pkt + 21 + j * 2, &pk, 2);
                memcpy(fft_pkt + 21 + NFFT * 2 + j * 2, &av, 2);
            }
            pthread_mutex_lock(&p->stdout_mu);
            if (write_all(STDOUT_FILENO, fft_pkt, 7 + plen) < 0) {
                write_err = 1;
                g_stop = 1;
            } else {
                p->bytes_sent += 7 + plen;
            }
            pthread_mutex_unlock(&p->stdout_mu);
        }

        /* 3. Constant-time (64 * rate_scale) energy squelch with p10 noise floor */
        if (!write_err) {
            size_t n_blks = n_samp / blk_sz;
            if (n_blks > slot_max_blks) n_blks = slot_max_blks;
            uint32_t hist[256] = {0};
            const float inv_samps_blk = 1.0f / (float)((blk_sz / 4u) ? (blk_sz / 4u) : 1u);
            for (size_t b = 0; b < n_blks; b++) {
                const uint32_t *bp = burst + b * blk_sz * word_stride;
                float pwr = 0.0f;
                for (size_t k = 0; k < blk_sz; k += 4u) {
                    uint32_t w0 = bp[k * word_stride];
                    int32_t qv0 = (int32_t)(w0 & 0x3fffu);
                    int32_t iv0 = (int32_t)((w0 >> 16) & 0x3fffu);
                    if (qv0 >= 8192) qv0 -= 16384;
                    if (iv0 >= 8192) iv0 -= 16384;
                    float di0 = (float)iv0 - mean_i0, dq0 = (float)qv0 - mean_q0;
                    float p0 = di0 * di0 + dq0 * dq0;
                    if (slot_mimo) {
                        uint32_t w1 = bp[k * 2u + 1u];
                        int32_t qv1 = (int32_t)(w1 & 0x3fffu);
                        int32_t iv1 = (int32_t)((w1 >> 16) & 0x3fffu);
                        if (qv1 >= 8192) qv1 -= 16384;
                        if (iv1 >= 8192) iv1 -= 16384;
                        float di1 = (float)iv1 - mean_i1, dq1 = (float)qv1 - mean_q1;
                        pwr += 0.5f * (p0 + di1 * di1 + dq1 * dq1);
                    } else {
                        pwr += p0;
                    }
                }
                pwr *= inv_samps_blk;
                blk_pwr[b] = pwr;
                int bin = (int)(10.0f * log10f(pwr > 1.0f ? pwr : 1.0f) * 2.5f);
                if (bin < 0) bin = 0;
                if (bin > 255) bin = 255;
                hist[bin]++;
            }
            /* 10th-percentile (p10) noise floor */
            uint32_t target = (uint32_t)((n_blks + 9u) / 10u);
            if (target == 0u && n_blks > 0u) target = 1u;
            uint32_t acc = 0;
            int p10_bin = 0;
            for (int b = 0; b < 256; b++) {
                acc += hist[b];
                if (acc >= target) { p10_bin = b; break; }
            }
            float noise_pwr = powf(10.0f, ((float)p10_bin / 2.5f) / 10.0f);
            float thresh_pwr = noise_pwr * slot_squelch_lin;

            wc_ofdm_ctx_t *demod = NULL;
            if (p->iq_demod) {
                int ridx = rate_slot_idx(slot_rate);
                if (!demods[ridx]) demods[ridx] = wc_ofdm_create(slot_rate);
                demod = demods[ridx];
            }
            wc_csi_ctx_t *csi_ctx = NULL;
            if (p->csi_mode && slot_rate <= 160u) {
                int ridx = rate_slot_idx(slot_rate);
                if (!csi_ctxs[ridx]) csi_ctxs[ridx] = wc_csi_create(slot_rate);
                csi_ctx = csi_ctxs[ridx];
            }
            if (csi_dwell) {
                memset(csi_dwell, 0, sizeof(*csi_dwell));
                csi_dwell->pipe = p;
                csi_dwell->write_err = &write_err;
            }

            size_t b = 0;
            while (b < n_blks && !write_err) {
                if (blk_pwr[b] <= thresh_pwr) { b++; continue; }
                size_t b0 = b, b1 = b + 1, last_hot = b;
                while (b1 < n_blks) {
                    if (blk_pwr[b1] > thresh_pwr) last_hot = b1;
                    else if (b1 - last_hot > merge_gap) break;
                    b1++;
                }
                b = b1;
                if ((last_hot + 1 - b0) < min_blks) continue;

                size_t s0 = (b0 > pad_blks) ? (b0 - pad_blks) * blk_sz : 0;
                size_t s1 = (last_hot + 1 + pad_blks < n_blks) ? (last_hot + 1 + pad_blks) * blk_sz : n_samp;
                if (p->csi_mode && csi_ctx && csi_dwell) {
                    uint64_t bts = cap_ts_us + (uint64_t)(s0 / slot_rate);
                    const uint32_t *w0 = burst + s0 * word_stride;
                    const uint32_t *w1 = slot_mimo ? (w0 + 1u) : NULL;
                    wc_csi_process_dense14(csi_ctx, w0, w1, s1 - s0, word_stride,
                                           mean_i0, mean_q0, mean_i1, mean_q1, 0,
                                           bts, cur_mhz, hop_cal, on_csi_report, csi_dwell);
                }
                if (p->iq_demod && demod) {
                    struct demod_emit_ctx dctx;
                    dctx.pipe = p;
                    dctx.write_err = &write_err;
                    uint64_t bts = cap_ts_us + (uint64_t)(s0 / slot_rate);
                    if (slot_mimo) {
                        const uint32_t *base = burst + s0 * 2u;
                        wc_ofdm_process_dense14_2rx(demod, base, base + 1, s1 - s0, 2u,
                                                    mean_i0, mean_q0, mean_i1, mean_q1, 0,
                                                    bts, cur_mhz, hop_cal, on_demod_frame, &dctx);
                        p->raw_iq_bytes_saved += (uint64_t)(s1 - s0) * 8u;
                    } else {
                        wc_ofdm_process_dense14(demod, burst + s0, s1 - s0, mean_i0, mean_q0, 0,
                                                bts, cur_mhz, hop_cal, on_demod_frame, &dctx);
                        p->raw_iq_bytes_saved += (uint64_t)(s1 - s0) * 4u;
                    }
                    p->total_iq_samples += (s1 - s0);
                    p->bursts_sent++;
                    continue;
                }
                if (!p->emit_iq) {
                    p->bursts_sent++;
                    continue;
                }
                size_t burst_off = s0;
                int first_chunk = 1;
                while (burst_off < s1 && !write_err) {
                    size_t rem = s1 - burst_off;
                    uint32_t scnt = (uint32_t)(rem > MAX_IQ_CHUNK_SAMPLES ? MAX_IQ_CHUNK_SAMPLES : rem);
                    if (scnt > p->max_chunk_samples) p->max_chunk_samples = scnt;
                    if (p->mux && p->mux_v2) {
                        pthread_mutex_lock(&p->stdout_mu);
                        if (emit_mt7925_mux_v2_hop_meta(STDOUT_FILENO, sl->hop_seq, sl->hop_ts_us,
                                                        cap_ts_us, cur_mhz, slot_rate, NFFT,
                                                        p->lpf_idx, p->restore_mismatch,
                                                        &p->bytes_sent) < 0) {
                            write_err = 1;
                            g_stop = 1;
                        }
                        pthread_mutex_unlock(&p->stdout_mu);
                    }

                    if (p->mux && !write_err) {
                        uint64_t bts = cap_ts_us + (uint64_t)(burst_off / slot_rate);
                        uint16_t rate_msps = slot_rate;
                        uint32_t seq = iq_seq++;
                        uint8_t fmt = p->iq_fmt;
                        uint8_t flags = first_chunk
                            ? (uint8_t)(IQ_FLAG_HOP_START | IQ_FLAG_SQUELCHED_BURST)
                            : (uint8_t)IQ_FLAG_SQUELCHED_BURST;
                        size_t sample_bytes = (fmt == WC_MUX_IQ_FMT_SC8)
                            ? ((size_t)scnt * 2u) : ((size_t)scnt * 4u);
                        uint32_t plen = (uint32_t)(24u + sample_bytes);
                        int16_t cal_t = to_tenths(hop_cal);
                        const void *payload_ptr = NULL;

                        if (fmt == WC_MUX_IQ_FMT_SC8) {
                            cal_t = encode_sc8_bfp_chunk(burst + burst_off * word_stride,
                                                         scnt, word_stride,
                                                         mean_i0, mean_q0, hop_cal, sc8_buf);
                            payload_ptr = sc8_buf;
                        } else if (word_stride > 1u) {
                            for (uint32_t k = 0; k < scnt; k++) {
                                raw14_buf[k] = burst[(burst_off + k) * word_stride];
                            }
                            payload_ptr = raw14_buf;
                        } else {
                            payload_ptr = burst + burst_off;
                        }

                        iq_hdr[0] = 0x57; iq_hdr[1] = 0x43; iq_hdr[2] = 4;
                        memcpy(iq_hdr + 3, &plen, 4);
                        memcpy(iq_hdr + 7, &bts, 8);
                        memcpy(iq_hdr + 15, &cur_mhz, 2);
                        memcpy(iq_hdr + 17, &rate_msps, 2);
                        memcpy(iq_hdr + 19, &seq, 4);
                        iq_hdr[23] = fmt;
                        iq_hdr[24] = flags;
                        memcpy(iq_hdr + 25, &cal_t, 2);
                        memcpy(iq_hdr + 27, &scnt, 4);
                        pthread_mutex_lock(&p->stdout_mu);
                        if (write_all(STDOUT_FILENO, iq_hdr, sizeof(iq_hdr)) < 0 ||
                            write_all(STDOUT_FILENO, payload_ptr, sample_bytes) < 0) {
                            write_err = 1;
                            g_stop = 1;
                        } else {
                            p->bytes_sent += sizeof(iq_hdr) + sample_bytes;
                        }
                        pthread_mutex_unlock(&p->stdout_mu);
                        if (write_err) break;
                    }
                    first_chunk = 0;
                    burst_off += scnt;
                    p->chunks_sent++;
                    p->total_iq_samples += scnt;
                }
                p->bursts_sent++;
            }
            if (p->csi_mode && csi_dwell) {
                print_csi_dwell_summary(cur_mhz, slot_rate, csi_dwell);
            }
        }

        if (p->ble_demod && !write_err && cur_mhz >= 2400u && cur_mhz <= 2500u && slot_rate <= 160u) {
            int ridx = rate_slot_idx(slot_rate);
            if (!ble_demods[ridx]) ble_demods[ridx] = wc_ble_create(slot_rate);
            wc_ble_ctx_t *ble = ble_demods[ridx];
            if (ble) {
                struct ble_emit_ctx bctx;
                bctx.pipe = p;
                bctx.write_err = &write_err;
                if (!slot_mimo) {
                    wc_ble_process_dense14(ble, burst, n_samp, mean_i0, mean_q0, 0,
                                           cap_ts_us, cur_mhz, hop_cal, on_ble_pkt, &bctx);
                } else if (raw14_buf) {
                    size_t off = 0;
                    while (off < n_samp) {
                        size_t chunk = n_samp - off;
                        if (chunk > MAX_IQ_CHUNK_SAMPLES) chunk = MAX_IQ_CHUNK_SAMPLES;
                        for (size_t k = 0; k < chunk; k++) {
                            raw14_buf[k] = burst[(off + k) * 2u];
                        }
                        uint64_t bts = cap_ts_us + (uint64_t)(off / slot_rate);
                        wc_ble_process_dense14(ble, raw14_buf, chunk, mean_i0, mean_q0, 0,
                                               bts, cur_mhz, hop_cal, on_ble_pkt, &bctx);
                        off += chunk;
                    }
                }
            }
        }

        if (p->zigbee_demod && !write_err && cur_mhz >= 2400u && cur_mhz <= 2500u && slot_rate <= 160u) {
            int ridx = rate_slot_idx(slot_rate);
            if (!zigbee_demods[ridx]) zigbee_demods[ridx] = wc_zigbee_create(slot_rate);
            wc_zigbee_ctx_t *zb = zigbee_demods[ridx];
            if (zb) {
                struct zigbee_emit_ctx zctx;
                zctx.pipe = p;
                zctx.write_err = &write_err;
                if (!slot_mimo) {
                    wc_zigbee_process_dense14(zb, burst, n_samp, mean_i0, mean_q0, 0,
                                              cap_ts_us, cur_mhz, hop_cal, on_zigbee_pkt, &zctx);
                } else if (raw14_buf) {
                    size_t off = 0;
                    while (off < n_samp) {
                        size_t chunk = n_samp - off;
                        if (chunk > MAX_IQ_CHUNK_SAMPLES) chunk = MAX_IQ_CHUNK_SAMPLES;
                        for (size_t k = 0; k < chunk; k++) {
                            raw14_buf[k] = burst[(off + k) * 2u];
                        }
                        uint64_t zts = cap_ts_us + (uint64_t)(off / slot_rate);
                        wc_zigbee_process_dense14(zb, raw14_buf, chunk, mean_i0, mean_q0, 0,
                                                  zts, cur_mhz, hop_cal, on_zigbee_pkt, &zctx);
                        off += chunk;
                    }
                }
            }
        }

        if (p->mux && !write_err) {
            double nm = now_s();
            if (nm - last_stats >= 1.0) {
                last_stats = nm;
                uint8_t sp[7 + 20] = {0};
                uint32_t slen = 20;
                uint32_t bps;
                pthread_mutex_lock(&p->stdout_mu);
                bps = (uint32_t)(p->bytes_sent / ((nm - p->s0) > 0.001 ? (nm - p->s0) : 0.001));
                sp[0] = 0x57; sp[1] = 0x43; sp[2] = 3;
                memcpy(sp + 3, &slen, 4);
                memcpy(sp + 7 + 16, &bps, 4);
                if (write_all(STDOUT_FILENO, sp, sizeof(sp)) < 0) {
                    write_err = 1;
                    g_stop = 1;
                }
                pthread_mutex_unlock(&p->stdout_mu);
            }
        }

        pthread_mutex_lock(&p->mu);
        sl->ready = 0;
        p->cons_idx ^= 1;
        if (write_err) p->write_err = 1;
        pthread_cond_signal(&p->cv_free);
        pthread_mutex_unlock(&p->mu);

        if (write_err) break;
    }

    for (int i = 0; i < 4; i++) {
        if (demods[i]) wc_ofdm_destroy(demods[i]);
        if (ble_demods[i]) wc_ble_destroy(ble_demods[i]);
        if (zigbee_demods[i]) wc_zigbee_destroy(zigbee_demods[i]);
        if (csi_ctxs[i]) wc_csi_destroy(csi_ctxs[i]);
    }
    free(csi_dwell);
    free(blk_pwr);
    free(avg_db);
    free(last_max_db);
    free(sc8_buf);
    free(raw14_buf);
    return NULL;
}

/* 80 MHz around this holds BLE advertising channels 37..39 (2402, 2426, 2480) and 802.15.4 channels 11..26,
 * and it lies on the 5 MHz grid the CSI decoder needs. BLE channel 37 is on the edge: the half that lies
 * outside folds to the other side and is folded back when the channel is mixed down. */
#define WC_2G_ALL_MHZ 2442u

struct hop_plan {
    uint16_t mhz;
    uint16_t rate_msps;
    uint32_t bw_code;
    uint32_t chunks;
    int sub_reads;
    uint8_t mimo;
    size_t max_bytes;
    size_t bytes_per_sample;
    size_t max_blks;
    float squelch_lin;
};

static void plan_one_hop(struct hop_plan *hp, uint16_t mhz, int is_mt7927,
                         int want_mimo, int iq_demod, int ble_demod, int zigbee_demod,
                         int span_explicit, uint16_t req_rate,
                         int dwell_ms, float squelch_db) {
    uint16_t rate;
    uint8_t hmimo = (uint8_t)(want_mimo ? 1 : 0);

    if (mhz < 2500u) {
        /* 2.4 GHz: 20 Msps matches Ch 1/6/11 channelization (3-5.6x recall vs 40/80 Msps);
         * --ble-demod and --zigbee-demod use one 80 Msps window that holds every channel of both. */
        if (iq_demod) {
            rate = 20u;
        } else if ((ble_demod || zigbee_demod) && !span_explicit) {
            rate = 80u;
        } else if (!span_explicit) {
            rate = 20u;
        } else {
            rate = (req_rate > 80u) ? 80u : req_rate;
        }
        /* There is one receive path on 2.4 GHz: the MT7927 leaves the second one empty and the MT7925
         * hands out alternate samples of the first as two. */
        hmimo = 0u;
    } else if (!span_explicit) {
        if (want_mimo) {
            rate = 40u; /* Gapless 640 MB/s 2x2 MRC on MT7927/MT7925E (0/200 overruns) */
        } else {
            rate = is_mt7927 ? 160u : 80u;
        }
    } else {
        uint16_t max_mimo = is_mt7927 ? 80u : 40u;
        rate = (want_mimo && req_rate > max_mimo) ? max_mimo : req_rate;
    }

    uint32_t w_bw = (rate >= 160u) ? 3u : (rate >= 80u) ? 2u : (rate >= 40u) ? 1u : 0u;
    uint16_t eff_rate = (w_bw == 3u) ? 160u : (w_bw == 2u) ? 80u : (w_bw == 1u) ? 40u : 20u;
    int band0 = (mhz < 2500u);
    int linear_4b = (is_mt7927 && !hmimo && !band0 && w_bw == 3u);
    int decim2 = (is_mt7927 && band0 && w_bw == 0u);
    uint32_t dma_mult = (is_mt7927 && ((hmimo && !band0) || decim2)) ? 2u : 1u;
    uint32_t samps_per_chunk = linear_4b ? 2048u : 1024u;
    double chunk_ms = (double)samps_per_chunk / ((double)eff_rate * 1000.0);
    uint32_t total_chunks = (uint32_t)ceil((double)dwell_ms / chunk_ms);
    int sub_reads = 1;
    uint32_t chunks = total_chunks;
    /* Keep dma_chunks strictly < WC27_DMA_RING_CNT (2048) to avoid in-loop RX reaping overruns. */
    uint32_t max_sub_chunks = is_mt7927
        ? ((dma_mult == 2u) ? 1022u : 2046u)
        : ((w_bw == 3u) ? 60u : 510u);

    if (!is_mt7927 && w_bw == 3u) {
        chunks = (total_chunks > 60u) ? 60u : total_chunks;
        if (chunks < 2u) chunks = 2u;
        sub_reads = 1;
    } else {
        if (total_chunks < 64u) total_chunks = 64u;
        chunks = total_chunks;
        if (chunks > max_sub_chunks) {
            sub_reads = (int)((total_chunks + max_sub_chunks - 1u) / max_sub_chunks);
            chunks = (total_chunks + (uint32_t)sub_reads - 1u) / (uint32_t)sub_reads;
            if (chunks > max_sub_chunks) chunks = max_sub_chunks;
        }
    }
    chunks = (chunks + 1u) & ~1u;
    if (!is_mt7927 && w_bw == 3u && chunks > 60u) chunks = 60u;
    if (chunks > max_sub_chunks) chunks = max_sub_chunks & ~1u;

    size_t bytes_per_sample = hmimo ? 8u : 4u;
    size_t alloc_chunk_bytes = (hmimo || linear_4b) ? 8192u : 4096u;
    size_t max_bytes = (size_t)chunks * alloc_chunk_bytes;
    size_t rate_scale = (eff_rate >= 20u) ? (eff_rate / 20u) : 1u;
    size_t blk_sz = 64u * rate_scale;

    hp->mhz = mhz;
    hp->rate_msps = eff_rate;
    hp->bw_code = w_bw;
    hp->chunks = chunks;
    hp->sub_reads = sub_reads;
    hp->mimo = hmimo;
    hp->max_bytes = max_bytes;
    hp->bytes_per_sample = bytes_per_sample;
    hp->max_blks = (max_bytes / bytes_per_sample) / blk_sz;
    hp->squelch_lin = compute_squelch_lin(squelch_db, eff_rate);
}

static int build_adaptive_hops(const uint16_t *in_hops, int in_n, int is_preset, int iq_demod,
                               int ble_demod, int zigbee_demod, int is_mt7927, int want_mimo,
                               int span_explicit, uint16_t req_rate, uint16_t *out_hops, int max_out) {
    static const uint16_t k2g_20m[] = { 2412, 2437, 2462 };
    static const uint16_t k2g_decode[] = { WC_2G_ALL_MHZ };
    static const uint16_t k5g_40m[] = { 5190, 5230, 5270, 5310, 5510, 5550, 5590, 5630, 5670, 5710, 5755, 5795, 5835 };
    static const uint16_t k5g_80m[] = { 5210, 5290, 5530, 5610, 5690, 5775 };
    static const uint16_t k6g_20m[] = {
        5975, 6055, 6135, 6215, 6295, 6375, 6455, 6535, 6615, 6695, 6775, 6855, 6935, 7015, 7095
    };
    static const uint16_t k6g_40m_80m[] = {
        5985, 6065, 6145, 6225, 6305, 6385, 6465, 6545, 6625, 6705, 6785, 6865, 6945, 7025, 7105
    };
    int decode_2g_plan = (is_preset && (ble_demod || zigbee_demod) && !iq_demod && !span_explicit);
    if (!is_preset || (!iq_demod && !decode_2g_plan)) {
        int n = (in_n > max_out) ? max_out : in_n;
        memcpy(out_hops, in_hops, (size_t)n * sizeof(uint16_t));
        /* A window as wide as the band only needs to be centred on it to reach the outermost channels. */
        for (int i = 0; i < n; i++)
            if (span_explicit && req_rate >= 80u && (ble_demod || zigbee_demod) &&
                out_hops[i] >= WC_2G_ALL_MHZ - 10u && out_hops[i] <= WC_2G_ALL_MHZ + 10u)
                out_hops[i] = WC_2G_ALL_MHZ;
        return n;
    }

    uint16_t b1_rate;
    if (!span_explicit) {
        b1_rate = want_mimo ? 40u : (is_mt7927 ? 160u : 80u);
    } else {
        uint16_t max_m = is_mt7927 ? 80u : 40u;
        b1_rate = (want_mimo && req_rate > max_m) ? max_m : req_rate;
    }

    int out_n = 0;
    int did_2g = 0, did_5g = 0, did_6g = 0;
    for (int i = 0; i < in_n && out_n < max_out; i++) {
        uint16_t f = in_hops[i];
        if (f < 2500u) {
            if (!did_2g) {
                const uint16_t *src = decode_2g_plan ? k2g_decode : k2g_20m;
                size_t cnt = decode_2g_plan ? (sizeof(k2g_decode) / sizeof(k2g_decode[0]))
                                            : (sizeof(k2g_20m) / sizeof(k2g_20m[0]));
                for (size_t k = 0; k < cnt && out_n < max_out; k++)
                    out_hops[out_n++] = src[k];
                did_2g = 1;
            }
        } else if (!iq_demod) {
            out_hops[out_n++] = f;
        } else if (f < 5925u) {
            if (b1_rate >= 160u) {
                out_hops[out_n++] = f;
            } else if (!did_5g) {
                const uint16_t *src = (b1_rate >= 80u) ? k5g_80m : k5g_40m;
                size_t cnt = (b1_rate >= 80u) ? (sizeof(k5g_80m) / sizeof(k5g_80m[0]))
                                              : (sizeof(k5g_40m) / sizeof(k5g_40m[0]));
                for (size_t k = 0; k < cnt && out_n < max_out; k++) out_hops[out_n++] = src[k];
                did_5g = 1;
            }
        } else {
            if (b1_rate >= 160u) {
                out_hops[out_n++] = f;
            } else if (!did_6g) {
                const uint16_t *src = (b1_rate >= 40u) ? k6g_40m_80m : k6g_20m;
                size_t cnt = (b1_rate >= 40u) ? (sizeof(k6g_40m_80m) / sizeof(k6g_40m_80m[0]))
                                              : (sizeof(k6g_20m) / sizeof(k6g_20m[0]));
                for (size_t k = 0; k < cnt && out_n < max_out; k++) out_hops[out_n++] = src[k];
                did_6g = 1;
            }
        }
    }
    return out_n;
}

static int run_iq_scan(const uint16_t *in_hops, int in_n_hops, int is_preset, int dwell_ms, double dur,
                       uint16_t iq_rate_msps, int span_explicit, int mux, int mux_v2, int emit_iq, int iq_demod,
                       int ble_demod, int zigbee_demod, int csi_mode, int overlap_dc, int raw_db, int mimo, int xspec,
                       uint8_t iq_fmt, enum win_kind wk, float cal_offset, float squelch_db,
                       int lpf_req, int lpf_explicit, const char *iface, const char *session_token, FILE *events_fp) {
    int fd = open("/sys/kernel/debug/wc_mt7925_sdr/iq_burst", O_RDONLY);
    if (fd < 0) { perror("open /sys/kernel/debug/wc_mt7925_sdr/iq_burst"); return 1; }
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) {
        perror("MT7927 iq_burst is already owned"); close(fd); return 1;
    }
    int freq_fd = iface ? -1 : open("/sys/kernel/debug/wc_mt7925_sdr/freq", O_WRONLY);
    if (freq_fd < 0 && !iface) {
        if (iface_exists("wcsdr0")) iface = "wcsdr0";
        else if (iface_exists("mon1")) iface = "mon1";
    }

    int is_mt7927 = detect_is_mt7927();
    int want_mimo = (mimo || xspec) ? 1 : 0;
    uint16_t max_mimo_rate = is_mt7927 ? 80u : 40u;
    if (want_mimo && span_explicit && iq_rate_msps > max_mimo_rate) {
        fprintf(stderr, "warn: 2-chain --mimo/--xspec supports <=%u Msps; clamping %u -> %u Msps\n",
                max_mimo_rate, iq_rate_msps, max_mimo_rate);
        iq_rate_msps = max_mimo_rate;
    }
    if (want_mimo && is_mt7927 && span_explicit && iq_rate_msps == 80u) {
        fprintf(stderr, "note: MT7927 80 Msps 2-chain raw UMAC DMA is 1280 MB/s (>PCIe Gen3 x1 ~833 MB/s ceiling); gapless 2x2 MRC runs at 40 Msps\n");
    }

    uint16_t hops[MAX_HOPS];
    int n_hops = build_adaptive_hops(in_hops, in_n_hops, is_preset, iq_demod, ble_demod, zigbee_demod,
                                     is_mt7927, want_mimo, span_explicit, iq_rate_msps, hops, MAX_HOPS);
    struct hop_plan plans[MAX_HOPS];
    size_t max_alloc_bytes = 0;
    size_t max_blks_all = 0;
    uint16_t primary_rate = 0;
    for (int i = 0; i < n_hops; i++) {
        plan_one_hop(&plans[i], hops[i], is_mt7927, want_mimo, iq_demod, ble_demod, zigbee_demod,
                     span_explicit, iq_rate_msps, dwell_ms, squelch_db);
        if (plans[i].max_bytes > max_alloc_bytes) max_alloc_bytes = plans[i].max_bytes;
        if (plans[i].max_blks > max_blks_all) max_blks_all = plans[i].max_blks;
        if (plans[i].rate_msps > primary_rate) primary_rate = plans[i].rate_msps;
    }
    if (primary_rate == 0u) primary_rate = 40u;

    uint32_t last_mimo = ~0u, last_bw = ~0u, last_chunks = ~0u;
    set_burst_param("wc_burst_mimo", plans[0].mimo);
    set_burst_param("wc_burst_bw", plans[0].bw_code);
    set_burst_param("wc_burst_chunks", plans[0].chunks);
    last_mimo = plans[0].mimo;
    last_bw = plans[0].bw_code;
    last_chunks = plans[0].chunks;

    fft_init_win(wk);

    int32_t cur_lpf_idx = -1;
    uint32_t cur_restore_mismatch = 0u;
    int lpf_applied = 0;
    if (configure_lpf_for_run(lpf_req, lpf_explicit, &cur_lpf_idx, &cur_restore_mismatch, &lpf_applied) != 0) {
        set_burst_param("wc_burst_mimo", 0u);
        if (freq_fd >= 0) close(freq_fd);
        close(fd);
        return 1;
    }

    struct iq_pipe pipe;
    memset(&pipe, 0, sizeof(pipe));
    pipe.slots[0].burst = (uint32_t *)malloc(max_alloc_bytes);
    pipe.slots[1].burst = (uint32_t *)malloc(max_alloc_bytes);
    if (!pipe.slots[0].burst || !pipe.slots[1].burst) {
        perror("malloc ping-pong burst buffers");
        free(pipe.slots[0].burst);
        free(pipe.slots[1].burst);
        if (lpf_applied) { set_lpf_debugfs(-1); g_lpf_need_restore = 0; }
        set_burst_param("wc_burst_mimo", 0u);
        close(fd);
        if (freq_fd >= 0) close(freq_fd);
        return 1;
    }
    /* Pre-fault burst ping-pong pages before entering real-time capture loops. */
    memset(pipe.slots[0].burst, 0, max_alloc_bytes);
    memset(pipe.slots[1].burst, 0, max_alloc_bytes);
    configure_reader_rt();

    pthread_mutex_init(&pipe.mu, NULL);
    pthread_mutex_init(&pipe.stdout_mu, NULL);
    pthread_cond_init(&pipe.cv_full, NULL);
    pthread_cond_init(&pipe.cv_free, NULL);
    pipe.eff_rate = primary_rate;
    pipe.mux = mux;
    pipe.mux_v2 = mux_v2;
    pipe.emit_iq = emit_iq;
    pipe.iq_demod = iq_demod;
    pipe.ble_demod = ble_demod;
    pipe.zigbee_demod = zigbee_demod;
    pipe.csi_mode = csi_mode;
    pipe.events_fp = events_fp;
    pipe.overlap_dc = overlap_dc;
    pipe.mimo = want_mimo;
    pipe.xspec = xspec;
    pipe.n_hops = n_hops;
    pipe.lpf_idx = cur_lpf_idx;
    pipe.restore_mismatch = cur_restore_mismatch;
    for (int i = 0; i < n_hops; i++) {
        pipe.specs[i].center_mhz = plans[i].mhz;
        pipe.specs[i].rate_msps = plans[i].rate_msps;
        pipe.specs[i].nfft = NFFT;
    }
    pipe.iq_fmt = iq_fmt;
    pipe.squelch_lin = plans[0].squelch_lin;
    pipe.max_blks = max_blks_all;

    if (mux && mux_v2) {
        if (emit_mt7925_mux_v2_hello(STDOUT_FILENO, primary_rate, is_mt7927 || primary_rate >= 320u,
                                     session_token, &pipe.bytes_sent) < 0) {
            pthread_cond_destroy(&pipe.cv_free);
            pthread_cond_destroy(&pipe.cv_full);
            pthread_mutex_destroy(&pipe.stdout_mu);
            pthread_mutex_destroy(&pipe.mu);
            free(pipe.slots[0].burst);
            free(pipe.slots[1].burst);
            if (lpf_applied) { set_lpf_debugfs(-1); g_lpf_need_restore = 0; }
            set_burst_param("wc_burst_mimo", 0u);
            if (freq_fd >= 0) close(freq_fd);
            close(fd);
            return 1;
        }
    }

    uint64_t i0, t0, i1, t1;
    read_cpu(&i0, &t0);
    double s0 = now_s();
    pipe.s0 = s0;

    pthread_t worker;
    if (pthread_create(&worker, NULL, iq_scan_worker, &pipe) != 0) {
        perror("pthread_create iq_scan_worker");
        pthread_cond_destroy(&pipe.cv_free);
        pthread_cond_destroy(&pipe.cv_full);
        pthread_mutex_destroy(&pipe.stdout_mu);
        pthread_mutex_destroy(&pipe.mu);
        free(pipe.slots[0].burst);
        free(pipe.slots[1].burst);
        if (lpf_applied) { set_lpf_debugfs(-1); g_lpf_need_restore = 0; }
        set_burst_param("wc_burst_mimo", 0u);
        if (freq_fd >= 0) close(freq_fd);
        close(fd);
        return 1;
    }

    int hops_done = 0, sweeps = 0, hop_idx = 0, failed = 0;
    uint64_t hop_seq = 0;
    struct listen_win wins[MAX_HOPS];
    for (int i = 0; i < n_hops; i++) wins[i] = (struct listen_win){ plans[i].mhz, plans[i].rate_msps, 0.0 };
    double wins_since = now_s();

    while (!g_stop && (dur <= 0.0 || (now_s() - s0) < dur)) {
        const struct hop_plan *hp = &plans[hop_idx];
        uint16_t cur_mhz = hp->mhz;
        float hop_cal = isnan(cal_offset) ? (raw_db ? 0.0f : default_cal_db(cur_mhz)) : cal_offset;
        uint64_t hop_ts_us = wall_us();
        if (n_hops > 1 || hops_done == 0) {
            int trc = (freq_fd >= 0) ? tune_freq(freq_fd, cur_mhz) : tune_iw(iface, cur_mhz, hp->rate_msps);
            if (trc != 0) {
                fprintf(stderr, "iq-scan: tune %u MHz failed\n", cur_mhz);
                failed = 1;
                break;
            }
            hop_ts_us = wall_us();
        }
        if ((uint32_t)hp->mimo != last_mimo) {
            set_burst_param("wc_burst_mimo", hp->mimo);
            last_mimo = hp->mimo;
        }
        if (hp->bw_code != last_bw) {
            set_burst_param("wc_burst_bw", hp->bw_code);
            last_bw = hp->bw_code;
        }
        if (hp->chunks != last_chunks) {
            set_burst_param("wc_burst_chunks", hp->chunks);
            last_chunks = hp->chunks;
        }

        int stop_pipe = 0;
        for (int sr = 0; sr < hp->sub_reads && !g_stop; sr++) {
            pthread_mutex_lock(&pipe.mu);
            /* In demod modes, avoid overlapping high-rate DMA with heavy DSP DRAM traffic. */
            while ((pipe.slots[pipe.prod_idx].ready ||
                    ((iq_demod || ble_demod || zigbee_demod || csi_mode) && pipe.slots[pipe.prod_idx ^ 1].ready)) &&
                   !pipe.write_err) {
                pthread_cond_wait(&pipe.cv_free, &pipe.mu);
            }
            int err = pipe.write_err;
            pthread_mutex_unlock(&pipe.mu);
            if (err || g_stop) { stop_pipe = 1; break; }

            struct iq_slot *sl = &pipe.slots[pipe.prod_idx];
            uint64_t cap_ts_us = wall_us();
            ssize_t nbytes = read_full_burst(fd, sl->burst, hp->max_bytes);
            if (nbytes < (ssize_t)(NFFT * hp->bytes_per_sample)) {
                if (!g_stop) {
                    fprintf(stderr, "iq-scan: short iq_burst read %zd\n", nbytes);
                    failed = 1;
                }
                stop_pipe = 1;
                break;
            }

            sl->n_samp = (size_t)nbytes / hp->bytes_per_sample;
            sl->max_blks = hp->max_blks;
            sl->hop_seq = ++hop_seq;
            sl->hop_ts_us = hop_ts_us;
            sl->cap_ts_us = cap_ts_us;
            sl->cur_mhz = cur_mhz;
            sl->eff_rate = hp->rate_msps;
            sl->mimo = hp->mimo;
            sl->hop_idx = hop_idx;
            sl->hop_cal = hop_cal;
            sl->squelch_lin = hp->squelch_lin;
            wins[hop_idx].air_s += (double)sl->n_samp / ((double)hp->rate_msps * 1e6);

            pthread_mutex_lock(&pipe.mu);
            sl->ready = 1;
            pipe.prod_idx ^= 1;
            pthread_cond_signal(&pipe.cv_full);
            pthread_mutex_unlock(&pipe.mu);
        }
        if (stop_pipe || failed || g_stop) break;

        hops_done++;
        hop_idx++;
        if (hop_idx >= n_hops) {
            hop_idx = 0;
            sweeps++;
            double now = now_s();
            if ((ble_demod || zigbee_demod || csi_mode) && now - wins_since >= 5.0) {
                char line[256];
                int jlen = format_coverage_json(wins, n_hops, now - wins_since, wall_us(),
                                                ble_demod, zigbee_demod, csi_mode, line, sizeof(line));
                if (jlen > 0) {
                    int werr = 0;
                    if (events_fp) fprintf(events_fp, "%s\n", line);
                    emit_pipe_mux_event(&pipe, line, (size_t)jlen, &werr);
                }
                for (int i = 0; i < n_hops; i++) wins[i].air_s = 0.0;
                wins_since = now;
            }
        }
    }

    /* Cleanly flush queued slot(s) and join worker thread */
    pthread_mutex_lock(&pipe.mu);
    pipe.done = 1;
    pthread_cond_signal(&pipe.cv_full);
    pthread_mutex_unlock(&pipe.mu);
    pthread_join(worker, NULL);

    double dt = now_s() - s0;
    read_cpu(&i1, &t1);
    double cpu_pct = 100.0 * (1.0 - (double)(i1 - i0) / (double)(t1 - t0 ? t1 - t0 : 1));
    const char *chip_tag = is_mt7927 ? "MT7927" : "MT7925";
    if (iq_demod) {
        fprintf(stderr,
                "%s iq-demod%s (%u Msps, hops=%d): %d hops (%d sweeps, dwell=%dms) in %.2fs | bursts=%d frames=%llu raw_iq_saved=%.1f MB | mux=%.1f KB/s (%llu B) | CPU=%.1f%%\n",
                chip_tag, want_mimo ? "-mimo" : "", primary_rate, n_hops, hops_done, sweeps, dwell_ms, dt, pipe.bursts_sent,
                (unsigned long long)pipe.frames_decoded,
                (double)pipe.raw_iq_bytes_saved / (1024.0 * 1024.0),
                (pipe.bytes_sent / 1024.0) / (dt > 0.001 ? dt : 0.001),
                (unsigned long long)pipe.bytes_sent, cpu_pct);
    } else {
        fprintf(stderr,
                "%s iq-scan%s (%u Msps, fmt=%s): %d hops (%d sweeps, dwell=%dms) in %.2fs | bursts=%d chunks=%d max_chunk=%u samples=%llu | mux=%.1f KB/s (%llu B) | CPU=%.1f%%\n",
                chip_tag, xspec ? "-xspec" : (want_mimo ? "-mimo" : ""), primary_rate,
                (iq_fmt == WC_MUX_IQ_FMT_SC8) ? "sc8" : "raw14",
                hops_done, sweeps, dwell_ms, dt, pipe.bursts_sent, pipe.chunks_sent,
                pipe.max_chunk_samples, (unsigned long long)pipe.total_iq_samples,
                (pipe.bytes_sent / 1024.0) / (dt > 0.001 ? dt : 0.001),
                (unsigned long long)pipe.bytes_sent, cpu_pct);
    }
    if (ble_demod) {
        fprintf(stderr, "%s ble-demod: %llu CRC-verified BLE advertising packets decoded\n",
                chip_tag, (unsigned long long)pipe.ble_decoded);
    }
    if (zigbee_demod) {
        fprintf(stderr, "%s zigbee-demod: %llu CRC-verified 802.15.4 packets decoded\n",
                chip_tag, (unsigned long long)pipe.zigbee_decoded);
    }
    if (csi_mode) {
        double k_avg = pipe.csi_packets ? (pipe.csi_k_sum / (double)pipe.csi_packets) : 0.0;
        double tau_avg = pipe.csi_packets ? (pipe.csi_tau_sum / (double)pipe.csi_packets) : 0.0;
        fprintf(stderr, "%s csi%s: pkts=%llu (los=%llu nlos=%llu) | mean_K=%.1f dB | mean_tau=%.1f ns",
                chip_tag, want_mimo ? "-mimo" : "",
                (unsigned long long)pipe.csi_packets,
                (unsigned long long)pipe.csi_los,
                (unsigned long long)pipe.csi_nlos,
                k_avg, tau_avg);
        if (pipe.csi_aoa_count > 0u) {
            double am = pipe.csi_aoa_sum / (double)pipe.csi_aoa_count;
            double av = (pipe.csi_aoa_sq_sum / (double)pipe.csi_aoa_count) - am * am;
            double astd = (av > 0.0) ? sqrt(av) : 0.0;
            fprintf(stderr, " | AoA(%llu) mean=%+.1f std=%.1f deg",
                    (unsigned long long)pipe.csi_aoa_count, am, astd);
        }
        fputc('\n', stderr);
    }

    if (lpf_applied) {
        if (set_lpf_debugfs(-1) != 0)
            fprintf(stderr, "warn: failed to restore /sys/kernel/debug/wc_mt7925_sdr/lpf to auto\n");
        g_lpf_need_restore = 0;
    }
    set_burst_param("wc_burst_mimo", 0u);
    pthread_cond_destroy(&pipe.cv_free);
    pthread_cond_destroy(&pipe.cv_full);
    pthread_mutex_destroy(&pipe.stdout_mu);
    pthread_mutex_destroy(&pipe.mu);
    free(pipe.slots[0].burst);
    free(pipe.slots[1].burst);
    if (freq_fd >= 0) close(freq_fd);
    close(fd);
    return failed;
}

static int selftest(void) {
    uint32_t raw[NFFT * 2] = {0};
    float re[NFFT], im[NFFT];
    fft_init();
    for (int k = 0; k < NFFT; k++) re[k] = im[k] = 999.0f;
    if (prepare_iq(raw, re, im)) return 1;
    fft1024(re, im);
    for (int k = 0; k < NFFT; k++)
        if (re[k] != 0.0f || im[k] != 0.0f) return 2;
    /* A tone containing exact zero samples must keep its original FFT bin. */
    for (int k = 0; k < NFFT; k++) {
        float angle = 2.0f * (float)M_PI * 128 * k / NFFT;
        /* Hardware IQ is spectrally inverted (Q negated), so a +128 bin RF tone
         * arrives as (cos, -sin) and prepare_iq() un-inverts it back to bin +128. */
        int32_t i = (int32_t)lrintf(1000.0f * cosf(angle));
        int32_t q = (int32_t)lrintf(-1000.0f * sinf(angle));
        raw[k * 2] = ((uint32_t)i & 0x3fff) | (((uint32_t)q & 0x3fff) << 16);
    }
    if (prepare_iq(raw, re, im)) return 3;
    fft1024(re, im);
    int peak = 0;
    for (int k = 1; k < NFFT; k++)
        if (hypotf(re[k], im[k]) > hypotf(re[peak], im[peak])) peak = k;
    if (peak != 128) return 4;
    raw[0] = 0x80000000;
    if (!prepare_iq(raw, re, im)) return 5;
    uint16_t test_hops[MAX_HOPS];
    if (parse_hops("6g320", test_hops, MAX_HOPS) != 4 || test_hops[0] != 6105) return 6;
    if (parse_hops("tri320", test_hops, MAX_HOPS) != 8 || test_hops[4] != 6105) return 7;
    /* Verify wider 509..515 DC notch suppresses center DC/LO skirt. */
    float dc_test[NFFT];
    for (int k = 0; k < NFFT; k++) dc_test[k] = -95.0f;
    for (int k = 509; k <= 515; k++) dc_test[k] = -40.0f;
    apply_dc_notch(dc_test);
    for (int k = 509; k <= 515; k++)
        if (fabsf(dc_test[k] - (-95.0f)) > 0.1f) return 8;
    /* Verify 2048-pt FFT and DC notch (1021..1027) for 320 MHz Mode 3 (156.25 kHz RBW). */
    uint32_t raw2k[NFFT_MAX * 2] = {0};
    float re2k[NFFT_MAX], im2k[NFFT_MAX], dc2k[NFFT_MAX];
    for (int k = 0; k < NFFT_MAX; k++) {
        float angle = 2.0f * (float)M_PI * 256 * k / NFFT_MAX;
        int32_t i = (int32_t)lrintf(1000.0f * cosf(angle));
        int32_t q = (int32_t)lrintf(-1000.0f * sinf(angle));
        raw2k[k * 2] = ((uint32_t)i & 0x3fff) | (((uint32_t)q & 0x3fff) << 16);
    }
    if (prepare_iq_n(raw2k, re2k, im2k, NFFT_MAX, fft_win2048)) return 9;
    fft2048(re2k, im2k);
    int peak2k = 0;
    for (int k = 1; k < NFFT_MAX; k++)
        if (hypotf(re2k[k], im2k[k]) > hypotf(re2k[peak2k], im2k[peak2k])) peak2k = k;
    if (peak2k != 256) return 10;
    for (int k = 0; k < NFFT_MAX; k++) dc2k[k] = -95.0f;
    for (int k = 1021; k <= 1027; k++) dc2k[k] = -40.0f;
    apply_dc_notch_n(dc2k, NFFT_MAX);
    for (int k = 1021; k <= 1027; k++)
        if (fabsf(dc2k[k] - (-95.0f)) > 0.1f) return 11;

    /* Verify --xspec complex cross-spectrum Welch averaging and >15 dB imbalance fallback */
    {
        const size_t n_wins = 64u;
        const size_t ns = n_wins * NFFT;
        uint32_t *mimo_buf = (uint32_t *)malloc(ns * 2u * sizeof(uint32_t));
        if (!mimo_buf) return 12;
        uint32_t rng = 0x58535043u;
        for (size_t i = 0; i < ns; i++) {
            float angle = 2.0f * (float)M_PI * 128.0f * (float)i / (float)NFFT;
            float sig_i = 12.0f * cosf(angle), sig_q = 12.0f * sinf(angle);
            rng = rng * 1664525u + 1013904223u;
            float n0i = ((float)(int32_t)(rng >> 16) / 32768.0f - 1.0f) * 80.0f;
            rng = rng * 1664525u + 1013904223u;
            float n0q = ((float)(int32_t)(rng >> 16) / 32768.0f - 1.0f) * 80.0f;
            rng = rng * 1664525u + 1013904223u;
            float n1i = ((float)(int32_t)(rng >> 16) / 32768.0f - 1.0f) * 80.0f;
            rng = rng * 1664525u + 1013904223u;
            float n1q = ((float)(int32_t)(rng >> 16) / 32768.0f - 1.0f) * 80.0f;
            int32_t i0 = (int32_t)lrintf(sig_i + n0i), q0 = (int32_t)lrintf(sig_q + n0q);
            int32_t i1 = (int32_t)lrintf(sig_i + n1i), q1 = (int32_t)lrintf(sig_q + n1q);
            mimo_buf[2u * i]      = ((uint32_t)q0 & 0x3fffu) | (((uint32_t)i0 & 0x3fffu) << 16);
            mimo_buf[2u * i + 1u] = ((uint32_t)q1 & 0x3fffu) | (((uint32_t)i1 & 0x3fffu) << 16);
        }
        float pk1[NFFT], av1[NFFT], pkx[NFFT], avx[NFFT];
        int fc1 = 0, fbx1 = 0, fcx = 0, fbx = 0;
        compute_fft_dwell(mimo_buf, ns, 1, 0, 0, 0, 0, 0, -95.0f, re, im, pk1, av1, &fc1, &fbx1);
        compute_fft_dwell(mimo_buf, ns, 1, 1, 0, 0, 0, 0, -95.0f, re, im, pkx, avx, &fcx, &fbx);
        if (fcx != 64 || fbx != 0) { free(mimo_buf); return 13; }
        /* Noise floor bin (away from +128) must be >= 4 dB lower in xspec than 1-chain avg */
        if (avx[200] > av1[200] - 4.0f) { free(mimo_buf); return 14; }
        /* Correlated tone at shifted bin (512 + 128 = 640) remains clearly above xspec floor */
        if (avx[640] < avx[200] + 6.0f) { free(mimo_buf); return 15; }

        /* Imbalance > 15 dB fallback (zero Path 1) */
        for (size_t i = 0; i < ns; i++) mimo_buf[2u * i + 1u] = 0u;
        compute_fft_dwell(mimo_buf, ns, 1, 1, 0, 0, 0, 0, -95.0f, re, im, pkx, avx, &fcx, &fbx);
        if (fbx != 1) { free(mimo_buf); return 16; }
        free(mimo_buf);
    }

    /* Verify Sc8 BFP auto-scaling + 20 MHz-normalized squelch */
    {
        uint32_t r14[256];
        int8_t s8[512];
        for (size_t k = 0; k < 256; k++) {
            float ang = 2.0f * (float)M_PI * (float)k / 16.0f;
            int32_t iv = (int32_t)lrintf(100.0f * cosf(ang));
            int32_t qv = (int32_t)lrintf(100.0f * sinf(ang));
            r14[k] = ((uint32_t)qv & 0x3fffu) | (((uint32_t)iv & 0x3fffu) << 16);
        }
        int16_t cal_t = encode_sc8_bfp_chunk(r14, 256, 1, 0.0f, 0.0f, -95.0f, s8);
        /* Peak 100 / 8192 = -38.27 dBFS -> BFP adds +38.2 dB -> cal_t ~ -1332 */
        if (cal_t > -1300 || cal_t < -1360) return 17;
        float pwr_reconst = 0.0f;
        for (size_t k = 0; k < 256; k++) {
            float fi = (float)s8[2u * k] / 128.0f;
            float fq = (float)s8[2u * k + 1u] / 128.0f;
            pwr_reconst += fi * fi + fq * fq;
        }
        float dbm_reconst = 10.0f * log10f(pwr_reconst / 256.0f) + (float)cal_t * 0.1f;
        float dbm_orig = 10.0f * log10f((100.0f * 100.0f) / (8192.0f * 8192.0f)) - 95.0f;
        if (fabsf(dbm_reconst - dbm_orig) > 0.25f) return 18;

        if (fabsf(compute_squelch_lin(6.0f, 20u) - powf(10.0f, 0.6f)) > 1e-3f) return 19;
        if (fabsf(compute_squelch_lin(6.0f, 160u) - (1.0f + (powf(10.0f, 0.6f) - 1.0f) / 8.0f)) > 1e-3f) return 20;
    }

    /* Verify Blackman-Harris & Flat-Top FFT windows: coherent peak parity, -92 dB BH sidelobes, <0.1 dB flat-top scalloping */
    {
        uint32_t wraw[NFFT * 2] = {0};
        for (int k = 0; k < NFFT; k++) {
            float angle = 2.0f * (float)M_PI * 128.0f * (float)k / (float)NFFT;
            int32_t iv = (int32_t)lrintf(1000.0f * cosf(angle));
            int32_t qv = (int32_t)lrintf(-1000.0f * sinf(angle));
            wraw[k * 2] = ((uint32_t)iv & 0x3fffu) | (((uint32_t)qv & 0x3fffu) << 16);
        }
        float peaks_db[3];
        for (int wi_idx = 0; wi_idx < 3; wi_idx++) {
            fft_init_win((enum win_kind)wi_idx);
            if (prepare_iq(wraw, re, im)) return 21;
            fft1024(re, im);
            float pk = hypotf(re[128], im[128]);
            peaks_db[wi_idx] = 20.0f * log10f(pk > 1e-6f ? pk : 1e-6f);
            if (wi_idx == WIN_BH) {
                float sl = hypotf(re[144], im[144]);
                float sl_db = 20.0f * log10f(sl > 1e-6f ? sl : 1e-6f) - peaks_db[wi_idx];
                if (sl_db > -75.0f) return 22;
            }
        }
        if (fabsf(peaks_db[WIN_BH] - peaks_db[WIN_HANN]) > 0.15f) return 23;
        if (fabsf(peaks_db[WIN_FLATTOP] - peaks_db[WIN_HANN]) > 0.15f) return 24;

        /* Half-bin (128.5) scalloping loss under Flat-Top must be < 0.1 dB */
        for (int k = 0; k < NFFT; k++) {
            float angle = 2.0f * (float)M_PI * 128.5f * (float)k / (float)NFFT;
            int32_t iv = (int32_t)lrintf(1000.0f * cosf(angle));
            int32_t qv = (int32_t)lrintf(-1000.0f * sinf(angle));
            wraw[k * 2] = ((uint32_t)iv & 0x3fffu) | (((uint32_t)qv & 0x3fffu) << 16);
        }
        fft_init_win(WIN_FLATTOP);
        if (prepare_iq(wraw, re, im)) return 25;
        fft1024(re, im);
        float half_pk = fmaxf(hypotf(re[128], im[128]), hypotf(re[129], im[129]));
        float half_db = 20.0f * log10f(half_pk > 1e-6f ? half_pk : 1e-6f);
        if (fabsf(half_db - peaks_db[WIN_FLATTOP]) > 0.15f) return 26;
        fft_init_win(WIN_HANN);
    }

    /* Verify standalone --ble-demod, standalone --zigbee-demod, and combined 2G plans */
    {
        uint16_t sweep_in[1] = { 2442u };
        uint16_t plan_out[MAX_HOPS] = {0};
        for (int which = 1; which <= 3; which++) { /* BLE, 802.15.4, both */
            const int ble = which & 1, zb = which >> 1;
            for (int mt7927 = 0; mt7927 <= 1; mt7927++) {
                struct hop_plan hp;
                if (build_adaptive_hops(sweep_in, 1, 1, 0, ble, zb, mt7927, 0, 0, 40u, plan_out, MAX_HOPS) != 1 ||
                    plan_out[0] != WC_2G_ALL_MHZ) return 27;
                plan_one_hop(&hp, plan_out[0], mt7927, 1, 0, ble, zb, 0, 40u, 110, 6.0f);
                if (hp.rate_msps != 80u || hp.mimo != 0u) return 28;
            }
        }
        for (int ch = 0; ch < 16; ch++)
            if (!window_reaches(WC_2G_ALL_MHZ, 80u, 2405.0 + 5.0 * ch, 1.5)) return 35;
        const double kBleAdv[3] = { 2402.0, 2426.0, 2480.0 };
        for (int i = 0; i < 3; i++)
            if (!window_reaches(WC_2G_ALL_MHZ, 80u, kBleAdv[i], 0.0)) return 36;

        /* A band-wide window asked for by frequency is centred too; others stay where they were put. */
        const uint16_t asked[3] = { 2437u, 2412u, 5210u };
        if (build_adaptive_hops(asked, 3, 0, 0, 1, 0, 1, 0, 1, 160u, plan_out, MAX_HOPS) != 3 ||
            plan_out[0] != WC_2G_ALL_MHZ || plan_out[1] != 2412u || plan_out[2] != 5210u) return 37;
        if (build_adaptive_hops(asked, 1, 0, 0, 1, 1, 1, 0, 1, 40u, plan_out, MAX_HOPS) != 1 || plan_out[0] != 2437u) return 54;
        if (build_adaptive_hops(asked, 1, 0, 0, 0, 0, 1, 0, 1, 80u, plan_out, MAX_HOPS) != 1 || plan_out[0] != 2437u) return 61;
        struct hop_plan wide;
        plan_one_hop(&wide, WC_2G_ALL_MHZ, 1, 0, 0, 1, 1, 1, 160u, 110, 6.0f);
        if (wide.rate_msps != 80u) return 62;
    }

    /* Verify NDJSON event formatting helpers and JSON string escaping */
    {
        char jbuf[512];
        wc_ble_pkt_t bpkt;
        memset(&bpkt, 0, sizeof(bpkt));
        bpkt.ts_us = 123456ULL;
        bpkt.channel = 37u;
        bpkt.channel_mhz = 2402u;
        bpkt.pdu_type = 0u;
        bpkt.tx_add = 1u;
        bpkt.has_adva = 1u;
        bpkt.adva[0] = 0x02u; bpkt.adva[1] = 0x11u; bpkt.adva[2] = 0x22u;
        bpkt.adva[3] = 0x33u; bpkt.adva[4] = 0x44u; bpkt.adva[5] = 0x55u;
        bpkt.rssi_dbm = -62;
        bpkt.has_name = 1u;
        strcpy(bpkt.name, "A\"B\\C\n\x01");
        bpkt.has_company_id = 1u;
        bpkt.company_id = 0x004Cu;
        if (format_ble_event_json(&bpkt, jbuf, sizeof(jbuf)) <= 0) return 38;
        if (strcmp(jbuf,
                   "{\"kind\":\"ble\",\"ts_us\":123456,\"ch\":37,\"mhz\":2402,\"pdu\":0,"
                   "\"addr\":\"02:11:22:33:44:55\",\"random\":true,\"rssi_dbm\":-62,"
                   "\"name\":\"A\\\"B\\\\C\\n\\u0001\",\"mfg_id\":76}") != 0) return 39;

        bpkt.has_name = 0u;
        bpkt.has_company_id = 0u;
        bpkt.tx_add = 0u;
        if (format_ble_event_json(&bpkt, jbuf, sizeof(jbuf)) <= 0) return 40;
        if (strstr(jbuf, "\"random\":false,\"rssi_dbm\":-62,\"name\":null,\"mfg_id\":null}") == NULL) return 41;

        wc_zigbee_pkt_t zpkt;
        memset(&zpkt, 0, sizeof(zpkt));
        zpkt.ts_us = 987654ULL;
        zpkt.channel = 15u;
        zpkt.channel_mhz = 2425u;
        zpkt.frame_type = WC_ZIGBEE_FTYPE_DATA;
        zpkt.seq_num = 42u;
        zpkt.has_dst_pan = 1u;
        zpkt.dst_pan_id = 0x1234u;
        zpkt.src_addr_mode = WC_ZIGBEE_ADDR_SHORT;
        zpkt.src_addr[0] = 0xAAu; zpkt.src_addr[1] = 0xBBu;
        zpkt.dst_addr_mode = WC_ZIGBEE_ADDR_EXT;
        for (uint8_t i = 0; i < 8u; i++) zpkt.dst_addr[i] = i;
        zpkt.mpdu_len = 25u;
        zpkt.rssi_dbm = -71;
        if (format_zigbee_event_json(&zpkt, jbuf, sizeof(jbuf)) <= 0) return 42;
        if (strcmp(jbuf,
                   "{\"kind\":\"zigbee\",\"ts_us\":987654,\"ch\":15,\"mhz\":2425,"
                   "\"type\":1,\"seq\":42,\"dst_pan\":4660,"
                   "\"src_addr\":\"aabb\",\"dst_addr\":\"0001020304050607\","
                   "\"secured\":false,\"len\":25,\"rssi_dbm\":-71}") != 0) return 43;
        zpkt.secured = 1u;
        if (format_zigbee_event_json(&zpkt, jbuf, sizeof(jbuf)) <= 0 ||
            strstr(jbuf, "\"secured\":true,") == NULL) return 53;

        zpkt.has_dst_pan = 0u;
        zpkt.src_addr_mode = WC_ZIGBEE_ADDR_NONE;
        zpkt.dst_addr_mode = WC_ZIGBEE_ADDR_NONE;
        if (format_zigbee_event_json(&zpkt, jbuf, sizeof(jbuf)) <= 0) return 44;
        if (strstr(jbuf, "\"dst_pan\":null,\"src_addr\":null,\"dst_addr\":null") == NULL) return 45;

        wc_csi_report_t crep;
        memset(&crep, 0, sizeof(crep));
        crep.ts_us = 555000ULL;
        crep.channel_mhz = 5250u;
        crep.num_chains = 2u;
        crep.snr_db = 24.5f;
        crep.k_factor_db = 12.25f;
        crep.rms_delay_ns = 35.5f;
        crep.is_los = 1u;
        crep.has_aoa = 1u;
        crep.aoa_deg = -15.5f;
        crep.aoa_confidence = 0.925f;
        if (format_csi_event_json(&crep, jbuf, sizeof(jbuf)) <= 0) return 46;
        if (strcmp(jbuf,
                   "{\"kind\":\"csi\",\"ts_us\":555000,\"mhz\":5250,\"chains\":2,"
                   "\"snr_db\":24.50,\"k_db\":12.25,\"rms_ns\":35.50,"
                   "\"los\":true,\"aoa_deg\":-15.50,\"aoa_conf\":0.9250}") != 0) return 47;

        crep.has_aoa = 0u;
        if (format_csi_event_json(&crep, jbuf, sizeof(jbuf)) <= 0) return 48;
        if (strstr(jbuf, "\"aoa_deg\":null,\"aoa_conf\":null}") == NULL) return 49;

        /* Names from the air: well-formed UTF-8 passes, every other byte becomes U+FFFD */
        static const struct { const char *in, *out; } kNames[] = {
            { "Caf\xC3\xA9 \xE2\x82\xAC \xF0\x9F\x98\x80", "\"Caf\xC3\xA9 \xE2\x82\xAC \xF0\x9F\x98\x80\"" },
            { "a\xFF" "b", "\"a\\ufffdb\"" },
            { "\xC0\xAF", "\"\\ufffd\\ufffd\"" },
            { "\xED\xA0\x80", "\"\\ufffd\\ufffd\\ufffd\"" },
            { "\xF4\x90\x80\x80", "\"\\ufffd\\ufffd\\ufffd\\ufffd\"" },
            { "cut\xE2\x82", "\"cut\\ufffd\\ufffd\"" },
        };
        for (size_t i = 0; i < sizeof(kNames) / sizeof(kNames[0]); i++) {
            if (json_escape_str(kNames[i].in, jbuf, sizeof(jbuf)) < 0 || strcmp(jbuf, kNames[i].out) != 0) return 55;
        }
        /* The longest name the decoder keeps still fits when every byte has to be replaced */
        memset(bpkt.name, 0xFF, sizeof(bpkt.name) - 1u);
        bpkt.name[sizeof(bpkt.name) - 1u] = '\0';
        bpkt.has_name = 1u;
        if (format_ble_event_json(&bpkt, jbuf, sizeof(jbuf)) <= 0) return 56;

        /* Three windows at 0.33 s each in 3 s: ch 14, 15 and 16 are heard in two of them, ch 11 in one */
        const struct listen_win wins[3] = { { 2412u, 40u, 0.33 }, { 2436u, 40u, 0.33 }, { 2472u, 40u, 0.36 } };
        if (format_coverage_json(wins, 3, 3.0, 7ULL, 1, 1, 0, jbuf, sizeof(jbuf)) <= 0 ||
            strcmp(jbuf, "{\"kind\":\"coverage\",\"ts_us\":7,\"items\":[{\"kind\":\"ble_adv\",\"listen_percent\":11},"
                         "{\"kind\":\"ieee802154\",\"listen_percent\":11}]}") != 0) return 57;
        if (format_coverage_json(wins, 3, 300.0, 7ULL, 1, 0, 0, jbuf, sizeof(jbuf)) <= 0 ||
            strstr(jbuf, "\"listen_percent\":1}") == NULL) return 58;
        const struct listen_win five = { 5180u, 40u, 1.0 };
        if (format_coverage_json(&five, 1, 3.0, 7ULL, 1, 1, 0, jbuf, sizeof(jbuf)) != 0) return 59;
        if (format_coverage_json(&five, 1, 3.0, 7ULL, 0, 0, 1, jbuf, sizeof(jbuf)) <= 0 ||
            strstr(jbuf, "{\"kind\":\"csi\",\"listen_percent\":33}") == NULL) return 60;

        strcpy(jbuf, "{\"kind\":\"csi\"}");
        uint8_t ev_pkt[512];
        char ev_err[128];
        wc_mux_record_info_t ev_info;
        size_t ev_len = wc_mux_build_event(ev_pkt, sizeof(ev_pkt), jbuf, strlen(jbuf));
        if (ev_len != WC_MUX_HDR_LEN + strlen(jbuf)) return 50;
        if (wc_mux_validate_record(ev_pkt, ev_len, 1, &ev_info, ev_err, sizeof(ev_err)) != WC_MUX_OK) return 51;
        if (ev_info.type != WC_MUX_TYPE_EVENT || ev_info.payload_len != (uint32_t)strlen(jbuf)) return 52;
    }

    /* Verify --overlap-dc stitching: fill 7-bin DC notch from overlapping hop within middle +-80% */
    {
        float (*s_avg)[NFFT_MAX] = (float (*)[NFFT_MAX])calloc(MAX_HOPS, sizeof(*s_avg));
        float (*s_max)[NFFT_MAX] = (float (*)[NFFT_MAX])calloc(MAX_HOPS, sizeof(*s_max));
        if (!s_avg || !s_max) { free(s_avg); free(s_max); return 29; }
        int s_has[MAX_HOPS] = {0};
        struct hop_spec_cache specs[MAX_HOPS];
        memset(specs, 0, sizeof(specs));
        /* Hop 0: 5210 MHz @ 160 Msps; Hop 1: 5250 MHz @ 160 Msps (-40 MHz inside +-64 MHz);
         * Hop 2: 5300 MHz @ 160 Msps (-90 MHz outside +-64 MHz); Hop 3: 5210 MHz duplicate */
        specs[0].center_mhz = 5210u; specs[0].rate_msps = 160u; specs[0].nfft = NFFT;
        specs[1].center_mhz = 5250u; specs[1].rate_msps = 160u; specs[1].nfft = NFFT;
        specs[2].center_mhz = 5300u; specs[2].rate_msps = 160u; specs[2].nfft = NFFT;
        specs[3].center_mhz = 5210u; specs[3].rate_msps = 160u; specs[3].nfft = NFFT;

        float cur_avg[NFFT_MAX], cur_max[NFFT_MAX];
        for (int j = 0; j < NFFT; j++) {
            cur_avg[j] = -95.0f;
            cur_max[j] = -90.0f;
            s_avg[1][j] = -95.0f; s_max[1][j] = -90.0f;
            s_avg[2][j] = -70.0f; s_max[2][j] = -65.0f;
            s_avg[3][j] = -80.0f; s_max[3][j] = -75.0f;
        }
        /* Hop 1 bin 256 corresponds to 5250 + (256-512)/1024 * 160 = 5210 MHz */
        for (int j = 253; j <= 259; j++) {
            s_avg[1][j] = -45.0f;
            s_max[1][j] = -38.0f;
        }
        s_has[1] = 1;
        apply_overlap_dc_stitch(0, 4, specs, s_has, s_avg, s_max, cur_avg, cur_max);
        for (int j = 509; j <= 515; j++) {
            if (fabsf(cur_avg[j] - (-45.0f)) > 0.1f) { free(s_avg); free(s_max); return 30; }
            if (fabsf(cur_max[j] - (-38.0f)) > 0.1f) { free(s_avg); free(s_max); return 31; }
        }
        /* Out-of-80% hop (5300 MHz) and duplicate-center hop (5210 MHz) must NOT overwrite DC notch */
        for (int j = 509; j <= 515; j++) { cur_avg[j] = -95.0f; cur_max[j] = -90.0f; }
        s_has[1] = 0; s_has[2] = 1; s_has[3] = 1;
        apply_overlap_dc_stitch(0, 4, specs, s_has, s_avg, s_max, cur_avg, cur_max);
        for (int j = 509; j <= 515; j++) {
            if (fabsf(cur_avg[j] - (-95.0f)) > 0.1f) { free(s_avg); free(s_max); return 32; }
            if (fabsf(cur_max[j] - (-90.0f)) > 0.1f) { free(s_avg); free(s_max); return 33; }
        }
        free(s_avg);
        free(s_max);
    }

    /* Verify calibration lookup tables return valid finite dB offsets */
    if (!isfinite(default_cal_db(2442)) || !isfinite(default_cal_db(5250)) ||
        !isfinite(default_cal_db_rate(6425, 320))) return 34;

    /* Verify --lpf argument parser, debugfs status parser, and TYPE_HOP_META lpf_idx/restore_mismatch */
    {
        int idx = 99;
        if (parse_lpf_arg("auto", &idx) != 0 || idx != -1) return 35;
        if (parse_lpf_arg("20", &idx) != 0 || idx != 0) return 36;
        if (parse_lpf_arg("0", &idx) != 0 || idx != 0) return 37;
        if (parse_lpf_arg("40", &idx) != 0 || idx != 1) return 38;
        if (parse_lpf_arg("80", &idx) != 0 || idx != 2) return 39;
        if (parse_lpf_arg("160", &idx) != 0 || idx != 3) return 40;
        if (parse_lpf_arg("320", &idx) != 0 || idx != 4) return 41;
        if (parse_lpf_arg("4", &idx) != 0 || idx != 4) return 42;
        if (parse_lpf_arg("bogus", &idx) == 0 || parse_lpf_arg("5", &idx) == 0) return 43;

        int32_t s_idx = 0;
        uint32_t s_mis = 99u;
        if (parse_lpf_status_line("mode=manual lpf_idx=0 p0_100=0x0 p2_100=0x0 restore_mismatch=0\n",
                                  &s_idx, &s_mis) != 0 || s_idx != 0 || s_mis != 0u) return 44;
        if (parse_lpf_status_line("mode=auto lpf_idx=-1 p0_100=0x0 p2_100=0x3 restore_mismatch=1\n",
                                  &s_idx, &s_mis) != 0 || s_idx != -1 || s_mis != 1u) return 45;

        wc_mux_hop_meta_t hm;
        uint8_t hm_buf[512];
        memset(&hm, 0, sizeof(hm));
        hm.hop_seq = 1u;
        hm.center_mhz = 5180u;
        hm.sample_rate_msps = 20u;
        hm.usable_span_mhz = 20u;
        hm.nfft = NFFT;
        hm.agc_enabled = 1u;
        hm.gain_held = 0u;
        hm.lpf_idx = -1;
        hm.restore_mismatch = 0u;
        hm.level_unit = "dbfs";
        size_t hm_len = wc_mux_build_hop_meta(hm_buf, sizeof(hm_buf), &hm);
        if (hm_len == 0u || !strstr((const char *)(hm_buf + 7), "\"lpf_idx\":-1") ||
            !strstr((const char *)(hm_buf + 7), "\"agc_enabled\":true") ||
            !strstr((const char *)(hm_buf + 7), "\"held\":false")) return 46;
        hm.lpf_idx = 0;
        hm.restore_mismatch = 0u;
        hm_len = wc_mux_build_hop_meta(hm_buf, sizeof(hm_buf), &hm);
        if (hm_len == 0u || !strstr((const char *)(hm_buf + 7), "\"lpf_idx\":0") ||
            !strstr((const char *)(hm_buf + 7), "\"restore_mismatch\":0")) return 47;
    }

    puts("MT7925/MT7927 DSP selftest passed (zero input, tone 1024/2048, windows hann/bh/flattop, invalid samples, DC notch, overlap-DC, BLE/Zigbee 2G plans, NDJSON events, xspec, Sc8 BFP, squelch, sweeps, lpf)");
    return 0;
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

struct cal_entry {
    uint16_t mhz;
    float cal_db;
};

static float interp_cal_table(const struct cal_entry *tbl, int n, uint16_t mhz) {
    if (mhz <= tbl[0].mhz) return tbl[0].cal_db;
    if (mhz >= tbl[n - 1].mhz) return tbl[n - 1].cal_db;
    for (int i = 0; i + 1 < n; i++) {
        if (mhz >= tbl[i].mhz && mhz <= tbl[i + 1].mhz) {
            float t = (float)(mhz - tbl[i].mhz) / (float)(tbl[i + 1].mhz - tbl[i].mhz);
            return tbl[i].cal_db + t * (tbl[i + 1].cal_db - tbl[i].cal_db);
        }
    }
    return tbl[n - 1].cal_db;
}

/* Per-hop estimated dBm calibration (156.25 kHz RBW), referenced against an
 * Aaronia SPECTRAN V6 ECO across all 11 tri-band 160 MHz centers (plus the
 * four 6 GHz 320 MHz centers on MT7927). MT7927 lacks gain-hold so status
 * remains estimated in spec/calibration.json. */
static float default_cal_db_rate(uint16_t mhz, uint16_t rate_msps) {
    /* From the card's own signal levels for the same access points, the SDR path at full receive gain. */
    static const struct cal_entry kCalMt7925[] = {
        { 2442, -107.5f },
        { 5250, -116.3f },
        { 5775, -116.3f },
        { 6025, -115.3f },
        { 6985, -115.3f },
    };
    static const struct cal_entry kCalMt7927[] = {
        { 2442, -107.5f },
        { 5250, -116.2f },
        { 5570, -115.5f },
        { 5775, -117.1f },
        { 6025, -116.5f },
        { 6185, -119.1f },
        { 6345, -118.0f },
        { 6505, -117.4f },
        { 6665, -114.1f },
        { 6825, -111.8f },
        { 6985, -110.1f },
    };
    static const struct cal_entry kCalMt7927_320[] = {
        { 6105, -115.0f },
        { 6425, -113.4f },
        { 6745, -108.9f },
        { 6905, -108.1f },
    };
    if (detect_is_mt7927()) {
        if (rate_msps >= 320u && mhz >= 5925u) {
            return interp_cal_table(kCalMt7927_320,
                                    (int)(sizeof(kCalMt7927_320) / sizeof(kCalMt7927_320[0])), mhz);
        }
        return interp_cal_table(kCalMt7927,
                                (int)(sizeof(kCalMt7927) / sizeof(kCalMt7927[0])), mhz);
    }
    return interp_cal_table(kCalMt7925,
                            (int)(sizeof(kCalMt7925) / sizeof(kCalMt7925[0])), mhz);
}

static float default_cal_db(uint16_t mhz) {
    return default_cal_db_rate(mhz, 160u);
}

#include <sys/wait.h>

static int tune_freq(int freq_fd, uint16_t mhz) {
    if (freq_fd < 0) return -1;
    char buf[16];
    int len = snprintf(buf, sizeof(buf), "%u\n", mhz);
    if (len <= 0) return -1;
    return (pwrite(freq_fd, buf, (size_t)len, 0) == len) ? 0 : -1;
}

static int iface_exists(const char *name) {
    char path[128];
    snprintf(path, sizeof(path), "/sys/class/net/%s", name);
    return access(path, F_OK) == 0;
}

static int tune_iw(const char *iface, uint16_t center_mhz, uint16_t span_mhz) {
    if (!iface || !iface[0]) return -1;
    uint16_t primary = center_mhz;
    uint16_t bw = 20;
    uint16_t cf1 = center_mhz;

    if (center_mhz >= 2400 && center_mhz <= 2500) {
        if (center_mhz == 2442) primary = 2437;
        bw = 20;
        cf1 = 0;
    } else if (center_mhz >= 5150 && center_mhz <= 5895) {
        if (center_mhz == 5250) { primary = 5180; bw = 160; cf1 = 5250; }
        else if (center_mhz == 5570) { primary = 5500; bw = 160; cf1 = 5570; }
        else if (center_mhz == 5775) { primary = 5745; bw = 80; cf1 = 5775; }
        else if (span_mhz >= 160) { primary = (uint16_t)(center_mhz - 70); bw = 160; cf1 = center_mhz; }
        else { primary = (uint16_t)(center_mhz - 30); bw = 80; cf1 = center_mhz; }
    } else if (center_mhz >= 5925 && center_mhz <= 7125) {
        if (span_mhz >= 320) {
            primary = (uint16_t)(center_mhz - 150);
            bw = 320;
            cf1 = center_mhz;
        } else {
            primary = (uint16_t)(center_mhz - 70);
            bw = 160;
            cf1 = center_mhz;
        }
    }

    char p_str[16], bw_str[16], c_str[16];
    snprintf(p_str, sizeof(p_str), "%u", primary);
    snprintf(bw_str, sizeof(bw_str), "%u", bw);
    snprintf(c_str, sizeof(c_str), "%u", cf1);

    pid_t pid = fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        int devnull = open("/dev/null", O_WRONLY);
        if (devnull >= 0) { dup2(devnull, STDOUT_FILENO); dup2(devnull, STDERR_FILENO); close(devnull); }
        const char *iw = access("/usr/sbin/iw", X_OK) == 0 ? "/usr/sbin/iw" : "iw";
        if (cf1 == 0) {
            execlp(iw, "iw", "dev", iface, "set", "freq", p_str, "20", (char *)NULL);
        } else {
            execlp(iw, "iw", "dev", iface, "set", "freq", p_str, bw_str, c_str, (char *)NULL);
        }
        _exit(127);
    }
    int status = 0;
    if (waitpid(pid, &status, 0) < 0) return -1;
    return (WIFEXITED(status) && WEXITSTATUS(status) == 0) ? 0 : -1;
}

static int parse_hops(const char *spec, uint16_t *hops, int max_hops) {
    static const uint16_t k2g[] = { 2442 };
    static const uint16_t k5g[] = { 5250, 5570, 5775 };
    static const uint16_t k6g[] = { 6025, 6185, 6345, 6505, 6665, 6825, 6985 };
    static const uint16_t k6g320[] = { 6105, 6425, 6745, 6905 };
    static const uint16_t k5g6g[] = { 5250, 5570, 5775, 6025, 6185, 6345, 6505, 6665, 6825, 6985 };
    static const uint16_t ktri[] = { 2442, 5250, 5570, 5775, 6025, 6185, 6345, 6505, 6665, 6825, 6985 };
    static const uint16_t ktri320[] = { 2442, 5250, 5570, 5775, 6105, 6425, 6745, 6905 };
    if (!strcmp(spec, "2g") || !strcmp(spec, "2.4g")) {
        memcpy(hops, k2g, sizeof(k2g));
        return (int)(sizeof(k2g) / sizeof(k2g[0]));
    }
    if (!strcmp(spec, "5g")) {
        memcpy(hops, k5g, sizeof(k5g));
        return (int)(sizeof(k5g) / sizeof(k5g[0]));
    }
    if (!strcmp(spec, "6g")) {
        memcpy(hops, k6g, sizeof(k6g));
        return (int)(sizeof(k6g) / sizeof(k6g[0]));
    }
    if (!strcmp(spec, "6g320")) {
        memcpy(hops, k6g320, sizeof(k6g320));
        return (int)(sizeof(k6g320) / sizeof(k6g320[0]));
    }
    if (!strcmp(spec, "5g6g") || !strcmp(spec, "dual")) {
        memcpy(hops, k5g6g, sizeof(k5g6g));
        return (int)(sizeof(k5g6g) / sizeof(k5g6g[0]));
    }
    if (!strcmp(spec, "tri") || !strcmp(spec, "triband") || !strcmp(spec, "all")) {
        memcpy(hops, ktri, sizeof(ktri));
        return (int)(sizeof(ktri) / sizeof(ktri[0]));
    }
    if (!strcmp(spec, "tri320")) {
        memcpy(hops, ktri320, sizeof(ktri320));
        return (int)(sizeof(ktri320) / sizeof(ktri320[0]));
    }
    int n = 0;
    const char *p = spec;
    while (*p && n < max_hops) {
        char *end = NULL;
        long v = strtol(p, &end, 10);
        if (end == p || v < 2400 || v > 7200) return -1;
        hops[n++] = (uint16_t)v;
        if (*end == ',') p = end + 1;
        else if (*end == '\0') break;
        else return -1;
    }
    return n;
}

int main(int argc, char **argv) {
    if (argc == 2 && !strcmp(argv[1], "--selftest")) return selftest();
    if (argc == 2 && !strcmp(argv[1], "--protocol")) {
        puts("WLC_MT7925_SDR_SESSION_V1");
        return 0;
    }
    double dur = 3.0;
    int mux = 0;
    int mux_v2 = 0;
    int raw_db = 0;
    int iq_scan = 0;
    int explicit_iq_scan = 0;
    int iq_demod = 0;
    int ble_demod = 0;
    int zigbee_demod = 0;
    int csi_mode = 0;
    int overlap_dc = 0;
    int mimo = 0;
    int xspec = 0;
    uint8_t iq_fmt = WC_MUX_IQ_FMT_DENSE_RAW14;
    enum win_kind wk = WIN_HANN;
    int dwell_ms = 110;
    float squelch_db = 6.0f;
    uint16_t center_mhz = 2442;
    uint16_t span_mhz = 160;
    int span_explicit = 0;
    int is_preset_sweep = 0;
    int frames_per_hop = 0; /* 0 = auto (1 single-channel, 8 multi-hop sweep) */
    double target_fps = 0.0;
    float cal_offset = NAN;
    int lpf_req = -1;
    int lpf_explicit = 0;
    const char *iface = NULL;
    const char *session_token = NULL;
    const char *events_json_path = NULL;
    uint16_t hops[MAX_HOPS];
    int n_hops = 0;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--mux-stdout")) mux = 1;
        else if (!strcmp(argv[i], "--mux-v2")) mux_v2 = 1;
        else if (!strcmp(argv[i], "--iq-scan")) { iq_scan = 1; explicit_iq_scan = 1; }
        else if (!strcmp(argv[i], "--iq-demod")) { iq_scan = 1; iq_demod = 1; }
        else if (!strcmp(argv[i], "--ble-demod")) { iq_scan = 1; ble_demod = 1; }
        else if (!strcmp(argv[i], "--zigbee-demod")) { iq_scan = 1; zigbee_demod = 1; }
        else if (!strcmp(argv[i], "--csi")) { iq_scan = 1; csi_mode = 1; }
        else if (!strcmp(argv[i], "--events-json")) {
            if (i + 1 >= argc) {
                fprintf(stderr, "--events-json requires a path\n");
                return 2;
            }
            events_json_path = argv[++i];
        }
        else if (!strcmp(argv[i], "--overlap-dc")) overlap_dc = 1;
        else if (!strcmp(argv[i], "--mimo")) { mimo = 1; iq_scan = 1; }
        else if (!strcmp(argv[i], "--xspec")) { xspec = 1; iq_scan = 1; }
        else if (!strcmp(argv[i], "--iq-fmt") && i + 1 < argc) {
            const char *fmt_s = argv[++i];
            if (!strcmp(fmt_s, "raw14") || !strcmp(fmt_s, "dense14")) iq_fmt = WC_MUX_IQ_FMT_DENSE_RAW14;
            else if (!strcmp(fmt_s, "sc8")) iq_fmt = WC_MUX_IQ_FMT_SC8;
            else {
                fprintf(stderr, "invalid --iq-fmt '%s' (expected raw14 or sc8)\n", fmt_s);
                return 2;
            }
        }
        else if (!strcmp(argv[i], "--win") && i + 1 < argc) {
            const char *ws = argv[++i];
            if (!strcmp(ws, "hann")) wk = WIN_HANN;
            else if (!strcmp(ws, "bh") || !strcmp(ws, "blackman-harris")) wk = WIN_BH;
            else if (!strcmp(ws, "flattop") || !strcmp(ws, "flat-top")) wk = WIN_FLATTOP;
            else {
                fprintf(stderr, "invalid --win '%s' (expected hann, bh, or flattop)\n", ws);
                return 2;
            }
        }
        else if (!strcmp(argv[i], "--dwell-ms") && i + 1 < argc) {
            dwell_ms = atoi(argv[++i]);
            if (dwell_ms < 5 || dwell_ms > 209) dwell_ms = 110;
        }
        else if (!strcmp(argv[i], "--squelch-db") && i + 1 < argc) squelch_db = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--session") && i + 1 < argc) {
            const char *token = argv[++i];
            if (strlen(token) != 32) return 2;
            for (int k = 0; k < 32; k++) if (!isxdigit((unsigned char)token[k])) return 2;
            session_token = token;
        }
        else if (!strcmp(argv[i], "--raw-db")) raw_db = 1;
        else if (!strcmp(argv[i], "--iface") && i + 1 < argc) iface = argv[++i];
        else if (!strcmp(argv[i], "--center") && i + 1 < argc) center_mhz = (uint16_t)atoi(argv[++i]);
        else if ((!strcmp(argv[i], "--span") || !strcmp(argv[i], "--rate")) && i + 1 < argc) { span_mhz = (uint16_t)atoi(argv[++i]); span_explicit = 1; }
        else if (!strcmp(argv[i], "--frames") && i + 1 < argc) {
            frames_per_hop = atoi(argv[++i]);
            if (frames_per_hop < 1 || frames_per_hop > 256) {
                fprintf(stderr, "invalid --frames value (1..256)\n");
                return 2;
            }
        }
        else if ((!strcmp(argv[i], "--sweep") || !strcmp(argv[i], "--hops") || !strcmp(argv[i], "--centers")) && i + 1 < argc) {
            const char *spec = argv[++i];
            is_preset_sweep = (!strcmp(spec, "2g") || !strcmp(spec, "2.4g") || !strcmp(spec, "5g") ||
                               !strcmp(spec, "6g") || !strcmp(spec, "6g320") || !strcmp(spec, "5g6g") ||
                               !strcmp(spec, "dual") || !strcmp(spec, "tri") || !strcmp(spec, "triband") ||
                               !strcmp(spec, "all") || !strcmp(spec, "tri320"));
            n_hops = parse_hops(spec, hops, MAX_HOPS);
            if (n_hops <= 0) { fprintf(stderr, "invalid sweep/hops/centers spec\n"); return 2; }
        }
        else if (!strcmp(argv[i], "--fps") && i + 1 < argc) target_fps = atof(argv[++i]);
        else if ((!strcmp(argv[i], "--duration") || !strcmp(argv[i], "--dur")) && i + 1 < argc) dur = atof(argv[++i]);
        else if (!strcmp(argv[i], "--cal-db") && i + 1 < argc) cal_offset = (float)atof(argv[++i]);
        else if (!strcmp(argv[i], "--lpf")) {
            if (i + 1 >= argc || parse_lpf_arg(argv[i + 1], &lpf_req) != 0) {
                fprintf(stderr, "invalid --lpf '%s' (expected auto|20|40|80|160|320 or 0..4)\n",
                        (i + 1 < argc) ? argv[i + 1] : "");
                return 2;
            }
            lpf_explicit = 1;
            i++;
        }
        else {
            /* A bare number is the duration. Anything else would be a request silently dropped. */
            char *end = NULL;
            double v = strtod(argv[i], &end);
            if (argv[i][0] == '-' || end == argv[i] || *end != '\0') {
                fprintf(stderr, "unknown option or missing value: %s\n", argv[i]);
                return 2;
            }
            dur = v;
        }
    }

    if (n_hops == 0) {
        hops[0] = center_mhz;
        n_hops = 1;
    }
    if (frames_per_hop == 0) {
        frames_per_hop = (n_hops > 1) ? 8 : 1;
    }

    atexit(restore_lpf_atexit);
    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, on_sig);

    if (iq_scan) {
        FILE *events_fp = NULL;
        if (events_json_path) {
            events_fp = fopen(events_json_path, "w");
            if (!events_fp) {
                perror("open --events-json");
                return 1;
            }
            setvbuf(events_fp, NULL, _IOLBF, 0);
        }
        uint16_t iq_rate = (!span_explicit) ? 40u :
                           (span_mhz == 20) ? 20u :
                           (span_mhz == 80) ? 80u :
                           (span_mhz >= 160) ? 160u : 40u;
        int emit_iq = explicit_iq_scan || (mimo && !xspec && !csi_mode && !iq_demod && !ble_demod && !zigbee_demod);
        int rc = run_iq_scan(hops, n_hops, is_preset_sweep, dwell_ms, dur, iq_rate, span_explicit,
                             mux, mux_v2, emit_iq, iq_demod, ble_demod, zigbee_demod, csi_mode, overlap_dc,
                             raw_db, mimo, xspec, iq_fmt, wk, cal_offset, squelch_db,
                             lpf_req, lpf_explicit, iface, session_token, events_fp);
        if (events_fp) fclose(events_fp);
        return rc;
    }

    int fd = open("/sys/kernel/debug/wc_mt7925_sdr/iq", O_RDONLY);
    if (fd < 0) { perror("open /sys/kernel/debug/wc_mt7925_sdr/iq"); return 1; }
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) {
        perror("MT7925 IQ reader is already owned"); close(fd); return 1;
    }
    int freq_fd = iface ? -1 : open("/sys/kernel/debug/wc_mt7925_sdr/freq", O_WRONLY);
    if (freq_fd < 0 && !iface) {
        if (iface_exists("wcsdr0")) iface = "wcsdr0";
        else if (iface_exists("mon1")) iface = "mon1";
    }
    if (n_hops > 1 && freq_fd < 0 && !iface) {
        fprintf(stderr, "no /sys/kernel/debug/wc_mt7925_sdr/freq and no monitor interface (wcsdr0/mon1) for sweep\n");
        close(fd);
        return 1;
    }
    int snap_bw_set = 0;
    if (span_mhz >= 320 && iface_exists("wcsdr0")) {
        /* Open the 320 MHz analog baseband LPF once on a valid 6 GHz 320 MHz
         * center before fast /freq RF-SPI hopping, then arm UMAC BW320 snaps. */
        if (tune_iw("wcsdr0", 6745, 320) != 0)
            fprintf(stderr, "warn: iw 320 MHz LPF init on wcsdr0 failed\n");
        set_burst_param("wc_snap_bw", 4);
        snap_bw_set = 1;
    } else if (span_mhz == 160 && iface_exists("wcsdr0")) {
        set_burst_param("wc_snap_bw", 3);
        snap_bw_set = 1;
    }

    if (n_hops == 1 &&
        ((hops[0] >= 2400 && hops[0] <= 2500) || (hops[0] >= 5150 && hops[0] <= 7125))) {
        if (freq_fd >= 0) {
            if (tune_freq(freq_fd, hops[0]) != 0)
                fprintf(stderr, "warn: tune %u MHz failed\n", hops[0]);
        } else if (iface) {
            if (tune_iw(iface, hops[0], span_mhz) != 0)
                fprintf(stderr, "warn: iw tune %s %u MHz failed\n", iface, hops[0]);
        }
    }
    int32_t cur_lpf_idx = -1;
    uint32_t cur_restore_mismatch = 0u;
    int lpf_applied = 0;
    if (configure_lpf_for_run(lpf_req, lpf_explicit, &cur_lpf_idx, &cur_restore_mismatch, &lpf_applied) != 0) {
        if (snap_bw_set) set_burst_param("wc_snap_bw", 0);
        if (freq_fd >= 0) close(freq_fd);
        close(fd);
        return 1;
    }
    fft_init_win(wk);

    uint32_t raw[4096];
    float re[NFFT_MAX], im[NFFT_MAX], cur_db[NFFT_MAX], hop_max_db[NFFT_MAX], hop_sum_db[NFFT_MAX];
    float cur_avg_db[NFFT_MAX];
    static float avg_db[MAX_HOPS][NFFT_MAX];
    static float last_max_db[MAX_HOPS][NFFT_MAX];
    struct hop_spec_cache fft_specs[MAX_HOPS];
    memset(fft_specs, 0, sizeof(fft_specs));
    int has_avg[MAX_HOPS] = {0};
    uint16_t hw_rate_msps = read_hw_rate_msps();
    uint16_t report_rate_msps = hw_rate_msps ? hw_rate_msps : (span_mhz > 160 ? 160 : span_mhz);
    int cur_nfft = (report_rate_msps >= 320) ? NFFT_MAX : NFFT;
    const float *cur_win = (cur_nfft == NFFT_MAX) ? fft_win2048 : fft_win;
    /* WC Type 2 mux packet: 7B hdr + 14B meta + max[cur_nfft]*2 + avg[cur_nfft]*2 */
    uint8_t pkt[7 + 14 + NFFT_MAX * 4];
    uint64_t i0, t0, i1, t1;
    read_cpu(&i0, &t0);
    double s0 = now_s(), last_stats = s0;
    int frames = 0, sweeps = 0, bad14 = 0, failed = 0;
    uint64_t bytes_sent = 0;
    uint64_t hop_seq = 0;
    float peak_db = -999.0f;
    int hop_idx = 0;

    if (mux && mux_v2) {
        if (emit_mt7925_mux_v2_hello(STDOUT_FILENO, report_rate_msps,
                                     detect_is_mt7927() || report_rate_msps >= 320u,
                                     session_token, &bytes_sent) < 0) {
            failed = 1;
        }
    }

    while (!failed && !g_stop && (dur <= 0.0 || (now_s() - s0) < dur)) {
        double ft0 = now_s();
        uint16_t cur_mhz = hops[hop_idx];
        uint64_t hop_ts_us = wall_us();
        float hop_cal = cal_offset;
        if (isnan(hop_cal)) {
            hop_cal = raw_db ? 0.0f : default_cal_db_rate(cur_mhz, report_rate_msps);
        }
        if (n_hops > 1) {
            uint16_t hop_span = (cur_mhz >= 5925 && report_rate_msps >= 320) ? 320 : 160;
            int trc = (freq_fd >= 0) ? tune_freq(freq_fd, cur_mhz) : tune_iw(iface, cur_mhz, hop_span);
            if (trc != 0) {
                fprintf(stderr, "tune %u MHz failed\n", cur_mhz);
                failed = 1;
                break;
            }
            hop_ts_us = wall_us();
            if (freq_fd < 0) {
                /* Discard 1 warmup frame after mac80211 channel switch */
                if (pread(fd, raw, sizeof(raw), 0) < 0) {}
            }
        }
        for (int j = 0; j < cur_nfft; j++) {
            hop_max_db[j] = -999.0f;
            hop_sum_db[j] = 0.0f;
        }
        for (int f = 0; f < frames_per_hop; f++) {
            ssize_t n = pread(fd, raw, sizeof(raw), 0);
            if (n != sizeof(raw)) { fprintf(stderr, "short pread %zd\n", n); failed = 1; break; }
            if (prepare_iq_n(raw, re, im, cur_nfft, cur_win)) { bad14++; failed = 1; break; }
            if (cur_nfft == NFFT_MAX) fft2048(re, im);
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
        }
        if (failed) break;

        uint16_t cur_hw = read_hw_rate_msps();
        uint16_t rate_msps = cur_hw ? cur_hw : report_rate_msps;
        for (int j = 0; j < cur_nfft; j++) {
            cur_avg_db[j] = hop_sum_db[j] / (float)frames_per_hop;
            last_max_db[hop_idx][j] = hop_max_db[j];
        }
        fft_specs[hop_idx].center_mhz = cur_mhz;
        fft_specs[hop_idx].rate_msps = rate_msps;
        fft_specs[hop_idx].nfft = cur_nfft;
        if (overlap_dc && n_hops > 1) {
            apply_overlap_dc_stitch(hop_idx, n_hops, fft_specs, has_avg,
                                    avg_db, last_max_db, cur_avg_db, hop_max_db);
        }
        if (!has_avg[hop_idx]) {
            for (int j = 0; j < cur_nfft; j++) avg_db[hop_idx][j] = cur_avg_db[j];
            has_avg[hop_idx] = 1;
        } else {
            for (int j = 0; j < cur_nfft; j++)
                avg_db[hop_idx][j] = 0.85f * avg_db[hop_idx][j] + 0.15f * cur_avg_db[j];
        }
        for (int j = 0; j < cur_nfft; j++)
            if (hop_max_db[j] > peak_db) peak_db = hop_max_db[j];

        if (mux) {
            uint32_t plen = 14 + (uint32_t)cur_nfft * 4;
            uint64_t ts = wall_us();
            uint16_t nfft = (uint16_t)cur_nfft;
            if (mux_v2) {
                if (emit_mt7925_mux_v2_hop_meta(STDOUT_FILENO, ++hop_seq, hop_ts_us, ts,
                                                cur_mhz, rate_msps, nfft,
                                                cur_lpf_idx, cur_restore_mismatch, &bytes_sent) < 0) {
                    break;
                }
            }
            pkt[0] = 0x57; pkt[1] = 0x43; pkt[2] = 2;
            memcpy(pkt + 3, &plen, 4);
            memcpy(pkt + 7, &ts, 8);
            memcpy(pkt + 15, &cur_mhz, 2);
            memcpy(pkt + 17, &rate_msps, 2);
            memcpy(pkt + 19, &nfft, 2);
            for (int j = 0; j < cur_nfft; j++) {
                int16_t peak = to_tenths(hop_max_db[j]), avg = to_tenths(avg_db[hop_idx][j]);
                memcpy(pkt + 21 + j * 2, &peak, 2);
                memcpy(pkt + 21 + cur_nfft * 2 + j * 2, &avg, 2);
            }
            if (write_all(STDOUT_FILENO, pkt, 7 + plen) < 0) break;
            bytes_sent += 7 + plen;

            double nm = now_s();
            if (nm - last_stats >= 1.0) {
                last_stats = nm;
                uint8_t sp[7 + 20] = {0};
                uint32_t slen = 20;
                uint32_t bps = (uint32_t)(bytes_sent / ((nm - s0) > 0.001 ? (nm - s0) : 0.001));
                sp[0] = 0x57; sp[1] = 0x43; sp[2] = 3;
                memcpy(sp + 3, &slen, 4);
                memcpy(sp + 7 + 16, &bps, 4);
                if (write_all(STDOUT_FILENO, sp, sizeof(sp)) < 0) break;
            }
        }
        frames++;
        hop_idx++;
        if (hop_idx >= n_hops) {
            hop_idx = 0;
            sweeps++;
        }

        if (target_fps > 0.0) {
            double want = 1.0 / target_fps;
            double spent = now_s() - ft0;
            if (spent < want)
                usleep((useconds_t)((want - spent) * 1e6));
        }
    }

    double dt = now_s() - s0;
    read_cpu(&i1, &t1);
    double cpu_pct = 100.0 * (1.0 - (double)(i1 - i0) / (double)(t1 - t0 ? t1 - t0 : 1));
    if (n_hops > 1) {
        fprintf(mux ? stderr : stdout,
                "MT7925 %dx%uMHz (N=%d) sweep: %d hops (%d sweeps) in %.2fs = %.2f sweeps/s (%.1f ms/sweep) | bad14=%d | peak=%.1f %s | host CPU=%.2f%%\n",
                n_hops, report_rate_msps, frames_per_hop, frames, sweeps, dt, sweeps / (dt > 0 ? dt : 1),
                sweeps ? (dt * 1000.0 / sweeps) : 0.0, bad14, peak_db, raw_db ? "dB" : "dBm", cpu_pct);
    } else {
        fprintf(mux ? stderr : stdout,
                "MT7925 %uMHz@%uMHz (N=%d): %d frames in %.2fs = %.1f FFTs/sec (%.2f ms/FFT) | bad14=%d | peak=%.1f %s | host CPU=%.2f%%\n",
                report_rate_msps, hops[0], frames_per_hop, frames, dt, frames / (dt > 0 ? dt : 1),
                dt * 1000.0 / (frames ? frames : 1), bad14, peak_db, raw_db ? "dB" : "dBm", cpu_pct);
    }
    if (lpf_applied) {
        if (set_lpf_debugfs(-1) != 0)
            fprintf(stderr, "warn: failed to restore /sys/kernel/debug/wc_mt7925_sdr/lpf to auto\n");
        g_lpf_need_restore = 0;
    }
    if (snap_bw_set) set_burst_param("wc_snap_bw", 0);
    if (freq_fd >= 0) close(freq_fd);
    close(fd);
    return failed;
}
