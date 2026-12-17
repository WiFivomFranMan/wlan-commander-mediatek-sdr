/* SPDX-License-Identifier: MIT
 * Live wideband multi-channel 802.11a/g (6..54 Mbps) management/roaming capture
 * directly from one MediaTek MT7921 USB card via BirriaSDR.
 *
 * Streams 20/40/80 MSps raw I/Q asynchronously over USB 3.0, channelizes into
 * 1/2/4 x 20 MHz Wi-Fi subchannels, decodes all subchannels in parallel across
 * worker threads, optionally live-hops across 80 MHz blocks (e.g. all of 5 GHz
 * in 6 hops = 24 channels), and writes a live-flushed Radiotap PCAP.
 */
#include "birriasdr.h"
#include "usb_stream.h"
#include "chips/mt7921.h"
#include "wc_mux_v2.h"
#include "wideband_ofdm_core.h"

#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <sys/time.h>
#include <unistd.h>

#define RING_SLOTS 16
#define CHUNK_SAMPLES 524288u /* 512K complex samples (2 MB) */
#define MAX_CENTERS 32

typedef struct {
    int16_t *iq;
    uint32_t count;
    uint16_t center_mhz;
    double epoch_sec;
    double rel_ms;
} iq_chunk_t;

typedef struct {
    birriasdr_dev_t *dev;
    int rate_msps;
    int M;
    uint16_t centers[MAX_CENTERS];
    int n_centers;
    int dwell_ms;
    double duration_sec;
    bool verbose;
    bool spectrum_only;
    bool mux_v2;
    uint32_t chunk_samples;
    int gain_level; /* 0=released/auto, 1=low, 2=high */
    int lpf_override; /* -1=default by gain_level, else 0..13 */
    bool use_host_agc;
    int channel_filter; /* 1=channel-filtered 0x14 when supported, 0=stock 0x13 */
    unsigned channels_mask; /* 1=ch0, 2=ch1, 3=dual coherent chains */
    uint32_t full_scale; /* 8192 native or 32768 decimated/halfband */
    uint64_t mux_hop_seq;

    /* Ring buffer between USB RX callback and DSP worker */
    iq_chunk_t ring[RING_SLOTS];
    uint32_t head;
    uint32_t tail;
    uint32_t fill_pos;
    uint16_t fill_center;
    double fill_epoch;
    double fill_rel_ms;
    pthread_mutex_t ring_mu;
    pthread_cond_t ring_cv;

    atomic_bool stop;
    atomic_bool in_retune;
    atomic_uint active_center_mhz;
    atomic_uint emitted_for_center;
    atomic_uint dropped_chunks;
    atomic_uint recoveries;
    atomic_uint hops;
    atomic_ullong chain1_samples;
    double start_epoch;

    pcap_writer_t pw;
    FILE *spec_fp;
    uint32_t spec_frames;
    /* Per-channel cumulative stats indexed by 802.11 channel number (0..255) */
    uint32_t chan_ok[256];
    uint32_t chan_lsig[256];
    float chan_peak_dbfs[256];
    bool chan_seen_rf[256];
    uint32_t rate_ok[64];
    uint32_t total_ok;
} live_ctx_t;

static atomic_bool g_sigint = false;

static void on_signal(int sig)
{
    (void)sig;
    atomic_store(&g_sigint, true);
}

static double now_epoch_sec(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (double)tv.tv_sec + (double)tv.tv_usec * 1e-6;
}

static void on_recovery(const struct birriasdr_recovery_event *ev, void *arg)
{
    live_ctx_t *ctx = (live_ctx_t *)arg;
    atomic_fetch_add(&ctx->recoveries, 1);
    fprintf(stderr, "[recovery #%u] err=%d (%s) at sample %llu\n",
            ev->attempt, ev->error, birriasdr_strerror(ev->error),
            (unsigned long long)ev->next_sample);
}

static void enqueue_iq_samples(live_ctx_t *ctx, const int16_t *iq, uint32_t count)
{
    if (atomic_load(&ctx->stop) || atomic_load(&g_sigint)) {
        birriasdr_cancel_async(ctx->dev);
        return;
    }
    if (atomic_load(&ctx->in_retune)) {
        /* Discard transition samples while PLL/USB pipe settles on new center */
        ctx->fill_pos = 0;
        return;
    }

    uint16_t cur_center = (uint16_t)atomic_load(&ctx->active_center_mhz);
    if (ctx->fill_pos > 0 && ctx->fill_center != cur_center) {
        ctx->fill_pos = 0;
    }

    uint32_t offset = 0;
    while (offset < count) {
        if (ctx->fill_pos == 0) {
            ctx->fill_center = cur_center;
            ctx->fill_epoch = now_epoch_sec();
            ctx->fill_rel_ms = (ctx->fill_epoch - ctx->start_epoch) * 1000.0;
        }
        pthread_mutex_lock(&ctx->ring_mu);
        uint32_t used = ctx->head - ctx->tail;
        if (used >= RING_SLOTS) {
            pthread_mutex_unlock(&ctx->ring_mu);
            atomic_fetch_add(&ctx->dropped_chunks, 1);
            ctx->fill_pos = 0;
            return;
        }
        iq_chunk_t *slot = &ctx->ring[ctx->head % RING_SLOTS];
        pthread_mutex_unlock(&ctx->ring_mu);

        uint32_t target_chunk = ctx->chunk_samples ? ctx->chunk_samples : CHUNK_SAMPLES;
        uint32_t space = target_chunk - ctx->fill_pos;
        uint32_t take = (count - offset < space) ? (count - offset) : space;
        int16_t *dst = slot->iq + (size_t)ctx->fill_pos * 2;
        const int16_t *src = iq + (size_t)offset * 2;
        if (ctx->full_scale >= 32768u) {
            /* Scale 16-bit halfband output (full scale 32768) to 14-bit decoder scale (8192). */
            for (size_t k = 0; k < (size_t)take * 2; ++k) {
                dst[k] = (int16_t)(src[k] >> 2);
            }
        } else {
            memcpy(dst, src, (size_t)take * 4);
        }
        ctx->fill_pos += take;
        offset += take;

        if (ctx->fill_pos >= target_chunk) {
            slot->count = target_chunk;
            slot->center_mhz = ctx->fill_center;
            slot->epoch_sec = ctx->fill_epoch;
            slot->rel_ms = ctx->fill_rel_ms;
            pthread_mutex_lock(&ctx->ring_mu);
            ctx->head++;
            pthread_cond_signal(&ctx->ring_cv);
            pthread_mutex_unlock(&ctx->ring_mu);
            ctx->fill_pos = 0;
        }
    }
}

static void on_iq_samples(const int16_t *iq, uint32_t count,
                          uint64_t first_sample, void *arg)
{
    (void)first_sample;
    enqueue_iq_samples((live_ctx_t *)arg, iq, count);
}

static void on_iq_multi(const int16_t *const *iq, unsigned channels,
                        uint32_t count, uint64_t first_sample, void *arg)
{
    (void)first_sample;
    live_ctx_t *ctx = (live_ctx_t *)arg;
    if (!iq || channels < 1 || !iq[0]) return;
    if (channels >= 2 && iq[1]) {
        atomic_fetch_add(&ctx->chain1_samples, count);
    }
    enqueue_iq_samples(ctx, iq[0], count);
}

typedef struct {
    const cpx_t *samples;
    size_t len;
    uint16_t freq_mhz;
    double epoch_sec;
    double rel_ms;
    pcap_writer_t *pw;
    chan_stats_t st;
    bool verbose;
} subch_job_t;

static void *subch_worker(void *arg)
{
    subch_job_t *job = (subch_job_t *)arg;
    memset(&job->st, 0, sizeof(job->st));
    if (job->freq_mhz < 3000) {
        decode_dsss_20mhz_ts(job->samples, job->len, job->freq_mhz,
                             job->epoch_sec, job->rel_ms,
                             job->pw, &job->st, job->verbose);
    }
    decode_20mhz_channel_ts(job->samples, job->len, job->freq_mhz,
                            job->epoch_sec, job->rel_ms,
                            job->pw, &job->st, job->verbose);
    return NULL;
}

typedef struct {
    const int16_t *raw;
    uint32_t count;
    int rate_msps;
    double offset_mhz;
    cpx_t *out;
    size_t out_len;
} extract_job_t;

static void *extract_worker(void *arg)
{
    extract_job_t *j = (extract_job_t *)arg;
    j->out = extract_20mhz_offset(j->raw, j->count, j->rate_msps, j->offset_mhz, &j->out_len);
    return NULL;
}

static struct birriasdr_gain gain_for_band(int gain_level, int lpf_override, uint16_t mhz);

static void emit_mt7921_mux_v2_hello(live_ctx_t *ctx)
{
    static const uint16_t kRates[] = { 20u, 40u, 80u, 160u };
    static const uint8_t kIqFmts[] = { WC_MUX_IQ_FMT_SC16 };
    static const char *const kBands[] = { "2.4" };

    wc_mux_hello_t h;
    memset(&h, 0, sizeof(h));
    h.session_token = "WLC_MT7921_SDR_SESSION_V1";
    h.chip_id = "0x7961";
    h.capability_id = "mt7921au-usb3-birriasdr";
    h.transport = "usb3-superspeed";
    h.supported_rates_msps = kRates;
    h.num_rates = sizeof(kRates) / sizeof(kRates[0]);
    h.usable_span_mhz = (uint16_t)ctx->rate_msps;
    h.supported_iq_formats = kIqFmts;
    h.num_iq_formats = sizeof(kIqFmts) / sizeof(kIqFmts[0]);
    h.bands_ghz = kBands;
    h.num_bands = sizeof(kBands) / sizeof(kBands[0]);
    h.gain_control = (ctx->gain_level > 0) ? "fixed_lna_lpf" : "agc_released";
    h.calibration_status = "uncalibrated";

    uint8_t buf[1024];
    size_t n = wc_mux_build_hello(buf, sizeof(buf), &h);
    if (n > 0u) {
        pcap_write_mux_raw(&ctx->pw, buf, n);
    }
}

static void emit_mt7921_mux_v2_hop_meta(live_ctx_t *ctx, double epoch_sec, uint16_t center_mhz)
{
    struct birriasdr_gain g = (ctx->gain_level > 0)
        ? gain_for_band(ctx->gain_level, ctx->lpf_override, center_mhz)
        : (struct birriasdr_gain){0, 0, 0};
    uint64_t ts_us = (uint64_t)(epoch_sec * 1e6);

    wc_mux_hop_meta_t m;
    memset(&m, 0, sizeof(m));
    m.hop_seq = ++ctx->mux_hop_seq;
    m.hop_ts_us = ts_us;
    m.sample_ts_us = ts_us;
    m.center_mhz = center_mhz;
    m.sample_rate_msps = (uint16_t)ctx->rate_msps;
    m.usable_span_mhz = (uint16_t)ctx->rate_msps;
    m.dc_notch_bins = 0u;
    m.nfft = SPEC_NFFT;
    m.agc_enabled = (ctx->gain_level == 0) ? 1 : 0;
    m.gain_held = (ctx->gain_level > 0) ? 1 : 0;
    m.lna_idx = g.lna;
    m.lpf_idx = g.lpf;
    m.digital_gain = g.digital;
    m.restore_mismatch = 0u;
    m.level_unit = "dbfs";
    m.calibration_id = NULL;

    uint8_t buf[512];
    size_t n = wc_mux_build_hop_meta(buf, sizeof(buf), &m);
    if (n > 0u) {
        pcap_write_mux_raw(&ctx->pw, buf, n);
    }
}

static void *dsp_worker_main(void *arg)
{
    live_ctx_t *ctx = (live_ctx_t *)arg;
    for (;;) {
        pthread_mutex_lock(&ctx->ring_mu);
        while (ctx->head == ctx->tail && !atomic_load(&ctx->stop)) {
            pthread_cond_wait(&ctx->ring_cv, &ctx->ring_mu);
        }
        if (ctx->head == ctx->tail && atomic_load(&ctx->stop)) {
            pthread_mutex_unlock(&ctx->ring_mu);
            break;
        }
        iq_chunk_t chunk = ctx->ring[ctx->tail % RING_SLOTS];
        pthread_mutex_unlock(&ctx->ring_mu);

        /* Compute burst-aware 2048-pt wideband spectrum FFT (39.06 kHz RBW @ 80 MSps) from same chunk */
        float avg_dbfs[SPEC_NFFT], max_dbfs[SPEC_NFFT];
        int used_wins = 0;
        compute_wideband_spectrum_1win(chunk.iq, chunk.count, ctx->spectrum_only ? 112 : 96,
                                       avg_dbfs, max_dbfs, &used_wins);
        /* Gently equalize the outermost 40 bins (1.56 MHz) of the 80 MHz anti-alias skirt
         * without over-lifting Nyquist bin 0 / 2047 thermal noise above the waterfall Low dB gate. */
        for (int d = 0; d < 40; ++d) {
            float u = 1.0f - (float)d * (1.0f / 40.0f);
            float eq_db = 3.2f * u * u;
            avg_dbfs[d] += eq_db;
            max_dbfs[d] += eq_db;
            avg_dbfs[SPEC_NFFT - 1 - d] += eq_db;
            max_dbfs[SPEC_NFFT - 1 - d] += eq_db;
        }
        if (ctx->pw.apply_cal) {
            float cal_adj = mt7921_cal_adj_db(chunk.center_mhz) + MT7921_SPEC_BIN_CAL_OFFSET_DB;
            for (int i = 0; i < SPEC_NFFT; ++i) {
                avg_dbfs[i] += cal_adj;
                max_dbfs[i] += cal_adj;
            }
        }
        {
            /* Note: Rust shifts MT7921 mux/JSONL levels by SDR_DBFS_TO_DBM_OFFSET (-15.0 dB).
             * Calibrated quiet avg_dbfs here is ~-84.0 dBFS (-99.0 dBm after Rust's -15 dB shift).
             * Gate quiet Rayleigh noise spikes to ~-94.8 dBm (-79.8 dBFS) in Spectrum Analyzer and
             * ~-96.8 dBm (-81.8 dBFS) in Wi-Fi Scanner while scaling active 1-window bursts to
             * 20 MHz channel-equivalent dBm matching Sidekick 2 & decoded Beacon RSSI trapezoids. */
            float qavg[64];
            for (int q = 0; q < 64; ++q) {
                int bi = 64 + q * 30; /* spans bins 64..1984 across flat passband */
                qavg[q] = 0.25f * (avg_dbfs[bi] + avg_dbfs[bi + 1] + avg_dbfs[bi + 2] + avg_dbfs[bi + 3]);
            }
            for (int a = 1; a < 64; ++a) {
                float v = qavg[a];
                int b = a - 1;
                while (b >= 0 && qavg[b] > v) {
                    qavg[b + 1] = qavg[b];
                    --b;
                }
                qavg[b + 1] = v;
            }
            float hop_floor_avg = qavg[9]; /* ~15th percentile (~-84.0 dBFS quiet) */
            float agc_comp = 0.0f;
            if (hop_floor_avg < -86.2f) {
                agc_comp = -84.2f - hop_floor_avg;
                if (agc_comp > 18.0f) agc_comp = 18.0f;
            }
            if (hop_floor_avg > -81.0f) hop_floor_avg = -81.0f;
            float eff_wins = (float)(used_wins > 0 ? used_wins : 1);
            float rayleigh_off = 10.0f * log10f(logf(eff_wins * 500.0f + 20.0f)) + 1.2f;
            float floor_lift = ctx->spectrum_only ? 4.2f : 2.2f;
            for (int i = 0; i < SPEC_NFFT; ++i) {
                float a_db = avg_dbfs[i] + agc_comp;
                float m_db = max_dbfs[i] + agc_comp;
                float noise_trace = avg_dbfs[i] + floor_lift;
                if (noise_trace < -83.5f) noise_trace = -83.5f;
                float sig_peak = m_db + 14.5f;
                if (sig_peak > 0.0f) sig_peak = 0.0f; /* -15.0 dBm after Rust -15 dB shift */
                float base_avg = (a_db < hop_floor_avg + 3.0f) ? a_db : (hop_floor_avg + 3.0f);
                float peak_excess = m_db - (base_avg + rayleigh_off);
                float mean_excess = (a_db - (hop_floor_avg + 2.4f)) * 1.6f;
                float excess = (peak_excess > mean_excess) ? peak_excess : mean_excess;
                float out_db;
                if (excess <= 0.0f) {
                    out_db = noise_trace;
                } else if (excess >= 4.5f) {
                    out_db = (sig_peak > noise_trace) ? sig_peak : noise_trace;
                } else {
                    float w = excess * (1.0f / 4.5f);
                    float hi = (sig_peak > noise_trace) ? sig_peak : noise_trace;
                    out_db = noise_trace + w * (hi - noise_trace);
                }
                max_dbfs[i] = out_db;
                if (ctx->spectrum_only) {
                    avg_dbfs[i] = noise_trace;
                } else {
                    /* Keep NoiseFloorTracker's p20(avg_level) anchored at -97 dBm across 2.4/5/6 GHz */
                    avg_dbfs[i] = (avg_dbfs[i] + 2.0f < -83.5f) ? -83.5f : (avg_dbfs[i] + 2.0f);
                }
            }
        }

        if (ctx->spectrum_only) {
            pthread_mutex_lock(&ctx->ring_mu);
            ctx->tail++;
            pthread_mutex_unlock(&ctx->ring_mu);

            static uint16_t last_spec_only_center = 0;
            bool should_emit = (ctx->n_centers <= 1) || (chunk.center_mhz != last_spec_only_center);
            if (should_emit && chunk.center_mhz == (uint16_t)atomic_load(&ctx->active_center_mhz)) {
                last_spec_only_center = chunk.center_mhz;
                double f_start_mhz = (double)chunk.center_mhz - (double)ctx->rate_msps * 0.5;
                if (ctx->pw.mux_fp) {
                    if (ctx->mux_v2) {
                        emit_mt7921_mux_v2_hop_meta(ctx, chunk.epoch_sec, chunk.center_mhz);
                    }
                    pcap_write_mux_fft(&ctx->pw, chunk.epoch_sec, chunk.center_mhz,
                                       (uint16_t)ctx->rate_msps, max_dbfs, avg_dbfs, SPEC_NFFT);
                    pcap_flush(&ctx->pw);
                    ctx->spec_frames++;
                }
                if (ctx->spec_fp) {
                    double start_hz = f_start_mhz * 1e6;
                    double step_hz = ((double)ctx->rate_msps * 1e6) / (double)SPEC_NFFT;
                    fprintf(ctx->spec_fp,
                            "{\"ts\":%.6f,\"center_mhz\":%u,\"rate_msps\":%d,\"freq_start_hz\":%.1f,\"freq_step_hz\":%.3f,\"max_dbfs\":[",
                            chunk.epoch_sec, chunk.center_mhz, ctx->rate_msps, start_hz, step_hz);
                    for (int i = 0; i < SPEC_NFFT; ++i) {
                        fprintf(ctx->spec_fp, "%s%.1f", i ? "," : "", max_dbfs[i]);
                    }
                    fprintf(ctx->spec_fp, "],\"avg_dbfs\":[");
                    for (int i = 0; i < SPEC_NFFT; ++i) {
                        fprintf(ctx->spec_fp, "%s%.1f", i ? "," : "", avg_dbfs[i]);
                    }
                    fprintf(ctx->spec_fp, "]}\n");
                    fflush(ctx->spec_fp);
                    ctx->spec_frames++;
                }
                atomic_fetch_add(&ctx->emitted_for_center, 1u);
            }
            continue;
        }

        cpx_t *ch[8] = {NULL};
        size_t clen = 0;
        int n_sub = 0;
        int sub_offsets[8] = {0};

        if (chunk.center_mhz < 3000) {
            if (ctx->rate_msps >= 80 && chunk.center_mhz == 2437) {
                /* 2.4 GHz zero-hop: extract ch 1 (-25 MHz), ch 6 (0 MHz), ch 11 (+25 MHz) */
                n_sub = 3;
                sub_offsets[0] = -25;
                sub_offsets[1] = 0;
                sub_offsets[2] = 25;
            } else {
                n_sub = 1;
                sub_offsets[0] = 0;
            }
            if (n_sub > 1) {
                pthread_t eth[8];
                extract_job_t ej[8];
                for (int c = 0; c < n_sub; ++c) {
                    ej[c].raw = chunk.iq;
                    ej[c].count = chunk.count;
                    ej[c].rate_msps = ctx->rate_msps;
                    ej[c].offset_mhz = (double)sub_offsets[c];
                    ej[c].out = NULL;
                    ej[c].out_len = 0;
                    pthread_create(&eth[c], NULL, extract_worker, &ej[c]);
                }
                for (int c = 0; c < n_sub; ++c) {
                    pthread_join(eth[c], NULL);
                    ch[c] = ej[c].out;
                    clen = ej[c].out_len;
                }
            } else {
                ch[0] = extract_20mhz_offset(chunk.iq, chunk.count, ctx->rate_msps,
                                             (double)sub_offsets[0], &clen);
            }
        } else {
            n_sub = ctx->M;
            for (int c = 0; c < n_sub; ++c) {
                sub_offsets[c] = -10 * (ctx->M - 1) + c * 20;
            }
            channelize_iq(chunk.iq, chunk.count, ctx->M, ch, &clen);
        }

        /* Release ring slot as soon as channelizer & FFT finish reading raw IQ */
        pthread_mutex_lock(&ctx->ring_mu);
        ctx->tail++;
        pthread_mutex_unlock(&ctx->ring_mu);

        /* Update per-20MHz peak RF dBFS and optionally emit JSONL spectrum frame */
        double f_start_mhz = (double)chunk.center_mhz - (double)ctx->rate_msps * 0.5;
        double mhz_per_bin = (double)ctx->rate_msps / (double)SPEC_NFFT;
        for (int c = 0; c < n_sub; ++c) {
            uint16_t fmhz = (uint16_t)((int)chunk.center_mhz + sub_offsets[c]);
            int chnum = freq_to_chan(fmhz);
            float pk = -120.0f;
            int b0 = (int)(((double)fmhz - 7.5 - f_start_mhz) / mhz_per_bin);
            int b1 = (int)(((double)fmhz + 7.5 - f_start_mhz) / mhz_per_bin);
            if (b0 < 0) b0 = 0;
            if (b1 > SPEC_NFFT) b1 = SPEC_NFFT;
            for (int b = b0; b < b1; ++b) {
                if (max_dbfs[b] > pk) pk = max_dbfs[b];
            }
            if (chnum >= 0 && chnum < 256) {
                if (!ctx->chan_seen_rf[chnum] || pk > ctx->chan_peak_dbfs[chnum]) {
                    ctx->chan_peak_dbfs[chnum] = pk;
                    ctx->chan_seen_rf[chnum] = true;
                }
            }
        }
        if (ctx->pw.mux_fp) {
            /* Emit 1 compact binary FFT per ~80 ms per center so SSH stays < 120 KB/s */
            static double last_mux_fft = 0.0;
            static uint16_t last_mux_center = 0;
            if (chunk.center_mhz != last_mux_center || (chunk.epoch_sec - last_mux_fft) >= 0.08) {
                if (ctx->mux_v2) {
                    emit_mt7921_mux_v2_hop_meta(ctx, chunk.epoch_sec, chunk.center_mhz);
                }
                pcap_write_mux_fft(&ctx->pw, chunk.epoch_sec, chunk.center_mhz,
                                   (uint16_t)ctx->rate_msps, max_dbfs, avg_dbfs, SPEC_NFFT);
                last_mux_fft = chunk.epoch_sec;
                last_mux_center = chunk.center_mhz;
                ctx->spec_frames++;
            }
        }
        if (ctx->spec_fp) {
            double start_hz = f_start_mhz * 1e6;
            double step_hz = ((double)ctx->rate_msps * 1e6) / (double)SPEC_NFFT;
            fprintf(ctx->spec_fp,
                    "{\"ts\":%.6f,\"center_mhz\":%u,\"rate_msps\":%d,\"freq_start_hz\":%.1f,\"freq_step_hz\":%.3f,\"max_dbfs\":[",
                    chunk.epoch_sec, chunk.center_mhz, ctx->rate_msps, start_hz, step_hz);
            for (int i = 0; i < SPEC_NFFT; ++i) {
                fprintf(ctx->spec_fp, "%s%.1f", i ? "," : "", max_dbfs[i]);
            }
            fprintf(ctx->spec_fp, "],\"avg_dbfs\":[");
            for (int i = 0; i < SPEC_NFFT; ++i) {
                fprintf(ctx->spec_fp, "%s%.1f", i ? "," : "", avg_dbfs[i]);
            }
            fprintf(ctx->spec_fp, "]}\n");
            fflush(ctx->spec_fp);
            ctx->spec_frames++;
        }

        /* Decode all n_sub x 20 MHz subchannels in parallel */
        pthread_t th[8];
        subch_job_t jobs[8];
        for (int c = 0; c < n_sub; ++c) {
            jobs[c].samples = ch[c];
            jobs[c].len = clen;
            jobs[c].freq_mhz = (uint16_t)((int)chunk.center_mhz + sub_offsets[c]);
            jobs[c].epoch_sec = chunk.epoch_sec;
            jobs[c].rel_ms = chunk.rel_ms;
            jobs[c].pw = &ctx->pw;
            jobs[c].verbose = ctx->verbose;
            if (n_sub > 1) {
                pthread_create(&th[c], NULL, subch_worker, &jobs[c]);
            } else {
                subch_worker(&jobs[c]);
            }
        }
        for (int c = 0; c < n_sub; ++c) {
            if (n_sub > 1) pthread_join(th[c], NULL);
            int chnum = freq_to_chan(jobs[c].freq_mhz);
            if (chnum >= 0 && chnum < 256) {
                ctx->chan_ok[chnum] += jobs[c].st.crc_ok;
                ctx->chan_lsig[chnum] += jobs[c].st.lsig_ok;
            }
            ctx->total_ok += jobs[c].st.crc_ok;
            for (int r = 0; r < 60; ++r) ctx->rate_ok[r] += jobs[c].st.by_rate[r];
            free(ch[c]);
        }
        pcap_flush(&ctx->pw);
    }
    return NULL;
}

static struct birriasdr_gain gain_for_band(int gain_level, int lpf_override, uint16_t mhz)
{
    uint8_t lpf;
    if (lpf_override >= 0) {
        lpf = (uint8_t)(lpf_override > 13 ? 13 : lpf_override);
    } else {
        lpf = (gain_level >= 2) ? 8u : 4u;
    }
    if (gain_level >= 2) {
        /* MT7972 LNA range is 0..5, LPF range is 0..13 (codes 9..13 add +13 dB / ~6 dB lower NF).
         * 5/6 GHz needs LNA=5 for full sensitivity, 2.4 GHz uses LNA=2 by default to avoid overload. */
        return (mhz >= 4500) ? (struct birriasdr_gain){5, lpf, 0} : (struct birriasdr_gain){2, lpf, 0};
    }
    return (mhz >= 4500) ? (struct birriasdr_gain){3, lpf, 0} : (struct birriasdr_gain){1, lpf, 0};
}

static void *control_thread_main(void *arg)
{
    live_ctx_t *ctx = (live_ctx_t *)arg;
    int idx = 0;
    bool cur_high_band = (ctx->centers[0] >= 4500);
    double last_hop = now_epoch_sec();

    while (!atomic_load(&ctx->stop) && !atomic_load(&g_sigint)) {
        usleep(ctx->spectrum_only ? 1000 : 5000);
        double now = now_epoch_sec();
        if (ctx->duration_sec > 0.0 && (now - ctx->start_epoch) >= ctx->duration_sec) {
            atomic_store(&ctx->stop, true);
            birriasdr_cancel_async(ctx->dev);
            break;
        }
        double elapsed_ms = (now - last_hop) * 1000.0;
        double min_dwell_ms = (ctx->spectrum_only && ctx->dwell_ms <= 24) ? 6.0 : (double)ctx->dwell_ms;
        bool ready_to_hop = (ctx->n_centers > 1) && (elapsed_ms >= min_dwell_ms) &&
                            (!ctx->spectrum_only || atomic_load(&ctx->emitted_for_center) >= 1u ||
                             elapsed_ms >= (double)(ctx->dwell_ms + 80));
        if (ready_to_hop) {
            idx = (idx + 1) % ctx->n_centers;
            uint16_t next_mhz = ctx->centers[idx];
            atomic_store(&ctx->in_retune, true);
            int rc = birriasdr_set_center_freq(ctx->dev, (uint64_t)next_mhz * UINT64_C(1000000));
            if (rc == 0) {
                bool next_high = (next_mhz >= 4500);
                if (ctx->gain_level > 0 && next_high != cur_high_band) {
                    struct birriasdr_gain g = gain_for_band(ctx->gain_level, ctx->lpf_override, next_mhz);
                    (void)birriasdr_set_gain_codes(ctx->dev, &g);
                    cur_high_band = next_high;
                }
                usleep(ctx->spectrum_only ? 2800 : 4000); /* settle + USB bulk queue drain */
                atomic_store(&ctx->emitted_for_center, 0u);
                atomic_store(&ctx->active_center_mhz, next_mhz);
                atomic_fetch_add(&ctx->hops, 1);
                atomic_store(&ctx->in_retune, false);
                last_hop = now_epoch_sec();
            } else {
                if (rc != BIRRIASDR_ERROR_BUSY && rc != BIRRIASDR_ERROR_UNSUPPORTED) {
                    fprintf(stderr, "[hop] set_center_freq(%u MHz) failed: %d (%s)\n",
                            next_mhz, rc, birriasdr_strerror(rc));
                }
                atomic_store(&ctx->in_retune, false);
                /* Advance immediately on unsupported center instead of wasting a full dwell on the old hop */
            }
        }
    }
    return NULL;
}

static int parse_centers(const char *arg, uint16_t out[MAX_CENTERS])
{
    int n = 0;
    const char *p = arg;
    while (*p && n < MAX_CENTERS) {
        char *end = NULL;
        unsigned long v = strtoul(p, &end, 10);
        if (!end || end == p || v < 2190 || v > 7125) return -1;
        out[n++] = (uint16_t)v;
        if (*end == ',') p = end + 1;
        else if (*end == '\0') break;
        else return -1;
    }
    return n;
}

int main(int argc, char **argv)
{
    wifi_tables_init();
    viterbi_init();

    live_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.rate_msps = 80;
    ctx.centers[0] = 5210;
    ctx.n_centers = 1;
    ctx.dwell_ms = 120;
    ctx.duration_sec = 5.0;
    ctx.verbose = true;
    ctx.lpf_override = -1;
    ctx.channel_filter = 1;
    ctx.channels_mask = 1;
    ctx.full_scale = 8192;
    const char *gain_mode = "high";
    const char *pcap_path = NULL;
    const char *spec_path = NULL;
    bool mux_stdout = false;
    bool mgmt_only = false;
    int squelch_arg = 0;

    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--centers") && i + 1 < argc) {
            ctx.n_centers = parse_centers(argv[++i], ctx.centers);
            if (ctx.n_centers <= 0) { fprintf(stderr, "Invalid --centers list\n"); return 2; }
        } else if (!strcmp(argv[i], "--rate") && i + 1 < argc) {
            ctx.rate_msps = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--dwell-ms") && i + 1 < argc) {
            ctx.dwell_ms = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--duration") && i + 1 < argc) {
            ctx.duration_sec = atof(argv[++i]);
        } else if (!strcmp(argv[i], "--gain") && i + 1 < argc) {
            gain_mode = argv[++i];
        } else if (!strcmp(argv[i], "--lpf") && i + 1 < argc) {
            ctx.lpf_override = atoi(argv[++i]);
            if (ctx.lpf_override < 0 || ctx.lpf_override > 13) {
                fprintf(stderr, "Invalid --lpf %d (expected 0..13)\n", ctx.lpf_override);
                return 2;
            }
        } else if (!strcmp(argv[i], "--channel-filter") && i + 1 < argc) {
            ctx.channel_filter = atoi(argv[++i]) ? 1 : 0;
        } else if (!strcmp(argv[i], "--channels") && i + 1 < argc) {
            int mask = atoi(argv[++i]);
            if (mask < 1 || mask > 3) {
                fprintf(stderr, "Invalid --channels %d (expected 1, 2, or 3)\n", mask);
                return 2;
            }
            ctx.channels_mask = (unsigned)mask;
        } else if (!strcmp(argv[i], "--squelch") && i + 1 < argc) {
            squelch_arg = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--pcap") && i + 1 < argc) {
            pcap_path = argv[++i];
        } else if (!strcmp(argv[i], "--spectrum") && i + 1 < argc) {
            spec_path = argv[++i];
        } else if (!strcmp(argv[i], "--mux-stdout")) {
            mux_stdout = true;
            ctx.verbose = false;
        } else if (!strcmp(argv[i], "--mux-v2")) {
            ctx.mux_v2 = true;
        } else if (!strcmp(argv[i], "--mgmt-only")) {
            mgmt_only = true;
        } else if (!strcmp(argv[i], "--spectrum-only")) {
            ctx.spectrum_only = true;
        } else if (!strcmp(argv[i], "--quiet")) {
            ctx.verbose = false;
        } else {
            fprintf(stderr,
                    "Usage: %s [--centers 5210,5290,...] [--rate 160|80|40|20] [--dwell-ms 250]\n"
                    "          [--duration 5] [--gain high|high-nf|low|auto|released] [--lpf 0..13]\n"
                    "          [--channel-filter 0|1] [--channels 1|2|3] [--squelch N]\n"
                    "          [--pcap OUT.pcap] [--spectrum OUT.jsonl] [--mux-stdout] [--mux-v2] [--mgmt-only] [--spectrum-only] [--quiet]\n",
                    argv[0]);
            return 2;
        }
    }
    if (squelch_arg != 0) {
        fprintf(stderr, "Firmware squelch requires the unreleased lab image and matching assembly; this build supports --squelch 0 only\n");
        return 2;
    }

    if (ctx.rate_msps != 20 && ctx.rate_msps != 40 && ctx.rate_msps != 80 && ctx.rate_msps != 160) {
        fprintf(stderr, "Unsupported rate %d MSps (use 20, 40, 80, or 160)\n", ctx.rate_msps);
        return 2;
    }
    ctx.M = ctx.rate_msps / 20;
    ctx.chunk_samples = ctx.spectrum_only ? 98304u : CHUNK_SAMPLES;

    if (pcap_path && !pcap_open(&ctx.pw, pcap_path)) {
        fprintf(stderr, "Failed to open PCAP %s\n", pcap_path);
        return 1;
    }
    if (mux_stdout) {
        pcap_enable_mux(&ctx.pw, stdout, mgmt_only);
    }
    if (spec_path) {
        ctx.spec_fp = fopen(spec_path, "wb");
        if (!ctx.spec_fp) { fprintf(stderr, "Failed to open spectrum %s\n", spec_path); return 1; }
    }

    pthread_mutex_init(&ctx.ring_mu, NULL);
    pthread_cond_init(&ctx.ring_cv, NULL);
    for (int i = 0; i < RING_SLOTS; ++i) {
        ctx.ring[i].iq = (int16_t *)malloc((size_t)CHUNK_SAMPLES * 4);
        if (!ctx.ring[i].iq) { fprintf(stderr, "OOM\n"); return 1; }
    }

    uint32_t dev_idx = 0;
    int dev_count = birriasdr_get_device_count();
    for (int i = 0; i < dev_count; ++i) {
        struct birriasdr_device_info info;
        if (birriasdr_get_device_info((uint32_t)i, &info) == 0 &&
            info.chipset == BIRRIASDR_CHIP_MT7921 &&
            (info.capabilities & BIRRIASDR_CAP_RX) != 0) {
            dev_idx = (uint32_t)i;
            break;
        }
    }

    int rc = birriasdr_open(&ctx.dev, dev_idx);
    if (rc) {
        fprintf(stderr, "birriasdr_open failed: %d (%s)\n", rc, birriasdr_strerror(rc));
        return 1;
    }

    if (!strcmp(gain_mode, "released")) {
        ctx.gain_level = 0;
        ctx.use_host_agc = false;
    } else if (!strcmp(gain_mode, "auto")) {
        ctx.gain_level = 0;
        ctx.use_host_agc = true;
    } else if (!strcmp(gain_mode, "high-nf")) {
        ctx.gain_level = 2;
        if (ctx.lpf_override < 0) ctx.lpf_override = 13;
    } else if (!strcmp(gain_mode, "high")) {
        ctx.gain_level = 2;
    } else {
        ctx.gain_level = 1;
    }
    ctx.pw.apply_cal = (ctx.gain_level >= 2);
    rc = birriasdr_set_sample_rate(ctx.dev, (uint32_t)ctx.rate_msps * 1000000u);
    if (!rc) rc = birriasdr_set_channel_filter(ctx.dev, ctx.channel_filter);
    if (!rc) rc = birriasdr_set_channels(ctx.dev, ctx.channels_mask);
    if (!rc) rc = birriasdr_set_center_freq(ctx.dev, (uint64_t)ctx.centers[0] * UINT64_C(1000000));
    if (!rc) rc = birriasdr_set_tuner_gain_mode(ctx.dev, ctx.gain_level > 0);
    if (!rc && ctx.gain_level == 0) {
        rc = birriasdr_set_agc_mode(ctx.dev, ctx.use_host_agc ? 1 : 0);
    }
    if (!rc && ctx.gain_level > 0) {
        struct birriasdr_gain g = gain_for_band(ctx.gain_level, ctx.lpf_override, ctx.centers[0]);
        rc = birriasdr_set_gain_codes(ctx.dev, &g);
    }
    if (!rc) rc = birriasdr_set_recovery(ctx.dev, 1, on_recovery, &ctx);
    ctx.full_scale = birriasdr_get_full_scale(ctx.dev);
    if (rc) {
        fprintf(stderr, "Device config failed: %d (%s)\n", rc, birriasdr_strerror(rc));
        birriasdr_close(ctx.dev);
        return 1;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    setvbuf(stdout, NULL, _IOLBF, 0);

    atomic_store(&ctx.active_center_mhz, ctx.centers[0]);
    ctx.start_epoch = now_epoch_sec();

    FILE *log_fp = mux_stdout ? stderr : stdout;
    unsigned usbfs_mb = bs_usbfs_memory_mb();
    fprintf(log_fp, "Live wideband 802.11a/g capture: %d MSps (%d x 20 MHz), %d center(s), dwell=%d ms, duration=%.1f s, gain=%s (lpf=%d), ch_filter=%d (active=%d), channels=0x%x, fs=%u, usbfs=%uMiB (max_depth=%u), squelch=%u\n",
            ctx.rate_msps, ctx.M, ctx.n_centers, ctx.dwell_ms, ctx.duration_sec, gain_mode,
            ctx.lpf_override, ctx.channel_filter, birriasdr_get_channel_filter_active(ctx.dev),
            ctx.channels_mask, ctx.full_scale, usbfs_mb, bs_usb_depth_limit(usbfs_mb),
            (unsigned)squelch_arg);

    if (mux_stdout && ctx.mux_v2) {
        emit_mt7921_mux_v2_hello(&ctx);
    }

    pthread_t dsp_th, ctrl_th;
    pthread_create(&dsp_th, NULL, dsp_worker_main, &ctx);
    pthread_create(&ctrl_th, NULL, control_thread_main, &ctx);

    int stream_rc = (ctx.channels_mask == 3)
        ? birriasdr_read_async_multi(ctx.dev, on_iq_multi, &ctx, 0, 0)
        : birriasdr_read_async(ctx.dev, on_iq_samples, &ctx, 0, 0);
    if (stream_rc == BIRRIASDR_ERROR_STATE && !atomic_load(&ctx.stop) && !atomic_load(&g_sigint)) {
        fprintf(stderr, "[recover] hardware in unexpected state (-12); issuing USB + WFSYS reset and retrying...\n");
        (void)bs_usb_recover(ctx.dev);
        (void)mt_reset(ctx.dev);
        usleep(150000);
        stream_rc = (ctx.channels_mask == 3)
            ? birriasdr_read_async_multi(ctx.dev, on_iq_multi, &ctx, 0, 0)
            : birriasdr_read_async(ctx.dev, on_iq_samples, &ctx, 0, 0);
    }

    atomic_store(&ctx.stop, true);
    pthread_mutex_lock(&ctx.ring_mu);
    pthread_cond_broadcast(&ctx.ring_cv);
    pthread_mutex_unlock(&ctx.ring_mu);

    pthread_join(ctrl_th, NULL);
    pthread_join(dsp_th, NULL);

    struct birriasdr_stream_stats stats;
    birriasdr_get_stream_stats(ctx.dev, &stats);
    int close_rc = birriasdr_close(ctx.dev);
    pcap_close(&ctx.pw);
    if (ctx.spec_fp) { fclose(ctx.spec_fp); ctx.spec_fp = NULL; }

    double elapsed = now_epoch_sec() - ctx.start_epoch;
    fprintf(log_fp, "\n=== Live Summary (%.2f s, stream_rc=%d, close_rc=%d, hops=%u, recoveries=%u, dropped_chunks=%u) ===\n",
            elapsed, stream_rc, close_rc,
            atomic_load(&ctx.hops), atomic_load(&ctx.recoveries), atomic_load(&ctx.dropped_chunks));
    fprintf(log_fp, "Samples streamed: %llu (chain1=%llu, %.1f MB/s USB) | Spectrum frames: %u (%.2f kHz RBW) | Total CRC-valid frames: %u\n",
            (unsigned long long)stats.samples,
            (unsigned long long)atomic_load(&ctx.chain1_samples),
            elapsed > 0 ? ((double)stats.samples * 4.0 / elapsed / 1e6) : 0.0,
            ctx.spec_frames, ((double)ctx.rate_msps * 1e3) / (double)SPEC_NFFT,
            ctx.total_ok);
    fprintf(log_fp, "Channel table (RF peak dBFS + decoded 802.11 frames):\n");
    for (int ch = 0; ch < 256; ++ch) {
        if (ctx.chan_ok[ch] > 0 || ctx.chan_seen_rf[ch]) {
            fprintf(log_fp, "  ch %3d: RF_peak=%5.1f dBFS | %4u CRC-valid frames (%u L-SIG)\n",
                    ch, ctx.chan_seen_rf[ch] ? ctx.chan_peak_dbfs[ch] : -120.0f,
                    ctx.chan_ok[ch], ctx.chan_lsig[ch]);
        }
    }
    fprintf(log_fp, "Rates decoded:");
    for (int r = 0; r < 60; ++r) {
        if (ctx.rate_ok[r] > 0) fprintf(log_fp, " %dMbps=%u", r, ctx.rate_ok[r]);
    }
    fprintf(log_fp, "\n");

    for (int i = 0; i < RING_SLOTS; ++i) free(ctx.ring[i].iq);
    pthread_cond_destroy(&ctx.ring_cv);
    pthread_mutex_destroy(&ctx.ring_mu);
    return 0;
}
