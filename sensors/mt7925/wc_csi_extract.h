/* SPDX-License-Identifier: MIT
 * Clean-room IEEE 802.11a/g (Clause 17) wideband L-LTF Channel State Information
 * (CSI), Power Delay Profile (PDP), LoS/multipath metrics, and 2-antenna Angle
 * of Arrival (AoA) extractor for 1x1 and coherent 2x2 IQ captures (20/40/80/160 Msps).
 */
#ifndef WC_CSI_EXTRACT_H
#define WC_CSI_EXTRACT_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Active non-HT OFDM subcarriers: -26..-1 (indices 0..25), +1..+26 (indices 26..51) */
#define WC_CSI_N_TONES 52u

/* 64-point IFFT Power Delay Profile length (50 ns/tap on a 20 MHz primary channel) */
#define WC_CSI_PDP_LEN 64u

typedef struct {
    uint64_t ts_us;                   /* Estimated packet start timestamp (us) */
    uint16_t channel_mhz;             /* Detected 20 MHz primary channel center (MHz) */
    uint8_t  num_chains;              /* Active RX chains used (1 or 2) */
    float    rssi_dbm;                /* Estimated L-LTF signal level (dBm) */
    float    snr_db;                  /* L-LTF frequency-domain SNR estimate (dB) */

    /* Complex CSI per active tone (-26..-1 in [0..25], +1..+26 in [26..51]) */
    float    h0_re[WC_CSI_N_TONES];
    float    h0_im[WC_CSI_N_TONES];
    float    h1_re[WC_CSI_N_TONES];   /* Populated when num_chains == 2; zeroed for 1x1 */
    float    h1_im[WC_CSI_N_TONES];

    /* Normalized 64-tap circular Power Delay Profile (50 ns/tap, peak == 1.0f) */
    float    pdp[WC_CSI_PDP_LEN];

    /* Multipath / LoS metrics (derived via noise-thresholded 52-tone CLEAN PDP) */
    float    direct_path_ns;          /* Earliest significant tap delay relative to peak (ns, <= 0) */
    float    rms_delay_ns;            /* RMS delay spread above noise threshold (ns) */
    float    k_factor_db;             /* Rician K-factor estimate: peak / diffuse energy (dB) */
    uint8_t  is_los;                  /* 1 if dominant single tap / high K-factor, 0 if multipath */

    /* Coherent 2-antenna Angle of Arrival */
    uint8_t  has_aoa;                 /* 1 when num_chains == 2 and cross-spectrum SNR is valid */
    float    inter_chain_phase_rad;   /* Calibrated inter-chain phase delta_phi in [-pi, pi] */
    float    aoa_deg;                 /* Estimated Angle of Arrival in [-90.0f, +90.0f] deg */
    float    aoa_confidence;          /* Cross-spectrum coherence in [0.0f, 1.0f] */
} wc_csi_report_t;

typedef void (*wc_csi_cb)(const wc_csi_report_t *report, void *user);

typedef struct wc_csi_ctx wc_csi_ctx_t;

/* Create a reusable CSI/AoA extractor context for rate_msps in {20, 40, 80, 160}.
 * Defaults array geometry to antenna_spacing_lambda = 0.5f and phase_cal_rad = 0.0f.
 * Returns NULL on unsupported rate or OOM. */
wc_csi_ctx_t *wc_csi_create(uint32_t rate_msps);

/* Configure 2-element ULA geometry (element spacing in wavelengths, cable phase
 * calibration offset subtracted from arg(S10) in radians). */
void wc_csi_set_array_geom(wc_csi_ctx_t *ctx,
                           float antenna_spacing_lambda,
                           float phase_cal_rad);

void wc_csi_destroy(wc_csi_ctx_t *ctx);

/* Extract per-packet CSI, PDP, and AoA from wideband float32 IQ buffers
 * (length n_samp at ctx->rate_msps). re1/im1 may be NULL for 1x1 operation.
 * Returns the number of CSI reports emitted via cb. */
size_t wc_csi_process_cf32(wc_csi_ctx_t *ctx,
                           const float *re0, const float *im0,
                           const float *re1, const float *im1,
                           size_t n_samp, uint64_t start_ts_us,
                           uint16_t center_mhz, float cal_db,
                           wc_csi_cb cb, void *user);

/* Convenience wrapper for MT7925/MT7927 DenseRaw14 packed words:
 *   bits  0..13 = signed 14-bit Q
 *   bits 16..29 = signed 14-bit I
 * Set invert_q != 0 if the hardware IQ is spectrally inverted.
 * words1 may be NULL for 1x1 operation. For interleaved 8 B/sample [Path0, Path1],
 * pass words0 = buf, words1 = buf + 1, word_stride = 2; for separate contiguous
 * buffers, pass word_stride = 1. Returns the number of CSI reports emitted via cb. */
size_t wc_csi_process_dense14(wc_csi_ctx_t *ctx,
                              const uint32_t *words0, const uint32_t *words1,
                              size_t n_samp, size_t word_stride,
                              float mean_i0, float mean_q0,
                              float mean_i1, float mean_q1,
                              int invert_q,
                              uint64_t start_ts_us, uint16_t center_mhz,
                              float cal_db,
                              wc_csi_cb cb, void *user);

#ifdef __cplusplus
}
#endif

#endif /* WC_CSI_EXTRACT_H */
