/* SPDX-License-Identifier: MIT
 * Clean-room IEEE 802.11a/g (Clause 17) multi-channel polyphase channelizer and
 * non-HT OFDM demodulator for wideband (20/40/80/160/320 Msps) IQ captures.
 *
 * Splits a wideband complex baseband capture into M = rate_msps / 20 odd-stacked
 * 20 MHz Wi-Fi subchannels (aligned to exact 20 MHz Wi-Fi primary centers, e.g.
 * +-10, +-30, +-50, +-70 MHz for 160 MHz), demodulates all 8 Clause 17 rates
 * (6..54 Mbps), verifies the 32-bit IEEE 802.11 FCS CRC-32, and invokes a
 * callback with each verified 802.11 MAC frame + subchannel center frequency,
 * rate, and RSSI.
 */
#ifndef WC_OFDM_DEMOD_H
#define WC_OFDM_DEMOD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WC_OFDM_MAX_MPDU 2350u

typedef struct {
    uint64_t ts_us;          /* Estimated packet start timestamp (us) */
    uint16_t channel_mhz;    /* Decoded 20 MHz primary channel center (MHz) */
    uint8_t  rate_500kbps;   /* IEEE 802.11 rate in 500 kbps units (12 = 6 Mbps) */
    int8_t   rssi_dbm;       /* Estimated signal level (dBm) */
    uint16_t mpdu_len;       /* Length of decoded 802.11 MPDU including 4-byte FCS */
    const uint8_t *mpdu;     /* Pointer to verified 802.11 MPDU bytes */
    uint8_t  header_only;    /* Beacons-only mode: the FCS failed but the 24-byte beacon header is
                              * self-consistent; mpdu_len is 24 and nothing after it is valid */
} wc_ofdm_frame_t;

typedef void (*wc_ofdm_frame_cb)(const wc_ofdm_frame_t *frame, void *user);

typedef struct wc_ofdm_ctx wc_ofdm_ctx_t;

/* Create a reusable channelizer + demodulator context for rate_msps in
 * {20, 40, 80, 160, 320}. Returns NULL on unsupported rate or OOM. */
wc_ofdm_ctx_t *wc_ofdm_create(uint32_t rate_msps);
void wc_ofdm_destroy(wc_ofdm_ctx_t *ctx);

/* With on != 0, decode only beacons and probe responses: the first bytes of each packet are decoded
 * on their own and any other packet is skipped. Much faster on a busy channel.
 * A beacon with a damaged body is still delivered, marked header_only, when its header proves itself
 * (broadcast destination, source equal to BSSID): enough to know that the network is there. */
void wc_ofdm_beacons_only(wc_ofdm_ctx_t *ctx, int on);

/* The MT7927 fills only the first two words of every 16-byte line in 2.4 GHz. With this on,
 * wc_ofdm_process_dense14() takes such a recording (40 or 80 Msps, 2.4 GHz) as it is: `n_samp`
 * counts samples, `words` holds 2 * n_samp words. */
void wc_ofdm_half_lines(wc_ofdm_ctx_t *ctx, int on);

/* Demodulate a wideband float I/Q buffer (length n_samp at ctx->rate_msps).
 * center_mhz is the wideband LO center (e.g. 5250 for 5170..5330 MHz).
 * cal_db is the power calibration offset in dB (dBm = 10*log10(mean_iq_pwr) + cal_db).
 * Returns the number of CRC-32 verified 802.11 frames emitted via cb. */
size_t wc_ofdm_process_cf32(wc_ofdm_ctx_t *ctx,
                            const float *re, const float *im, size_t n_samp,
                            uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                            wc_ofdm_frame_cb cb, void *user);

/* Convenience wrapper for MT7925/MT7927 DenseRaw14 packed words:
 *   bits  0..13 = signed 14-bit Q
 *   bits 16..29 = signed 14-bit I
 * Set invert_q != 0 if the hardware IQ is spectrally inverted (e.g. A9000 ICAP0). */
size_t wc_ofdm_process_dense14(wc_ofdm_ctx_t *ctx,
                               const uint32_t *words, size_t n_samp,
                               float mean_i, float mean_q, int invert_q,
                               uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                               wc_ofdm_frame_cb cb, void *user);

/* 2x2 MIMO L-LTF Maximal-Ratio Combining (MRC) demodulators across two RX chains.
 * Supports arbitrary sample rates (20/40/80/160/320 Msps), per-chain noise variance
 * estimation, automatic single-chain fallback (dead/no-antenna/low-SNR/CFO-divergence/DC-rail),
 * CSI-weighted soft LLR scaling, and dual-chain 2.4 GHz DSSS duplicate suppression. */
size_t wc_ofdm_process_cf32_2rx(wc_ofdm_ctx_t *ctx,
                                const float *re0, const float *im0,
                                const float *re1, const float *im1,
                                size_t n_samp,
                                uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                wc_ofdm_frame_cb cb, void *user);

/* Dual-chain DenseRaw14 wrapper. For interleaved 8 B/sample streams [Path0, Path1],
 * pass words0 = buf, words1 = buf + 1, word_stride = 2. For separate contiguous
 * buffers, pass word_stride = 1. */
size_t wc_ofdm_process_dense14_2rx(wc_ofdm_ctx_t *ctx,
                                   const uint32_t *words0, const uint32_t *words1,
                                   size_t n_samp, size_t word_stride,
                                   float mean_i0, float mean_q0,
                                   float mean_i1, float mean_q1,
                                   int invert_q,
                                   uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                   wc_ofdm_frame_cb cb, void *user);

/* Build a standard 18-byte Radiotap header + MPDU into out_buf (must hold
 * 18 + frame->mpdu_len bytes). Returns total bytes written. */
size_t wc_ofdm_build_radiotap(const wc_ofdm_frame_t *frame, uint8_t *out_buf, size_t out_cap);

/* IEEE 802.11 CRC-32 (FCS) helper exposed for tests. */
uint32_t wc_ofdm_crc32(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* WC_OFDM_DEMOD_H */
