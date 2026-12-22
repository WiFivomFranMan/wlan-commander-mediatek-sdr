/* SPDX-License-Identifier: MIT
 * Clean-room IEEE 802.15.4-2015 Clause 12 (2.4 GHz O-QPSK DSSS) demodulator
 * for wideband (20/40/80/160 Msps) 2.4 GHz IQ captures.
 */
#ifndef WC_ZIGBEE_DEMOD_H
#define WC_ZIGBEE_DEMOD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WC_ZIGBEE_MAX_MPDU   127u  /* Max IEEE 802.15.4 PSDU/MPDU length including 2B FCS */
#define WC_ZIGBEE_MIN_MPDU   5u    /* Minimum valid MPDU (e.g. 5-byte Imm-Ack) */
#define WC_ZIGBEE_CH_MIN     11u
#define WC_ZIGBEE_CH_MAX     26u
#define WC_ZIGBEE_SFD        0xA7u

/* IEEE 802.15.4 MAC Frame Control frame types (Clause 7.2.1.1) */
#define WC_ZIGBEE_FTYPE_BEACON   0u
#define WC_ZIGBEE_FTYPE_DATA     1u
#define WC_ZIGBEE_FTYPE_ACK      2u
#define WC_ZIGBEE_FTYPE_CMD      3u

/* IEEE 802.15.4 MAC Addressing Modes (Clause 7.2.1.6 / 7.2.1.8) */
#define WC_ZIGBEE_ADDR_NONE      0u
#define WC_ZIGBEE_ADDR_SHORT     2u
#define WC_ZIGBEE_ADDR_EXT       3u

typedef struct {
    uint64_t ts_us;          /* Estimated packet start timestamp (us) */
    uint16_t channel_mhz;    /* IEEE 802.15.4 center frequency (2405..2480 MHz) */
    uint8_t  channel;        /* IEEE 802.15.4 channel index (11..26) */
    uint8_t  frame_type;     /* MAC FCF frame type (0=Beacon, 1=Data, 2=Ack, 3=Cmd, ...) */
    uint8_t  secured;        /* Non-zero if the FCF Security Enabled bit is set */
    uint8_t  seq_num;        /* MAC Sequence Number (0 if suppressed) */
    uint8_t  has_seq;        /* Non-zero if sequence number field is present */
    uint8_t  has_dst_pan;    /* Non-zero if Destination PAN ID is present */
    uint16_t dst_pan_id;     /* Destination PAN ID (16-bit LE in OTA MPDU) */
    uint8_t  dst_addr_mode;  /* 0=None, 2=16-bit short, 3=64-bit extended */
    uint8_t  dst_addr[8];    /* Destination address MSB-first (2B short or 8B extended) */
    uint8_t  has_src_pan;    /* Non-zero if Source PAN ID is present */
    uint16_t src_pan_id;     /* Source PAN ID (16-bit LE in OTA MPDU) */
    uint8_t  src_addr_mode;  /* 0=None, 2=16-bit short, 3=64-bit extended */
    uint8_t  src_addr[8];    /* Source address MSB-first (2B short or 8B extended) */
    float    pwr_dbfs;       /* Measured in-channel packet power (dBFS) */
    int8_t   rssi_dbm;       /* Calibrated RSSI: clamp(round(pwr_dbfs + cal_db), -128, 127) */
    uint8_t  mpdu_len;       /* Total MPDU bytes (5..127), including 2-byte FCS */
    uint8_t  mpdu[WC_ZIGBEE_MAX_MPDU]; /* Verified MPDU bytes including 2-byte FCS */
} wc_zigbee_pkt_t;

typedef void (*wc_zigbee_pkt_cb)(const wc_zigbee_pkt_t *pkt, void *user);

typedef struct wc_zigbee_ctx wc_zigbee_ctx_t;

/* Create a reusable IEEE 802.15.4 2.4 GHz O-QPSK demodulator context for
 * rate_msps in {20, 40, 80, 160}. Returns NULL on unsupported rate or OOM. */
wc_zigbee_ctx_t *wc_zigbee_create(uint32_t rate_msps);
void wc_zigbee_destroy(wc_zigbee_ctx_t *ctx);

/* Demodulate a wideband float I/Q buffer (length n_samp at ctx->rate_msps)
 * across IEEE 802.15.4 channels 11..26 (2405 + 5*(ch-11) MHz) falling within
 * |f_ch - center_mhz| <= rate_msps / 2.0 - 1.5.
 * cal_db is the power calibration offset in dB (rssi_dbm = pwr_dbfs + cal_db).
 * Returns the number of ITU-T CRC-16 verified packets emitted via cb. */
size_t wc_zigbee_process_cf32(wc_zigbee_ctx_t *ctx,
                              const float *re, const float *im, size_t n_samp,
                              uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                              wc_zigbee_pkt_cb cb, void *user);

/* Convenience wrapper for MT7925/MT7927 DenseRaw14 packed words:
 *   bits  0..13 = signed 14-bit Q
 *   bits 16..29 = signed 14-bit I
 * Set invert_q != 0 if the hardware IQ is spectrally inverted. */
size_t wc_zigbee_process_dense14(wc_zigbee_ctx_t *ctx,
                                 const uint32_t *words, size_t n_samp,
                                 float mean_i, float mean_q, int invert_q,
                                 uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                                 wc_zigbee_pkt_cb cb, void *user);

/* Compute the IEEE 802.15.4 Clause 7.2.10 ITU-T CRC-16-CCITT
 * (x^16 + x^12 + x^5 + 1, bit-reflected poly 0x8408, init 0x0000, LSB-first).
 * Including the 2-byte little-endian FCS yields 0x0000. */
uint16_t wc_zigbee_crc16(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* WC_ZIGBEE_DEMOD_H */
