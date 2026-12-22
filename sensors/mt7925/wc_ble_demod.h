/* SPDX-License-Identifier: MIT
 *
 * Bluetooth LE 1M advertising channel demodulator for wideband 2.4 GHz IQ captures.
 * Derived in part from apps/radio-detector/src/ble.rs in
 * https://github.com/flipperdevices/flipctl-apps, commit
 * 1952acf9adc9552595fc0fc257f579946d02c83f ("apps: Add Radio Detector", by Yury MonZon).
 * This is not a clean-room implementation.
 *
 * From that file: the decoder for one channel at 5 Msps. That is the 17-tap channel
 * filter's place in the chain, the phase step read as frequency, the five-sample sum per
 * bit on five symbol phases, the search for the advertising access address, the slicing
 * level midway between the address's ones and zeros, dewhitening, the CRC check, and the
 * reading of the advertiser's address, name and company. It was rewritten from Rust to C.
 *
 * Written for this kit: tuning and decimation from 20/40/80/160 Msps, the Kaiser filters,
 * work on whole buffers, one tolerated bit error in the access address, removal of repeat
 * detections, TX power and manufacturer bytes, and the C interface.
 *
 * The upstream file has no notice of its own. The LICENSE of its repository reads:
 *
 * MIT License
 *
 * Copyright (c) 2026 Flipper Devices
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#ifndef WC_BLE_DEMOD_H
#define WC_BLE_DEMOD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WC_BLE_MAX_PDU        257u  /* 2-byte header + up to 255-byte payload */
#define WC_BLE_ADV_AA         0x8E89BED6u

/* Advertising channel PDU types (Bluetooth Core Vol 6 Part B §2.3) */
#define WC_BLE_PDU_ADV_IND         0u
#define WC_BLE_PDU_ADV_DIRECT_IND  1u
#define WC_BLE_PDU_ADV_NONCONN_IND 2u
#define WC_BLE_PDU_SCAN_REQ        3u
#define WC_BLE_PDU_SCAN_RSP        4u
#define WC_BLE_PDU_CONNECT_IND     5u
#define WC_BLE_PDU_ADV_SCAN_IND    6u

typedef struct {
    uint64_t ts_us;          /* Estimated packet start timestamp (us) */
    uint16_t channel_mhz;    /* BLE advertising center frequency (2402, 2426, 2480) */
    uint8_t  channel;        /* BLE advertising channel index (37, 38, 39) */
    uint8_t  pdu_type;       /* 4-bit advertising PDU type (0..6) */
    uint8_t  tx_add;         /* TxAdd bit: 0 = public address, 1 = random address */
    uint8_t  rx_add;         /* RxAdd bit */
    uint8_t  payload_len;    /* PDU payload length in bytes (excluding 2B header & 3B CRC) */
    uint8_t  adva[6];        /* 6-byte AdvA stored MSB-first for standard display (adva[0]:...:adva[5]) */
    uint8_t  has_adva;       /* Non-zero if adva was extracted for this PDU type */
    uint8_t  has_name;       /* Non-zero if Local Name (0x08/0x09) AD structure found */
    uint8_t  name_complete;  /* Non-zero if Complete Local Name (0x09), 0 if Shortened (0x08) */
    char     name[32];       /* NUL-terminated Local Name (truncated to 31 chars if longer) */
    uint8_t  has_company_id; /* Non-zero if Manufacturer Specific Data (0xFF) found */
    uint16_t company_id;     /* 16-bit little-endian Company ID from AD type 0xFF */
    uint8_t  mfg_len;        /* Manufacturer payload bytes following company_id (<= 32) */
    uint8_t  mfg_data[32];   /* Manufacturer payload bytes following company_id */
    uint8_t  has_tx_power;   /* Non-zero if TX Power Level (0x0A) AD structure found */
    int8_t   tx_power_dbm;   /* Signed TX power level (dBm) from AD type 0x0A */
    float    pwr_dbfs;       /* Measured in-channel packet power (dBFS) */
    int8_t   rssi_dbm;       /* Calibrated RSSI: clamp(round(pwr_dbfs + cal_db), -128, 127) */
    uint16_t pdu_len;        /* Total dewhitened PDU bytes (2 + payload_len), excluding CRC */
    uint8_t  pdu[WC_BLE_MAX_PDU]; /* Dewhitened PDU bytes (2-byte header + payload) */
} wc_ble_pkt_t;

typedef void (*wc_ble_pkt_cb)(const wc_ble_pkt_t *pkt, void *user);

typedef struct wc_ble_ctx wc_ble_ctx_t;

/* Create a reusable BLE 1M advertising demodulator context for rate_msps in
 * {20, 40, 80, 160}. Returns NULL on unsupported rate or OOM. */
wc_ble_ctx_t *wc_ble_create(uint32_t rate_msps);
void wc_ble_destroy(wc_ble_ctx_t *ctx);

/* Demodulate a wideband float I/Q buffer (length n_samp at ctx->rate_msps)
 * across BLE advertising channels 37 (2402 MHz), 38 (2426 MHz), and 39 (2480 MHz)
 * that fall within the captured span around center_mhz.
 * cal_db is the power calibration offset in dB (rssi_dbm = pwr_dbfs + cal_db).
 * Returns the number of 24-bit CRC verified BLE packets emitted via cb. */
size_t wc_ble_process_cf32(wc_ble_ctx_t *ctx,
                           const float *re, const float *im, size_t n_samp,
                           uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                           wc_ble_pkt_cb cb, void *user);

/* Convenience wrapper for MT7925/MT7927 DenseRaw14 packed words:
 *   bits  0..13 = signed 14-bit Q
 *   bits 16..29 = signed 14-bit I
 * Set invert_q != 0 if the hardware IQ is spectrally inverted. */
size_t wc_ble_process_dense14(wc_ble_ctx_t *ctx,
                              const uint32_t *words, size_t n_samp,
                              float mean_i, float mean_q, int invert_q,
                              uint64_t start_ts_us, uint16_t center_mhz, float cal_db,
                              wc_ble_pkt_cb cb, void *user);

/* Compute the 24-bit BLE advertising CRC (x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1,
 * preset 0x555555, LSB-first PDU input). Returns the 24-bit LFSR state (position 23
 * in bit 23 down to position 0 in bit 0). On air, positions 23..0 are transmitted MSB-first. */
uint32_t wc_ble_crc24(const uint8_t *data, size_t len);

/* Apply or remove BLE 7-bit LFSR data whitening (x^7 + x^4 + 1, seeded with 0x40 | channel). */
void wc_ble_whiten(uint8_t *data, size_t len, uint8_t channel);

#ifdef __cplusplus
}
#endif

#endif /* WC_BLE_DEMOD_H */
