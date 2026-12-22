# WC-Mux Binary Wire Protocol & Capability Handshake Specification

**Spec version:** `2.0-draft` (backwards-compatible documentation of deployed `v1` stream + normative `v2` capability/version handshake and refusal rules).

This document is the single source of truth shared between chip-side producers (sensor helpers, AP helpers, USB SDR hosts) and consumers (PCAPAI, WLAN Commander sensor pipelines).

---

## 1. Framing (All Integers Little-Endian)

Every record on the stream (`--mux-stdout`) starts with a 7-byte header:

```text
Offset  Size  Field         Description
------  ----  ------------  --------------------------------------------
0       2     magic         ASCII "WC" (0x57, 0x43)
2       1     type          Message type ID (u8)
3       4     payload_len   Byte length of payload following this header (u32 LE)
7       N     payload       Exact payload_len bytes
```

### Size & Resynchronization Rules
- Leading non-protocol bytes before the first `"WC"` magic (e.g., SSH login banners) may be skipped only during initial stream sync.
- `MAX_PAYLOAD` for non-IQ types (`1`, `2`, `3`, `5`, `6`, `7`): `262,144` bytes (256 KiB).
- `MAX_IQ_PAYLOAD` for `TYPE_IQ` (`4`): `16,777,216` bytes (16 MiB).
- `MAX_FFT_POINTS`: `4096`.
- A declared `payload_len` exceeding the applicable limit MUST cause the consumer to stop and return a framing error rather than allocating memory.

### Normative Refusal Rule (v2)
- **Unknown message types or unsupported protocol versions MUST be refused with an explicit diagnostic error reason.** Consumers MUST NOT silently drop unknown types (`_ => None` is forbidden in v2-compliant readers).

---

## 2. Message Types

| Type ID | Name | Status | Summary |
|---:|---|---|---|
| `1` | `TYPE_FRAME` | v1 + v2 | Decoded 802.11 frame (radiotap + MPDU) |
| `2` | `TYPE_FFT` | v1 + v2 | Spectrum FFT frame (`max` + `avg` arrays in tenths of dB) |
| `3` | `TYPE_STATS` | v1 + v2 | Link throughput statistics |
| `4` | `TYPE_IQ` | v1 + v2 | Raw complex IQ sample chunk with 24-byte LE header |
| `5` | `TYPE_HELLO` | v2 | Versioned capability & session handshake (UTF-8 JSON payload) |
| `6` | `TYPE_HOP_META` | v2 | Structured per-hop metadata (timestamps, usable span, gain state, calibration provenance) |
| `7` | `TYPE_EVENT` | v2 | Live sideband NDJSON event (single UTF-8 JSON object: BLE, Zigbee/802.15.4, or Wi-Fi CSI) |

Any other `type` value MUST be refused with an error naming the unexpected `type` byte.

---

## 3. Payload Layouts

### Type 1 — `TYPE_FRAME` (Decoded 802.11 Frame)
```text
Offset  Size  Field       Type
------  ----  ----------  --------
0       8     ts_us       u64 LE (monotonic or sensor-clock microseconds)
8       2     freq_mhz    u16 LE (channel center frequency in MHz)
10      N     frame       Radiotap header followed by raw 802.11 MPDU
```
*Note on decoding placement:* Host analysis (PCAPAI) is the authoritative IQ decoder. On-device decoded Type 1 frames are an optimization (e.g., for bandwidth-constrained links or W1700K 320 Msps APs) and MUST be verified against PCAPAI on shared reference IQ captures.

### Type 2 — `TYPE_FFT` (Spectrum FFT)
```text
Offset      Size        Field        Type
----------  ----------  -----------  -----------------------------------------------
0           8           ts_us        u64 LE
8           2           center_mhz   u16 LE
10          2           rate_msps    u16 LE (true hardware sample rate in Msps)
12          2           nfft         u16 LE (1..=4096; typically 1024 or 2048)
14          2 * nfft    max_db_x10   [i16 LE; nfft] (tenths of dB; max-hold over dwell)
14+2*nfft   2 * nfft    avg_db_x10   [i16 LE; nfft] (tenths of dB; EMA average)
```
- `payload_len` MUST equal `14 + 4 * nfft`.
- **Level units:** In v1, Type 2 carries no unit bit on the wire; consumers MUST treat levels as **uncalibrated dBFS** unless explicitly paired with a measured calibration entry (see `spec/calibration.json`) or v2 `TYPE_HELLO` / `TYPE_HOP_META` declaring `LEVELS_DBM_CAL`.

### Type 3 — `TYPE_STATS` (Link Stats)
```text
Offset  Size  Field          Type
------  ----  -------------  ------------------------------
0       16    reserved       [u8; 16] (zeroed in v1/v2)
16      4     bytes_per_sec  u32 LE
```
`payload_len` MUST be `>= 20`.

### Type 4 — `TYPE_IQ` (Raw IQ Chunk)
24-byte little-endian header followed immediately by `sample_bytes`:
```text
Offset  Size  Field                 Type
------  ----  --------------------  ---------------------------------------------
0       8     ts_us                 u64 LE (monotonic timestamp of first sample)
8       2     center_mhz            u16 LE
10      2     rate_msps             u16 LE (true hardware sample rate in Msps)
12      4     seq                   u32 LE (monotonic chunk sequence number)
16      1     format                u8 (IqFormat enum below)
17      1     flags                 u8 (IqFlags bitmask below)
18      2     cal_offset_tenths_db  i16 LE (0 unless LEVELS_DBM_CAL is set)
20      4     sample_count          u32 LE (number of complex I/Q samples)
24      M     sample_bytes          Packed sample payload
```

#### `IqFormat` (`format` byte)
| Value | Name | Packing | Full-Scale LSB | Byte Length for `N` samples |
|---:|---|---|---:|---|
| `1` | `Sc16` | Interleaved signed 16-bit LE `(I, Q)` | `32768.0` | `N * 4` |
| `2` | `Pack28` | Packed 14-bit signed IQ: 8 samples per 7 u32 LE; `Q` in `[13:0]`, `I` in `[27:14]` | `8192.0` | `ceil(N / 8) * 28` |
| `3` | `DenseRaw14` | Unpacked 14-bit signed IQ in u32 LE; `Q` in `[13:0]`, `I` in `[29:16]` | `8192.0` | `N * 4` |
| `4` | `Sc8` | Interleaved signed 8-bit `(I, Q)` | `128.0` | `N * 2` |

Any other `format` value MUST be refused. `payload_len` MUST equal `24 + expected_byte_len(format, sample_count)`.

#### `IqFlags` (`flags` bitmask)
| Bit | Mask | Name | Meaning |
|---:|---:|---|---|
| 0 | `0x01` | `HOP_START` | First chunk after a frequency hop or stream reset; flushes decoder overlap buffers |
| 1 | `0x02` | `SQUELCHED_BURST` | Emitted by a squelched burst detector rather than a continuous stream |
| 2 | `0x04` | `LEVELS_DBM_CAL` | `cal_offset_tenths_db` is a **measured** calibration offset with provenance (never an arbitrary fixed fudge like `-15 dB`) |

Reserved flag bits (`0xF8`) MUST be `0` in v1/v2; consumers SHOULD refuse unknown non-zero flag bits in strict v2 mode.

---

### Type 5 — `TYPE_HELLO` (v2 Capability & Version Handshake)
Sent once as the first record of a v2 stream. Payload is compact UTF-8 JSON:

```json
{
  "protocol": "wc-mux",
  "version": 2,
  "session_token": "WLC_MT7925_SDR_SESSION_V1",
  "chip_id": "0x7925",
  "capability_id": "mt7925u-usb2-gated",
  "transport": "usb2-high-speed",
  "firmware_sha256": "2544e0d6bf820a6dea4adb4db2e98a9a7c539460ceec4fa45519a0f53b8ab6ad",
  "supported_rates_msps": [20, 40, 80, 160],
  "usable_span_mhz": 40,
  "supported_iq_formats": [2, 3],
  "bands_ghz": ["2.4", "5", "6"],
  "gain_control": "fixed_table_or_lpf_override",
  "calibration_status": "uncalibrated"
}
```
- If `protocol != "wc-mux"` or `version` is not supported by the consumer, the consumer MUST terminate the session and report the exact mismatch.

### Type 6 — `TYPE_HOP_META` (v2 Per-Hop Metadata & Gain State)
Optional per-hop structured metadata record emitted immediately before a dwell's Type 2/4 records. Payload is compact UTF-8 JSON:

```json
{
  "hop_seq": 42,
  "hop_ts_us": 1234567890,
  "sample_ts_us": 1234568100,
  "center_mhz": 5180,
  "sample_rate_msps": 40,
  "usable_span_mhz": 40,
  "dc_notch_bins": 7,
  "nfft": 1024,
  "gain": {
    "agc_enabled": false,
    "held": true,
    "lna_idx": 1,
    "lpf_idx": 4,
    "digital_gain": 0,
    "restore_mismatch": 0
  },
  "level_unit": "dbfs",
  "calibration_id": null
}
```
- On adapters whose signal strength is only valid while gain is held (e.g., A9000 / MT7925U), consumers MUST check `gain.held` before trusting per-hop RSSI comparisons.
- `level_unit` MUST be `"dbfs"` unless `calibration_id` references a measured entry in `spec/calibration.json` (in which case `"dbm_cal"` is permitted).

### Type 7 — `TYPE_EVENT` (Live Sideband NDJSON Event)
Emitted on `--mux-stdout` during active sideband sessions (`--csi`, `--ble-demod`, `--zigbee-demod`). Payload is a single compact UTF-8 JSON object matching the `--events-json` NDJSON schema (`"kind"` in `{"ble", "zigbee", "csi", "coverage"}`), with `payload_len <= 262,144` and **no trailing newline**:

```json
{"kind":"ble","ts_us":123456,"ch":37,"mhz":2402,"pdu":0,"addr":"02:11:22:33:44:55","random":true,"rssi_dbm":-62,"name":"Beacon","mfg_id":76}
```
- A name from the air is made valid UTF-8: a byte that is not becomes U+FFFD.
- `zigbee` events carry `"secured"`: the Security Enabled bit of the frame control field.
- Only packets whose CRC or FCS passed are sent.

About every 5 s, at the end of a pass over the windows, one record says how much of the time each running decoder really listened:

```json
{"kind":"coverage","ts_us":123456,"items":[{"kind":"ble_adv","listen_percent":11},{"kind":"ieee802154","listen_percent":11}]}
```
- `listen_percent` is measured since the last such record: whole percent, at least 1, for the least-heard channel that any window reaches. Item kinds are those of the `signals` block in section 4.
- Capturing and decoding take turns, so this is well below what the list of windows suggests. Consumers MUST show this figure and not work one out from the windows.
- Consumers skip kinds they do not know.
- Empty payloads, non-JSON-object payloads, or payloads containing `\r` / `\n` MUST be refused.

---

## 4. Session Protocol Tokens & Mode-Switch JSON Contract

### `--protocol` Identifiers
Helpers advertise their session token via `--protocol`:
- `WLC_MT7925_SDR_SESSION_V1` — PCIe MT7925 / MT7927 (`wc-mt7925-fft`)
- `WLC_MT7996_SDR_SESSION_V1` — AP MT7996 / W1700K (`wc-mt7996-fft`)

### Mode-Switch Status JSON (`wc-mt7925-mode status`, `wc-mt7996-mode status`)
Mode helpers output a single JSON object describing active radio mode and hardware capability so sensor/AP packaging and remote consumers never hard-code chip assumptions:
```json
{
  "chip": "mt7925",
  "mode": "wifi7",
  "phy": "phy0",
  "wideband_160mhz_sdr": true,
  "wideband_320mhz_sdr": false
}
```
A helper that can decode more than Wi-Fi from the samples adds a `signals` block (shortened here):
```json
{
  "signals": {"version": 1, "items": [
    {"kind": "ble_adv", "channels": [37, 38, 39], "with": ["spectrum", "ieee802154", "csi"],
     "level": "estimated", "listen_percent": 2, "weakest_dbm": -77}
  ]}
}
```
- Kinds: `spectrum`, `wifi_iq`, `ble_adv`, `ieee802154`, `csi`. A kind that is not listed is not supported. Consumers skip kinds they do not know.
- `with`: functions that can run in the same session.
- `level`: `calibrated`, `estimated` or `relative`.
- `listen_percent` and `weakest_dbm` are measurements recorded under `evidence/`, taken with every decoder on. They are left out when not measured. While a session runs, its `coverage` events (type 7) carry the actual share.
- `weakest_dbm`: the weakest level at which about half the packets still decode. Weaker ones are mostly missed.

SDR mode is **never enabled at boot**; switching modes requires explicit operator/consumer action and refuses associated stations or active capture users.
