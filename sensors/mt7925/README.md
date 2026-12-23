# MT7925 / MT7927 Wideband SDR Sensor Helpers

Linux sensor-side helpers for PCIe MediaTek MT7925 (`14c3:7925`, `160 MHz`) and MT7927 / MT6639 (`14c3:7927`, `14c3:6639`, `14c3:0738`, `160` & `320 MHz`) wideband 14-bit IQ capture and zero-reboot switching between stock Wi-Fi 7 monitor mode and SDR mode.

## Files
- `wc_mt7925_fft.c` — Zero-dependency C ARM64 1024-pt Hann-windowed FFT & `"WC"` binary mux streamer (`Type 2` FFT + `Type 3` Stats).
  - Reads 16 KiB raw 14-bit IQ snapshots via `pread()` from `/sys/kernel/debug/wc_mt7925_sdr/iq` (unpacking 1024 consecutive complex samples at `raw[k * 2]`).
  - Supports multi-snapshot max-hold per hop (`--frames N`, defaulting to `8` during multi-hop sweeps and `1` for single-channel streaming) so short RF bursts are captured in Type 2 `max[]` while `avg[]` tracks the EMA average.
  - Reports the true kernel-exposed hardware sample rate from `/sys/kernel/debug/wc_mt7925_sdr/rate_msps` (never inflating `rate_msps` to an unproven CLI `--span` label).
  - Supports fast multi-hop 2.4 / 5 / 6 GHz wideband sweeping (`--sweep 2g | 5g | 6g | 5g6g | tri` or `--hops f1,f2,...`) via direct in-kernel RF SPI (`/sys/kernel/debug/wc_mt7925_sdr/freq` with VCO PLL lock verification on `0xca4`; fallback to `--iface` / `iw` when `freq` is absent).
  - Removes per-frame IQ DC mean before FFT and linearly interpolates the 7-bin center DC/LO skirt (`509..515`) anchored on the medians of `505..508` and `516..519`.
  - Applies band-appropriate dBm estimated calibration offsets (`spec/calibration.json`; override with `--cal-db` or `--raw-db`).
- `wc_mt7925_scan.c` — Fast BSSID scan of every 2.4, 5 and 6 GHz channel from raw IQ. See "Fast BSSID scan" below.
- `wc-mt7925-mode` — Zero-reboot mode switcher (`status | sdr | wifi7`) supporting MT7925 (`20|40|80|160 MHz`) and MT7927 (`20|40|80|160|320 MHz`), reporting JSON capability status (`wideband_160mhz_sdr`, `wideband_320mhz_sdr`, `chip`, `mode`, `phy`), and the `signals` block of `spec/wc-mux.md` section 4. Reports `wideband_320mhz_sdr: true` on MT7927 (hardware-proven 320 Msps 6 GHz complex 14-bit IQ via `UNI_CMD 0x30` `bw=4`, `NFFT=2048` at 156.25 kHz RBW) and `false` on MT7925.

## Fast BSSID scan

```bash
sudo wc-mt7925-mode sdr
sudo wc-mt7925-scan              # one JSON object: timing, then each BSSID with its channel and level
sudo wc-mt7925-scan --passes 2   # twice the time, finds more of the weak networks
sudo wc-mt7925-scan --bands 2    # 2.4 GHz only; also 5, 6 or any mix
```

The output contains BSSIDs: keep it private.

| | MT7927 | MT7925 |
|---|---|---|
| Block | 160 MHz at 160 Msps | 80 MHz at 80 Msps |
| Blocks for the 87 channels of 5 and 6 GHz | 12 | 22 |
| Block for channels 1-13 of 2.4 GHz | 1, 80 MHz at 80 Msps | 1, 80 MHz at 80 Msps |
| Time, all bands | 2.0 s | 3.3 s |
| Time, 5 and 6 GHz | 1.57 s | not measured alone |

A normal passive scan of 84 of these channels took 25.5 s on the same MT7927. At -85 dBm or stronger
it found 98.6% of the networks and the fast scan 97.6%; below that the passive scan is much better
([measurement](../../evidence/mt7927-fast-bssid-scan-2026-12-22.md)). On 2.4 GHz the MT7927 finds as many networks as a passive
scan. The MT7925 finds about three quarters there and nine tenths on 5 GHz in one pass
([measurement](../../evidence/mt7925-receiver-fixes-2026-12-22.md)).

On the MT7927 enter SDR mode with the default tune. Entered on a 2.4 GHz channel it receives nothing on 5 and 6 GHz.

What it needs and what it does to the host:

- MT7927 needs a PCIe Gen3 slot. Some boards start the slot at Gen2; that is too slow.
- Three recordings of 71 MB are held in memory while it runs (`--buffers`), and freed when it exits.
- The driver switches off the receiver's own blanking, which zeroes about 1.3 us of samples at
  gain changes and packet detections, and restores it when SDR mode ends
  ([measurements](../../evidence/mt7927-receive-blanking-2026-12-22.md)).
- The driver records with interrupts and preemption off on one core, for 108 ms at a time. The tool
  uses the last core for that. A single-core host stalls for the length of each recording.
- Beacons whose checksum fails are still reported when the header is intact; `n_header_only` counts them.

Read `iq_burst` at offset 0 to record. A recording longer than the driver's ring (MT7927: 2,048 chunks
or more at `wc_burst_bw=3`; MT7925: more than 4,096 frames at `wc_burst_bw=1` or `2`) stays in buffers
of that file handle and can be mapped (`PROT_READ`, `MAP_SHARED`, offset 0) instead of read. A handle
cannot record again until its mapping is gone. Up to four handles have buffers of their own.

## Qualification and driver provenance

Experimental: automated DSP and protocol tests do not qualify RF accuracy, reconnect,
slow-link buffering or concurrent multi-radio operation. The offsets are estimates;
6 GHz has no reference calibration. Use a separate management connection. Explicitly
stop capture before switching this PCIe radio; the mode helper refuses associated
stations and other users of the common driver. SDR is never enabled at boot.

`../../gpl/mt7925-mt7927/driver-experimental.patch` contains the resident RV32I experiment and debugfs IQ
endpoint against the unified 7.3.0+ kernel source. Only normal mode (0) and resident
mode (3) are accepted; timed-out snapshots fail rather than returning stale bytes.
Build the matching common and PCIe modules together with `../../gpl/mt7925-mt7927/build-native.sh` on the
native Linux build host. The build receipt binds kernel configuration, symbols,
module ABI, exact stock inputs, patch and resulting modules. It must be rebuilt
for another kernel. This is a sensor driver patch, distributed under the kernel's
GPL-2.0 license; it includes no vendor ROM or RAM dumps.

The FFT helper advertises `WLC_MT7925_SDR_SESSION_V1` via `--protocol`, takes an
optional 32-hex `--session` token and exclusively locks its IQ file. Consumers can
stop their own token's process without killing unrelated readers.

## Build (ARM64 Linux)
```bash
make -C sensors/mt7925 CC=aarch64-linux-gnu-gcc all
make -C sensors/mt7925 test
```

## Wire Protocol (`"WC"` Binary Mux)
All integers are little-endian:
```text
Header (7 bytes): "WC" (2B) | type (u8) | payload_len (u32)
Type 2 (FFT):     ts_us (u64) | center_mhz (u16) | rate_msps (u16) | nfft (u16)
                  | max ([i16; nfft], tenths of dB) | avg ([i16; nfft], tenths of dB)
Type 3 (Stats):   16B reserved | bytes_per_sec (u32)
```

## Usage on Sensor
```bash
# Check capability and active mode (JSON)
/usr/local/bin/wc-mt7925-mode status

# Switch to 160 MHz SDR mode (optional warm-tune)
/usr/local/bin/wc-mt7925-mode sdr --freq 6775 --bw 160 --center 6825 --rate 0

# Stream 30 FPS calibrated "WC" Type 2 FFT frames on stdout (single 160 MHz channel)
/usr/local/bin/wc-mt7925-fft --mux-stdout --center 6825 --span 160 --fps 30 --duration 0

# Stream fast 10-hop 5+6 GHz (1600 MHz span) 160 MHz wideband sweeps (~5.3 sweeps/sec)
/usr/local/bin/wc-mt7925-fft --mux-stdout --sweep 5g6g --span 160 --duration 0

# Decode Bluetooth LE advertising and IEEE 802.15.4 beside the spectrum, one JSON line per packet.
# This one window holds every channel of both; --csi can be added.
/usr/local/bin/wc-mt7925-fft --ble-demod --zigbee-demod --center 2442 --span 80 --events-json events.ndjson --duration 60 > /dev/null

# Switch cleanly back to stock Wi-Fi 7 monitor mode (zero reboot)
/usr/local/bin/wc-mt7925-mode wifi7
```
