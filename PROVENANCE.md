# Provenance & Licensing

This repository was created as a clean, privacy-audited fresh import (no copied lab git history) so that PCAPAI and WLAN Commander sensor/AP builds share a single source of truth for MediaTek SDR chip-side code.

## Component Provenance

| Path | Origin | License | Notes |
|---|---|---|---|
| `firmware/a9000/{sdr_fw.c,entry.S,link.ld,build_firmware.py,a9000_fw_image.h}` | Clean-room first-party MIT RV32I receiver for MT7925U (originally developed 2026-11-29; synced through USB 2 gated scan + 40 Msps single-chain 4 B/sample commit `e1f8dae26`) | MIT | Deterministically rebuilt from source via `build_firmware.py --check`. Host helper `a9000_sdr_host.c` remains in PCAPAI; shared constants pinned by `spec/a9000-mailbox-contract.json`. |
| `firmware/firmware-manifest.json` | Stock MediaTek firmware SHA-256 pins from `linux-firmware` commit `e981caea6ed33c48d25b7dbf473327dbd01df163` | Data / `LICENCE.mediatek` at fetch time | Unmodified stock firmware only; never committed. Bluetooth blobs (`BT_RAM_CODE_*`) explicitly excluded. |
| `third_party/birriasdr/` | Upstream [BirriaSDR](https://github.com/luigifcruz/BirriaSDR) (`3b227724`) + `flipperdevices/BirriaSDR` (`flipper-devel` through `b94fed5`, including `7763861`, `189e93f`, `5e69edf`, `34b6ed3`, `653e01a`, `a70ef0d`, `b94fed5`) + sensor 6 GHz (`7125 MHz`) tweaks (`da51437`) | MIT + BSD-3-Clause-Clear (`usb.c`, `mt7921_boot.c`) | Original `NOTICE`, `LICENSE`, `LICENSES/BSD-3-Clause-Clear.txt`, and `firmware/iq_stream.S` (1664 B, 128 B headers, TX FIFO 1 threshold=2) retained. Adds LPF `0..13` gain (`59 dB` 2.4G / `53 dB` 5G), channel-filtered mode `0x14` + 2-chain capture, 1.25 MHz offset + 27-tap halfband, 128 KiB USB aggregates, and `usbfs_memory_mb` depth clamping. |
| `sensors/mt7925/{wc_mt7925_fft.c,wc_ofdm_demod.{c,h},test_ofdm_demod.c,wc-mt7925-mode}` | Sensor repository `tools/mt7925-sdr/` (commit `8f47280`) | MIT | PCIe MT7925/MT7927 userspace FFT/IQ mux streamer, on-device Clause 17 OFDM demodulator, and mode helper. |
| `sensors/mt7925/{wc_mt7925_scan.c,wc_downconvert.h}` | Written for this kit (2026-12-22) | MIT | Fast BSSID scan from raw IQ, and the tuning and decimation filter shared by the Bluetooth and 802.15.4 decoders. |
| `sensors/mt7925/wc_ble_demod.{c,h}` | Derived in part from `apps/radio-detector/src/ble.rs` in [flipperdevices/flipctl-apps](https://github.com/flipperdevices/flipctl-apps) (`1952acf`) | MIT, `Copyright (c) 2026 Flipper Devices`; notice kept in both files | The decoder for one channel at 5 Msps follows that file, rewritten from Rust to C. Tuning, decimation from 20 to 160 Msps, repeat removal and the C interface were written for this kit. Not clean-room. |
| `sensors/mt7921/{wideband_live_rx.c,wideband_ofdm_core.h,wideband_ofdm_rx.c,test_mt7921_rf_upgrade.c,CMakeLists.txt}` | Sensor repository `tools/mt7921-sdr/` (commit `da51437`) + MT7921AU RF upgrade integration | MIT | USB MT7921 wideband live receiver (`--lpf`, `--channel-filter`, `--channels`), offline OFDM selftest, and RF upgrade unit tests, linked against `third_party/birriasdr/`. |
| `sensors/w1700k/{wc_mt7996_fft.c,wc-mt7996-mode}` | Sensor repository `tools/mt7925-sdr/wc_mt7996_fft.c` & `packaging/aps/w1700k/wc-mt7996-mode` (commit `a901c15`) | MIT | Userspace MT7996 FFT/mux streamer and AP mode switcher. Includes `gpl/w1700k/w1700k_sdr.h` solely as the Linux ioctl UAPI header (`GPL-2.0 WITH Linux-syscall-note`). |
| `gpl/mt7925-mt7927/{driver-experimental.patch,build-native.sh,rv32/}` | Sensor repository `tools/mt7925-sdr/` + deterministic RV32I `.S` sources (`rv32/{mt7925_sdr_stub.S,mt7925_pse_pump.S,link.ld,build_rv32.py}`) | GPL-2.0 | Linux kernel `mt76` PCIe experimental SDR patch, native module build script, and deterministic RV32I assembly sources verified byte-for-byte against `wc_nonce_text[]`, `wc25_rv32_pump[]`, and the cmd2->pump branch hook via `build_rv32.py --check`. Isolated under `gpl/`. The receive-blanking registers follow public findings on related chips (flipperdevices/BirriaSDR, snokvist/mt-wifi-sdr, h0m3us3r/w1700k-sdr); no code was taken, see `evidence/mt7927-receive-blanking-2026-12-22.md`. |
| `gpl/w1700k/{w1700k_sdr.h,mt7996-sdr-npu-teardown.patch}` | Sensor repository commit `a901c15` | `GPL-2.0 WITH Linux-syscall-note` (`w1700k_sdr.h`), `GPL-2.0` (patch) | Linux UAPI header for `/dev/w1700k-sdr` and `mt7996e` puncturing / `npu_enable` module parameter patch. |

## Explicitly Excluded

- **PCAPAI proprietary code**: no `pcapai-core`, EPANAI, Rust IQ decoder, desktop UI, or `a9000_sdr_host.c`.
- **Nexmon / `raw80` MT7961 binary patch**: excluded until upstream GPL-3.0 patch source questions are resolved.
- **Prebuilt `.ko` modules and binaries**: excluded; sensor/AP images build from source against their target kernel.
- **External `w1700k_sdr.ko` and custom `w1700k_*.bin` firmware images**: excluded until upstream source and license are verified.
- **Unreviewed experimental branches** (e.g. `gemini-sdr-spectrum`): excluded.

## Audit & Follow-Up Status

1. **RV32I source for `gpl/mt7925-mt7927/driver-experimental.patch` — RESOLVED**: checked-in GPL-2.0 RV32I assembly sources (`gpl/mt7925-mt7927/rv32/{mt7925_sdr_stub.S,mt7925_pse_pump.S,link.ld}`) and deterministic builder (`build_rv32.py --check`, wired into `tests/test_contracts.py`) verify exact byte-for-byte reproduction of both `wc_nonce_text[]` (1184 B, including PDA LFSR trailer), `wc25_rv32_pump[]` (59 words / 236 B), and the `0x22639063U` runtime branch hook. Verbatim `GPL-2.0-only` and `Linux-syscall-note` texts are included under `gpl/LICENSE` and `LICENSES/`.
2. **Full clean-room & privacy audit — RESOLVED**: `scripts/privacy-scan.py` (0 findings) and `tests/test_contracts.py` (5/5 pass) verified across the full tree.
3. **Post-1.0.39 follow-up — Unify BirriaSDR extensions**: fold PCAPAI's finite-epoch re-arm and final-DMA drain observer into `third_party/birriasdr/` so PCAPAI and sensors pin one canonical copy.
4. **Post-1.0.39 follow-up — Host Rust IQ parity**: synthetic 802.11a/g beacon IQ cross-decoder check (`tests/test_cross_decoder.c`) verifies parity between `sensors/mt7925/wc_ofdm_demod` and `sensors/mt7921/wideband_ofdm_rx`; add the matching parity check against PCAPAI's host Rust IQ decoder when PCAPAI pins this repo.
