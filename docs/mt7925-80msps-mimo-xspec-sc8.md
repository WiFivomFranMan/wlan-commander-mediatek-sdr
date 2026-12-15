# MT7925E 80 Msps Continuous IQ, MT7927 Band 0 Fix, 2×2 MIMO MRC, Cross-Spectrum & Sc8 BFP

**Date:** 2026-12-15  
**Scope:** `gpl/mt7925-mt7927/` (`driver-experimental.patch`, `rv32/mt7925_pse_pump.S`) and `sensors/mt7925/` (`wc_ofdm_demod.{h,c}`, `wc_mt7925_fft.c`, `wc-mt7925-mode`, `test_ofdm_demod.c`).

---

## 1. MT7925E PCIe Gen2 x1 Hardware Envelope & 80 Msps Continuous Mode

- **Measured PCIe Gen2 x1 + WFDMA0 RX0 sustained ceiling:** `~416–418 MB/s` across 512–4096-chunk continuous transfers (zero overruns).
- **DFE clock divider (`0x830ad448` bits `[17:16]`):** Power-of-two shift divider (`320 >> val` Msps -> `160`, `80`, `40`, `20` Msps); bits `[7:0]` select the live tap (`0x14`/`0x18`). Intermediate fractional rates do not exist in DFE hardware.
- **Single-chain linear 4 B/sample capture (`wc_burst_mimo=0`, `bw >= 1`):**
  - Programs `d440=0x10`, `d464=0x10`, `d468=0`, `CR10=0x08000000`, `CR12=0xa8027fff` so each 14-bit I/Q sample occupies one `u32` word (50% DMA reduction vs 8 B/sample 2-chain packing).
  - **`bw=1` (`40 Msps`, `d448=0x00130014`):** `160 MB/s` continuous, `bad=0`.
  - **`bw=2` (`80 Msps`, `d448=0x00120014`):** **`320 MB/s` continuous gapless IQ**, `~97 MB/s` margin below the PCIe Gen2 x1 ceiling, `reaped=3908/3908`, `bad=0`.
  - **`bw=3` (`160 Msps`, `d448=0x00110014`):** `640 MB/s` exceeds Gen2 x1 continuously, so `wc25_capture_burst()` uses 256 KiB linear oneshot (`CR9=0x403`) capped at `<= 60` frames (`240 KiB` / `384 µs` micro-bursts), `bad=0`.
- **2-chain MIMO (`wc_burst_mimo=1`, `d440=0x11`):**
  - Interleaved `[Path0_u32, Path1_u32]` (`8 B/sample`) fits PCIe Gen2 x1 at **`20 Msps` (`160 MB/s`)** and **`40 Msps` (`320 MB/s`)** with `reaped=1564/1564`, `bad=0`.
- **DMA & PSE pacing hardening:**
  - Expanded `WC25_DMA_RING_CNT` from `128` to `512` descriptors (`2 MiB`), raised `mt7925_pse_pump.S` max lead `s5` from `32` to `56` slots (`224 KiB` of `256 KiB` PSE SRAM), and re-initialized PSE before every burst so `pid_slot` always starts aligned with ICAP0 `HEAD`.
  - Fixed DLM mailbox race in `wc25_capture_burst()`: `wc_sdr_mmio_wr()` uses `cmd == 2` on the same DLM mailbox (`0x02212800`), so ICAP0 `CR9` trigger must execute *before* staging `cmd == 3` (`wc25_rv32_pump`) mailbox arguments.
- **2.4 GHz channelization insight:** Live A/B benchmarks on both MT7925E and MT7927 confirmed that `20 Msps` (`2412, 2437, 2462` MHz) yields **3–5.6× more decoded frames/s** on 2.4 GHz than `40` or `80 Msps` (e.g., `192` vs `43–69` frames on MT7925E; `292` vs `52–77` frames on MT7927), whereas `5 GHz` and `6 GHz` benefit directly from `80 Msps` (`442` frames 5 GHz, `1,246` frames 6 GHz on MT7925E).

## 2. MT7927 (`14c3:7927`) Band 0 (`2.4 GHz`) Fix & STR Findings

- **Root cause fixed in `wc27_capture_burst()`:** On Band 0 (`wc27_last_band == 2`), `UNI_CMD 0x30` populates only words `w0..w1` of each 16-byte DMA line (`w2 = w3 = 0`) and runs at 2× Band 1's `uni_bw` clock (`uni_bw=0` -> `~40 Msps`, `uni_bw=1` -> `~80 Msps`). Disallowing `linear_4b` on Band 0 and matching `decim2`/`uni_bw` restored live 2.4 GHz IQ demodulation (`292 frames / 6.05s`, previously `0`).
- **Dual-band STR finding:** RF `Port 0` (`2.4 GHz`) and `Port 2` (`5/6 GHz`) maintain simultaneous independent PLL locks (`0xca4`) for zero-dead-time dual-band tuning, while `UNI_CMD 0x30` shares one UMAC sample stream and `5/6 GHz` share `Port 2`.

## 3. 2×2 MIMO MRC Demodulator, Cross-Spectrum Welch FFT & `Sc8` BFP

- **`wc_ofdm_demod` (`wc_ofdm_process_cf32_2rx` / `wc_ofdm_process_dense14_2rx`):**
  - Lockstep 2-chain polyphase channelizer (`pfb_channelize_2rx`) and per-chain L-LTF noise variance estimation $\hat{\sigma}_{f,c}^2$ (L-LTF1 vs L-LTF2, DC bin excluded) driving per-subcarrier noise-weighted Maximum Ratio Combining (MRC), post-MRC pilot CPE+SFO tracking, and CSI-weighted soft Viterbi metrics.
  - Automatic single-chain fallback protects against disconnected antennas, ADC DC-rail saturation, low SNR (`< 0.5`), or excessive inter-chain CFO divergence.
  - Unit suite passes complementary deep-notch (`0%/0% -> 100%`), +3 dB AWGN threshold (`25%/5% -> 100%` over 20 seeds), dead/rail fallbacks (`5/5`), and dual-chain 2.4 GHz DSSS duplicate suppression.
- **Welch Cross-Spectrum (`--xspec`):** Averages conjugated cross-spectral power $\Re\{X_0[k] X_1^*[k]\}$ across half-overlapping Hann windows when antenna powers match within `15 dB` (uncorrelated per-chain thermal/ADC noise averages toward zero while correlated RF signals add coherently).
- **`Sc8` Block Floating-Point (`--iq-fmt sc8`):** Packs normalized 14-bit I/Q into `2 B/sample` signed 8-bit pairs with per-chunk exponent carried in `WC_TYPE_IQ.cal_offset_tenths_db`. Measured live over `--mux-stdout`: **`13,669 KB/s`** (`2.036 B/sample`) vs **`24,977 KB/s`** (`4.045 B/sample`) for `raw14` (**49.7% wire bandwidth reduction**).
