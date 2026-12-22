# MT7927 PCIe Gain-Hold Probe & Sticky RF 0x100 LPF Evidence (2026-12-18)

**Device:** PCIe MT7927 (`14c3:7927`) on ARM64 Linux (`7.3.0+`)
**Firmware:** Stock WM RAM (`WIFI_RAM_CODE_MT6639_2_1.bin`, build `____000000`, timestamp `20260414134255`)
**Taint:** `/proc/sys/kernel/tainted` remained `5120` before, during, and after all SDR probes and restoration to `wifi7` mode.

> **Corrected 2026-12-22:** two registers this probe did not try, `0x83000124[27:24]` and
> `0x83100124[27:24]`, do stop the gain updates, at whatever gain is current. See
> [mt7927-receive-blanking-2026-12-22.md](mt7927-receive-blanking-2026-12-22.md).

## 1. Summary

1. **Full PHY/RF gain-hold via direct MMIO or `RF` register writes is NOT viable under stock WM firmware.** Stock WM firmware (`WIFI_RAM_CODE_MT6639_2_1.bin`) continuously overwrites Band 0 and Band 1 `RF` AGC/LNA registers (`0x739..0x73d`, `0x76c`, `0x851`, `0x984`) within `< 50 ms` even while the device is idle (no traffic, no active bursts).
2. **Direct PHY MMIO registers do not freeze AGC jumps.** Legacy MT7921 gain offsets (`0x830800c4/d0/108/150`, `0x831800c4/d0/108/150`) read `0`. Writable PHY registers in `0x830xxxxx` / `0x831xxxxx` either have no gain effect or still allow AGC step jumps during `iq_burst` captures.
3. **Upstream `mt76` testmode command (`MCU_UNI_CMD_TESTMODE_CTRL = 0x46`)** exists in kernel headers with an opaque `u8 rf_at_info[84]` payload and undocumented command IDs, so true MT7927 gain-hold requires either reverse-engineering `TESTMODE_CTRL (0x46)` or a custom WM RAM stub (similar to the A9000 RV32I `sdr_fw.c` approach).
4. **`RF 0x100` (analog LPF bandwidth index `0..4`) IS sticky across `iq_burst` captures and 100% reversible (`restore_mismatch == 0`).** Narrowing Band 1 `RF p2 0x100` from `0x3` (`160 MHz`) to `0x0` (`20 MHz`) produced an **`-8.4 dB`** out-of-band noise floor drop at `20 Msps` (`137.2 -> 51.9` quiet RMS) and restored cleanly to `0x3`.

## 2. Baseline Register Snapshot

From `/sys/kernel/debug/wc_mt7925_sdr/gain` prior to writes:

- Initial idle baseline:
  `agc=0x14141414 ctrl=0x03ff2101 b1_04=0x60320000 b1_08=0x60320000`
- Post-`iq_burst` on 5 GHz (with `BIT(25)` set in `b1_04`/`b1_08`):
  `b1_04=0x62320000 b1_08=0x62320000`

## 3. Stock WM Firmware Overwrites on RF AGC/LNA Registers

Probed via `wc27_rf_rd` / `wc27_rf_wr` (`MCU_WM_UNI_CMD(REG_ACCESS)`, address `0x99000000 | (port << 16) | reg`) using debugfs `rw`:

### Band 1 (`RF p2`, `0x99020xxx`, 5180 MHz)

| RF Reg | Baseline | Test Write(s) | Immediate Readback (`rb0`) | Idle / Post-Burst Readback | Result |
| --- | --- | --- | --- | --- | --- |
| `0x76c` | `0x80000000` | `0x00000000`, `0x8f800000`, `0xbf800000` | Took written value | `+200 ms idle = 0x80000000`, `+burst = 0x80000000` | Overwritten by FW |
| `0x739` | `0xa3003007` | `0x00000000` | Took written value | `+50 ms idle = 0x62003007` | Overwritten by FW |
| `0x73a` | `0x03010000` | `0x03010001` | Took written value | `+50 ms idle = 0x03010000` | Overwritten by FW |
| `0x73b` | `0x0906310c` <-> `0x08063110` | `0x00000000`, `0x0806311f` | Took written value | `+50 ms idle = 0x0906310c` | Overwritten by FW |
| `0x73c` | `0x08075300` | `0x00000000`, `0x80000000` | Took written value | `+50 ms idle = 0x08075300` | Overwritten by FW |
| `0x73d` | `0x00000002` | `0x00000000` | Took written value | `+50 ms idle = 0x00000002` | Overwritten by FW |
| `0x851` | `0x00000700` | `0x0000070f` | Took written value | `+50 ms idle = 0x00000700` | Overwritten by FW |
| `0x984` | `0x2a751202` | `0x00000000` | Took written value | `+50 ms idle = 0x26741202` | Overwritten by FW |

### Band 0 (`RF p0`, `0x99000xxx`, 2437 MHz)

| RF Reg | Baseline | Test Write(s) | Post-Idle/Burst Readback | Result |
| --- | --- | --- | --- | --- |
| `0x76c` | `0x8e240000` | `0x00000000`, `0x80000000`, `0xbf800000` | `0x8e240000` | Overwritten by FW |
| `0x768` | `0x00006400` | `0x80000000` | `0x00000000` | Overwritten by FW |

## 4. Direct PHY MMIO Probing

1. **Legacy MT7921 gain offsets:**
   - Band 0 (`0x830800c4`, `0x830800d0`, `0x83080108`, `0x83080150`) and Band 1 (`0x831800c4`, `0x831800d0`, `0x83180108`, `0x83180150`) all read `0x00000000`.
   - Common-base offsets `0x830000c4` (`0xf4000000`), `0x830000d0` (`0x40234000`), `0x83000108` (`0x00000f18`), and `0x83000150` (`0x0040f0fa`) accept writes, but show zero effect on AGC/gain.
2. **Sticky PHY registers that fail to stop AGC jumps on 5180 MHz:**
   - `0x830a0004`, `0x830a0000`, `0x830af00c`, `0x831af00c`, `0x83088000`, `0x83188000`, `0x83188010`, `0x83180004`, `0x83181070`, `0x83181084`, `0x831810a4`, `0x83185000`, `0x8318e000`, `0x8318f088`, `0x831a9000`, `0x831ac000` all hold written values, yet `iq_burst` `p10` RMS at 5180 MHz continues jumping between `~137` and `~72` (`-5.6 dB`).
   - `0x831ae000` (baseline `0x00060300`): setting bit 0 (`0x00060301` / `0x00060311`) shifted quiet RMS from `~137` to `~81` (`-4.56 dB`), but burst #12 of 20 at `0x00060311` still jumped to `140.7`.
   - All modified PHY registers restored 100% (`restore_mismatch == 0`).

## 5. Sticky & Reversible Analog LPF Override (`RF 0x100`)

| Band / Port / Freq | Baseline `0x100` | Override Write | `rb0` & Post-`iq_burst` | Signal / Noise Effect | Restored `0x100` | `restore_mismatch` |
| --- | --- | --- | --- | --- | --- | --- |
| Band 1 (`RF p2`, 5180 MHz) | `0x3` (160 MHz) | `0x0` (20 MHz) | `0x0` (sticky) | Quiet RMS at 20 Msps dropped `137.2 -> 51.9` (`-8.4 dB` OOB noise rejection) | `0x3` | `0` |
| Band 0 (`RF p0`, 2437 MHz) | `0x0` (20 MHz) | `0x3` (160 MHz) | `0x3` (sticky) | Sticky across `iq_burst` | `0x0` | `0` |

## 6. Future Paths for True MT7927 Gain-Hold

1. **Testmode UNI command (`MCU_UNI_CMD_TESTMODE_CTRL = 0x46`):** Populate `rf_at_info[84]` with the vendor testmode RX gain-lock subcommand once mapped from `mt76`/vendor traces so stock WM firmware stops its background AGC loop cleanly.
2. **Custom WM RAM stub:** Replace/patch the WM firmware's periodic RF AGC loop or expose an MCU register-lock command, analogous to the A9000 custom RV32I `sdr_fw.c` implementation.

Until one of those paths is implemented and verified on hardware, `spec/capabilities.json` and `TYPE_HELLO` / `TYPE_HOP_META` continue to report `supports_gain_hold: false`, `agc_enabled: 1`, `gain_held: 0`, and `gain_control: "firmware_agc"`, while exposing the verified `RF 0x100` LPF override (`--lpf` / `/sys/kernel/debug/wc_mt7925_sdr/lpf`).
