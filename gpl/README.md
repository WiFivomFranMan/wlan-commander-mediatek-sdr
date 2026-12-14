# GPL-2.0 Kernel Patches & Linux UAPI Headers

Everything in this directory is licensed under **GPL-2.0** (or **GPL-2.0 WITH Linux-syscall-note** for UAPI headers) and is kept strictly separate from the MIT / BSD-3-Clause-Clear code in the rest of this repository.

## Contents

- `mt7925-mt7927/driver-experimental.patch` — Experimental Linux `mt76` PCIe SDR debugfs IQ capture patch for MT7925E and MT7927/MT6639.
- `mt7925-mt7927/rv32/` — Checked-in GPL-2.0 RV32I assembly sources (`mt7925_sdr_stub.S`, `mt7925_pse_pump.S`, `link.ld`) and deterministic builder (`build_rv32.py --check`) verifying exact byte-for-byte reproduction of `wc_nonce_text[]`, `wc25_rv32_pump[]`, and the cmd2->pump runtime branch hook in `driver-experimental.patch`.
- `mt7925-mt7927/build-native.sh` — Native Linux kernel module build script and build receipt generator.
- `w1700k/w1700k_sdr.h` — Linux character-device UAPI header (`/dev/w1700k-sdr`, ABI v5, `GPL-2.0 WITH Linux-syscall-note`). Userspace MIT helpers (`sensors/w1700k/wc_mt7996_fft.c`) include this header strictly as a kernel syscall/ioctl interface.
- `w1700k/mt7996-sdr-npu-teardown.patch` — Linux `mt7996e` patch adding `NL80211_EXT_FEATURE_PUNCT` / `MCU_UNI_CMD_PP` and the `npu_enable` module parameter for clean SDR mode transitions on the W1700K AP.

## Excluded

- Prebuilt `.ko` modules are never committed here; sensor and AP image pipelines build them from source against their target kernel.
- External `w1700k_sdr.ko` and custom `w1700k_*.bin` firmware images are excluded until upstream source and license verification is complete.
