# W1700K (MT7996) AP SDR Userspace Helpers

MIT-licensed userspace helpers for the MT7996 (W1700K OpenWrt AP) 320 Msps SDR profile:

- `wc_mt7996_fft.c` — Streams `"WC"` binary mux FFT frames (and on-device OFDM demod frames) from `/dev/w1700k-sdr` (`WLC_MT7996_SDR_SESSION_V1`).
- `wc-mt7996-mode` — Zero-reboot AP mode switcher (`status | sdr | ap`) managing `mt7996e` / `npu_enable=0` teardown cleanly.

## License Separation

`wc_mt7996_fft.c` includes `../../gpl/w1700k/w1700k_sdr.h` strictly as the Linux kernel ioctl UAPI header (`GPL-2.0 WITH Linux-syscall-note`). The matching `mt7996e` puncturing and `npu_enable` kernel patch lives under `gpl/w1700k/mt7996-sdr-npu-teardown.patch`.

External `w1700k_sdr.ko` and custom `w1700k_*.bin` firmware images are excluded from this repository until upstream source and license verification is complete.

## Cross-Build (ARM64 Linux / OpenWrt)

```bash
make -C sensors/w1700k CC=aarch64-linux-gnu-gcc
```
