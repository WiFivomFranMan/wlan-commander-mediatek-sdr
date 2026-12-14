# NETGEAR A9000 (MT7925U, `0846:9072`) On-Chip RV32I Receiver Firmware

MIT-licensed resident receiver program for the MediaTek MT7925 WM RISC-V CPU (`0x0090d000` ILM / `0x02213000` DLM).

## Files

| File | Description |
|---|---|
| `sdr_fw.c` | Device-side RF SPI tuning (2.4 / 5 / 6 GHz), shadow register save/restore (`cmd 9`), ICAP0 capture & pack28 (`cmd 5`/`6`/`8`), zero-copy PSE Bulk-IN continuous/gated capture (`cmd 12`, including `MBOX_TAIL_DRAIN` for USB 2 and 40 Msps single-chain 4 B/sample `d448 = 0x00130014`) |
| `entry.S` | RV32I entry stub (stack setup, `.bss` clear, jump to `sdr_main`) |
| `link.ld` | ILM (`0x0090d000`, 72 KiB) and DLM (`0x02213000`, 48 KiB) linker layout |
| `build_firmware.py` | Deterministic builder producing `a9000_fw_image.h` with PDA LFSR trailer |
| `a9000_fw_image.h` | Generated C header embedded by host drivers (e.g., PCAPAI's `a9000_sdr_host.c`) |

## Rebuilding & Verifying

Requires LLVM `clang` (with `riscv32` backend), `ld.lld` (or `rust-lld`), and `llvm-objcopy`:

```bash
# Verify checked-in header matches source bit-for-bit
python3 -I firmware/a9000/build_firmware.py --check

# Regenerate a9000_fw_image.h after editing sdr_fw.c, entry.S, or link.ld
python3 -I firmware/a9000/build_firmware.py
```

## Host ↔ Firmware Contract

Every mailbox offset, boot handshake constant, command ID (`1..12`), and `cmd 12` rate divider is pinned in `spec/a9000-mailbox-contract.json` and checked by `python3 tests/test_contracts.py`. Never change a mailbox layout or command ID here without updating the contract and coordinating the matching host helper update in PCAPAI.

## Volatile Writes & Cleanup

All writes are strictly volatile (RF SPI bridge `0x7c098000`, ICAP/DFE registers, PSE SRAM, DLM); no flash, eFuse, OTP, or transmit paths are enabled. Every RF SPI and MMIO write is shadowed on first write and restored/verified by `cmd 9` before the host issues WFSYS reset.
