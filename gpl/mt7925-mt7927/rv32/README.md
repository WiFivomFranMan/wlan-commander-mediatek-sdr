# MT7925 / MT7927 PCIe RV32I Stub & PSE-DMA Pump Sources (GPL-2.0)

This directory contains the canonical, commented RV32I assembly sources and deterministic
builder for the two on-chip RV32I programs embedded in
`gpl/mt7925-mt7927/driver-experimental.patch`:

| Symbol in patch | Source file | Load address (ILM) | Size | Role |
|---|---|---|---:|---|
| `wc_nonce_text[]` | `mt7925_sdr_stub.S` | `0x0090d000` | 1184 B (1168 B code + 16 B PDA LFSR trailer) | Initializes UMAC/PHY/DFE/ICAP capture path and serves DLM mailbox (`0x02212800`) commands (`cmd=1` MMIO read, `cmd=2` MMIO write, legacy one-shot 16 KiB ICAP capture) |
| `wc25_rv32_pump[]` | `mt7925_pse_pump.S` | `0x0090d500` | 236 B (59 words) | Continuous `cmd=3` PSE-DMA frame pump (4 KiB PSE page alloc, ICAP0 64-slot ring pacing, RXD0 stamping, WFDMA HIF enqueue) |

At runtime, once `wc25_rv32_pump[]` is uploaded to `0x0090d500`, the driver patches the
`cmd == 2` fall-through branch at `wc_stub_cmd2_branch` (`0x0090d2e0`) to
`bne t2, t1, wc25_rv32_pump` (`0x22639063U`).

## Verification

Verify exact byte-for-byte reproduction of both arrays and the runtime branch hook against
`../driver-experimental.patch`:

```bash
python3 gpl/mt7925-mt7927/rv32/build_rv32.py --check
```

To print regenerated C arrays after modifying the assembly sources:

```bash
python3 gpl/mt7925-mt7927/rv32/build_rv32.py --emit-c
```
