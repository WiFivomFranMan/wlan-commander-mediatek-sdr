# MediaTek SDR Kit (`wlan-commander-mediatek-sdr`)

Neutral radio-layer kit for MediaTek wideband SDR and spectrum work across USB and PCIe adapters and embedded APs. Both **PCAPAI** and **WLAN Commander** sensor/AP images consume this repository at a pinned commit/tag and submit chip-side changes back here via pull request.

## Layer Boundary

| Layer | Repository | Owns |
|---|---|---|
| **1. Radio kit** | **This repo** | On-chip firmware sources and deterministic build tools (`firmware/a9000/`), canonical BirriaSDR fork (`third_party/birriasdr/`), sensor/AP userspace helpers and on-device demod (`sensors/`), GPL-2.0 kernel patches and UAPI headers (`gpl/`), versioned WC-mux wire protocol (`spec/wc-mux.md`), capability matrix (`spec/capabilities.json`), calibration table (`spec/calibration.json`), A9000 mailbox contract (`spec/a9000-mailbox-contract.json`), stock firmware fetch/verify manifest (`firmware/firmware-manifest.json`), and measured hardware evidence (`evidence/`). |
| **2. Host analysis & USB-direct** | PCAPAI (separate, private) | Host-side IQ decoding, spectrum UI, USB-direct host drivers (`a9000_sdr_host.c`), radiotap/RSSI calibration pipeline. |
| **3. Sensor / AP packaging** | Sensor image repo | Builds this kit from source at a pinned revision for each target kernel; never commits `.ko` or helper binaries. |

## Repository Layout

```text
├── firmware/
│   ├── a9000/                     # MIT RV32I resident receiver for MT7925U (source + build_firmware.py)
│   ├── firmware-manifest.json     # Pinned stock linux-firmware SHA-256 manifest (never commits blobs)
│   └── fetch-firmware.sh          # Downloads and verifies stock MediaTek firmware + LICENCE.mediatek
├── third_party/
│   └── birriasdr/                 # Canonical MIT + BSD-3-Clause-Clear BirriaSDR fork (MT7921U)
├── sensors/
│   ├── mt7925/                    # MIT PCIe MT7925/MT7927 FFT/mux streamer, on-device OFDM demod, mode helper
│   ├── mt7921/                    # MIT USB MT7921 wideband live RX + offline OFDM selftest
│   └── w1700k/                    # MIT MT7996 (W1700K AP) FFT/mux streamer and mode helper
├── gpl/                           # Strictly isolated GPL-2.0 kernel patches & UAPI headers
│   ├── mt7925-mt7927/             # mt76 PCIe experimental SDR kernel patch + native build script
│   └── w1700k/                    # w1700k_sdr.h UAPI header + mt7996 puncturing/NPU teardown patch
├── spec/
│   ├── wc-mux.md                  # Versioned WC-mux binary stream & capability handshake spec
│   ├── capabilities.json          # Single-source Chip × Transport × Host capability matrix
│   ├── calibration.json           # Per-chip / transport / band calibration table with provenance
│   └── a9000-mailbox-contract.json# Machine-checked host ↔ firmware mailbox & command contract
├── evidence/                      # Recorded hardware measurements ("green" means measured)
├── scripts/
│   └── privacy-scan.py            # Pre-commit hygiene & binary/lab-leak gate
└── tests/
    └── test_contracts.py          # Schema, mailbox contract, firmware rebuild & license boundary checks
```

## Quick Verification

```bash
# 1. Run contract, schema, license-boundary, and A9000 firmware rebuild checks
python3 tests/test_contracts.py

# 2. Run privacy & repository hygiene scan
python3 scripts/privacy-scan.py

# 3. Build and run on-device OFDM demodulator unit tests
make -C sensors/mt7925 test

# 4. Build and run MT7921 wideband offline selftest & BirriaSDR C tests (requires libusb + cmake)
cmake -S sensors/mt7921 -B build/mt7921 -DBUILD_SHARED_LIBS=OFF
cmake --build build/mt7921 -j4
ctest --test-dir build/mt7921 --output-on-failure
```

## Licensing

Top-level code is **MIT** unless marked otherwise:
- `third_party/birriasdr/` — MIT with BSD-3-Clause-Clear mt76-derived files (see `third_party/birriasdr/NOTICE`).
- `sensors/mt7925/wc_ble_demod.{c,h}` — MIT, derived in part from Flipper Devices' `flipctl-apps`; its copyright and permission notice is in both files.
- `gpl/` — **GPL-2.0** (and `GPL-2.0 WITH Linux-syscall-note` for `w1700k_sdr.h`), strictly isolated from MIT/BSD code.
- Stock MediaTek firmware binaries are **never committed**; `firmware/fetch-firmware.sh` fetches unmodified images directly from `linux-firmware` under `LICENCE.mediatek`.

See [PROVENANCE.md](PROVENANCE.md) for full provenance, upstream hashes, and pre-public audit items.
