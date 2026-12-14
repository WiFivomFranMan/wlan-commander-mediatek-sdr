# Agent & Contributor Rules

## 1. Repository Visibility & Privacy Hygiene
- Keep this repository **PRIVATE** until all pre-public audit items in `PROVENANCE.md` are resolved and verified.
- **Zero private lab data in any commit, comment, README, spec, or evidence file**: no internal/private IP addresses, no lab hostnames, no MAC addresses/BSSIDs/SSIDs, no credentials, and no local user home paths.
- Always run `python3 scripts/privacy-scan.py` before committing or pushing.

## 2. Strict Boundary with PCAPAI and App Repos
- **No PCAPAI private source** (`pcapai-core`, EPANAI, host Rust IQ decoder, desktop UI, or host-only USB drivers such as `a9000_sdr_host.c`) belongs in this repository.
- **No WLAN Commander mobile app code** belongs in this repository.
- Consumers (PCAPAI, WLAN Commander sensor/AP images) pin a version of this kit and PR chip-side changes here rather than editing vendored copies in place.

## 3. License Separation
- Keep all **GPL-2.0** kernel patches and Linux UAPI headers strictly under `gpl/`.
- Do not mix GPL-2.0 code into MIT/BSD-3-Clause-Clear directories (`firmware/`, `sensors/`, `third_party/birriasdr/`).
- Do not commit modified MediaTek vendor firmware blobs or Nexmon/GPL-3 binary patches. Stock MediaTek firmware is fetched and SHA-256 verified at build/deploy time via `firmware/fetch-firmware.sh`.
- Never commit prebuilt `.ko` kernel modules or compiled executables.

## 4. Contract & Verification Discipline
- Any change to `firmware/a9000/sdr_fw.c`, `entry.S`, or `link.ld` MUST:
  1. Rebuild `a9000_fw_image.h` with `python3 -I firmware/a9000/build_firmware.py` and verify `--check`.
  2. Update `spec/a9000-mailbox-contract.json` if any mailbox offset, command number, magic, or rate mode changed, and coordinate the matching host change in PCAPAI.
  3. Pass `python3 tests/test_contracts.py`.
- **Measured means measured**: do not mark any row in `spec/capabilities.json` as `measured` or `spec/calibration.json` as `measured` without a recorded hardware measurement under `evidence/`.
- **No GitHub Actions**: do not add `.github/workflows/`. Run builds and tests natively on the target/build machines.
