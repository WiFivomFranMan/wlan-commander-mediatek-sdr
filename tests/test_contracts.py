#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Contract, schema, license-boundary, and deterministic firmware verification suite."""
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def load_json(rel: str) -> dict:
    p = ROOT / rel
    assert p.exists(), f"missing {rel}"
    return json.loads(p.read_text())


def check_a9000_mailbox_contract() -> None:
    c = load_json("spec/a9000-mailbox-contract.json")
    fw = (ROOT / c["firmware_files"]["source"]).read_text()
    ld = (ROOT / c["firmware_files"]["linker_script"]).read_text()
    hdr = (ROOT / c["firmware_files"]["header"]).read_text()

    mm = c["memory_map"]
    # Check linker script addresses
    assert re.search(rf"ILM\s*\([^)]*\)\s*:\s*ORIGIN\s*=\s*{mm['ENTRY_ADDR']}\s*,\s*LENGTH\s*=\s*{mm['ILM_LENGTH']}", ld, re.IGNORECASE), \
        "ILM ORIGIN/LENGTH mismatch in link.ld"
    assert re.search(rf"DLM\s*\([^)]*\)\s*:\s*ORIGIN\s*=\s*{mm['DLM_ORIGIN']}\s*,\s*LENGTH\s*=\s*{mm['DLM_LENGTH']}", ld, re.IGNORECASE), \
        "DLM ORIGIN/LENGTH mismatch in link.ld"

    # Check #define memory addresses in sdr_fw.c
    for sym in ("MBOX_BASE", "HOP_TABLE", "ICAP_SRAM", "DEFAULT_DST", "IQ_BUF_B", "RF_SPI_BASE"):
        val = mm[sym]
        pat = rf"#define\s+{sym}\s+{val}u?\b"
        assert re.search(pat, fw, re.IGNORECASE), f"{sym} != {val} in sdr_fw.c"

    # Check boot handshake constants
    bh = c["boot_handshake"]
    assert f"challenge << {bh['challenge_rol_bits']}" in fw, "challenge ROL bits mismatch"
    assert f"rol ^ {bh['challenge_xor']}u" in fw.lower(), "challenge XOR mismatch"
    assert f"mbox[{bh['done_word_index']}] = {bh['done_magic']}u;" in fw.lower(), "done magic mismatch"

    # Check every command ID exists in sdr_fw.c dispatch
    for cmd_id, cmd_name in c["commands"].items():
        assert re.search(rf"\bcmd\s*==\s*{cmd_id}u\b", fw), f"cmd {cmd_id} ({cmd_name}) missing in sdr_fw.c"

    # Check MBOX_LPF (offset 64 = word 16) and MBOX_TAIL_DRAIN (word 20, 0xA5 tag)
    assert "MBOX_BASE + 64u" in fw, "MBOX_LPF offset 64 missing in sdr_fw.c"
    td = c["cmd12_tail_drain"]
    assert "mbox[20]" in fw, "mbox[20] (MBOX_TAIL_DRAIN) missing in sdr_fw.c"
    assert td["tag_mask"] in fw.lower() and td["tag_value"] in fw.lower() and td["loops_mask"] in fw.lower(), \
        "cmd12_tail_drain tag/mask mismatch in sdr_fw.c"

    # Check cmd 12 rate divider formula (rates 0..2 single-chain 4B, rate 3 2-chain 8B)
    assert "0x00100014u | ((rate + 1u) << 16)" in fw, "single-chain d448 divider formula missing"
    assert "0x00200014u | (rate << 16)" in fw, "2-chain 20 Msps d448 formula missing"
    assert "0x08000000u : 0x08010000u" in fw, "CR10 packing switch missing"
    assert "0xa8027fffu" in fw.lower(), "CR12 single-chain unpack constant missing"

    # Check generated header defines SHA256 macro
    m = re.search(r'#define\s+PCAPAI_A9000_FW_SHA256\s+"([0-9a-f]{64})"', hdr)
    assert m, "a9000_fw_image.h missing SHA256 macro"
    print(f"OK  a9000-mailbox-contract (fw sha256 {m.group(1)[:16]}...)")


def check_a9000_firmware_reproducible() -> None:
    clang = shutil.which("clang", path="/opt/homebrew/opt/llvm/bin") or shutil.which("clang")
    objcopy = shutil.which("llvm-objcopy", path="/opt/homebrew/opt/llvm/bin") or shutil.which("llvm-objcopy")
    lld = shutil.which("ld.lld", path="/opt/homebrew/opt/lld@20/bin") or shutil.which("ld.lld")
    env = os.environ.copy()
    extra_paths = [p for p in ("/opt/homebrew/opt/llvm/bin", "/opt/homebrew/opt/lld@20/bin") if os.path.isdir(p)]
    if extra_paths:
        env["PATH"] = ":".join(extra_paths) + ":" + env.get("PATH", "")

    if not clang or not objcopy or not lld:
        print("SKIP a9000 build_firmware.py --check (RISC-V LLVM toolchain not on PATH)")
        return

    res = subprocess.run(
        [sys.executable, "-I", str(ROOT / "firmware/a9000/build_firmware.py"), "--check"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert res.returncode == 0, f"build_firmware.py --check failed:\n{res.stdout}\n{res.stderr}"
    print(f"OK  a9000 build_firmware.py --check ({res.stdout.strip()})")


def check_mt7925_gpl_rv32_reproducible() -> None:
    clang = shutil.which("clang", path="/opt/homebrew/opt/llvm/bin") or shutil.which("clang")
    objcopy = shutil.which("llvm-objcopy", path="/opt/homebrew/opt/llvm/bin") or shutil.which("llvm-objcopy")
    lld = shutil.which("ld.lld", path="/opt/homebrew/opt/lld@20/bin") or shutil.which("ld.lld")
    env = os.environ.copy()
    extra_paths = [p for p in ("/opt/homebrew/opt/llvm/bin", "/opt/homebrew/opt/lld@20/bin") if os.path.isdir(p)]
    if extra_paths:
        env["PATH"] = ":".join(extra_paths) + ":" + env.get("PATH", "")

    if not clang or not objcopy or not lld:
        print("SKIP gpl/mt7925-mt7927/rv32/build_rv32.py --check (RISC-V LLVM toolchain not on PATH)")
        return

    res = subprocess.run(
        [sys.executable, "-I", str(ROOT / "gpl/mt7925-mt7927/rv32/build_rv32.py"), "--check"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert res.returncode == 0, f"build_rv32.py --check failed:\n{res.stdout}\n{res.stderr}"
    print(f"OK  gpl/mt7925-mt7927/rv32 build_rv32.py --check ({res.stdout.strip()})")


def check_capabilities_and_calibration() -> None:
    caps = load_json("spec/capabilities.json")
    cals = load_json("spec/calibration.json")
    fwm = load_json("firmware/firmware-manifest.json")

    profile_ids = {p["id"] for p in caps["profiles"]}
    assert len(profile_ids) == len(caps["profiles"]), "duplicate profile ids"

    # Every referenced capability_profile in USB/PCI tables must exist
    for tbl in ("usb_device_ids", "pci_device_ids"):
        for row in caps[tbl]:
            for pid in row["capability_profiles"]:
                assert pid in profile_ids, f"{tbl} references unknown profile {pid}"

    # Every 'measured' profile MUST link to an existing evidence file
    for p in caps["profiles"]:
        assert p["status"] in ("measured", "experimental", "unimplemented"), f"bad status in {p['id']}"
        if p["status"] == "measured":
            ev = p.get("evidence")
            assert ev and (ROOT / ev).exists(), f"measured profile {p['id']} missing evidence file {ev}"
        if p.get("firmware_source"):
            assert (ROOT / p["firmware_source"]).exists(), f"missing firmware_source {p['firmware_source']}"

    # Calibration checks: no fixed -15 dB fudge, measured requires provenance
    assert cals["policy"]["no_fixed_fudge_offset"] is True
    for entry in cals["entries"]:
        assert entry["capability_profile"] in profile_ids, f"calibration {entry['id']} unknown profile"
        assert entry["status"] in ("uncalibrated", "estimated", "measured")
        if entry["status"] == "measured":
            prov = entry.get("provenance") or {}
            assert prov.get("reference_instrument") and prov.get("measured_date"), \
                f"measured calibration {entry['id']} missing provenance"
        if entry["status"] == "uncalibrated":
            assert entry["offset_db"] is None, f"uncalibrated entry {entry['id']} must have null offset_db"

    # Firmware manifest checks: no BT blobs, valid SHA-256 hex
    assert re.fullmatch(r"[0-9a-f]{64}", fwm["license"]["sha256"])
    for f in fwm["files"]:
        assert "BT_RAM_CODE" not in f["path"], "BT firmware must never be in manifest"
        assert re.fullmatch(r"[0-9a-f]{64}", f["sha256"]), f"invalid sha256 for {f['path']}"

    print(f"OK  capabilities ({len(profile_ids)} profiles), calibration ({len(cals['entries'])} entries), firmware-manifest ({len(fwm['files'])} blobs)")


def check_mode_status_signals() -> None:
    script = ROOT / "sensors/mt7925/wc-mt7925-mode"
    blocks = re.findall(r"^ *signals='(,\"signals\":.*)'$", script.read_text(), re.MULTILINE)
    assert len(blocks) == 2, "wc-mt7925-mode status needs one signals block for each chip"
    for block in blocks:
        signals = json.loads('{"chip":"any"' + block + "}")["signals"]
        assert signals["version"] == 1
        items = {i["kind"]: i for i in signals["items"]}
        assert set(items) == {"ble_adv", "ieee802154", "csi"} and len(items) == len(signals["items"])
        assert items["ble_adv"]["channels"] == [37, 38, 39]
        assert items["ieee802154"]["channels"] == list(range(11, 27))
        for kind, item in items.items():
            assert item["level"] == "estimated", f"{kind}: levels are estimates until calibrated"
            assert set(item["with"]) == ({"spectrum"} | set(items)) - {kind}, f"{kind}: pairing must hold both ways"
            assert 1 <= item.get("listen_percent", 1) <= 100
            assert -128 <= item.get("weakest_dbm", -1) < 0

    # The whole line must stay one JSON object. Without a card there is nothing to report.
    status = json.loads(subprocess.check_output(["bash", str(script), "status"], text=True))
    if not status["wideband_160mhz_sdr"]:
        assert "signals" not in status
    print("OK  mode status signals block")


def check_license_boundaries() -> None:
    # Ensure no GPL-2.0 SPDX headers appear outside gpl/ (except documentation mentioning them)
    code_exts = {".c", ".h", ".S", ".py", ".sh", ".patch"}
    gpl_rx = re.compile(r"SPDX-License-Identifier:\s*GPL", re.IGNORECASE)
    for dp, dns, fns in os.walk(ROOT):
        dns[:] = [d for d in dns if d not in {".git", "build", "gpl"}]
        for fn in fns:
            fp = Path(dp) / fn
            if fp.suffix not in code_exts:
                continue
            rel = fp.relative_to(ROOT)
            if rel.parts[0] == "tests":
                continue
            txt = fp.read_text(errors="replace")
            if gpl_rx.search(txt):
                raise AssertionError(f"GPL SPDX header found outside gpl/: {rel}")
    print("OK  license boundaries (GPL strictly isolated under gpl/)")


def main() -> int:
    check_a9000_mailbox_contract()
    check_a9000_firmware_reproducible()
    check_mt7925_gpl_rv32_reproducible()
    check_capabilities_and_calibration()
    check_mode_status_signals()
    check_license_boundaries()
    print("ALL CONTRACT CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
