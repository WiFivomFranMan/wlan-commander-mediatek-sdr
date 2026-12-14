#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Deterministically rebuild and verify the MT7925/MT7927 PCIe RV32I programs.

Assembles `mt7925_sdr_stub.S` and `mt7925_pse_pump.S` using LLVM's RISC-V
toolchain (`clang`, `ld.lld` or `rust-lld -flavor gnu`, `llvm-objcopy`), applies
the MT7925 PDA LFSR trailer to the stub, and verifies exact byte-for-byte
reproduction of `wc_nonce_text[]`, `wc25_rv32_pump[]`, and the cmd==2 -> cmd==3
runtime branch hook (`0x22639063U`) in `../driver-experimental.patch`.

Usage:
    python3 gpl/mt7925-mt7927/rv32/build_rv32.py --check
    python3 gpl/mt7925-mt7927/rv32/build_rv32.py --emit-c
"""
import argparse
import glob
import hashlib
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
PATCH = HERE.parent / "driver-experimental.patch"

CFLAGS = [
    "--target=riscv32-unknown-elf",
    "-march=rv32i",
    "-mabi=ilp32",
    "-ffreestanding",
    "-nostdlib",
]


def pda_lfsr(data: bytes) -> int:
    """Compute the MT7925 boot ROM PDA word-wise LFSR (taps 0x10921111)."""
    state = 0
    for (word,) in struct.iter_unpack("<I", data):
        parity = bin(state & 0x10921111).count("1") & 1
        state = (state >> 1) ^ (parity << 31) ^ word
    return state


def with_trailer(code: bytes) -> bytes:
    """Pad to 16 bytes + 12 zero bytes + 4-byte PDA LFSR cancellation word."""
    body = code + b"\0" * ((-len(code)) % 16) + b"\0" * 12
    state = pda_lfsr(body)
    word = (state >> 1) ^ ((bin(state & 0x10921111).count("1") & 1) << 31)
    image = body + struct.pack("<I", word)
    assert pda_lfsr(image) == 0
    return image


def encode_rv32_bne(rs1: int, rs2: int, offset: int) -> int:
    """Encode RV32I B-type `bne rs1, rs2, offset` (funct3=001, opcode=0x63)."""
    assert offset % 2 == 0 and -4096 <= offset <= 4094
    imm = offset & 0x1FFF
    b12 = (imm >> 12) & 1
    b10_5 = (imm >> 5) & 0x3F
    b4_1 = (imm >> 1) & 0xF
    b11 = (imm >> 11) & 1
    return (
        (b12 << 31)
        | (b10_5 << 25)
        | ((rs2 & 0x1F) << 20)
        | ((rs1 & 0x1F) << 15)
        | (0x1 << 12)
        | (b4_1 << 8)
        | (b11 << 7)
        | 0x63
    )


def default_linker() -> list:
    lld = shutil.which("ld.lld", path="/opt/homebrew/opt/lld@20/bin") or shutil.which("ld.lld")
    if lld:
        return [lld]
    found = sorted(glob.glob(os.path.expanduser("~/.rustup/toolchains/*/lib/rustlib/*/bin/rust-lld")))
    if found:
        return [found[-1], "-flavor", "gnu"]
    sys.exit("no ELF linker found: install lld or pass --linker")


def build(clang: str, linker: list, objcopy: str) -> tuple[bytes, list[int], int]:
    """Assemble and link both RV32I programs; return (stub_bytes, pump_words, hook_word)."""
    with tempfile.TemporaryDirectory(prefix="mt7925-rv32-") as tmp:
        t = Path(tmp)
        for src, obj in [("mt7925_sdr_stub.S", "stub.o"), ("mt7925_pse_pump.S", "pump.o")]:
            subprocess.run([clang, *CFLAGS, "-c", str(HERE / src), "-o", str(t / obj)], check=True)
        elf = t / "rv32.elf"
        subprocess.run(
            [*linker, "-T", str(HERE / "link.ld"), "-o", str(elf), str(t / "stub.o"), str(t / "pump.o")],
            check=True,
        )
        stub_raw = t / "stub.bin"
        pump_raw = t / "pump.bin"
        subprocess.run([objcopy, "-O", "binary", "-j", ".text.stub", str(elf), str(stub_raw)], check=True)
        subprocess.run([objcopy, "-O", "binary", "-j", ".text.pump", str(elf), str(pump_raw)], check=True)
        stub_code = stub_raw.read_bytes()
        pump_bytes = pump_raw.read_bytes()

    if not stub_code or len(stub_code) % 4:
        raise SystemExit(f"unexpected stub code size {len(stub_code)}")
    if not pump_bytes or len(pump_bytes) % 4:
        raise SystemExit(f"unexpected pump code size {len(pump_bytes)}")

    stub_image = with_trailer(stub_code)
    pump_words = [w for (w,) in struct.iter_unpack("<I", pump_bytes)]
    # Hook instruction at wc_stub_cmd2_branch (0x0090d2e0): bne t2(x7), t1(x6), +0x220 (-> 0x0090d500)
    hook_word = encode_rv32_bne(rs1=7, rs2=6, offset=0x500 - 0x2E0)
    return stub_image, pump_words, hook_word


def extract_patch_arrays(patch_path: Path) -> tuple[bytes, list[int], int]:
    text = patch_path.read_text()

    m_nonce = re.search(r"static const u8 wc_nonce_text\[\] = \{\s*(.*?)\s*\};", text, re.S)
    if not m_nonce:
        raise SystemExit(f"wc_nonce_text[] not found in {patch_path}")
    nonce_bytes = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]{2})", m_nonce.group(1)))

    m_pump = re.search(r"static const u32 wc25_rv32_pump\[\] = \{\s*(.*?)\s*\};", text, re.S)
    if not m_pump:
        raise SystemExit(f"wc25_rv32_pump[] not found in {patch_path}")
    pump_words = [int(x, 16) for x in re.findall(r"0x([0-9a-fA-F]+)U?", m_pump.group(1))]

    m_hook = re.search(
        r"wc_sdr_mmio_wr\(dev,\s*WC_NONCE_ENTRY\s*\+\s*0x2e0U,\s*0x([0-9a-fA-F]+)U?\);",
        text,
    )
    if not m_hook:
        raise SystemExit(f"cmd2->pump hook write at +0x2e0 not found in {patch_path}")
    hook_word = int(m_hook.group(1), 16)

    return nonce_bytes, pump_words, hook_word


def emit_c(stub_image: bytes, pump_words: list[int], hook_word: int) -> str:
    nonce_hex = ", ".join(f"0x{b:02x}" for b in stub_image)
    pump_rows = []
    for i in range(0, len(pump_words), 4):
        pump_rows.append("\t" + ", ".join(f"0x{w:08x}U" for w in pump_words[i : i + 4]) + ",")
    return (
        f"/* Generated by gpl/mt7925-mt7927/rv32/build_rv32.py */\n"
        f"static const u8 wc_nonce_text[{len(stub_image)}] = {{\n\t{nonce_hex}\n}};\n\n"
        f"static const u32 wc25_rv32_pump[{len(pump_words)}] = {{\n"
        + "\n".join(pump_rows)
        + "\n};\n"
        f"/* Runtime cmd2->pump branch hook at WC_NONCE_ENTRY + 0x2e0U: 0x{hook_word:08x}U */\n"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--clang", default=shutil.which("clang", path="/opt/homebrew/opt/llvm/bin") or "clang")
    ap.add_argument("--linker", nargs="+", default=None)
    ap.add_argument(
        "--objcopy",
        default=shutil.which("llvm-objcopy", path="/opt/homebrew/opt/llvm/bin") or "llvm-objcopy",
    )
    ap.add_argument("--patch", type=Path, default=PATCH)
    ap.add_argument("--check", action="store_true", help="verify byte-for-byte match against driver-experimental.patch")
    ap.add_argument("--emit-c", action="store_true", help="print generated C array definitions to stdout")
    args = ap.parse_args()

    stub_image, pump_words, hook_word = build(args.clang, args.linker or default_linker(), args.objcopy)
    stub_sha = hashlib.sha256(stub_image).hexdigest()
    pump_bytes = struct.pack(f"<{len(pump_words)}I", *pump_words)
    pump_sha = hashlib.sha256(pump_bytes).hexdigest()

    if args.emit_c:
        print(emit_c(stub_image, pump_words, hook_word))
        return 0

    if args.check:
        exp_stub, exp_pump, exp_hook = extract_patch_arrays(args.patch)
        if stub_image != exp_stub:
            print(
                f"MISMATCH wc_nonce_text: built {len(stub_image)} B ({stub_sha[:16]}), "
                f"patch {len(exp_stub)} B ({hashlib.sha256(exp_stub).hexdigest()[:16]})",
                file=sys.stderr,
            )
            for idx in range(min(len(stub_image), len(exp_stub))):
                if stub_image[idx] != exp_stub[idx]:
                    print(f"  first diff at byte 0x{idx:x}: built=0x{stub_image[idx]:02x} patch=0x{exp_stub[idx]:02x}", file=sys.stderr)
                    break
            return 1
        if pump_words != exp_pump:
            print(
                f"MISMATCH wc25_rv32_pump: built {len(pump_words)} words ({pump_sha[:16]}), "
                f"patch {len(exp_pump)} words",
                file=sys.stderr,
            )
            for idx in range(min(len(pump_words), len(exp_pump))):
                if pump_words[idx] != exp_pump[idx]:
                    print(f"  first diff at word {idx} (0x{idx*4:x}): built=0x{pump_words[idx]:08x} patch=0x{exp_pump[idx]:08x}", file=sys.stderr)
                    break
            return 1
        if hook_word != exp_hook:
            print(f"MISMATCH cmd2 hook: built=0x{hook_word:08x} patch=0x{exp_hook:08x}", file=sys.stderr)
            return 1
        print(
            f"wc_nonce_text {len(stub_image)}B ({stub_sha[:16]}) + "
            f"wc25_rv32_pump {len(pump_words)}w ({pump_sha[:16]}) + "
            f"hook 0x{hook_word:08x} MATCH"
        )
        return 0

    print(f"wc_nonce_text {len(stub_image)} bytes sha256 {stub_sha}")
    print(f"wc25_rv32_pump {len(pump_words)} words ({len(pump_bytes)} bytes) sha256 {pump_sha}")
    print(f"cmd2->pump hook 0x{hook_word:08x}U")
    return 0


if __name__ == "__main__":
    sys.exit(main())
