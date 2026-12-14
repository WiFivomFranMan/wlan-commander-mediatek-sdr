#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Pre-commit privacy and repository hygiene scanner for wlan-commander-mediatek-sdr.

Fails (exit 1) if any tracked or working-tree file contains:
- Private/lab IPv4 addresses (10.x, 192.168.x, 172.16-31.x, 100.64-127.x Tailscale CGNAT)
- Known lab hostnames, user names, domains, or local home paths
- Private PCAPAI source paths or identifiers
- Forbidden binary artifacts (.ko, .bin, .elf, .exe, .dylib, .so, .pcap, .pcapng)
- GitHub Actions workflow files (.github/workflows/)
"""
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

SKIP_DIRS = {".git", "build", "__pycache__", ".pytest_cache"}
SELF_REL = Path("scripts/privacy-scan.py")

FORBIDDEN_EXTENSIONS = {
    ".ko", ".bin", ".elf", ".exe", ".dll", ".dylib", ".so", ".a",
    ".pcap", ".pcapng", ".img", ".raw", ".mux", ".iq",
}

PATTERNS = [
    ("private_ipv4_10", re.compile(r"\b10\.\d{1,3}\.\d{1,3}\.\d{1,3}\b")),
    ("private_ipv4_192", re.compile(r"\b192\.168\.\d{1,3}\.\d{1,3}\b")),
    ("private_ipv4_172", re.compile(r"\b172\.(1[6-9]|2\d|3[01])\.\d{1,3}\.\d{1,3}\b")),
    ("tailscale_cgnat", re.compile(r"\b100\.(6[4-9]|[7-9]\d|1[01]\d|12[0-7])\.\d{1,3}\.\d{1,3}\b")),
    ("lab_host_a7z", re.compile(r"\bA7[ZS]\b", re.IGNORECASE)),
    ("lab_host_ramslammer", re.compile(r"ram[-_ ]?slammer", re.IGNORECASE)),
    ("lab_host_fred", re.compile(r"\bFred\b")),
    ("lab_host_evo", re.compile(r"\bEVO\b")),
    ("lab_host_nuc", re.compile(r"\bNUC\b")),
    ("lab_host_nanopi_id", re.compile(r"(nanopi-9f7c92|9f7c92|9fc262|WC-nanopi)", re.IGNORECASE)),
    ("local_path_mac", re.compile(r"/Users/[A-Za-z0-9._-]+")),
    ("local_path_win", re.compile(r"[A-Za-z]:\\Users\\[A-Za-z0-9._-]+")),
    ("personal_name", re.compile(r"\bkevin(franman)?\b", re.IGNORECASE)),
    ("personal_domain", re.compile(r"(wlangeeks|franzen)", re.IGNORECASE)),
    ("lab_cred_ssh", re.compile(r"(wlanpi@|sshpass)", re.IGNORECASE)),
    ("pcapai_private_path", re.compile(r"(pcapai-core/|pcapai-desktop/|pcapai-standalone/)", re.IGNORECASE)),
]

# Known harmless matches (e.g. RFC/test dummy MACs or compiler macros are already excluded by word boundaries)
ALLOWLIST_LINES = [
    # Third-party BirriaSDR docs/comments do not contain private lab strings; keep allowlist empty by default.
]


def scan() -> int:
    errors = []

    gh_wf = ROOT / ".github" / "workflows"
    if gh_wf.exists():
        errors.append(f"FORBIDDEN: GitHub Actions directory exists: {gh_wf.relative_to(ROOT)}")

    for dp, dns, fns in os.walk(ROOT):
        dns[:] = [d for d in dns if d not in SKIP_DIRS and not d.startswith("build-")]
        for fn in sorted(fns):
            fp = Path(dp) / fn
            rel = fp.relative_to(ROOT)
            if rel == SELF_REL:
                continue

            if fp.suffix.lower() in FORBIDDEN_EXTENSIONS:
                errors.append(f"FORBIDDEN BINARY: {rel}")
                continue

            try:
                raw = fp.read_bytes()
            except OSError as exc:
                errors.append(f"READ ERROR: {rel}: {exc}")
                continue

            # Reject accidental NUL-bearing binary files
            if b"\x00" in raw:
                errors.append(f"BINARY FILE (NUL bytes): {rel}")
                continue

            text = raw.decode("utf-8", errors="replace")
            for ln, line in enumerate(text.splitlines(), 1):
                for name, rx in PATTERNS:
                    if rx.search(line):
                        errors.append(f"{rel}:{ln}: [{name}] {line.strip()[:140]}")

    if errors:
        print(f"privacy-scan FAILED with {len(errors)} finding(s):", file=sys.stderr)
        for e in errors[:100]:
            print("  " + e, file=sys.stderr)
        if len(errors) > 100:
            print(f"  ... (+{len(errors) - 100} more)", file=sys.stderr)
        return 1

    print("privacy-scan PASSED (0 findings)")
    return 0


if __name__ == "__main__":
    sys.exit(scan())
