#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Fetch and SHA-256 verify pinned stock MediaTek firmware blobs and LICENCE.mediatek.
# Usage: ./firmware/fetch-firmware.sh [--verify-only] [output_dir]
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MANIFEST="$SCRIPT_DIR/firmware-manifest.json"
VERIFY_ONLY=0

if [[ "${1:-}" == "--verify-only" ]]; then
  VERIFY_ONLY=1
  shift
fi

OUT_DIR="${1:-$SCRIPT_DIR/blobs}"
mkdir -p "$OUT_DIR"

python3 - "$MANIFEST" "$OUT_DIR" "$VERIFY_ONLY" <<'PY'
import hashlib
import json
import os
import sys
import urllib.request
from pathlib import Path

manifest_path = Path(sys.argv[1])
out_dir = Path(sys.argv[2])
verify_only = sys.argv[3] == "1"

m = json.loads(manifest_path.read_text())
commit = m["linux_firmware_commit"]
base_url = m["base_url"].rstrip("/")

items = [
    ("LICENCE.mediatek", m["license"]["path"], m["license"]["sha256"]),
]
for f in m["files"]:
    items.append((f["path"], f["path"], f["sha256"]))

for label, rel_path, expected_sha in items:
    dest = out_dir / rel_path
    if not dest.exists():
        if verify_only:
            print(f"MISSING: {dest}", file=sys.stderr)
            sys.exit(1)
        dest.parent.mkdir(parents=True, exist_ok=True)
        url = f"{base_url}/{commit}/{rel_path}"
        print(f"Fetching {url} -> {dest}")
        urllib.request.urlretrieve(url, dest)
    got = hashlib.sha256(dest.read_bytes()).hexdigest()
    if got != expected_sha:
        print(f"SHA256 MISMATCH for {label}: expected {expected_sha}, got {got}", file=sys.stderr)
        sys.exit(1)
    print(f"OK  {got[:16]}  {rel_path}")
PY
