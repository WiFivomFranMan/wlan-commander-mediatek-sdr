# Hardware Measurement Evidence

**Rule:** A profile row in `spec/capabilities.json` may only be marked `status: "measured"` when a recorded measurement exists in this directory. Unit tests and synthetic fixtures do not qualify RF accuracy, USB/PCIe sustained throughput, or register restoration.

All evidence files must be scrubbed of private lab identifiers (IPs, hostnames, MACs/BSSIDs, SSIDs, local paths).

## Recorded Evidence

- [a9000-usb2-usb3-2026-12-14.md](a9000-usb2-usb3-2026-12-14.md) — NETGEAR A9000 (`0846:9072`, MT7925U) USB 2 gated scan (40 Msps single-chain 4 B/sample + per-dwell FFT gating) and USB 3 SuperSpeed ungated regression across 20/40/80/160 Msps and 2.4/5/6 GHz.
