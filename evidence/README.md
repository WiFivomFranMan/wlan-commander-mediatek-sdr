# Hardware Measurement Evidence

**Rule:** A profile row in `spec/capabilities.json` may only be marked `status: "measured"` when a recorded measurement exists in this directory. Unit tests and synthetic fixtures do not qualify RF accuracy, USB/PCIe sustained throughput, or register restoration.

All evidence files must be scrubbed of private lab identifiers (IPs, hostnames, MACs/BSSIDs, SSIDs, local paths).

## Recorded Evidence

- [a9000-usb2-usb3-2026-12-14.md](a9000-usb2-usb3-2026-12-14.md) — NETGEAR A9000 (`0846:9072`, MT7925U) USB 2 gated scan (40 Msps single-chain 4 B/sample + per-dwell FFT gating) and USB 3 SuperSpeed ungated regression across 20/40/80/160 Msps and 2.4/5/6 GHz.
- [ble-802154-one-window-2026-12-22.md](ble-802154-one-window-2026-12-22.md) — MT7925 and MT7927 Bluetooth LE advertising, IEEE 802.15.4 and channel state from one 80 MHz window over all of 2.4 GHz: counts beside a Bluetooth adapter, weakest decodable level.
- [mt7925-receiver-fixes-2026-12-22.md](mt7925-receiver-fixes-2026-12-22.md) — MT7925 faults on 2.4 GHz entry, gain and spectrum after a burst; estimated levels; fast scan of 2.4/5/6 GHz beside a passive scan on both chips.
- [mt7927-ble-802154-reception-2026-12-22.md](mt7927-ble-802154-reception-2026-12-22.md) — MT7927 Bluetooth LE advertising and IEEE 802.15.4 reception: counts per channel beside an ordinary Bluetooth adapter, weakest decodable level, listening share, and two known faults.
- [mt7927-fast-bssid-scan-2026-12-22.md](mt7927-fast-bssid-scan-2026-12-22.md) — MT7927 scan of all 5/6 GHz channels from raw IQ in 1.57 s beside a 25.5 s passive scan on the same card: networks found by signal level, and late chunks.
- [mt7927-receive-blanking-2026-12-22.md](mt7927-receive-blanking-2026-12-22.md) — MT7927 samples the receiver zeroes at gain changes and packet detections: up to 2,017 holes a second stock, none with three register bits cleared; effect on spectrum and scans; bits that freeze the gain.
