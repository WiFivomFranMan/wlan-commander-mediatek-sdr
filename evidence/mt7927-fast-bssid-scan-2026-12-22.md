# MT7927 Fast BSSID Scan From Raw IQ (2026-12-22)

`wc-mt7925-scan` against an ordinary passive monitor-mode scan **on the same card and antennas**, in
alternation, on an ARM64 sensor (4 x Cortex-A76, PCIe Gen3 x1). Kernel 7.3.0, driver and tool from
this change. No identifiers are recorded here; networks were matched by BSSID in private files.

- **Passive reference:** 84 channels of 20 MHz (5180-5320, 5500-5720, 5745-5825, 5955-7115), one
  beacon interval of listening on each, two receive chains.
- **SDR scan:** 12 blocks of 160 MHz at 160 Msps, 108 ms each, one receive chain. Covers the same 84
  channels and 5845, 5865 and 5885.
- **Order:** three rounds of 1 passive scan, then SDR scans of 1, 2, 1, 2, 1, 1 passes.

## Result

55 networks were seen in total. The SDR scan never reported one the passive scan had not seen.

| Scan | Runs | Time (median, range) | Networks found | All 55 | -85 dBm or stronger (49) |
|---|---|---|---|---|---|
| Passive | 3 | 25.53 s (25.42-25.63) | 50, 54, 55 | 96.4% | 98.6% |
| SDR, 1 pass | 12 | **1.57 s** (1.56-1.58) | 45-51, median 48.5 | 88.0% | 97.6% |
| SDR, 2 passes | 6 | **3.05 s** (3.05-3.07) | 49-51 | 90.9% | 99.0% |

Share of networks found per scan, by strongest passive signal level:

| Level | Networks | Passive | SDR, 1 pass | SDR, 2 passes |
|---|---|---|---|---|
| -60 dBm or stronger | 27 | 100% | 98.8% | 98.8% |
| -75 to -60 dBm | 17 | 96.1% | 98.5% | 100% |
| -85 to -75 dBm | 5 | 100% | 88.3% | 96.7% |
| below -85 dBm | 6 | 77.8% | 9.7% | 25.0% |

Below -85 dBm the passive scan is clearly better: it combines two receive chains, the 160 Msps stream
carries one. One beacon that both scans miss at times is not sent every interval: the recorded
samples show an idle channel at its expected time.

## Capture

- 342 bursts of the benchmark (12 x 12 + 6 x 24, and one buffer-allocation burst per handle and run):
  335 without a late chunk, 7 with 1 to 5 late chunks out of 8,438.
- After the benchmark the driver gained the MT7925 burst path and a fix to how it counts mappings.
  Eleven further scans with it took 1.56-1.58 s.
- Per block 108 ms of samples in 122-123 ms: about 10 ms retune, the rest burst setup.
- Copying a finished burst to user space while the next one was captured made **every** burst late by
  83 to 927 chunks. The buffers are therefore mapped, never copied.
- `dma_alloc_pages()` instead of `GFP_DMA32` pages: on a host whose PCIe window is the first 2 GB,
  the old buffers went through the 64 MB swiotlb and long bursts failed with `-ENOMEM`.
- The slot has to run at Gen3 (8 GT/s). At Gen2 x1 the link cannot carry 640 MB/s.

## Mapping checks

26 checks passed: writable, private, oversize, offset and second mappings refused; mapped bytes equal
read bytes; no capture into a mapped burst, also after a move or a partial unmap; mapping valid after
`close()`; not inherited by a child. Killing the tool in mid-capture and unbinding the driver under a
reading process (it gets `SIGBUS`) left no kernel warning and no lost memory, and the card scanned
again after a rebind.

## MT7925: not measured

No MT7925 was available. Its 80 Msps burst of a beacon interval and the 22-block plan compile and are
untested on hardware. The decoder half is checked: a 160 Msps MT7927 recording, filtered to 24 blocks
of 80 Msps, gave the same 50 networks as the original and took 0.75 s on two cores.
