# MT7925 (`14c3:7925`): receiver fixes and fast BSSID scan (2026-12-22)

First hardware measurements of the fast scan on the MT7925, and three driver faults found on the way. Kernel 7.3.0, driver and tools of this
change. No identifiers are recorded here; networks were matched by BSSID in private files.

## 1. Nearly deaf on 2.4 GHz after some mode changes

The driver restarts the receiver once, at the first tune. When that happened on a 2.4 GHz channel, about one time in four the gain control then
followed the other receive path: every 2.4 GHz sample was clipped and nothing decoded until SDR mode was entered again.

| | Mode changes | Deaf |
|---|---:|---:|
| Before | 27 | 7 |
| First restart done on 5250 MHz, then tuned to 2.4 GHz | 20 | 0 |

Doing the same by hand on a deaf radio cured it four times out of four.

## 2. Gain stuck low, and samples zeroed at gain changes

The gain bits and the blanking described for the [MT7927](mt7927-receive-blanking-2026-12-22.md) exist here too and are handled the same way. The
stuck gain cost 10 to 17 dB.

## 3. The spectrum after a burst

A burst left registers changed that the snapshot path also uses. The spectrum after it read 18 to 30 dB low or stopped. The driver now puts the
registers back before the next snapshot; spectra before and after bursts of every width are the same.

## 4. Levels

At full gain the offsets -107.5 dB (2.4 GHz), -116.3 dB (5 GHz) and -115.3 dB (6 GHz) agree with the card's own signal levels for the same access
points within 3 to 5 dB. The chip lowers its gain by about 13 dB when a strong packet arrives, and other signals then read that much low. In
the scans below the medians were 13, 10.5 and 6 dB low. No setting was found that holds the gain.

## 5. Fast scan beside a passive scan

`wc-mt7925-scan` with default settings, ten runs each. The passive reference is one beacon interval on each of 11 + 28 channels (2.4 and 5 GHz)
and 15 channels of 6 GHz on the same card, three runs. It is not the 84-channel reference of the first
[MT7927 measurement](mt7927-fast-bssid-scan-2026-12-22.md).

| Median networks found | 2.4 GHz | 5 GHz | 6 GHz | Time |
|---|---:|---:|---:|---:|
| MT7925, fast scan (100 channels) | 17.5 | 41 | 5.5 | 3.3 s |
| MT7925, passive | 23 | 45 | 5 | 17.4 s |
| MT7927, fast scan (100 channels) | 27.5 | 45.5 | 5 | 2.0 s |
| MT7927, passive | 26 | 46 | 6 | 17.5 s |

- The MT7925 misses the weaker networks of 2.4 GHz. Two scans together find 20 there and 44 on 5 GHz (`--passes 2`).
- The two cards are in different places and see different networks. The MT7925's place has about 15 dB more 2.4 GHz noise.

## 6. 2.4 GHz is recorded last

Three decoders working on the 2.4 GHz block of a 4 x Cortex-A76 host while the next block was recorded spoiled that block: 5 to 12 networks on
5180-5320 MHz against 22. The saved samples were noisy and decoded no better later. With 2.4 GHz last it is 22, whatever the number of decoders.

More than two decoders on the 2.4 GHz block are slower than two (whole scan 2.34 s against 1.96 s), because its 13 channels do not fit the cache.

## Not measured

- Whether the two halves of a two-chain MT7925 capture on 5 and 6 GHz are separate receive chains.
