# MT7927 Receive Blanking: Zeroed Samples In Raw IQ (2026-12-22)

At its own gain changes and packet detections the receiver replaces about 1.3 us of samples with exact
zeros (212 samples at 160 Msps) before they reach the capture path. Three register bits switch this off.
The driver now clears them before every capture and puts them back when SDR mode ends.

PCIe MT7927 on an ARM64 sensor (Gen3 x1), kernel 7.3.0, stock firmware. No identifiers are recorded here.

## Where the idea comes from

Found first by others on related chips; the MT7927 addresses and the measurements below are ours.

- **MT7921:** flipperdevices/BirriaSDR `319f720`, offered upstream as luigifcruz/BirriaSDR pull request 21:
  clear `0x83088200[22:21]`. Already in `third_party/birriasdr/`.
- **MT7922:** snokvist/mt-wifi-sdr `9008a0a`: clear `0x83000124[27:24]`.
- **MT7996:** h0m3us3r/w1700k-sdr: per band `+0x8d60[29]`, `+0x8550[1]`, `+0x8200[21]` and `[29]`.

## Bits on the MT7927

Zeroed stretches per second. Each row is 12 rounds, alternating between all states.

| Centre, rate | Stock | `0x8308_8d60[29]` = 0 | `0x8308_8200[21]` = 0 | Both |
|---|---|---|---|---|
| 2412 MHz, 80 Msps | 2,017 | 807 | 762 | **0** |
| 2462 MHz, 80 Msps | 1,351 | 767 | 508 | **0** |

| Centre, rate | Stock | `0x8318_8d60[29]` = 0 |
|---|---|---|
| 5250 MHz, 160 Msps | 509 | **0** |
| 5815 MHz, 160 Msps | 469 | **0** |

- The quiet level did not move: 33.3 and 35.1 dB at 2.4 GHz, 37.0 and 36.3 dB at 5 GHz, before and after.
- The firmware left the cleared bits alone, also over whole scans with retunes.
- `0x8318_xxxx` is the 5/6 GHz band, `0x8308_xxxx` the 2.4 GHz band.
- 6 GHz uses the same band registers and was not measured separately for blanks.

## With the driver change

- 0 zeroed stretches at 2412, 2437, 5250 and 5815 MHz with nothing else touching the registers.
- 40 snapshots at 320 Msps: no run of zeros.
- One-pass 5/6 GHz scans still take 1.57 s.
- After unbinding, the read-back of all three registers matched, so ordinary Wi-Fi gets the stock setting.
- All 26 mapping checks and the unbind under a reading process passed again.

## What it changes, and what it does not

- **Spectrum: false energy beside strong signals.** Writing one 212-sample hole into clean recordings during
  a very strong signal raised the quiet channels by 6.0 dB (median) and 17.1 dB (90th percentile); with a
  signal about 10 dB weaker, by 1.1 and 5.0 dB. That is a simulation. Real holes during a signal that
  strong occurred four times in the recordings, with a median rise of 4.2 dB. Elsewhere no rise was seen.
- **Scans: no measurable difference.** Nine scans each, alternating: 49.0 networks stock, 49.2 without
  blanking; damaged beacons 3.2% both times.
- **It does not lower the receiver's own noise.** The level of a quiet channel is unchanged.

## Gain freeze: a correction to the 2026-12-18 probe

`0x8310_0124[27:24]` (5/6 GHz) and `0x8300_0124[27:24]` (2.4 GHz) read `0xf` in stock state. Clearing them
also ends the blanking, and it **stops the automatic gain updates**. The earlier probe concluded that no
register written from the host does that; it had not tried these.

The gain stays at whatever value it had. In 5 GHz captures that was sometimes a high one, and strong
signals then clipped up to 545,000 samples a second. The driver does not use these bits. A usable gain
hold still needs a way to choose the value, so `supports_gain_hold` stays `false`.

## MT7925: not measured

The same behaviour is likely. No MT7925 was available to find or confirm its registers, so its capture
path is unchanged.
