/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Luigi C.
 */
#ifndef BIRRIASDR_H
#define BIRRIASDR_H

#include <stddef.h>
#include <stdint.h>

#if defined(__GNUC__)
#pragma GCC visibility push(default)
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** Opaque receiver. Each handle owns its USB context and one Wi-Fi interface. */
typedef struct birriasdr_dev birriasdr_dev_t;

enum birriasdr_error {
    BIRRIASDR_OK = 0,
    BIRRIASDR_ERROR_INVALID = -1,
    BIRRIASDR_ERROR_NO_DEVICE = -2,
    BIRRIASDR_ERROR_ACCESS = -3,
    BIRRIASDR_ERROR_BUSY = -4,
    BIRRIASDR_ERROR_IO = -5,
    BIRRIASDR_ERROR_TIMEOUT = -6,
    BIRRIASDR_ERROR_NO_MEMORY = -7,
    BIRRIASDR_ERROR_UNSUPPORTED = -8,
    BIRRIASDR_ERROR_COLD_BOOT = -9,
    BIRRIASDR_ERROR_PROTOCOL = -10,
    BIRRIASDR_ERROR_OVERRUN = -11,
    BIRRIASDR_ERROR_STATE = -12
};

enum birriasdr_chipset {
    BIRRIASDR_CHIP_UNKNOWN,
    BIRRIASDR_CHIP_MT7921,
    BIRRIASDR_CHIP_MT7925
};

enum birriasdr_capability {
    BIRRIASDR_CAP_RX = 1u << 0,
    BIRRIASDR_CAP_RAW_GAIN = 1u << 1,
    BIRRIASDR_CAP_GAIN_DB = 1u << 2,
    BIRRIASDR_CAP_AGC = 1u << 3,
    BIRRIASDR_CAP_FILTER = 1u << 4,
    BIRRIASDR_CAP_ANTENNA = 1u << 5,
    BIRRIASDR_CAP_CALIBRATION = 1u << 6,
    BIRRIASDR_CAP_LIVE_GAIN = 1u << 7,
    BIRRIASDR_CAP_TUNING = 1u << 8,
    BIRRIASDR_CAP_LIVE_TUNING = 1u << 9,
    BIRRIASDR_CAP_FREQ_CORRECTION = 1u << 10,
    BIRRIASDR_CAP_CHANNEL_FILTER = 1u << 11
};

/** Discovery includes recognized but unimplemented devices (capabilities=0).
 * Indices are enumeration snapshots: unplugging a device can change them.
 * No firmware is loaded and no interface is claimed during enumeration.
 */
struct birriasdr_device_info {
    uint16_t vid, pid;
    uint8_t bus, address;
    enum birriasdr_chipset chipset;
    uint32_t capabilities;
    char name[96];
};

/** Raw hardware indices, deliberately distinct from calibrated gain in dB. */
struct birriasdr_gain {
    uint8_t lna;       /**< MT7972 range 0..5; 5 GHz needs 4..5 for full sensitivity. */
    uint8_t lpf;       /**< Filter-stage gain 0..13; does not select bandwidth. */
    uint8_t digital;   /**< Digital gain code 0..12. */
};

/** Measured gain of every raw index of each stage for one band, in tenths of a dB
 * relative to index 0. Stages add: the gain of a code set is lna + lpf + digital.
 */
struct birriasdr_gain_table {
    int16_t lna[8];
    int16_t lpf[16];
    int16_t digital[16];
    uint8_t lna_count, lpf_count, digital_count;
};

/** Last hardware operation reached; useful when a read fails before samples arrive. */
enum birriasdr_stage {
    BIRRIASDR_STAGE_IDLE,
    BIRRIASDR_STAGE_RESET,
    BIRRIASDR_STAGE_ROM,
    BIRRIASDR_STAGE_DOWNLOAD,
    BIRRIASDR_STAGE_CAPTURE,
    BIRRIASDR_STAGE_RF,
    BIRRIASDR_STAGE_GAIN,
    BIRRIASDR_STAGE_STREAM,
    BIRRIASDR_STAGE_VERIFY
};

/** Summary of the most recent read, available after read_async/read_sync returns.
 * A nonzero read result invalidates continuity of that capture, even if some
 * samples were already delivered. firmware_state 9 means the ICAP ring overran.
 * An automatically recovered read can return zero despite notified gaps.
 * Samples/packets/bytes accumulate across attempts; the remaining fields describe
 * the final attempt. Each recovery event snapshots the current acquisition.
 * Packets count received data events, including the final packet discarded at
 * a device gap, so packets times payload size can exceed delivered samples.
 */
struct birriasdr_stream_stats {
    uint64_t samples;
    uint64_t packets;
    uint64_t usb_bytes;
    uint32_t firmware_state;
    uint32_t dma_errors;
    enum birriasdr_stage stage;
    int reset_error;
};

/** Samples are interleaved native-endian int16_t I,Q in [-8192,8191] at the
 * native rates, and in [-32768,32767] at the decimated ones, as
 * birriasdr_get_full_scale() reports.
 * count and first_sample count COMPLEX samples, not scalar components/bytes.
 * The buffer is borrowed until callback return; copy it to retain it. At the
 * native rates there is no host-side averaging, decimation, left shifting, or
 * floating-point conversion; the channel-filtered path with the 20 MHz filter
 * only turns them by its offset (birriasdr_set_channel_filter). At 10 and 20 MSps
 * the device's capture packer drops samples before they reach the host.
 * Run callbacks promptly: a stalled consumer can overrun the device's SRAM.
 * The center-frequency setter/getter, tuning-range getter, raw-gain mode/code
 * setters, gain-code getter and cancel_async may be called from the callback;
 * other operations must wait until the read returns.
 * Prefer a control thread for updates so callbacks keep draining data.
 */
typedef void (*birriasdr_read_async_cb_t)(const int16_t *iq, uint32_t count,
                                        uint64_t first_sample, void *context);

/** Notification at a source gap or before a full acquisition restart.
 * A local source gap keeps firmware, USB and receiver settings running. A full
 * restart drains the preceding acquisition first. Fresh samples follow this
 * event and are NOT continuous with preceding samples. The number of missing
 * samples is unknown; no zeros or invented timestamps are inserted.
 */
struct birriasdr_recovery_event {
    uint64_t next_sample; /**< Total samples delivered in this read; not elapsed RF time. */
    uint32_t attempt;     /**< Recovery number starting at one, saturating at UINT32_MAX. */
    int error;           /**< Error that caused this discontinuity. */
    struct birriasdr_stream_stats previous; /**< Acquisition snapshot at the gap, with its fault state. */
};

/** Called on the read thread, with no library lock held and no samples in flight
 * to application callbacks. May call cancel_async or getters allowed during a
 * read. Live setters are also allowed, but return BUSY during full restart or
 * cancellation. A local gap retains the live control window. A notification
 * is not a guarantee of further samples; read_async reports final failure.
 */
typedef void (*birriasdr_recovery_cb_t)(const struct birriasdr_recovery_event *event,
                                      void *context);

/** Return a static library version string; never NULL. */
const char *birriasdr_get_version(void);

/** Return a static explanation for a library error; never NULL. */
const char *birriasdr_strerror(int error);

/** Return the number of recognized USB devices, or a negative error. */
int birriasdr_get_device_count(void);

/** Describe a recognized device without claiming it. Returns 0 or an error. */
int birriasdr_get_device_info(uint32_t index, struct birriasdr_device_info *info);

/** Claim a supported Wi-Fi USB interface without loading firmware yet.
 * The interface must be free of a kernel Wi-Fi driver. The library never
 * unloads drivers, power-cycles a hub, downloads vendor firmware, or writes
 * nonvolatile memory. Startup may reset USB to recover a previous failure;
 * a reset that invalidates the handle returns NO_DEVICE. A retained vendor
 * patch is rejected when reading.
 * On failure *dev is NULL. Currently only COMFAST 3574:6211 is qualified.
 */
int birriasdr_open(birriasdr_dev_t **dev, uint32_t index);

/** Release the handle. Returns BUSY during a read; cancel and join it first.
 * The Wi-Fi kernel driver is not rebound (that could load vendor firmware).
 */
int birriasdr_close(birriasdr_dev_t *dev);

/** Return this backend's implemented capability bits, or 0 for NULL. */
uint32_t birriasdr_get_capabilities(const birriasdr_dev_t *dev);

/** Return inclusive command limits in Hz. Returns UNSUPPORTED if unknown.
 * These are programming limits, not guaranteed RF sensitivity or passband
 * coverage. The interval may contain gaps; use get_tuning_band for each
 * contiguous band. Safe during a read.
 */
int birriasdr_get_tuning_range(const birriasdr_dev_t *dev, uint64_t *minimum_hz,
                              uint64_t *maximum_hz);

/** Return contiguous band `index` in Hz, starting at 0. Returns INVALID past the
 * last band and UNSUPPORTED for a band this board cannot reach. Live retunes
 * may cross bands. Safe during a read.
 */
int birriasdr_get_tuning_band(const birriasdr_dev_t *dev, uint32_t index,
                              uint64_t *minimum_hz, uint64_t *maximum_hz);

/** Set a requested center in Hz, without channel-number rounding or host mixing.
 * The MT7921 bands are 2156000000..2610000000 and 4500000000..7125000000 Hz,
 * inclusive, with nominal 28.6102294921875 and 47.6837158203125 Hz hardware
 * steps; frequency accuracy is uncalibrated. Requests in the gap are UNSUPPORTED.
 * While idle, stage the center for the next read. With CAP_LIVE_TUNING, apply it
 * during capture without restarting ICAP/DMA or downloading firmware. Calls
 * serialize with gain and lifecycle controls; startup/shutdown may return BUSY.
 * During capture, success means calibration completed, known diagnostic rails
 * were absent and frequency readback passed. It does not prove PLL lock or settling.
 * Samples during a retune are disturbed; phase is not continuous. Queued data
 * can still belong to the old center after return. No exact sample boundary is
 * reported. A failed hardware retune attempts rollback and stops the acquisition;
 * enabled recovery can then restart with the preceding committed frequency.
 * An out-of-range request returns UNSUPPORTED without disrupting a live stream.
 */
int birriasdr_set_center_freq(birriasdr_dev_t *dev, uint64_t frequency_hz);

/** Return the last committed requested center in Hz, including during capture;
 * not a calibrated RF measurement or the center of buffered samples. Zero if NULL.
 */
uint64_t birriasdr_get_center_freq(const birriasdr_dev_t *dev);

/** Stage complex samples/second. MT7921 accepts 10000000, 20000000, 40000000
 * and 80000000. The sampled span equals the rate, using nominal 20, 40 or 80 MHz
 * analog and digital settings. 10 MSps uses the 20 MHz analog setting with a
 * narrower, about 10 MHz digital filter, which suppresses, but does not remove,
 * energy from just outside the span. USB load is about 80, 160, 160 and
 * 320 MB/s: the device pads samples at 10 and 20 MSps. Preparation reads back
 * the filter fields it owns and the rate-dependent capture bits, but cannot
 * confirm that the 10, 20 and 80 MSps digital class latch took effect.
 * This is not a calibrated passband or an alias-rejection guarantee.
 * 5000000, 2500000, 1250000 and 625000 run the hardware at 10 MSps and halve
 * it on the host, one half-band filter per halving: passband the inner 80
 * percent of the span, stopband 92.8 dB down, and two more bits of output.
 * 20 and 40 MSps use the channel-filtered path by default; see
 * birriasdr_set_channel_filter().
 */
int birriasdr_set_sample_rate(birriasdr_dev_t *dev, uint32_t samples_per_second);

/** With CAP_CHANNEL_FILTER, choose the receive path at 20 and 40 MSps for the
 * next read: 1, the default, takes the samples after the chip's Wi-Fi channel
 * filter; 0 the stock taps. Measured with a carrier swept past the span edge:
 *
 *   rate     path       -1 dB        -3 dB        folded in at the edge / 1.2x
 *   20 MSps  stock      +-7.7 MHz    +-9.7 MHz    -4 dB / -9 dB
 *   20 MSps  filtered   +-7.9 MHz    +-8.3 MHz    -80 dB, -29 dB at +10 MHz / below -70 dB
 *   40 MSps  stock      +-15.6 MHz   +-19.2 MHz   -4 dB / -9 dB
 *   40 MSps  filtered   +-13.4 MHz   +-13.7 MHz   -41 to -48 dB / below -54 dB
 *
 * The filtered path arrives as both chains at 40 MSps a chain, 320 MB/s, so it
 * is used only when the host takes bursts of 3 or more from the data endpoint
 * (tools/flipper-one/birria_burst); without them both rates use the stock path.
 * At 20 MSps the chip's 20 MHz channel filter sits 1.25 MHz below its LO, so the
 * library tunes 1.25 MHz high, turns the samples back and halves them with a
 * 27-tap half-band stage: the passband is centered on the requested frequency, the
 * output has two more bits (full scale 32768, birriasdr_get_full_scale) and the
 * chip's DC notch and LO leakage sit at +1.25 MHz, a dip of about 5 dB at +1.1.
 * 10 MSps and below and 80 MSps always use the stock path. Returns UNSUPPORTED
 * for 1 on a backend without the capability, BUSY during a read.
 */
int birriasdr_set_channel_filter(birriasdr_dev_t *dev, int enabled);

/** The channel-filter setting, 1 or 0. */
int birriasdr_get_channel_filter(const birriasdr_dev_t *dev);

/** 1 when the next read will use the channel-filtered path: the setting is on
 * and either two chains are set, or the rate is 20 or 40 MSps and the host bursts.
 */
int birriasdr_get_channel_filter_active(const birriasdr_dev_t *dev);

/** Return the nominal configured complex sample rate, or 0 for NULL. */
uint32_t birriasdr_get_sample_rate(const birriasdr_dev_t *dev);

/** The sample value of full scale at the set rate: 8192 at the native rates,
 * 32768 at the decimated ones, whose samples carry two more bits.
 */
uint32_t birriasdr_get_full_scale(const birriasdr_dev_t *dev);

/** The USB endpoint burst the next read programs, 1 to 15, or 0 for the
 * BIRRIA_BURST environment variable, else the ROM's setting. A burst above the
 * ROM's takes effect only when the device's configuration descriptor advertises
 * it, as mt7921-sdr-hold arranges on a Flipper One. Idle handles only.
 */
int birriasdr_set_usb_burst(birriasdr_dev_t *dev, unsigned burst);

/** The burst the next read programs, from the setting or BIRRIA_BURST; 0 keeps the ROM's. */
unsigned birriasdr_get_usb_burst(const birriasdr_dev_t *dev);

/** The CPUs the library's threads run on, and a read's calling thread until the
 * read returns, from the next read: a list such as "4-7" or "0,2", "" to leave
 * them unpinned, or NULL for the BIRRIA_CPUS environment variable. Pinning
 * applies on Linux only. Idle handles only.
 */
int birriasdr_set_cpus(birriasdr_dev_t *dev, const char *list);

/** The CPU list in effect, from the setting or BIRRIA_CPUS; "" when unpinned. */
const char *birriasdr_get_cpus(const birriasdr_dev_t *dev);

/** Set gain mode: 1 forces the requested indices, 0 is automatic. With CAP_AGC
 * automatic mode runs the library's AGC by default (see set_agc_mode), which
 * keeps the indices forced and moves them; get_gain_codes reports its choice.
 * Otherwise automatic mode releases the overrides to the chip, which is not a
 * claim of complete closed-loop AGC control.
 * While idle, settings apply at the next read. With CAP_LIVE_GAIN, a running
 * capture changes registers synchronously without rebooting or stopping ICAP.
 * Calls serialize with startup/cleanup; BUSY means no live control window is
 * available. Backends without live support return UNSUPPORTED during capture.
 * The update can take milliseconds and spans multiple register writes. Success
 * confirms readback, not an exact sample boundary: buffered samples may precede
 * the change and samples during the transition are not gain-calibrated.
 * A hardware update failure stops that acquisition and leaves cleanup to the
 * reader, which may automatically restart if set_recovery was enabled.
 */
int birriasdr_set_tuner_gain_mode(birriasdr_dev_t *dev, int manual);

/** Set manual LNA/LPF/digital indices. Requires manual mode. The same idle/live
 * semantics as set_tuner_gain_mode apply. The backend preserves unrelated fields,
 * verifies readbacks and restores the preceding settings if an update fails.
 */
int birriasdr_set_gain_codes(birriasdr_dev_t *dev, const struct birriasdr_gain *gain);

/** Read committed gain codes and mode, including during capture. These are
 * requested values while idle, not an instantaneous AGC or RF gain readback.
 */
int birriasdr_get_gain_codes(birriasdr_dev_t *dev, struct birriasdr_gain *gain,
                            int *manual);

/** Copy the measured stage table of the band holding the current center. With
 * CAP_GAIN_DB; UNSUPPORTED for a band without measurements. Retuning to the
 * other band changes the table but keeps the committed codes.
 */
int birriasdr_get_gain_table(const birriasdr_dev_t *dev, struct birriasdr_gain_table *table);

/** Set the total gain in tenths of a dB above all-zero codes, for the current
 * band. Requires manual mode, like set_gain_codes. The nearest reachable total
 * is used, filling the LNA first, then the filter stage, then digital gain,
 * since gain early in the chain gives the best sensitivity.
 */
int birriasdr_set_tuner_gain(birriasdr_dev_t *dev, int tenths_db);

/** The DC offset the current stream carries, in sample units (full scale 8192),
 * estimated from the delivered samples. The chip notches DC in hardware; what is
 * left is truncation in the digital gain stage, up to about -2 on I and Q at
 * digital code 12 and none at 0 and 6. The estimate restarts when the digital
 * code changes and settles to about 0.1 within 50 ms. Delivered samples are not
 * changed; subtract it from them, as the Soapy module does for CF32.
 */
int birriasdr_get_dc_offset(const birriasdr_dev_t *dev, float *i, float *q);

/** Report the codes set_tuner_gain would apply for this request in the current
 * band, without applying them; for front ends that store codes while automatic.
 */
int birriasdr_tuner_gain_codes(const birriasdr_dev_t *dev, int tenths_db,
                               struct birriasdr_gain *gain);

/** List the reachable totals of set_tuner_gain for the current band, ascending,
 * in tenths of a dB, about one dB apart. Fills at most capacity entries and
 * returns how many there are; gains may be NULL to ask for the count.
 */
int birriasdr_get_tuner_gains(birriasdr_dev_t *dev, int *gains, size_t capacity);

/** Choose what automatic gain mode does, with CAP_AGC. 1, the default, runs the
 * library's AGC on the measured gain, LNA first, keeping the RMS level between
 * about -30 and -12 dB of full scale: 6 dB down at once when the level is above
 * that or a sample nears full scale, which also holds the gain there for
 * 500 ms after the last such sample; below it, 1 dB up every 100 ms, and more
 * than 12 dB below it 6 dB every 20 ms, except within 2 s of such a sample. 0 releases the overrides
 * to the chip instead. Bands without a measured table leave the codes as they
 * are under 1. Same idle/live rules as set_tuner_gain_mode.
 */
int birriasdr_set_agc_mode(birriasdr_dev_t *dev, int enabled);

/** Choose the receive filter, with CAP_FILTER. Each sample rate has fixed filter
 * widths to choose from (get_tuner_bandwidths): the smallest at least
 * bandwidth_hz wide is used, and 0, the default, or a wider request gets the
 * widest, which matches the span. Applies at the next read; BUSY during
 * capture. They are nominal channel filters, not brick walls; see
 * docs/mt7921.md for their measured shapes.
 */
int birriasdr_set_tuner_bandwidth(birriasdr_dev_t *dev, uint32_t bandwidth_hz);

/** The filter width in Hz the next or current read uses at the set sample rate. */
uint32_t birriasdr_get_tuner_bandwidth(const birriasdr_dev_t *dev);

/** List the filter widths in Hz the set sample rate can use, ascending.
 * Fills at most capacity entries and returns how many there are; widths may
 * be NULL to ask for the count.
 */
int birriasdr_get_tuner_bandwidths(const birriasdr_dev_t *dev, uint32_t *widths, size_t capacity);

/** Correct the tuning for a reference crystal that is ppm parts per million off,
 * positive when it runs fast, as rtl-sdr does; -1000 to 1000. The synthesizer is
 * programmed for center / (1 + ppm / 1e6) while get_center_freq keeps reporting
 * the requested center. The sample clock shares the crystal and keeps its error.
 * With CAP_FREQ_CORRECTION; while idle it applies at the next read, and during
 * capture it retunes under the same rules as set_center_freq.
 */
int birriasdr_set_freq_correction(birriasdr_dev_t *dev, int ppm);
int birriasdr_get_freq_correction(const birriasdr_dev_t *dev);

#define BIRRIASDR_ANTENNA_AUTO 0xffu

/** Choose the receive chain, with CAP_ANTENNA: 0, the default, or 1 below
 * get_antenna_count. Each chain has its own antenna connector; which one is the
 * board's to say. Applies at the next read; BUSY during capture. Gain codes
 * apply to the chosen chain, and the gain table holds for both.
 *
 * BIRRIASDR_ANTENNA_AUTO keeps both chains receiving at the same gain codes and
 * captures the one with more power: measured for about 15 ms each at the start
 * of a read, before any sample is delivered, and again after each retune, when
 * the samples of those 40 ms can come from either chain. read_sync skips the
 * first comparison and captures the chain birriasdr_get_antenna reports.
 */
int birriasdr_set_antenna(birriasdr_dev_t *dev, unsigned antenna);
/** The chain captured: the chosen one, or the automatic choice so far. */
unsigned birriasdr_get_antenna(const birriasdr_dev_t *dev);
/** 1 while the antenna is automatic. */
int birriasdr_get_antenna_auto(const birriasdr_dev_t *dev);
unsigned birriasdr_get_antenna_count(const birriasdr_dev_t *dev);

/** Reserved: apply volatile calibration coefficients. UNSUPPORTED until their
 * format, routing and calibration procedure are decoded. Never programs eFuse.
 */
int birriasdr_set_calibration(birriasdr_dev_t *dev, const void *data, size_t length);

/** Clear host statistics while idle. Each read starts a fresh hardware capture;
 * this operation does not pretend to flush an active ICAP stream.
 */
int birriasdr_reset_buffer(birriasdr_dev_t *dev);

/** Enable automatic recovery for read_async; configure only while idle.
 * max_restarts is the device/transport fault budget per read call. A nonzero
 * budget requires a callback so discontinuities cannot be hidden. Zero disables
 * recovery and removes the callback (default).
 * Overruns, transient transport errors and failed live configuration updates
 * restart with the last committed settings. Explicit cancellation always wins.
 * With recovery enabled, clean device/host queue overruns report gaps and keep
 * restarting without spending this budget. An overrun with a failed reset,
 * DMA error or live-control failure still spends a bounded retry. The attempt
 * counter includes all recovery notifications, including clean overruns.
 * The MT7921 firmware recovers source overruns without reloading, resetting USB
 * or reapplying RF settings. The host retains one raw packet until the next
 * data event or clean terminal state confirms it. A gap discards that packet
 * and flushes the validated prefix before notifying, so buffers never span gaps.
 * A full host queue pauses resubmission and preserves completed USB bytes in
 * existing transfer buffers. The resulting device backpressure may cause a
 * notified source gap, but does not discard host framing or grow the queue.
 * Device removal, permissions, retained vendor patches and invalid/unsupported
 * requests are not retried. Fault-budget exhaustion returns the last capture error.
 * Finite read_sync calls remain strict and never splice separate acquisitions.
 */
int birriasdr_set_recovery(birriasdr_dev_t *dev, uint32_t max_restarts,
                          birriasdr_recovery_cb_t callback, void *context);

/** Capture an exact finite number of complex samples into I,Q int16_t pairs.
 * count must be a positive multiple of 2048, with room for 2*count int16_t's.
 * *n_read is initialized to zero and reports any prefix even on error. Samples
 * are continuous only within one successful call; consecutive calls restart
 * the acquisition program and must not be concatenated as a continuous stream.
 */
int birriasdr_read_sync(birriasdr_dev_t *dev, int16_t *iq, uint32_t count,
                       uint32_t *n_read);

/** Stream until cancel_async, device loss, or an unrecovered hardware/protocol error.
 * Like librtlsdr, this blocks the calling thread while asynchronous USB reads
 * run. transfer_count=0 selects 64 queued transfers, or 256 on macOS.
 * Allowed values are 4..256. On Linux a depth past what usbfs_memory_mb
 * allows, about 119 at its default 16 MiB, is lowered to fit.
 * buffer_samples=0 selects 16384; otherwise use a multiple of 2048, <=262144.
 * A final callback may be shorter. Cancellation drains submitted device
 * packets before returning; callbacks can still arrive after cancellation.
 * Returns 0 for a clean cancel, otherwise a negative error. Recovery is opt-in
 * through set_recovery and always reports a gap before another acquisition.
 * With recovery enabled, cancellation at a clean overrun also returns 0.
 * first_sample remains a cumulative delivered count across those gaps, not an
 * RF timestamp. Final statistics accumulate samples/packets/bytes over attempts;
 * firmware state, stage, DMA and reset errors describe the final attempt.
 * Without recovery enabled, no samples are silently skipped; check the return
 * value before treating a capture as valid.
 */
int birriasdr_read_async(birriasdr_dev_t *dev, birriasdr_read_async_cb_t callback,
                        void *context, uint32_t transfer_count,
                        uint32_t buffer_samples);

/** Two-chain samples: iq[0] holds count samples of chain 0 and iq[1] of chain 1,
 * taken at the same instants from one LO. Same rules as birriasdr_read_async_cb_t.
 * The phase between the chains is steady within a read (measured 0.2 degrees
 * standard deviation over 0.2 s) but differs from read to read, so direction
 * finding needs a calibration in each read.
 */
typedef void (*birriasdr_read_multi_cb_t)(const int16_t *const *iq, unsigned channels,
                                          uint32_t count, uint64_t first_sample, void *context);

/** Choose the receive chains for the next read: 1 (chain 0) or 2 (chain 1) use
 * the single-chain reads, like set_antenna; 3 captures both and needs
 * birriasdr_read_async_multi(). UNSUPPORTED where the backend has one chain.
 */
int birriasdr_set_channels(birriasdr_dev_t *dev, unsigned mask);

/** The chains the next read captures: 1, 2 or 3. */
unsigned birriasdr_get_channels(const birriasdr_dev_t *dev);

/** Stream both chains, set with birriasdr_set_channels(dev, 3), at 40 or 20 MSps
 * a chain. Both use the two-chain format at 40 MSps a chain, 320 MB/s, so the
 * host must take bursts of 3 or more (tools/flipper-one/birria_burst); 20 MSps
 * keeps every other sample on the host, after the chip's 20 MHz channel filter
 * (the channel-filter offset applies, as at single-chain 20 MSps). With the
 * channel filter off the chains come from the stock taps, only filtered to the
 * rate's profile. UNSUPPORTED for other rates or without the burst; otherwise
 * the same contract as birriasdr_read_async().
 */
int birriasdr_read_async_multi(birriasdr_dev_t *dev, birriasdr_read_multi_cb_t callback,
                               void *context, uint32_t depth, uint32_t buffer_samples);

/** Request cancellation concurrently with read_async/read_sync or its callback.
 * Live gain/tuning operations are also allowed as documented above. Not async-signal-safe:
 * signal handlers should set their own flag, then cancel from a normal thread.
 * Repeated cancellation is harmless; returns STATE if no read is active.
 */
int birriasdr_cancel_async(birriasdr_dev_t *dev);

/** Copy final statistics while idle; returns BUSY until the read has returned. */
int birriasdr_get_stream_stats(birriasdr_dev_t *dev,
                             struct birriasdr_stream_stats *stats);

/* All functions return 0 on success unless their comments say otherwise.
 * The center-frequency setter/getter, tuning-range getter, raw-gain mode/code
 * setters, gain-code getter and cancel_async may run concurrently with a read
 * and with each other. Callers must serialize all other operations on a handle,
 * including close after joining BOTH the reader and any control threads.
 * Different handles may be used independently from different threads.
 */
#ifdef __cplusplus
}
#endif
#if defined(__GNUC__)
#pragma GCC visibility pop
#endif
#endif
