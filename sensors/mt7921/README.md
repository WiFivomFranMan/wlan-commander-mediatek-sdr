# Experimental USB MT7921 wideband receiver

Standalone sensor C code under MIT and BSD-3-Clause-Clear licenses, imported from the
separate sensor VM experiment. This contains no mobile app or packet-analysis engine code.
The BirriaSDR snapshot combines upstream `3b227724` with `flipperdevices/BirriaSDR`
`flipper-devel` upgrades through `b94fed5` (`a70ef0d` LPF `9..13`, `b94fed5` channel-filtered
mode `0x14` + 2-chain capture + `1.25 MHz` offset/halfband, `5e69edf`/`653e01a` 128-byte aligned
headers & 128 KiB USB aggregates, `34b6ed3` `usbfs_memory_mb` depth clamping, `189e93f`
4-completion wake, `7763861` host halfband decimation) plus the 6 GHz (`7125 MHz`) extension.
Its notices and matching 1664-byte `firmware/iq_stream.S` source are retained and verified by
`test_image()` (PDA LFSR checksum). The separate lab's unreleased 1808-byte image remains excluded.

Build natively on a Linux build host (or macOS with Homebrew libusb), using native or ARM64 cross-compilers and libusb:

```sh
cmake -S sensors/mt7921 -B build/mt7921 -DBUILD_SHARED_LIBS=OFF
cmake --build build/mt7921 -j4
ctest --test-dir build/mt7921 --output-on-failure
```

The output `wc-wideband-rx` emits the documented WC mux protocol, including legacy
802.11a/g OFDM packets and FFT records. It does not decode every Wi-Fi modulation.
This is an experimental IQ receiver for the specifically supported USB MT7921 stepping;
it is separate from the kernel's ordinary MT7921/MT7925 monitor-mode support and from
the PCIe MT7925 resident SDR experiment. USB 2 bandwidth, every card revision, physical
RF calibration, and concurrent mixed-radio operation require separate measurements.
Installing a helper does not qualify those cases or enable radio mutation at boot.
