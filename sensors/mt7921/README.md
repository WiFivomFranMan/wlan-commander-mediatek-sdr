# Experimental USB MT7921 wideband receiver

Standalone sensor C code under MIT and BSD-3-Clause-Clear licenses, imported from the
separate sensor VM experiment. This contains no mobile app or packet-analysis engine code.
The unmodified BirriaSDR snapshot comes from upstream `3b227724`; its notices and original IQ
program assembly are retained. The separate lab's modified image is excluded: its 1808-byte
payload did not match the retained assembly and failed the independent 1632-byte image test.
Do not restore that payload without matching source, a reproducible build and physical QA.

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
