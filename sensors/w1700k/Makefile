# SPDX-License-Identifier: MIT
# Linux-only target (requires <linux/ioctl.h> and <linux/types.h> via gpl/w1700k/w1700k_sdr.h)
CC ?= aarch64-linux-gnu-gcc
CFLAGS ?= -O3 -std=gnu11 -Wall -Wextra -pthread -I../../gpl/w1700k -I../mt7925 -I../common
LDFLAGS ?= -lm -pthread

BUILD_DIR ?= build

.PHONY: all clean

all: $(BUILD_DIR)/wc-mt7996-fft

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/wc-mt7996-fft: wc_mt7996_fft.c ../mt7925/wc_ofdm_demod.c ../mt7925/wc_ofdm_demod.h ../common/wc_mux_v2.h ../../gpl/w1700k/w1700k_sdr.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -DWC_OFDM_SEPARATE_TU -o $@ wc_mt7996_fft.c ../mt7925/wc_ofdm_demod.c $(LDFLAGS)

clean:
	rm -rf $(BUILD_DIR)
