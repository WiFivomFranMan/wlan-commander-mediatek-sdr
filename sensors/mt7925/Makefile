# SPDX-License-Identifier: MIT
CC ?= cc
CFLAGS ?= -O3 -std=gnu11 -Wall -Wextra -pthread -I../common
LDFLAGS ?= -lm -pthread

BUILD_DIR ?= build

.PHONY: all test clean

all: $(BUILD_DIR)/wc-mt7925-fft $(BUILD_DIR)/test_ofdm_demod $(BUILD_DIR)/test_wc_mux_v2

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/wc-mt7925-fft: wc_mt7925_fft.c wc_ofdm_demod.c wc_ofdm_demod.h ../common/wc_mux_v2.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -DWC_OFDM_SEPARATE_TU -o $@ wc_mt7925_fft.c wc_ofdm_demod.c $(LDFLAGS)

$(BUILD_DIR)/test_ofdm_demod: test_ofdm_demod.c wc_ofdm_demod.c wc_ofdm_demod.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ test_ofdm_demod.c wc_ofdm_demod.c $(LDFLAGS)

$(BUILD_DIR)/test_wc_mux_v2: ../common/test_wc_mux_v2.c ../common/wc_mux_v2.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Wpedantic -Werror -o $@ ../common/test_wc_mux_v2.c

test: $(BUILD_DIR)/test_ofdm_demod $(BUILD_DIR)/test_wc_mux_v2 $(BUILD_DIR)/wc-mt7925-fft
	$(BUILD_DIR)/test_ofdm_demod
	$(BUILD_DIR)/test_wc_mux_v2
	$(BUILD_DIR)/wc-mt7925-fft --selftest

clean:
	rm -rf $(BUILD_DIR)
