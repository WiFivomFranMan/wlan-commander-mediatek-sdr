# SPDX-License-Identifier: MIT
CC ?= cc
CFLAGS ?= -O3 -std=gnu11 -Wall -Wextra -pthread
LDFLAGS ?= -lm -pthread

BUILD_DIR ?= build

.PHONY: all test clean

all: $(BUILD_DIR)/wc-mt7925-fft $(BUILD_DIR)/test_ofdm_demod

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/wc-mt7925-fft: wc_mt7925_fft.c wc_ofdm_demod.c wc_ofdm_demod.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ wc_mt7925_fft.c wc_ofdm_demod.c $(LDFLAGS)

$(BUILD_DIR)/test_ofdm_demod: test_ofdm_demod.c wc_ofdm_demod.c wc_ofdm_demod.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ test_ofdm_demod.c wc_ofdm_demod.c $(LDFLAGS)

test: $(BUILD_DIR)/test_ofdm_demod
	$(BUILD_DIR)/test_ofdm_demod

clean:
	rm -rf $(BUILD_DIR)
