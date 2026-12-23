# SPDX-License-Identifier: MIT
CC ?= cc
CFLAGS ?= -O3 -std=gnu11 -Wall -Wextra -pthread -I../common
LDFLAGS ?= -lm -pthread

BUILD_DIR ?= build

.PHONY: all test clean

all: $(BUILD_DIR)/wc-mt7925-fft $(BUILD_DIR)/wc-mt7925-scan $(BUILD_DIR)/test_ofdm_demod $(BUILD_DIR)/test_ble_demod $(BUILD_DIR)/test_zigbee_demod $(BUILD_DIR)/test_csi_extract $(BUILD_DIR)/test_wc_mux_v2 $(BUILD_DIR)/test_cross_decoder

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/wc-mt7925-fft: wc_mt7925_fft.c wc_ofdm_demod.c wc_ofdm_demod.h wc_ble_demod.c wc_ble_demod.h wc_downconvert.h wc_zigbee_demod.c wc_zigbee_demod.h wc_csi_extract.c wc_csi_extract.h ../common/wc_mux_v2.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -DWC_OFDM_SEPARATE_TU -DWC_BLE_SEPARATE_TU -DWC_ZIGBEE_SEPARATE_TU -DWC_CSI_SEPARATE_TU -o $@ wc_mt7925_fft.c wc_ofdm_demod.c wc_ble_demod.c wc_zigbee_demod.c wc_csi_extract.c $(LDFLAGS)

$(BUILD_DIR)/wc-mt7925-scan: wc_mt7925_scan.c wc_ofdm_demod.c wc_ofdm_demod.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ wc_mt7925_scan.c wc_ofdm_demod.c $(LDFLAGS)

$(BUILD_DIR)/test_ofdm_demod: test_ofdm_demod.c wc_ofdm_demod.c wc_ofdm_demod.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ test_ofdm_demod.c wc_ofdm_demod.c $(LDFLAGS)

$(BUILD_DIR)/test_ble_demod: test_ble_demod.c wc_ble_demod.c wc_ble_demod.h wc_downconvert.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ test_ble_demod.c wc_ble_demod.c $(LDFLAGS)

$(BUILD_DIR)/test_zigbee_demod: test_zigbee_demod.c wc_zigbee_demod.c wc_zigbee_demod.h wc_downconvert.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Wpedantic -Werror -o $@ test_zigbee_demod.c wc_zigbee_demod.c $(LDFLAGS)

$(BUILD_DIR)/test_csi_extract: test_csi_extract.c wc_csi_extract.c wc_csi_extract.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -o $@ test_csi_extract.c wc_csi_extract.c $(LDFLAGS)

$(BUILD_DIR)/test_wc_mux_v2: ../common/test_wc_mux_v2.c ../common/wc_mux_v2.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -Wpedantic -Werror -o $@ ../common/test_wc_mux_v2.c

$(BUILD_DIR)/test_cross_decoder: ../../tests/test_cross_decoder.c wc_ofdm_demod.c wc_ofdm_demod.h ../mt7921/wideband_ofdm_core.h ../common/wc_mux_v2.h | $(BUILD_DIR)
	$(CC) $(CFLAGS) -I. -I../mt7921 -o $@ ../../tests/test_cross_decoder.c wc_ofdm_demod.c $(LDFLAGS)

test: $(BUILD_DIR)/test_ofdm_demod $(BUILD_DIR)/test_ble_demod $(BUILD_DIR)/test_zigbee_demod $(BUILD_DIR)/test_csi_extract $(BUILD_DIR)/test_wc_mux_v2 $(BUILD_DIR)/test_cross_decoder $(BUILD_DIR)/wc-mt7925-fft
	$(BUILD_DIR)/test_ofdm_demod
	$(BUILD_DIR)/test_ble_demod
	$(BUILD_DIR)/test_zigbee_demod
	$(BUILD_DIR)/test_csi_extract
	$(BUILD_DIR)/test_wc_mux_v2
	$(BUILD_DIR)/test_cross_decoder
	$(BUILD_DIR)/wc-mt7925-fft --selftest
	@for bad in --no-such-option --center 5x; do \
	  $(BUILD_DIR)/wc-mt7925-fft $$bad 2>/dev/null; \
	  [ $$? -eq 2 ] || { echo "wc-mt7925-fft must refuse '$$bad' with status 2"; exit 1; }; \
	done; echo "wc-mt7925-fft refuses unknown options and missing values"

clean:
	rm -rf $(BUILD_DIR)
