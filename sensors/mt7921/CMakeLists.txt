cmake_minimum_required(VERSION 3.16)
project(wc_mt7921_sdr LANGUAGES C)
include(CTest)
find_package(Threads REQUIRED)
find_path(LIBUSB_INCLUDE_DIR libusb.h PATH_SUFFIXES libusb-1.0 REQUIRED)
find_library(LIBUSB_LIBRARY NAMES usb-1.0 REQUIRED)

set(BIRRIASDR_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/birriasdr")
add_subdirectory("${BIRRIASDR_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/birriasdr")

add_executable(wc-wideband-rx wideband_live_rx.c $<TARGET_OBJECTS:birriasdr_objects>)
target_compile_features(wc-wideband-rx PRIVATE c_std_11)
target_compile_options(wc-wideband-rx PRIVATE -O3 -Wall -Wextra -Wpedantic -Werror)
target_compile_definitions(wc-wideband-rx PRIVATE _POSIX_C_SOURCE=200809L _DEFAULT_SOURCE)
target_include_directories(wc-wideband-rx PRIVATE "${BIRRIASDR_DIR}/include" "${BIRRIASDR_DIR}/src" "${CMAKE_CURRENT_SOURCE_DIR}/../common" ${LIBUSB_INCLUDE_DIR})
target_link_libraries(wc-wideband-rx PRIVATE ${LIBUSB_LIBRARY} Threads::Threads m)

add_executable(wc-wideband-offline wideband_ofdm_rx.c)
target_compile_features(wc-wideband-offline PRIVATE c_std_11)
target_compile_options(wc-wideband-offline PRIVATE -O3 -Wall -Wextra -Wpedantic -Werror)
target_link_libraries(wc-wideband-offline PRIVATE Threads::Threads m)

add_executable(test_wc_mux_v2 ../common/test_wc_mux_v2.c)
target_compile_features(test_wc_mux_v2 PRIVATE c_std_11)
target_compile_options(test_wc_mux_v2 PRIVATE -O3 -Wall -Wextra -Wpedantic -Werror)
target_include_directories(test_wc_mux_v2 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../common")

add_executable(test_cross_decoder ../../tests/test_cross_decoder.c ../mt7925/wc_ofdm_demod.c)
target_compile_features(test_cross_decoder PRIVATE c_std_11)
target_compile_options(test_cross_decoder PRIVATE -O3 -Wall -Wextra -Werror)
target_include_directories(test_cross_decoder PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../mt7925"
    "${CMAKE_CURRENT_SOURCE_DIR}/../common")
target_link_libraries(test_cross_decoder PRIVATE Threads::Threads m)

add_executable(test_mt7921_rf_upgrade test_mt7921_rf_upgrade.c $<TARGET_OBJECTS:birriasdr_objects>)
target_compile_features(test_mt7921_rf_upgrade PRIVATE c_std_11)
target_compile_options(test_mt7921_rf_upgrade PRIVATE -O3 -Wall -Wextra -Wpedantic -Werror)
target_compile_definitions(test_mt7921_rf_upgrade PRIVATE _POSIX_C_SOURCE=200809L _DEFAULT_SOURCE)
target_include_directories(test_mt7921_rf_upgrade PRIVATE "${BIRRIASDR_DIR}/include" "${BIRRIASDR_DIR}/src" ${LIBUSB_INCLUDE_DIR})
target_link_libraries(test_mt7921_rf_upgrade PRIVATE ${LIBUSB_LIBRARY} Threads::Threads m)

add_test(NAME ofdm_multi_channel COMMAND wc-wideband-offline --selftest)
add_test(NAME wc_mux_v2 COMMAND test_wc_mux_v2)
add_test(NAME cross_decoder COMMAND test_cross_decoder)
add_test(NAME mt7921_rf_upgrade COMMAND test_mt7921_rf_upgrade)
