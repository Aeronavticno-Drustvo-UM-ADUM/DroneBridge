cmake_minimum_required(VERSION 3.16)

project(db_esp32_unit_tests C)

include(CTest)

add_executable(db_espnow_mavlink_parser_test
        db_espnow_mavlink_parser_test.c
        ../main/db_espnow_mavlink_parser.c)

target_compile_features(db_espnow_mavlink_parser_test PRIVATE c_std_11)
target_include_directories(db_espnow_mavlink_parser_test PRIVATE
        ../main
        ../components/fmav_c_lib_v2)

add_test(NAME db_espnow_mavlink_parser_test
        COMMAND db_espnow_mavlink_parser_test)

add_executable(db_rtcm_test
        db_rtcm_test.c
        ../main/db_rtcm.c)

target_compile_features(db_rtcm_test PRIVATE c_std_11)
target_compile_options(db_rtcm_test PRIVATE -Wall -Wextra -Wconversion -Werror)
target_include_directories(db_rtcm_test PRIVATE
        ../main)

add_test(NAME db_rtcm_test
        COMMAND db_rtcm_test)

find_path(MBEDTLS_INCLUDE_DIR mbedtls/gcm.h
        HINTS /opt/homebrew/include /usr/local/include)
find_library(MBEDCRYPTO_LIBRARY mbedcrypto
        HINTS /opt/homebrew/lib /usr/local/lib)
if(NOT MBEDTLS_INCLUDE_DIR OR NOT MBEDCRYPTO_LIBRARY)
    message(FATAL_ERROR "Host mbedtls headers and mbedcrypto library are required for ESP-NOW wire tests")
endif()

add_executable(db_espnow_v2_test
        db_espnow_v2_test.c
        ../main/db_espnow_wire.c
        ../main/db_rtcm_bundle.c
        ../main/db_rtcm.c)
target_compile_features(db_espnow_v2_test PRIVATE c_std_11)
target_compile_options(db_espnow_v2_test PRIVATE -Wall -Wextra -Werror)
target_include_directories(db_espnow_v2_test PRIVATE
        ${MBEDTLS_INCLUDE_DIR}
        ../main
        ../components/fmav_c_lib_v2)
target_link_libraries(db_espnow_v2_test PRIVATE ${MBEDCRYPTO_LIBRARY})
add_test(NAME db_espnow_v2_test COMMAND db_espnow_v2_test)
