/*
 *   This file is part of DroneBridge: https://github.com/DroneBridge/ESP32
 *
 *   Copyright 2026 Wolfgang Christl
 *
 *   Licensed under the Apache License, Version 2.0 (the "License");
 *   you may not use this file except in compliance with the License.
 *   You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 *   Unless required by applicable law or agreed to in writing, software
 *   distributed under the License is distributed on an "AS IS" BASIS,
 *   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *   See the License for the specific language governing permissions and
 *   limitations under the License.
 *
 */

/*
 * RTK GPS output for air units: MAVLink GPS_RTCM_DATA (#233) received from a ground unit is re-assembled into raw RTCM
 * and written to a second UART (UART0, TX only) wired to the RTCM input of an RTK GNSS receiver (e.g. u-blox F9P RX2).
 * Requires CONFIG_DB_RTCM_UART (console on USB/JTAG so UART0 is free). Settings: rtcm_en, rtcm_gpio_tx, rtcm_baud.
 */

#ifndef DB_ESP32_DB_RTCM_UART_H
#define DB_ESP32_DB_RTCM_UART_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <esp_err.h>

/**
 * Opens the RTK GPS output UART if the build supports it and the rtcm_en setting is on. Checks the configured TX pin
 * first: it must be a valid output, must not be a USB or flash pin and must not be used by the main serial UART. On any
 * problem the output stays off and the reason is logged; the rest of DroneBridge runs normally.
 * Must be called after the settings were read and before the control module opens the main serial UART.
 *
 * @return ESP_OK if the output is active or disabled by setting, ESP_ERR_NOT_SUPPORTED if the build has no support,
 *         another error if the configuration was rejected
 */
esp_err_t db_rtcm_uart_init(void);

/**
 * @return true if the RTK GPS output is running. GPS_RTCM_DATA must then not be forwarded to the flight controller.
 */
bool db_rtcm_uart_is_active(void);
/** True when the GND unit owns UART0 as an independent raw RTCM input. */
bool db_rtcm_uart_input_active(void);
/** Read the dedicated GND RTCM UART without blocking; returns zero when idle or inactive. */
int db_rtcm_uart_read(uint8_t *data, size_t capacity);

/** Validate and write one complete RTCM3 frame atomically with respect to the UART queue; false means dropped. */
bool db_rtcm_uart_write_frame(const uint8_t *frame, size_t length);

/**
 * Hands the content of one GPS_RTCM_DATA message to the RTK GPS output. Fragments are re-assembled; complete blocks are
 * written to the UART without blocking. If the UART send buffer has no room for a block (e.g. the receiver's baud rate
 * is too low for the correction stream), the block is dropped and counted instead of stalling the caller.
 * Does nothing if the output is not active.
 *
 * @param flags GPS_RTCM_DATA.flags
 * @param data GPS_RTCM_DATA.data
 * @param length GPS_RTCM_DATA.len
 */
void db_rtcm_uart_handle_gps_rtcm_data(uint8_t flags, const uint8_t *data, uint8_t length);

#endif // DB_ESP32_DB_RTCM_UART_H
