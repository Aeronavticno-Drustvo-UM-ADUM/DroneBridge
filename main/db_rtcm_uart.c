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

#include "db_rtcm_uart.h"

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_log.h>
#include <esp_private/esp_gpio_reserve.h>
#include <esp_timer.h>
#include <soc/soc_caps.h>
#include <soc/uart_pins.h>
#include <soc/io_mux_reg.h>

#include "db_parameters.h"
#include "db_rtcm.h"
#include "db_rtcm_bundle.h"
#include "db_diagnostics.h"

#define TAG "DB_RTCM_UART"

#define DB_RTCM_UART_NUM            UART_NUM_0
#define DB_RTCM_UART_RX_BUF_SIZE    4096                        // absorb correction bursts while main UART is serviced
#define DB_RTCM_UART_TX_BUF_SIZE    4096                        // about 4 s of corrections, absorbs radio bursts
#define DB_RTCM_UART_STATS_PERIOD_US (10 * 1000 * 1000)

static bool s_active = false;
static bool s_input = false;
static QueueHandle_t s_uart_events;
static db_rtcm_mav_reassembler_t s_reassembler;
static uint32_t s_blocks_written = 0;
static uint32_t s_bytes_written = 0;
static uint32_t s_blocks_dropped = 0;
static int64_t s_last_stats_us = 0;
static uint32_t s_frames_written, s_frames_invalid;
static int64_t s_last_frame_us, s_max_frame_gap_us;

/**
 * Checks if a GPIO can be used as RTK GPS output TX pin.
 *
 * @param pin GPIO number from the rtcm_gpio_tx setting
 * @return NULL if the pin is usable, otherwise a short reason for the log
 */
static __attribute__((unused)) const char *db_rtcm_uart_pin_problem(uint8_t pin) {
    if (!(s_input ? GPIO_IS_VALID_GPIO(pin) : GPIO_IS_VALID_OUTPUT_GPIO(pin))) {
        return "not a valid UART pin";
    }
#if defined(USB_INT_PHY0_DM_GPIO_NUM) && defined(USB_INT_PHY0_DP_GPIO_NUM)
    if (pin == USB_INT_PHY0_DM_GPIO_NUM || pin == USB_INT_PHY0_DP_GPIO_NUM) {
        return "USB pin (USB carries the log)";
    }
#endif
    if (esp_gpio_is_reserved(BIT64(pin))) {
        return "reserved (flash/PSRAM)";
    }
    if (pin == DB_PARAM_GPIO_TX || pin == DB_PARAM_GPIO_RX) {
        return "already used by the main serial UART (TX/RX)";
    }
    if (DB_PARAM_GPIO_RTS != DB_PARAM_GPIO_CTS && (pin == DB_PARAM_GPIO_RTS || pin == DB_PARAM_GPIO_CTS)) {
        return "already used by the main serial UART (RTS/CTS)";
    }
    return NULL;
}

/**
 * Opens the RTK GPS output UART if the build supports it and the rtcm_en setting is on. Checks the configured TX pin
 * first: it must be a valid output, must not be a USB or flash pin and must not be used by the main serial UART. On any
 * problem the output stays off and the reason is logged; the rest of DroneBridge runs normally.
 * Must be called after the settings were read and before the control module opens the main serial UART.
 *
 * @return ESP_OK if the output is active or disabled by setting, ESP_ERR_NOT_SUPPORTED if the build has no support,
 *         another error if the configuration was rejected
 */
esp_err_t db_rtcm_uart_init(void) {
#ifndef CONFIG_DB_RTCM_UART
    if (DB_PARAM_RTCM_EN) {
        ESP_LOGW(TAG, "RTK GPS output is enabled in the settings, but this build does not support it (CONFIG_DB_RTCM_UART)");
    }
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (!DB_PARAM_RTCM_EN) {
        ESP_LOGI(TAG, "RTK GPS output disabled by setting");
        return ESP_OK;
    }
    if ((DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_GND && DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_AIR) ||
        DB_PARAM_SERIAL_PROTO != DB_SERIAL_PROTOCOL_MAVLINK) {
        ESP_LOGE(TAG, "Dedicated RTCM UART requires ESP-NOW GND/AIR with main serial MAVLink mode");
        return ESP_ERR_INVALID_ARG;
    }
    s_input = DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_GND;
    const uint8_t tx_pin = s_input ? DB_PARAM_RTCM_GPIO_RX : DB_PARAM_RTCM_GPIO_TX;
    const char *problem = db_rtcm_uart_pin_problem(tx_pin);
    if (problem != NULL) {
        ESP_LOGE(TAG, "RTK GPS output NOT started: GPIO %u is %s. Change rtcm_gpio_tx or the main UART pins.", tx_pin,
                 problem);
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = uart_driver_install(DB_RTCM_UART_NUM, DB_RTCM_UART_RX_BUF_SIZE, DB_RTCM_UART_TX_BUF_SIZE, 16, &s_uart_events, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RTK GPS output NOT started: uart_driver_install failed (%s)", esp_err_to_name(err));
        return err;
    }
    const uart_config_t uart_config = {
            .baud_rate = DB_PARAM_RTCM_BAUD,
            .data_bits = UART_DATA_8_BITS,
            .parity    = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
    };
    err = uart_param_config(DB_RTCM_UART_NUM, &uart_config);
    if (err == ESP_OK) {
        err = uart_set_pin(DB_RTCM_UART_NUM, s_input ? UART_PIN_NO_CHANGE : tx_pin,
                           s_input ? tx_pin : UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RTK GPS output NOT started: UART configuration failed (%s)", esp_err_to_name(err));
        uart_driver_delete(DB_RTCM_UART_NUM);
        return err;
    }
    if (!s_input && tx_pin != U0TXD_GPIO_NUM) {
        // The default UART0 TX pin is still connected to UART0 by the IO MUX. Release it, so the corrections do not
        // also appear there. If the main UART uses that pin, it configures it again when it is opened afterwards.
        gpio_reset_pin(U0TXD_GPIO_NUM);
    }
    db_rtcm_mav_reassembler_init(&s_reassembler);
    s_last_stats_us = esp_timer_get_time();
    s_active = true;
    if (s_input) {
        ESP_LOGI(TAG, "RTCM input active on UART0 RX GPIO %u at %ld baud; main UART remains independent", tx_pin, (long) DB_PARAM_RTCM_BAUD);
        return ESP_OK;
    }
    ESP_LOGI(TAG, "RTK GPS output active: GPS_RTCM_DATA -> raw RTCM on UART%d TX GPIO %u, %ld baud. "
                  "#233 is no longer sent to the flight controller.", DB_RTCM_UART_NUM, tx_pin,
             (long) DB_PARAM_RTCM_BAUD);
    return ESP_OK;
#endif
}

/**
 * @return true if the RTK GPS output is running. GPS_RTCM_DATA must then not be forwarded to the flight controller.
 */
bool db_rtcm_uart_is_active(void) {
    return s_active && !s_input;
}

/** Return whether UART0 is a dedicated raw correction input on this GND unit. */
bool db_rtcm_uart_input_active(void) { return s_active && s_input; }

/** Read the independent GND correction UART without blocking the telemetry task. */
int db_rtcm_uart_read(uint8_t *data, size_t capacity) {
    if (!s_active || !s_input || !data || !capacity) return 0;
    uart_event_t event;
    for (unsigned i = 0; s_uart_events && i < 16 && xQueueReceive(s_uart_events, &event, 0) == pdTRUE; i++) {
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
            event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR) db_diag_record(DB_DIAG_SERIAL_ERROR, event.size);
    }
    const int count = uart_read_bytes(DB_RTCM_UART_NUM, data, capacity, 0);
    if (count < 0) db_diag_record(DB_DIAG_SERIAL_ERROR, 0);
    return count > 0 ? count : 0;
}

/**
 * Logs the output statistics at most once per DB_RTCM_UART_STATS_PERIOD_US, so the USB log shows the corrections
 * flowing without flooding it.
 */
static void db_rtcm_uart_log_stats(void) {
    const int64_t now = esp_timer_get_time();
    if (now - s_last_stats_us < DB_RTCM_UART_STATS_PERIOD_US) {
        return;
    }
    s_last_stats_us = now;
    ESP_LOGI(TAG, "RTK GPS output: %lu blocks, %lu bytes written, %lu blocks dropped (UART full), "
                  "%lu fragments discarded (incomplete), %lu invalid; v2 frames=%lu rejected=%lu max_gap_ms=%lld", (unsigned long) s_blocks_written,
             (unsigned long) s_bytes_written, (unsigned long) s_blocks_dropped,
             (unsigned long) s_reassembler.fragments_discarded, (unsigned long) s_reassembler.invalid,
             (unsigned long) s_frames_written, (unsigned long) s_frames_invalid, (long long) (s_max_frame_gap_us / 1000));
}

/** Copy one block only when the UART has room for all its bytes; the control task is the sole writer. */
static bool db_rtcm_uart_write_block(const uint8_t *block, size_t length) {
    if (!s_active || block == NULL || length == 0 || length > DB_RTCM3_MAX_FRAME_LEN) return false;
    size_t free_space = 0;
    if (uart_get_tx_buffer_free_size(DB_RTCM_UART_NUM, &free_space) != ESP_OK || free_space < length) {
        s_blocks_dropped++;
        db_diag_record(DB_DIAG_RTCM_OUTPUT_DROP, length);
        return false;
    }
    if (uart_write_bytes(DB_RTCM_UART_NUM, block, length) != (int) length) {
        s_blocks_dropped++;
        db_diag_record(DB_DIAG_RTCM_OUTPUT_DROP, length);
        return false;
    }
    db_diag_record(DB_DIAG_RTCM_OUTPUT, length);
    s_blocks_written++;
    s_bytes_written += (uint32_t) length;
    return true;
}

/** Validate a whole v2 correction and enqueue all bytes together; failed frames never reach the receiver. */
bool db_rtcm_uart_write_frame(const uint8_t *frame, size_t length) {
    bool written = false;
    if (!db_rtcm3_frame_valid(frame, length)) {
        s_frames_invalid++;
    } else if (db_rtcm_uart_write_block(frame, length)) {
        const int64_t now = esp_timer_get_time();
        if (s_last_frame_us != 0 && now - s_last_frame_us > s_max_frame_gap_us) s_max_frame_gap_us = now - s_last_frame_us;
        s_last_frame_us = now;
        s_frames_written++;
        written = true;
    }
    db_rtcm_uart_log_stats();
    return written;
}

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
void db_rtcm_uart_handle_gps_rtcm_data(uint8_t flags, const uint8_t *data, uint8_t length) {
    if (!s_active) {
        return;
    }
    const uint8_t *block = NULL;
    const uint16_t block_length = db_rtcm_mav_reassembler_add(&s_reassembler, flags, data, length, &block);
    if (block_length > 0) {
        db_rtcm_uart_write_block(block, block_length);
    }
    db_rtcm_uart_log_stats();
}
