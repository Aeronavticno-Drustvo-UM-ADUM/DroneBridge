/*
 *   This file is part of DroneBridge: https://github.com/DroneBridge/ESP32
 *
 *   Copyright 2024 Wolfgang Christl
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

#include "lwip/sockets.h"
#include "esp_log.h"
#include <esp_wifi.h>
#include <esp_timer.h>
#include <lwip/inet.h>
#include <esp_vfs_dev.h>
#include <esp_task_wdt.h>
#include <string.h>
#include <sys/param.h>
#include <sys/fcntl.h>
#include <sys/cdefs.h>
#include <stdint-gcc.h>
#include <driver/usb_serial_jtag.h>
#include "db_serial.h"
#include "main.h"
#include "db_led_indicator.h"
#include "db_esp32_control.h"
#include "db_protocol.h"
#include "msp_ltm_serial.h"
#include "globals.h"
#include "driver/uart.h"
#include <db_parameters.h>

#define FASTMAVLINK_ROUTER_LINKS_MAX  3
#define FASTMAVLINK_ROUTER_COMPONENTS_MAX  5

#include "db_mavlink_msgs.h"
#include "db_rtcm.h"
#include "db_rtcm_uart.h"
#include "db_rtcm_bundle.h"
#include "db_esp_now.h"
#include "db_diagnostics.h"
#include "db_pvt.h"

#define TAG "DB_SERIAL"

uint8_t DB_MAV_SYS_ID = 1;
uint32_t serial_total_byte_count = 0;
uint32_t serial_total_decoded_mav_msgs = 0;

static uint8_t ltm_frame_buffer[MAX_LTM_FRAMES_IN_BUFFER * LTM_MAX_FRAME_SIZE];
static uint ltm_frames_in_buffer = 0;
static uint ltm_frames_in_buffer_pnt = 0;

static fmav_message_t msg;
static QueueHandle_t s_uart_events;

// global parser variables used by timers and mavlink parser functions
fmav_status_t fmav_status_serial;    // fmav parser status struct for parser handling serial interface
fmav_status_t fmav_status_radio; // transmit sequence state for generated radio MAVLink messages

/**
 * Opens UART socket.
 * Enables UART flow control if RTS and CTS pins do NOT match.
 * Only open serial socket/UART if PINs are not matching - matching PIN nums mean they still need to be defined by
 * the user. No pre-defined pins since ESP32 boards have wildly different pin configurations
 *
 * 8 data bits, no parity, 1 stop bit
 * @return ESP_ERROR or ESP_OK
 */
esp_err_t open_uart_serial_socket() {
    // only open serial socket/UART if PINs are not matching - matching PIN nums mean they still need to be defined by
    // the user no pre-defined pins as of this release since ESP32 boards have wildly different pin configurations
    if (DB_PARAM_GPIO_RX == DB_PARAM_GPIO_TX) {
        ESP_LOGW(TAG, "Init UART socket aborted. TX GPIO == RX GPIO - Configure first!");
        return ESP_FAIL;
    }
    if (DB_PARAM_GPIO_TX > SOC_GPIO_IN_RANGE_MAX || DB_PARAM_GPIO_RX > SOC_GPIO_IN_RANGE_MAX || DB_PARAM_GPIO_CTS > SOC_GPIO_IN_RANGE_MAX || DB_PARAM_GPIO_RTS > SOC_GPIO_IN_RANGE_MAX) {
        ESP_LOGW(TAG, "UART GPIO numbers out of range %i. Configure first!", SOC_GPIO_IN_RANGE_MAX);
        return ESP_FAIL;
    }
    bool flow_control = DB_PARAM_GPIO_CTS != DB_PARAM_GPIO_RTS;
    ESP_LOGI(TAG, "Flow control enabled: %s", flow_control ? "true" : "false");
    uart_config_t uart_config = {
            .baud_rate = DB_PARAM_SERIAL_BAUD,
            .data_bits = UART_DATA_8_BITS,
            .parity    = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = flow_control ? UART_HW_FLOWCTRL_CTS_RTS : UART_HW_FLOWCTRL_DISABLE,
            .rx_flow_ctrl_thresh = DB_PARAM_SERIAL_RTS_THRESH,
    };
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM, DB_PARAM_GPIO_TX, DB_PARAM_GPIO_RX,
                                 flow_control ? DB_PARAM_GPIO_RTS : UART_PIN_NO_CHANGE,
                                 flow_control ? DB_PARAM_GPIO_CTS : UART_PIN_NO_CHANGE));
    return uart_driver_install(UART_NUM, DB_SERIAL_RX_BUFFER_SIZE, DB_SERIAL_TX_BUFFER_SIZE, 16, &s_uart_events, 0);
}

/**
 * Configures the onboard USB/JTAG interface for serial communication (instead of an UART). Board must support this interface.
 *
 * @return result of usb_serial_jtag_driver_install()
 */
esp_err_t open_jtag_serial_socket() {
    // Configure USB SERIAL JTAG
    usb_serial_jtag_driver_config_t usb_serial_jtag_config = {
            .rx_buffer_size = 4096,
            .tx_buffer_size = 4096,
    };
    ESP_LOGI(TAG, "Initializing USB/JTAG serial interface.");
    return usb_serial_jtag_driver_install(&usb_serial_jtag_config);
}

/**
 * Opens a serial socket for communication with a serial source. On the GND this is the GCS and on the air side this is the flight controller.
 * Depending on the configuration it may open a native UART socket or a JTAG based serial interface.
 * The JTAG serial based interface is a special feature of official DroneBridge for ESP32 boards. Uses the onboard USB for serial I/O with GCS. No FTDI required.
 *
 * @return ESP_FAIL on failure
 */
esp_err_t open_serial_socket() {
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
    // open JTAG based serial socket for comms with FC or GCS via FTDI - special feature of official DB for ESP32 boards. Uses the onboard USB for serial I/O with GCS.
    // this is basically the GND-Station mode for the ESP32
    return open_jtag_serial_socket();
#else
    // open UART based serial socket for comms with FC or GCS via FTDI - configured by pins in the web interface
    return open_uart_serial_socket();
#endif
}

/**
 * Writes data from buffer to the opened serial device
 * @param data_buffer Payload to write to UART
 * @param data_length Size of payload to write to UART
 */
void write_to_serial(const uint8_t data_buffer[], const unsigned int data_length) {
    if (DB_PARAM_SERIAL_PROTO == DB_SERIAL_PROTOCOL_RTCM_TO_MAVLINK) {
        // The serial port is the RTCM output of a GNSS base. Never send radio data or generated messages into it.
        return;
    }
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
    // Writes data from buffer to JTAG based serial interface
    int written = usb_serial_jtag_write_bytes(data_buffer, data_length, 20 / portTICK_PERIOD_MS);
    if (written != data_length) {
        ESP_LOGW(TAG, "Wrote only %i of %i bytes to JTAG", written, data_length);
    } else {
        // all good. Wrote all bytes
    }
#else
    // UART based serial socket for comms with FC or GCS via FTDI - configured by pins in the web interface
    // Writes data from buffer to native UART interface
    int written = uart_write_bytes(UART_NUM, data_buffer, data_length);
    if (written != data_length) {
        // This is a debug log since it happens very rarely that not all bytes get written. Save some cpu cycles.
        ESP_LOGD(TAG, "Wrote only %i of %i bytes to UART", written, data_length);
    } else {
        // all good
    }
#endif
}

/**
 * Read data from the open serial interface in non-blocking fashion.
 * @param uart_read_buf Pointer to buffer to put the read bytes into
 * @param length Max length to read
 * Invalid arguments or driver errors are treated as no data. Never expose a
 * negative driver result to callers that store byte counts in unsigned types.
 * @return Number of read bytes, or zero on idle/error.
 */
int db_read_serial(uint8_t *uart_read_buf, uint length) {
    if (uart_read_buf == NULL || length == 0U) return 0;
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
    const int bytes_read = usb_serial_jtag_read_bytes(uart_read_buf, length, 0);
#else
    // UART based serial socket for communication with FC or GCS via FTDI - configured by pins in the web interface
    uart_event_t event;
    for (unsigned i = 0; s_uart_events && i < 16 && xQueueReceive(s_uart_events, &event, 0) == pdTRUE; i++) {
        if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
            event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR) db_diag_record(DB_DIAG_SERIAL_ERROR, event.size);
    }
    const int bytes_read = uart_read_bytes(UART_NUM, uart_read_buf, length, 0);
#endif
    if (bytes_read < 0 || (uint) bytes_read > length) {
        // Retain evidence of persistent faults without flooding the control task's console.
        static uint32_t read_errors;
        if (read_errors < UINT32_MAX) read_errors++;
        if ((read_errors & (read_errors - 1U)) == 0U) {
            ESP_LOGW(TAG, "Serial read returned invalid count %d (errors=%lu)", bytes_read,
                     (unsigned long) read_errors);
        }
        db_diag_record(DB_DIAG_SERIAL_ERROR, 0);
        return 0;
    }
    if (bytes_read > 0) db_diag_record(DB_DIAG_SERIAL_RX, bytes_read);
    return bytes_read;
}

/**
 * Check armed state of LTM packet if feature DB_PARAM_DIS_RADIO_ON_ARM is set and we got a status frame.
 * Triggers the enabling or disabling of the Wi-Fi.
 * @param db_msp_ltm_port MSP/LTM parser struct
 */
void db_ltm_check_arm_state_set_wifi(const msp_ltm_port_t *db_msp_ltm_port) {
    if (DB_PARAM_DIS_RADIO_ON_ARM && db_msp_ltm_port->ltm_type == LTM_TYPE_S) {
        if (db_msp_ltm_port->ltm_frame_buffer[2 + LTM_TYPE_S_PAYLOAD_SIZE] & LTM_ARMED_BIT_MASK) {
            // autopilot says it is armed
            db_set_radio_status(false);  // disable Wi-Fi
        } else {
            // autopilot says it is <<not>> armed
            db_set_radio_status(true);   // enable Wi-Fi
        }
    } else {
        // nothing to do
    }
}

/**
 * @brief Reads serial interface, parses & sends complete MSP & LTM messages over the air.
 */
void db_parse_msp_ltm(int tcp_clients[], udp_conn_list_t *udp_connection, uint8_t msp_message_buffer[],
                      unsigned int *serial_read_bytes,
                      msp_ltm_port_t *db_msp_ltm_port) {
    uint8_t serial_bytes[TRANS_RD_BYTES_NUM];
    unsigned int read;
    if ((read = db_read_serial(serial_bytes, TRANS_RD_BYTES_NUM)) > 0) {
        serial_total_byte_count += read;
        for (unsigned int j = 0; j < read; j++) {
            (*serial_read_bytes)++;
            uint8_t serial_byte = serial_bytes[j];
            if (parse_msp_ltm_byte(db_msp_ltm_port, serial_byte)) {
                msp_message_buffer[(*serial_read_bytes - 1)] = serial_byte;
                if (db_msp_ltm_port->parse_state == MSP_PACKET_RECEIVED) {
                    db_send_to_all_clients(tcp_clients, udp_connection, msp_message_buffer, *serial_read_bytes);
                    *serial_read_bytes = 0;
                } else if (db_msp_ltm_port->parse_state == LTM_PACKET_RECEIVED) {
                    memcpy(&ltm_frame_buffer[ltm_frames_in_buffer_pnt], db_msp_ltm_port->ltm_frame_buffer,
                           (db_msp_ltm_port->ltm_payload_cnt + 4));
                    ltm_frames_in_buffer_pnt += (db_msp_ltm_port->ltm_payload_cnt + 4);
                    ltm_frames_in_buffer++;
                    db_ltm_check_arm_state_set_wifi(db_msp_ltm_port);
                    if (ltm_frames_in_buffer == db_param_ltm_per_packet.value.db_param_u8.value &&
                        (db_param_ltm_per_packet.value.db_param_u8.value <= MAX_LTM_FRAMES_IN_BUFFER)) {
                        db_send_to_all_clients(tcp_clients, udp_connection, ltm_frame_buffer, *serial_read_bytes);
                        ESP_LOGD(TAG, "Sent %i LTM message(s) to telemetry port!", ltm_frames_in_buffer);
                        ltm_frames_in_buffer = 0;
                        ltm_frames_in_buffer_pnt = 0;
                        *serial_read_bytes = 0;
                    }
                }
            } else { // Leads to crashes of the ESP32 without it!
                *serial_read_bytes = 0;
            }
        }
    }
}

/**
 * We received some MAVLink request via the origin. Decide on which interface to respond with an answer
 * @param buffer Data to send
 * @param length Data length to send
 * @param origin Origin of the MAVLink request
 * @param tcp_clients List of connected TCP client
 * @param udp_conns List of active UDP connections
 */
void db_route_mavlink_response(uint8_t *buffer, uint16_t length, enum DB_MAVLINK_DATA_ORIGIN origin, int *tcp_clients,
                               udp_conn_list_t *udp_conns) {
    if (origin == DB_MAVLINK_DATA_ORIGIN_SERIAL) {
        write_to_serial(buffer, length);
    } else if (origin == DB_MAVLINK_DATA_ORIGIN_RADIO) {
        db_send_to_all_clients(tcp_clients, udp_conns, buffer, length);
    } else {
        ESP_LOGE(TAG, "Unknown msg origin. Do not know on which link to respond!");
    }
}

/**
 * Parses MAVLink coming from WiFi/ESPNOW - and sends the packet to the serial output.
 *
 * @param tcp_clients Array of connected TCP clients
 * @param up_conns Structure containing all UDP connection data including the sockets
 * @param buffer Buffer containing the raw bytes to be parsed
 * @param bytes_read Number of bytes in the buffer
 * @param parser Receive state for the independent input byte stream
 * @param allow_local_endpoint_handling Whether messages for this DroneBridge endpoint may be handled locally
 */
void db_parse_mavlink_from_radio(int *tcp_clients, udp_conn_list_t *udp_conns, uint8_t *buffer, int bytes_read,
                                 db_mavlink_parser_t *parser, bool allow_local_endpoint_handling) {
    if (parser == NULL) {
        ESP_LOGE(TAG, "Cannot parse MAVLink without parser state");
        return;
    }
    // Parse each byte received
    for (int i = 0; i < bytes_read; ++i) {
        fmav_result_t result = {0};
        if (fmav_parse_and_check_to_frame_buf(&result, parser->frame_buf, &parser->status, buffer[i])) {
            db_diag_record(result.res == FASTMAVLINK_PARSE_RESULT_OK ? DB_DIAG_RADIO_MAV_VALID :
                result.res == FASTMAVLINK_PARSE_RESULT_MSGID_UNKNOWN ? DB_DIAG_RADIO_MAV_UNKNOWN : DB_DIAG_RADIO_MAV_INVALID, result.frame_len);
            if (result.msgid == 13000) {
                // PVT that came over the radio. PVT from our own serial port is counted as pvt_13000_*.
                db_diag_record(DB_DIAG_RADIO_PVT_SEEN, result.frame_len);
                if (result.res == FASTMAVLINK_PARSE_RESULT_OK || db_pvt_frame_valid(parser->frame_buf, result.frame_len))
                    db_diag_record(DB_DIAG_RADIO_PVT_VALID, result.frame_len);
            }
            if (result.msgid == FASTMAVLINK_MSG_ID_GPS_RTCM_DATA && db_rtcm_uart_is_active()) {
                // RTK corrections go to the GNSS receiver on the RTK GPS output UART and never to the flight
                // controller. Only corrections from a ground unit / GCS are used; another AIR unit's #233 is dropped.
                if (allow_local_endpoint_handling && result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                    db_status_led_mark_radio_rx();
                    fmav_frame_buf_to_msg(&msg, &result, parser->frame_buf);
                    fmav_gps_rtcm_data_t rtcm_data;
                    fmav_msg_gps_rtcm_data_decode(&rtcm_data, &msg);
                    db_rtcm_uart_handle_gps_rtcm_data(rtcm_data.flags, rtcm_data.data, rtcm_data.len);
                }
                continue;
            }
            if (db_mavlink_parse_result_is_forwardable(result.res)) {
                // Another AIR's flow-control reports must not throttle the local FC.
                const bool peer_air_to_fc = DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_AIR &&
                                            !allow_local_endpoint_handling;
                if (db_mavlink_filter_peer_radio_status(result.msgid, peer_air_to_fc)) {
                    continue;
                }
                // Preserve custom-dialect frames while rejecting known-invalid MAVLink frames.
                write_to_serial(parser->frame_buf, result.frame_len);
            }
            if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                db_status_led_mark_radio_rx();
                // AIR-to-AIR traffic is forwarded to the local FC without allowing peer traffic to control this endpoint.
                if (allow_local_endpoint_handling) {
                    fmav_frame_buf_to_msg(&msg, &result, parser->frame_buf);
                }
                if (allow_local_endpoint_handling && fmav_msg_is_for_me(db_get_mav_sys_id(), db_get_mav_comp_id(), &msg)) {
                    handle_mavlink_message(&msg, tcp_clients, udp_conns, &parser->status, DB_MAVLINK_DATA_ORIGIN_RADIO);
                }
            } else {
                switch (result.res) {
                    case FASTMAVLINK_PARSE_RESULT_MSGID_UNKNOWN:
                        ESP_LOGD(TAG, "Forwarding custom MAVLink message with unknown msgID: %lu", result.msgid);
                        break;
                    case FASTMAVLINK_PARSE_RESULT_LENGTH_ERROR:
                        ESP_LOGW(TAG, "fastmavlink parser had an error FASTMAVLINK_PARSE_RESULT_LENGTH_ERROR msgID: %lu", result.msgid);
                        break;
                    case FASTMAVLINK_PARSE_RESULT_CRC_ERROR:
                        ESP_LOGW(TAG, "fastmavlink parser had an error FASTMAVLINK_PARSE_RESULT_CRC_ERROR msgID: %lu", result.msgid);
                        break;
                    case FASTMAVLINK_PARSE_RESULT_SIGNATURE_ERROR:
                        ESP_LOGW(TAG, "fastmavlink parser had an error FASTMAVLINK_PARSE_RESULT_SIGNATURE_ERROR msgID: %lu", result.msgid);
                        break;
                    default:
                        ESP_LOGW(TAG, "fastmavlink parser had an error parsing the message: %i", result.res);
                        break;
                }

            }
        } else {
            // do nothing since parser did not detect a message
        }
    }
    // done parsing all received data via radio link
}

/**
 * Parses MAVLink messages and sends them via the radio link.
 * This function reads data from the serial interface, parses it for complete MAVLink messages, and sends those messages in a buffer.
 * It ensures that only complete messages are sent and that the buffer does not exceed TRANS_BUFF_SIZE.
 * Checks for a serial read timeout. In case timeout is reached all data read from serial so far will be flushed to radio interface
 * The parsing is done semi-transparent as in: parser understands the MavLink frame format but performs no further checks
 *
 * @param tcp_clients Array of connected TCP clients
 * @param up_conns Structure containing all UDP connection data including the sockets
 * @param serial_buffer Buffer that gets filled with data and then sent via radio, shall be >x2 the max payload
 * @param serial_buff_pos Number of bytes already read for the current packet
 * Reads serial_timeout on every call; runtime parameter changes apply without reopening the serial link.
 * Timeout checks retain this mode's existing buffering and flush behavior.
 * @return No value; buffered bytes are sent when the size limit or configured timeout is reached.
 */
void db_read_serial_parse_mavlink(int *tcp_clients, udp_conn_list_t *udp_conns, uint8_t *serial_buffer,
                                  unsigned int *serial_buff_pos) {
    static uint8_t mav_parser_rx_buf[296];  // at least 280 bytes which is the max len for a MAVLink v2 packet
    uint8_t uart_read_buf[DB_SERIAL_PACK_SIZE_MAX];
    uint16_t packet_size = DB_PARAM_SERIAL_PACK_SIZE;
    if (packet_size < 1U) {
        packet_size = 1U;
    } else if (packet_size > DB_SERIAL_PACK_SIZE_MAX) {
        packet_size = DB_SERIAL_PACK_SIZE_MAX;
    }

    // Flush data accumulated with a larger previous packet size before using the new limit.
    if (*serial_buff_pos >= packet_size) {
        db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
        *serial_buff_pos = 0;
    }

    // timeout variables
    static TickType_t last_tick = 0;    // time when we received something from the serial interface for the last time
    static TickType_t current_tick = 0;
    current_tick = xTaskGetTickCount(); // get current time

    // Read bytes from serial link (UART or USB/JTAG interface)
    int bytes_read = db_read_serial(uart_read_buf, packet_size);

    if (bytes_read == 0) {
        // did not read anything this cycle -> check serial read timeout
        if (current_tick - last_tick >= pdMS_TO_TICKS(DB_PARAM_SERIAL_TIMEOUT_MS)) {
            // serial read timeout detected
            last_tick = current_tick;   // reset timeout
            // flush buffer to air interface -> send what we have in the buffer (already parsed)
            if (*serial_buff_pos > 0) {
                db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                *serial_buff_pos = 0;
            } else {
                // do nothing since buffer is empty anyway
            }
        } else {
            // nothing received but no timeout yet -> do nothing
        }
    } else {
        // have received something -> reset timeout
        last_tick = current_tick;
    }

    serial_total_byte_count += bytes_read; // increase total bytes read via serial interface
    // Parse each byte received
    for (int i = 0; i < bytes_read; ++i) {
        fmav_result_t result = {0};

        if (fmav_parse_and_check_to_frame_buf(&result, mav_parser_rx_buf, &fmav_status_serial, uart_read_buf[i])) {
            db_diag_record(result.res == FASTMAVLINK_PARSE_RESULT_OK ? DB_DIAG_MAV_VALID :
                result.res == FASTMAVLINK_PARSE_RESULT_MSGID_UNKNOWN ? DB_DIAG_MAV_UNKNOWN : DB_DIAG_MAV_INVALID, result.frame_len);
            if (result.msgid == 13000) {
                db_diag_record(DB_DIAG_PVT_SEEN, result.frame_len);
                if (result.res == FASTMAVLINK_PARSE_RESULT_OK || db_pvt_frame_valid(mav_parser_rx_buf, result.frame_len))
                    db_diag_record(DB_DIAG_PVT_VALID, result.frame_len);
            }
            ESP_LOGD(TAG, "Parser detected a full message (%lu total): result.frame_len %i", serial_total_decoded_mav_msgs,
                     result.frame_len);
            if (result.msgid == 13000 && db_pvt_frame_valid(mav_parser_rx_buf, result.frame_len)) {
                // A complete PVT update must not wait for packet-size batching or a continuous stream's idle timeout.
                if (*serial_buff_pos) {
                    db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                    *serial_buff_pos = 0;
                }
                db_send_to_all_clients(tcp_clients, udp_conns, mav_parser_rx_buf, result.frame_len);
                db_status_led_mark_serial_mavlink_rx();
                continue;
            }
            // Check if the new message will fit in the buffer
            if (result.frame_len > packet_size) {
                if (*serial_buff_pos > 0) {
                    db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                    *serial_buff_pos = 0;
                }
                // frame_len is bigger than DB_PARAM_SERIAL_PACK_SIZE -> Split into multiple messages since
                // e.g. ESP-NOW can only handle DB_ESPNOW_PAYLOAD_MAXSIZE bytes which is less than MAVLink max msg length
                uint16_t sent_bytes = 0;
                uint16_t next_chunk_len = 0;
                do {
                    next_chunk_len = result.frame_len - sent_bytes;
                    if (next_chunk_len > packet_size) {
                        next_chunk_len = packet_size;
                    } else {}
                    db_send_to_all_clients(tcp_clients, udp_conns, &mav_parser_rx_buf[sent_bytes], next_chunk_len);
                    sent_bytes += next_chunk_len;
                } while (sent_bytes < result.frame_len);
            } else if (*serial_buff_pos + result.frame_len > packet_size) {
                // New message won't fit into the buffer, send buffer first
                db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                *serial_buff_pos = 0;
                // copy the new message to the uart send buffer and set buffer position
                memcpy(&serial_buffer[*serial_buff_pos], mav_parser_rx_buf, result.frame_len);
                *serial_buff_pos += result.frame_len;
            } else {
                // copy the new message to the uart send buffer and set buffer position
                memcpy(&serial_buffer[*serial_buff_pos], mav_parser_rx_buf, result.frame_len);
                *serial_buff_pos += result.frame_len;
            }

            // Decode message and react to it if it was for us
            fmav_frame_buf_to_msg(&msg, &result, mav_parser_rx_buf);
            if (result.res == FASTMAVLINK_PARSE_RESULT_OK) {
                db_status_led_mark_serial_mavlink_rx();
                serial_total_decoded_mav_msgs++;
                if (fmav_msg_is_for_me(db_get_mav_sys_id(), db_get_mav_comp_id(), &msg)) {
                    // This will also instantly send a response. That is OK at this position since we buffer and send
                    // out only full packets and this "MAVLink packet injection" into the stream will not mess with the
                    // main MAVLink packet stream.
                    handle_mavlink_message(&msg, tcp_clients, udp_conns, &fmav_status_serial,
                                           DB_MAVLINK_DATA_ORIGIN_SERIAL);
                } else {
                    // message was not for us so ignore it
                }
            } else {
                // message had a parsing error - we cannot decode it so skip
            }
        } else {
            // do nothing since parser had a now new message, LENGTH_ERROR, CRC_ERROR or SIGNATURE_ERROR
        }
    }
    // done parsing all received data via UART
}

/**
 * Reads TRANS_RD_BYTES_NUM bytes from serial interface and checks if we already got enough bytes to send them out.
 * Timeout ensures that no data is getting stuck in the buffer. Once serial read timeout is reached, the buffer will be
 * flushed to the radio interface (send what we have)
 *
 * @param tcp_clients Array of connected TCP clients
 * @param udp_connection Structure containing all UDP connection data including the sockets
 * @param serial_buffer Buffer that gets filled with data and then sent via radio
 * @param serial_read_bytes Number of bytes already read for the current packet
 * Reads serial_timeout on every call; runtime parameter changes apply without reopening the serial link.
 * Timeout checks retain this mode's existing buffering and flush behavior.
 * @return No value; buffered bytes are sent when the size limit or configured timeout is reached.
 */
void db_read_serial_parse_transparent(int tcp_clients[], udp_conn_list_t *udp_connection, uint8_t serial_buffer[],
                                      unsigned int *serial_read_bytes) {
    uint16_t read;
    uint16_t packet_size = DB_PARAM_SERIAL_PACK_SIZE;
    if (packet_size < 1U) {
        packet_size = 1U;
    } else if (packet_size > DB_SERIAL_PACK_SIZE_MAX) {
        packet_size = DB_SERIAL_PACK_SIZE_MAX;
    }

    static bool serial_read_timeout_reached = false;
    static TickType_t last_tick = 0;    // time when we received something from the serial interface for the last time
    static TickType_t current_tick = 0;
    current_tick = xTaskGetTickCount(); // get current time

    // A runtime decrease can leave bytes buffered past the new packet limit. Flush them before subtracting.
    if (*serial_read_bytes >= packet_size) {
        db_send_to_all_clients(tcp_clients, udp_connection, serial_buffer, *serial_read_bytes);
        *serial_read_bytes = 0;
    }

    // read from UART directly into TCP & UDP send buffer
    if ((read = db_read_serial(&serial_buffer[*serial_read_bytes], (packet_size - *serial_read_bytes))) > 0) {
        serial_total_byte_count += read;    // increase total bytes read via UART
        *serial_read_bytes += read; // set new buffer position
        serial_read_timeout_reached = false;    // reset serial read timeout
        last_tick = current_tick;               // reset time for serial read timeout
    } else {
        /* did not read anything this cycle -> check serial read timeout */
        if (current_tick - last_tick >= pdMS_TO_TICKS(DB_PARAM_SERIAL_TIMEOUT_MS)) {
            serial_read_timeout_reached = true;
            last_tick = current_tick;
        } else {
            // no timeout detected
        }
    }
    // send serial data over the air interface
    if (*serial_read_bytes >= packet_size || (serial_read_timeout_reached && *serial_read_bytes > 0)) {
        db_send_to_all_clients(tcp_clients, udp_connection, serial_buffer, *serial_read_bytes);
        *serial_read_bytes = 0; // reset buffer position
        serial_read_timeout_reached = false;    // reset serial read timeout
    }
}

/** State shared with the RTCM framer callback while one serial read is converted to MAVLink. */
typedef struct {
    int *tcp_clients;
    udp_conn_list_t *udp_conns;
    uint8_t *serial_buffer;
    unsigned int *serial_buff_pos;
    uint16_t packet_size;
} db_rtcm_to_mavlink_ctx_t;

// MAVLink system id of the GPS_RTCM_DATA messages generated in RTCM mode. A fixed id of its own, so the corrections
// never appear to come from a vehicle (INAV/ArduPilot use 1..n) or a ground control station (usually 255).
#define DB_RTCM_MAV_SYS_ID 67U

static db_rtcm3_framer_t db_rtcm_framer;    // static zero init = empty framer
static fmav_status_t fmav_status_rtcm;      // transmit sequence of the generated GPS_RTCM_DATA messages
static uint8_t db_rtcm_mav_sequence = 0;    // 5 bit GPS_RTCM_DATA sequence id for fragmented RTCM messages

_Static_assert(DB_RTCM_BUNDLE_MAX + DB_RTCM_PACK_PREFIX_LEN <= DB_ESPNOW_V2_PAYLOAD_MAX,
               "A complete correction must fit one v2 packet");

// v2 GND: complete corrections waiting for one ESP-NOW packet. A correction is sent at once while the radio TX queue
// is empty, so there is no added delay at normal load. While packets are waiting for the radio, new corrections are
// collected and sent together as soon as the queue is empty again, when the next one does not fit, or when the RTCM
// input was quiet for serial_timeout. Bursts then need few large packets instead of many small ones.
static uint8_t db_rtcm_pack[DB_ESPNOW_V2_PAYLOAD_MAX];
static size_t db_rtcm_pack_len = 0;

/** @return true if no packet waits in the radio TX queue, so a new packet goes on air right after the current one */
static bool db_rtcm_radio_queue_empty(void) {
    return db_espnow_send_queue == NULL || uxQueueMessagesWaiting(db_espnow_send_queue) == 0;
}

/** Queue the collected corrections as one ESP-NOW v2 packet; does nothing when nothing is collected. */
static void db_rtcm_pack_flush(void) {
    if (db_rtcm_pack_len == 0) return;
    db_espnow_queue_rtcm(db_rtcm_pack, db_rtcm_pack_len);
    db_rtcm_pack_len = 0;
}

/**
 * Adds one bundle to the v2 packet being collected; sends the collected packet first if the bundle does not fit.
 * Sends right away when the radio TX queue is empty.
 *
 * @param bundle All #233 messages of one complete RTCM frame
 * @param length Length of the bundle
 */
static void db_rtcm_pack_add(const uint8_t *bundle, size_t length) {
    size_t used = db_rtcm_pack_append(db_rtcm_pack, db_rtcm_pack_len, sizeof(db_rtcm_pack), bundle, length);
    if (used == 0 && db_rtcm_pack_len > 0) {
        db_rtcm_pack_flush();
        used = db_rtcm_pack_append(db_rtcm_pack, 0, sizeof(db_rtcm_pack), bundle, length);
    }
    if (used > 0) db_rtcm_pack_len = used;
    if (db_rtcm_radio_queue_empty()) db_rtcm_pack_flush();
}

/**
 * Validates one bundle of a received v2 RTCM packet and delivers its frame: raw to the RTK GPS output if active,
 * otherwise its #233 messages to the flight controller.
 *
 * @param bundle All #233 messages of one RTCM frame
 * @param length Length of the bundle
 * @param context uint32_t[2] counters: valid, invalid
 */
static void db_handle_one_rtcm_bundle(const uint8_t *bundle, size_t length, void *context) {
    uint32_t *counters = (uint32_t *) context;
    static uint8_t frame[DB_RTCM3_MAX_FRAME_LEN];
    const size_t frame_length = db_rtcm_bundle_decode(bundle, length, frame, sizeof(frame));
    if (frame_length == 0) {
        counters[1]++;
        return;
    }
    counters[0]++;
    db_diag_record(DB_DIAG_RTCM_VALID, frame_length);
    db_diag_rtcm_frame(db_rtcm3_message_type(frame, frame_length), frame_length);
    db_status_led_mark_radio_rx();
    if (db_rtcm_uart_is_active()) {
        db_rtcm_uart_write_frame(frame, frame_length);
    } else {
        // The entire bundle is validated before any of its #233 bytes reach the flight controller.
        write_to_serial(bundle, (unsigned int) length);
    }
}

/**
 * Delivers a received v2 RTCM packet: one or more bundles (see db_rtcm_bundle.h), each validated on its own, so no
 * partial state is shared between packets or radio sources. A packet with broken framing delivers nothing.
 */
void db_handle_rtcm_bundle(const uint8_t *packet, size_t length) {
    static uint32_t counters[2];    // valid, invalid bundles
    static uint32_t packets, malformed;
    static int64_t last_log_us;
    packets++;
    if (db_rtcm_pack_for_each(packet, length, db_handle_one_rtcm_bundle, counters) < 0) malformed++;
    const int64_t now = esp_timer_get_time();
    if (now - last_log_us >= 10000000) {
        last_log_us = now;
        ESP_LOGI(TAG, "RTCM v2: packets=%lu malformed=%lu bundles valid=%lu invalid=%lu", (unsigned long) packets,
                 (unsigned long) malformed, (unsigned long) counters[0], (unsigned long) counters[1]);
    }
}

/**
 * Adds one complete MAVLink frame to the radio send buffer, using the same rules as the MAVLink serial mode:
 * the buffer is sent first if the frame does not fit, and a frame larger than the packet size is sent in chunks.
 *
 * @param ctx Send buffer, its fill position and the radio clients
 * @param frame Complete MAVLink frame
 * @param frame_length Number of bytes in frame
 */
static void db_rtcm_buffer_mavlink_frame(db_rtcm_to_mavlink_ctx_t *ctx, uint8_t *frame, uint16_t frame_length) {
    if (frame_length > ctx->packet_size) {
        if (*ctx->serial_buff_pos > 0) {
            db_send_to_all_clients(ctx->tcp_clients, ctx->udp_conns, ctx->serial_buffer, *ctx->serial_buff_pos);
            *ctx->serial_buff_pos = 0;
        }
        uint16_t sent_bytes = 0;
        while (sent_bytes < frame_length) {
            uint16_t chunk = frame_length - sent_bytes;
            if (chunk > ctx->packet_size) {
                chunk = ctx->packet_size;
            }
            db_send_to_all_clients(ctx->tcp_clients, ctx->udp_conns, &frame[sent_bytes], chunk);
            sent_bytes += chunk;
        }
        return;
    }
    if (*ctx->serial_buff_pos + frame_length > ctx->packet_size) {
        db_send_to_all_clients(ctx->tcp_clients, ctx->udp_conns, ctx->serial_buffer, *ctx->serial_buff_pos);
        *ctx->serial_buff_pos = 0;
    }
    memcpy(&ctx->serial_buffer[*ctx->serial_buff_pos], frame, frame_length);
    *ctx->serial_buff_pos += frame_length;
}

/**
 * RTCM framer callback: wraps one complete, CRC-checked RTCM3 frame into MAVLink GPS_RTCM_DATA messages (#233),
 * fragmented according to the MAVLink rules, and adds them to the radio send buffer.
 *
 * @param frame Complete RTCM3 frame
 * @param frame_length Number of bytes in frame
 * @param context db_rtcm_to_mavlink_ctx_t of the current serial read
 */
static void db_rtcm_frame_to_mavlink(const uint8_t *frame, uint16_t frame_length, void *context) {
    db_rtcm_to_mavlink_ctx_t *ctx = (db_rtcm_to_mavlink_ctx_t *) context;
    db_diag_record(DB_DIAG_RTCM_VALID, frame_length);
    db_diag_rtcm_frame(db_rtcm3_message_type(frame, frame_length), frame_length);
    if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_GND && db_espnow_v2_enabled()) {
        static uint8_t bundle[DB_RTCM_BUNDLE_MAX];
        const size_t length = db_rtcm_bundle_encode(frame, frame_length, DB_RTCM_MAV_SYS_ID, db_get_mav_comp_id(),
                                                    &db_rtcm_mav_sequence, &fmav_status_rtcm, bundle, sizeof(bundle));
        if (length > 0) db_rtcm_pack_add(bundle, length);
        return; // Sent with the other corrections of this epoch when the input goes quiet or the packet is full.
    }
    db_rtcm_mav_part_t parts[DB_RTCM_MAV_MAX_PARTS];
    const uint8_t part_count = db_rtcm_mav_split(frame, frame_length, &db_rtcm_mav_sequence, parts);
    for (uint8_t i = 0; i < part_count; i++) {
        // fastmavlink always copies the full 180 byte data field, so never hand it a pointer into the frame directly
        uint8_t data[DB_RTCM_MAV_DATA_LEN] = {0};
        memcpy(data, parts[i].data, parts[i].length);
        uint8_t mav_frame[FASTMAVLINK_MSG_GPS_RTCM_DATA_FRAME_LEN_MAX];
        const uint16_t mav_frame_length = fmav_msg_gps_rtcm_data_pack_to_frame_buf(
                mav_frame, DB_RTCM_MAV_SYS_ID, db_get_mav_comp_id(), parts[i].flags, parts[i].length, data,
                &fmav_status_rtcm);
        db_rtcm_buffer_mavlink_frame(ctx, mav_frame, mav_frame_length);
    }
    ESP_LOGD(TAG, "RTCM %u (%u bytes) -> %u GPS_RTCM_DATA", db_rtcm3_message_type(frame, frame_length), frame_length,
             part_count);
}

/**
 * Reads raw RTCM3 from the serial interface (e.g. the RTCM output of a GNSS base), checks every frame with its CRC and
 * sends it via the radio link as MAVLink GPS_RTCM_DATA (#233) messages. Bytes that are not part of a valid RTCM3 frame
 * (UBX, NMEA, noise) are skipped. The generated MAVLink frames are packed like in the MAVLink serial mode and the send
 * buffer is flushed when the configured serial read timeout passes without new serial data.
 *
 * @param tcp_clients Array of connected TCP clients
 * @param udp_conns Structure containing all UDP connection data including the sockets
 * @param serial_buffer Buffer that collects MAVLink frames until they are sent via radio
 * @param serial_buff_pos Number of bytes already in serial_buffer
 */
static void db_read_rtcm_source(int *tcp_clients, udp_conn_list_t *udp_conns, uint8_t *serial_buffer,
                               unsigned int *serial_buff_pos, bool dedicated) {
    uint8_t uart_read_buf[DB_SERIAL_PACK_SIZE_MAX];
    uint16_t packet_size = DB_PARAM_SERIAL_PACK_SIZE;
    if (packet_size < 1U) {
        packet_size = 1U;
    } else if (packet_size > DB_SERIAL_PACK_SIZE_MAX) {
        packet_size = DB_SERIAL_PACK_SIZE_MAX;
    }
    db_rtcm_to_mavlink_ctx_t ctx = {
            .tcp_clients = tcp_clients,
            .udp_conns = udp_conns,
            .serial_buffer = serial_buffer,
            .serial_buff_pos = serial_buff_pos,
            .packet_size = packet_size,
    };

    // Flush data accumulated with a larger previous packet size before using the new limit.
    if (*serial_buff_pos >= packet_size) {
        db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
        *serial_buff_pos = 0;
    }

    static TickType_t last_tick = 0;    // time when we received something from the serial interface for the last time
    const TickType_t current_tick = xTaskGetTickCount();

    // v2: corrections collected while the radio was busy go out as one packet as soon as its TX queue is empty
    if (db_rtcm_pack_len > 0 && db_rtcm_radio_queue_empty()) db_rtcm_pack_flush();

    const int bytes_read = dedicated ? db_rtcm_uart_read(uart_read_buf, sizeof(uart_read_buf)) :
                                      db_read_serial(uart_read_buf, sizeof(uart_read_buf));
    if (bytes_read <= 0) {
        // did not read anything this cycle -> check serial read timeout
        if (current_tick - last_tick >= pdMS_TO_TICKS(DB_PARAM_SERIAL_TIMEOUT_MS)) {
            last_tick = current_tick;
            // Release real frames held back by a false frame start that is still waiting for bytes.
            const uint32_t skipped = db_rtcm_framer.skipped_bytes;
            db_rtcm3_framer_on_idle(&db_rtcm_framer, db_rtcm_frame_to_mavlink, &ctx);
            if (db_rtcm_framer.skipped_bytes != skipped) db_diag_record(DB_DIAG_RTCM_SKIPPED, db_rtcm_framer.skipped_bytes - skipped);
            db_rtcm_pack_flush();   // v2: the epoch is complete, send all collected corrections as one packet
            if (*serial_buff_pos > 0) {
                db_send_to_all_clients(tcp_clients, udp_conns, serial_buffer, *serial_buff_pos);
                *serial_buff_pos = 0;
            }
        }
        return;
    }
    last_tick = current_tick;
    serial_total_byte_count += bytes_read;
    db_diag_record(DB_DIAG_RTCM_INPUT, bytes_read);
    const uint32_t skipped = db_rtcm_framer.skipped_bytes;
    db_rtcm3_framer_feed(&db_rtcm_framer, uart_read_buf, (size_t) bytes_read, db_rtcm_frame_to_mavlink, &ctx);
    if (db_rtcm_framer.skipped_bytes != skipped) db_diag_record(DB_DIAG_RTCM_SKIPPED, db_rtcm_framer.skipped_bytes - skipped);
}

/** Feed the legacy single-port raw correction mode from its configured main serial source. */
void db_read_serial_rtcm_to_mavlink(int *tcp_clients, udp_conn_list_t *udp_conns, uint8_t *buffer, unsigned int *position) {
    db_read_rtcm_source(tcp_clients, udp_conns, buffer, position, false);
}

/** Feed UART0 RTCM independently of main-port MAVLink, retaining a separate batching buffer. */
void db_read_dedicated_rtcm(int *tcp_clients, udp_conn_list_t *udp_conns) {
    static uint8_t buffer[UART_BUF_SIZE];
    static unsigned int position;
    if (db_rtcm_uart_input_active()) db_read_rtcm_source(tcp_clients, udp_conns, buffer, &position, true);
}
