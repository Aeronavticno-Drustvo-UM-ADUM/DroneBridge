#include <sys/cdefs.h>
/*
 *   This file is part of DroneBridge:https://github.com/DroneBridge/ESP32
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

#ifndef DB_ESP32_DB_ESP_NOW_H
#define DB_ESP32_DB_ESP_NOW_H

#include <stdint.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <esp_now.h>
#include "db_espnow_limits.h"
#include "db_espnow_wire.h"

#define ESPNOW_QUEUE_SIZE   6
// Task stacks were 40960 bytes each. Measured on the C3 bench (MAVLink, Dec 2026): the radio task used ~2 KB and the
// ESP-NOW control task ~10 KB. Lowered a little, keeping a big margin for code paths not yet measured (RTCM, config).
// Check stack_free_radio / stack_free_control in status after changing anything here.
#define DB_ESPNOW_TASK_STACK_SIZE           (24 * 1024)
#define DB_CONTROL_ESPNOW_TASK_STACK_SIZE   (32 * 1024)
#define DB_ESPNOW_SEND_QUEUE_SIZE   16  // radio TX queue: room for bursts of packed RTCM next to telemetry
#define DB_ESPNOW_RTCM_ENQUEUE_WAIT_MS 10   // how long a correction packet may wait for a free TX queue slot
#define DB_ESPNOW_SEND_QUEUE_WAIT_MS 10   // how long a packet from the serial port may wait for a free TX queue slot
// GND -> AIR internal telemetry (RSSI and loss of each AIR as heard by the GND, 249 bytes on air): sent on a timer.
// The AIR only uses it for the remote RSSI of its RADIO_STATUS, so 1 Hz is plenty. Sent whatever the link quality.
#define DB_ESPNOW_INTERNAL_TELEMETRY_PERIOD_US 1000000LL
#define DB_ESPNOW_INTERNAL_TELEMETRY_RETRY_US   10000LL   // send queue was full: try again after this long
#define DB_ESPNOW_AES_KEY_LEN      256  // in bits 128 & 192 are supported by ESP32
#define DB_ESPNOW_PAYLOAD_MAXSIZE DB_ESPNOW_LEGACY_PAYLOAD_MAX

#define IS_BROADCAST_ADDR(addr) (memcmp(addr, BROADCAST_MAC, ESP_NOW_ETH_ALEN) == 0)

extern QueueHandle_t db_espnow_send_queue;    // Queue that contains data to be sent via ESP-NOW
extern QueueHandle_t db_uart_write_queue;    // Queue that contains data to be written to UART (filled by ESP-NOW task)

typedef struct {
    int8_t gnd_rssi;               // RSSI in dBm of that peer when we received the last message
    uint16_t last_seq_num;          // low 16 bits retained for legacy telemetry; full sequence is tracked locally
    uint16_t gnd_rx_lost_packets;   // number of lost packets on the GND side
    uint8_t broadcast_peer_mac[ESP_NOW_ETH_ALEN];  // mac address of a peer that sent us broadcast messages
} __attribute__((__packed__)) db_esp_now_bpeer_info_t;

// structure used by ESP-NOW (manly GND) to keep infos about RSSI from every device that sent us something
typedef struct {
    uint8_t size;               // number of peers within db_esp_now_bpeer_info
    int8_t gnd_noise_floor;    // noise floor as measured on GND side (not all ESP32s support that feature)
    db_esp_now_bpeer_info_t db_esp_now_bpeer_info[DB_ESPNOW_MAX_BROADCAST_PEERS];
} __attribute__((__packed__)) db_esp_now_clients_list_t;    // structure is sent as ESP-NOW internal telemetry frame to AIR ESP32

typedef enum {
    DB_ESPNOW_SEND_CB,
    DB_ESPNOW_RECV_CB,
} db_espnow_event_id_t;

typedef struct {
    uint8_t mac_addr[ESP_NOW_ETH_ALEN];
    esp_now_send_status_t status;
} db_espnow_event_send_cb_t;

typedef struct {
    uint8_t mac_addr[ESP_NOW_ETH_ALEN];
    int8_t rssi;
    int8_t noise_floor;
    uint16_t data_len;
    uint8_t *data;
} db_espnow_event_recv_cb_t;

typedef union {
    db_espnow_event_send_cb_t send_cb;
    db_espnow_event_recv_cb_t recv_cb;
} db_espnow_event_info_t;

/* When ESPNOW sending or receiving callback function is called, post event to ESPNOW task. */
typedef struct {
    db_espnow_event_id_t id;
    db_espnow_event_info_t info;
} db_espnow_event_t;

/* Element of db_espnow_send_queue. */
typedef struct {
    uint16_t data_len;
    uint8_t *data;
    db_espnow_queue_event_type_t packet_type;   // only relevant when reading queue that sends via ESP-NOW
} db_espnow_queue_event_t;

/** Element of db_uart_write_queue, including the source stream identity. */
typedef struct {
    uint16_t data_len;
    uint8_t *data;
    uint8_t source_mac[ESP_NOW_ETH_ALEN];
    uint32_t seq_num;
    uint8_t origin;
    uint8_t packet_type;
} db_espnow_uart_queue_event_t;

typedef struct {
    uint8_t origin;                         // type: db_espnow_data_origin_t: 0=packet sent by GCS - 1=packet sent by drone
    uint8_t packet_type;                    // DB_ESP_NOW_PACKET_TYPE_DATA or DB_ESP_NOW_PACKET_TYPE_INTERNAL_TELEMETRY or FEC in the future
    uint32_t seq_num;                       // Sequence number of the packet
    uint8_t aes_iv[DB_ESPNOW_AES_IV_LEN];   // Initialization vector for AES
} __attribute__((__packed__)) db_esp_now_packet_header_t;             // authenticated but NOT encrypted by AES-GCM

typedef struct {
    uint8_t payload_length_decrypted;           // length of unencrypted payload
    uint8_t payload[DB_ESPNOW_PAYLOAD_MAXSIZE]; // actual payload data
} __attribute__((__packed__)) db_esp_now_packet_protected_data_t; // encrypted & authenticated by AES-GCM

/* DroneBridge for ESP32 ESP-NOW packet */
typedef struct {
    db_esp_now_packet_header_t db_esp_now_packet_header;
    uint8_t tag[DB_ESPNOW_AES_TAG_LEN];     // AES-GCM Tag
    db_esp_now_packet_protected_data_t db_esp_now_packet_protected_data;    // shall be last in struct, so we can cut off when payload is smaller
} __attribute__((__packed__)) db_esp_now_packet_t;  // total size must be <=250bytes (ESP-NOW requirement)

void db_start_espnow_module();
/** Most packets ever waiting in the radio send queue since boot (queue size: DB_ESPNOW_SEND_QUEUE_SIZE). */
unsigned db_espnow_send_queue_peak(void);
/** Most received packets ever waiting to be written to the serial port since boot (queue size: ESPNOW_QUEUE_SIZE). */
unsigned db_espnow_uart_write_queue_peak(void);

/** Return the boot-selected transport mode; parameter changes take effect after reboot. */
bool db_espnow_v2_enabled(void);

/** Return the explicitly requested broadcast PHY, or zero for the SDK default. */
uint8_t db_espnow_phy_requested(void);
/** Return the applied PHY profile, -1 on a failed request, or zero for an unspecified SDK default. */
int db_espnow_phy_applied(void);
/** Return the last PHY configuration API result. */
esp_err_t db_espnow_phy_error(void);

/** Return the maximum user payload of the boot-selected transport envelope. */
size_t db_espnow_payload_max(void);

/** Copy one packed correction payload to the TX queue, waiting up to DB_ESPNOW_RTCM_ENQUEUE_WAIT_MS; false = dropped. */
bool db_espnow_queue_rtcm(const uint8_t *bundle, size_t length);

_Noreturn void process_espnow_data();

#endif //DB_ESP32_DB_ESP_NOW_H
