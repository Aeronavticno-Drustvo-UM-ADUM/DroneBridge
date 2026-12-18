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

#include <sys/cdefs.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/timers.h>
#include <string.h>
#include <esp_crc.h>
#include <esp_timer.h>
#include <stdatomic.h>
#include <mbedtls/gcm.h>
#include <mbedtls/md.h>
#include <mbedtls/pkcs5.h>
#include "db_esp_now.h"

#include <db_parameters.h>
#include "db_diagnostics.h"

#include "globals.h"
#include "main.h"
#include "espnow.h"

#define TAG "DB_ESPNOW"

// A normal "send done" callback comes back in about 1-5 ms. If none came after this long,
// we stop waiting for it so one lost callback can not stop the radio forever.
#define DB_ESPNOW_SEND_CALLBACK_TIMEOUT_US (50 * 1000)

static const uint8_t BROADCAST_MAC[ESP_NOW_ETH_ALEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static QueueHandle_t db_espnow_send_recv_callback_queue;    // Queue that contains ESP-NOW callback results
QueueHandle_t db_espnow_send_queue;    // Queue that contains data to be sent via ESP-NOW (filled by control task)
QueueHandle_t db_uart_write_queue;    // Queue that contains data to be written to UART (filled by ESP-NOW task)
static db_esp_now_clients_list_t *db_esp_now_clients_list; // Local list of known ESP-NOW peers with the last RSSI value and noise floor and sequence number

// Owned by the ESP-NOW task; large wire/scratch buffers are never placed on the callback stack.
static uint32_t s_sequence;
static bool s_v2;
static atomic_uchar s_phy_requested;
static atomic_int s_phy_applied;
static atomic_int s_phy_error;

/** Report the PHY request captured at radio initialization. */
uint8_t db_espnow_phy_requested(void) { return atomic_load(&s_phy_requested); }
/** Report only an API-confirmed PHY profile; zero does not claim a specific SDK default rate. */
int db_espnow_phy_applied(void) { return atomic_load(&s_phy_applied); }
/** Expose PHY configuration failure without hiding it behind the requested setting. */
esp_err_t db_espnow_phy_error(void) { return atomic_load(&s_phy_error); }
static uint8_t s_wire[DB_ESPNOW_V2_MAX];
static uint8_t s_plain[DB_ESPNOW_V2_PAYLOAD_MAX + 2U];
static atomic_bool s_send_complete;
static atomic_uint_least32_t s_tx_failed, s_rx_rejected, s_rx_queue_dropped, s_rtcm_queued, s_rtcm_dropped;
static uint32_t s_rtcm_submitted, s_rtcm_received;
static uint32_t s_peer_sequence[DB_ESPNOW_MAX_BROADCAST_PEERS];
static bool s_peer_seen[DB_ESPNOW_MAX_BROADCAST_PEERS];
static uint16_t s_tx_max, s_rx_max;
// Most packets ever waiting in each queue since boot. If a peak reaches the queue size, packets were dropped there.
static atomic_uint s_send_queue_peak, s_uart_write_queue_peak;
static int64_t s_stats_us;
mbedtls_gcm_context aes;

_Static_assert(DB_ESPNOW_V2_MAX <= ESP_NOW_MAX_DATA_LEN_V2, "SDK must support large ESP-NOW v2 packets");

/** Return the transport selected at initialization; changing the saved setting requires a reboot. */
bool db_espnow_v2_enabled(void) { return s_v2; }

/** Return the current envelope's payload capacity, excluding authentication and length fields. */
size_t db_espnow_payload_max(void) {
    return s_v2 ? DB_ESPNOW_V2_PAYLOAD_MAX : DB_ESPNOW_LEGACY_PAYLOAD_MAX;
}

/** Queue a whole correction without waiting behind a full queue or allocating unbounded memory. */
bool db_espnow_queue_rtcm(const uint8_t *bundle, size_t length) {
    if (!s_v2 || DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_GND || bundle == NULL || length == 0 ||
        length > DB_ESPNOW_V2_PAYLOAD_MAX || db_espnow_send_queue == NULL) {
        atomic_fetch_add(&s_rtcm_dropped, 1);
        db_diag_record(DB_DIAG_RADIO_QUEUE_DROP, length);
        return false;
    }
    db_espnow_queue_event_t event = {.data_len = (uint16_t) length, .packet_type = DB_ESP_NOW_PACKET_TYPE_RTCM};
    event.data = malloc(length);
    if (event.data == NULL) {
        atomic_fetch_add(&s_rtcm_dropped, 1);
        db_diag_record(DB_DIAG_RADIO_QUEUE_DROP, length);
        return false;
    }
    memcpy(event.data, bundle, length);
    // Called by the control task only. A short wait rides out a full queue while the radio sends; the serial input
    // keeps buffering meanwhile. Never called from the ESP-NOW task itself, which must not block on its own queue.
    if (xQueueSend(db_espnow_send_queue, &event, pdMS_TO_TICKS(DB_ESPNOW_RTCM_ENQUEUE_WAIT_MS)) != pdTRUE) {
        free(event.data);
        atomic_fetch_add(&s_rtcm_dropped, 1);
        db_diag_record(DB_DIAG_RADIO_QUEUE_DROP, length);
        return false;
    }
    db_diag_record(DB_DIAG_RADIO_QUEUED, length);
    atomic_fetch_add(&s_rtcm_queued, 1);
    return true;
}

/** Report cumulative local transport counters; successful submissions do not prove remote delivery. */
static void db_espnow_log_stats(void) {
    const int64_t now = esp_timer_get_time();
    if (now - s_stats_us < 10000000) return;
    s_stats_us = now;
    ESP_LOGI(TAG, "transport v%u: RTCM queued=%lu submitted=%lu tx_dropped=%lu received=%lu; "
                  "tx_failed=%lu rx_rejected=%lu rx_queue_dropped=%lu max_tx=%u max_rx=%u bytes",
             s_v2 ? 2U : 1U, (unsigned long) atomic_load(&s_rtcm_queued), (unsigned long) s_rtcm_submitted,
             (unsigned long) atomic_load(&s_rtcm_dropped), (unsigned long) s_rtcm_received,
             (unsigned long) atomic_load(&s_tx_failed), (unsigned long) atomic_load(&s_rx_rejected),
             (unsigned long) atomic_load(&s_rx_queue_dropped), s_tx_max, s_rx_max);
}

/**
 * Returns whether the local radio role is configured to accept a packet origin.
 *
 * AIR-to-AIR delivery is deliberately limited to MAVLink mode so MSP/LTM and
 * transparent serial links retain their existing peer isolation.
 *
 * @param origin Authenticated origin value from an ESP-NOW packet header.
 * @return true when packets from the origin may be processed locally.
 */
static bool db_espnow_origin_is_allowed(const uint8_t origin) {
    if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_GND) {
        return origin == DB_ESPNOW_ORIGIN_AIR || (DB_PARAM_MONITOR_RX_ALL && origin == DB_ESPNOW_ORIGIN_GND);
    }
    if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_AIR) {
        return origin == DB_ESPNOW_ORIGIN_GND ||
               (origin == DB_ESPNOW_ORIGIN_AIR &&
                DB_PARAM_SERIAL_PROTO == DB_SERIAL_PROTOCOL_MAVLINK &&
                DB_PARAM_ESPNOW_AIR2AIR);
    }
    return false;
}

/**
 * Generates a AES key from a password using pkcs5 - pbkdf2 and mbedTLS
 *
 * @param password The password that gets transformed to PKCS5 key used for encryption
 * @param key Output buffer for the key
 * @param keylen Length of the aes key to be generated
 */
void generate_pkcs5_key(const char* password, unsigned char* key, size_t keylen) {
    mbedtls_md_context_t mdctx;
    const mbedtls_md_info_t* md_info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256); // Use SHA-256 for key derivation

    // Initialize the context
    mbedtls_md_init(&mdctx);
    int ret = mbedtls_md_setup(&mdctx, md_info, 0);
    switch (ret) {
        case 0:
            // success
            break;
        case MBEDTLS_ERR_MD_BAD_INPUT_DATA:
            ESP_LOGW(TAG, "mbedtls_md_setup returned MBEDTLS_ERR_MD_BAD_INPUT_DATA");
            break;
        case MBEDTLS_ERR_MD_ALLOC_FAILED:
            ESP_LOGW(TAG, "mbedtls_md_setup returned MBEDTLS_ERR_MD_ALLOC_FAILED");
            break;
        default:
            ESP_LOGW(TAG, "mbedtls_md_setup returned unknown error: %i", ret);
            break;
    }
    static unsigned char generic_salt[] = "GenSalt147894562";    // Generic on purpose. No need for salt in this application
    ret = mbedtls_pkcs5_pbkdf2_hmac_ext(MBEDTLS_MD_SHA256,
                                        (const unsigned char *)password, strlen(password),
                                        generic_salt, strlen((char*) generic_salt), 10000, keylen, key);
    switch (ret) {
        case 0:
            // success
            break;
        case MBEDTLS_ERR_PKCS5_BAD_INPUT_DATA:
            ESP_LOGW(TAG, "MBEDTLS_ERR_PKCS5_BAD_INPUT_DATA");
            break;
        case MBEDTLS_ERR_PKCS5_INVALID_FORMAT:
            ESP_LOGW(TAG, "MBEDTLS_ERR_PKCS5_INVALID_FORMAT");
            break;
        case MBEDTLS_ERR_PKCS5_FEATURE_UNAVAILABLE:
            ESP_LOGW(TAG, "MBEDTLS_ERR_PKCS5_FEATURE_UNAVAILABLE");
            break;
        case MBEDTLS_ERR_PKCS5_PASSWORD_MISMATCH:
            ESP_LOGW(TAG, "MBEDTLS_ERR_PKCS5_PASSWORD_MISMATCH");
            break;
        default:
            ESP_LOGW(TAG, "mbedtls_pkcs5_pbkdf2_hmac returned unknown error: %02x", ret);
            break;
    }
    // Clean up
    mbedtls_md_free(&mdctx);
}

/** Encrypt and submit one queued message using the boot-selected envelope. Called only by the radio task. */
static bool db_espnow_send_event(const db_espnow_queue_event_t *event) {
    uint8_t iv[DB_ESPNOW_AES_IV_LEN];
    esp_fill_random(iv, sizeof(iv));
    const uint8_t origin = DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_GND ? DB_ESPNOW_ORIGIN_GND : DB_ESPNOW_ORIGIN_AIR;
    const size_t length = db_espnow_wire_encode(&aes, s_v2 ? DB_ESPNOW_WIRE_V2 : DB_ESPNOW_WIRE_LEGACY,
                                               origin, (uint8_t) event->packet_type, s_sequence, iv,
                                               event->data, event->data_len, s_wire, sizeof(s_wire));
    if (length == 0 || esp_now_send(BROADCAST_MAC, s_wire, length) != ESP_OK) {
        db_diag_record(DB_DIAG_RADIO_SUBMIT_FAIL, length);
        atomic_fetch_add(&s_tx_failed, 1);
        if (event->packet_type == DB_ESP_NOW_PACKET_TYPE_RTCM) atomic_fetch_add(&s_rtcm_dropped, 1);
        return false;
    }
    db_diag_record(DB_DIAG_RADIO_SUBMITTED, length);
    s_sequence++;
    if (length > s_tx_max) s_tx_max = (uint16_t) length;
    if (event->packet_type == DB_ESP_NOW_PACKET_TYPE_RTCM) s_rtcm_submitted++;
    return true;
}

/**
 * Tries to read one entry from the ESP-NOW send queue (mainly filled by the UART task) and sends the data via broadcast.
 * Only call this function when the last ESP-NOW send callback has returned! Otherwise order of packets is not guaranteed
 *
 * @return false if no packet was sent, true if packet was sent (actual sending will be confirmed by the send-callback)
 */
bool db_read_uart_queue_and_send() {
    db_espnow_queue_event_t event;
    if (db_espnow_send_queue == NULL || xQueueReceive(db_espnow_send_queue, &event, 0) != pdTRUE) return false;
    const bool sent = db_espnow_send_event(&event);
    free(event.data);
    return sent;
}

/**
 * Add a new ESP-NOW broadcast peer to the list of known ESP-NOW peers. Checks if peer is already known based on MAC.
 * List is then used to keep track of the RSSI, packet loss and signal quality on GND side.
 *
 * @param esp_now_clients List of broadcast peers (ESP-NOW) with their RSSI
 * @param broadcast_peer_mac MAC address of a potentially new broadcast peer
 * @return index of the peer inside the list or -1 in case of error e.g. if list is full or not initialized
 */
int16_t update_peer_list(db_esp_now_clients_list_t *esp_now_clients, uint8_t broadcast_peer_mac[6]) {
    if (esp_now_clients == NULL) { // Check if the list is NULL
        return -1; // Do nothing
    }
    for (uint8_t i = 0; i < esp_now_clients->size; i++) {
        if (memcmp(esp_now_clients->db_esp_now_bpeer_info[i].broadcast_peer_mac, broadcast_peer_mac, ESP_NOW_ETH_ALEN) == 0) {
            // found the client - he is already part of the known clients list
            return i;
        }
    }
    if (esp_now_clients->size == DB_ESPNOW_MAX_BROADCAST_PEERS) { // Check if the list is full
        return -1; // Do nothing - list is full already
    } else {
        // Add new peer to list - Copy the element data to the end of the array
        db_esp_now_bpeer_info_t db_esp_now_bpeer_info = {.gnd_rssi = -127, .last_seq_num = 0, .gnd_rx_lost_packets = 0};
        memcpy(db_esp_now_bpeer_info.broadcast_peer_mac, broadcast_peer_mac, ESP_NOW_ETH_ALEN);
        esp_now_clients->db_esp_now_bpeer_info[esp_now_clients->size] = db_esp_now_bpeer_info;
        esp_now_clients->size++; // Increment the size of the list
        return (esp_now_clients->size-1) ;
    }
}

/**
 * Steps to process received ESPNOW data. ESP firmware ensures that only correct packets are forwarded to us
 * 1. Decrypt & authenticate
 * 2. Check if we know the client based on MAC - update rssi in case we are GND - AIR side only expects to only ever have on GND peer anyways
 * 3. Check sequence number and if we are GND station then update lost packet count based on seq. numbers
 * 4. Write payload to uart-queue so it can be processed by the control_espnow task
 *
 * @param data Received raw data via ESP-NOW
 * @param data_len  Length of received data
 * @param src_addr Source MAC address of the data
 * @param rssi RSSI in dBm of this packet
 * @param noise_floor Noise floor in dBm measured while receiving this packet
 */
void db_espnow_process_rcv_data(uint8_t *data, uint16_t data_len, uint8_t *src_addr, int8_t rssi, int8_t noise_floor) {
    db_espnow_wire_info_t info;
    if (src_addr == NULL || !db_espnow_wire_decode(&aes, data, data_len, &info, s_plain, sizeof(s_plain)) ||
        (info.format == DB_ESPNOW_WIRE_V2 && !s_v2) || !db_espnow_origin_is_allowed(info.origin)) {
        atomic_fetch_add(&s_rx_rejected, 1);
        db_diag_record(DB_DIAG_RADIO_RX_REJECTED, 0);
        return;
    }
    const uint8_t origin = info.origin;
    const uint8_t *payload = s_plain + info.length_bytes;
    db_diag_record(DB_DIAG_RADIO_RX_ACCEPTED, data_len);
    if (data_len > s_rx_max) s_rx_max = data_len;

    /* Check if we know that peer already */
    if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_GND && origin == DB_ESPNOW_ORIGIN_AIR) {
        db_esp_now_clients_list->gnd_noise_floor = noise_floor;
        int16_t peer_index = update_peer_list(db_esp_now_clients_list, src_addr);
        if (peer_index != -1) {
            // Update the list with RSSI and packet loss only on the GND side.
            db_esp_now_clients_list->db_esp_now_bpeer_info[peer_index].gnd_rssi = rssi;
            // Preserve the legacy telemetry layout while tracking the full 32-bit sequence locally.
            db_esp_now_bpeer_info_t *peer = &db_esp_now_clients_list->db_esp_now_bpeer_info[peer_index];
            const uint32_t step = info.sequence - s_peer_sequence[peer_index];
            if (s_peer_seen[peer_index] && step > 0 && step < 0x80000000U) {
                const uint32_t missing = step - 1U;
                const uint32_t room = UINT16_MAX - peer->gnd_rx_lost_packets;
                peer->gnd_rx_lost_packets += (uint16_t) (missing > room ? room : missing);
            } else if (s_peer_seen[peer_index] && step >= 0x80000000U) {
                peer->gnd_rx_lost_packets = 0; // Sender restart or reordered packet; no invented loss burst.
            }
            if (!s_peer_seen[peer_index] || step != 0) s_peer_sequence[peer_index] = info.sequence;
            s_peer_seen[peer_index] = true;
            peer->last_seq_num = (uint16_t) info.sequence;
        }
    } else if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_AIR && origin == DB_ESPNOW_ORIGIN_GND) {
        // AIR link quality must describe the GND link, never a neighbouring AIR peer.
        db_esp_signal_quality.air_rssi = rssi;
        db_esp_signal_quality.air_noise_floor = noise_floor;
    }

    /* Process packet depending on packet type */
    if (info.type == DB_ESP_NOW_PACKET_TYPE_DATA || info.type == DB_ESP_NOW_PACKET_TYPE_RTCM) {
        // Pass data to UART queue
        db_espnow_uart_queue_event_t db_uart_evt = {0};
        db_uart_evt.data_len = (uint16_t) info.payload_length;
        db_uart_evt.packet_type = info.type;
        db_uart_evt.data = malloc(db_uart_evt.data_len);
        if (db_uart_evt.data == NULL) {
            atomic_fetch_add(&s_rx_queue_dropped, 1);
            db_diag_record(DB_DIAG_RADIO_RX_QUEUE_DROP, db_uart_evt.data_len);
            return;
        }
        memcpy(db_uart_evt.data, payload, db_uart_evt.data_len);
        memcpy(db_uart_evt.source_mac, src_addr, ESP_NOW_ETH_ALEN);
        db_uart_evt.seq_num = info.sequence;
        db_uart_evt.origin = origin;
        if (xQueueSend(db_uart_write_queue, &db_uart_evt, 0) != pdTRUE) {
            atomic_fetch_add(&s_rx_queue_dropped, 1);
            db_diag_record(DB_DIAG_RADIO_RX_QUEUE_DROP, db_uart_evt.data_len);
            free(db_uart_evt.data);
        } else {
            if (info.type == DB_ESP_NOW_PACKET_TYPE_RTCM) s_rtcm_received++;
        }
    } else if (info.type == DB_ESP_NOW_PACKET_TYPE_INTERNAL_TELEMETRY &&
               DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_AIR && origin == DB_ESPNOW_ORIGIN_GND) {
        /* This is only called on the AIR side since GND sends telemetry to AIR only */
        if (info.payload_length != sizeof(db_esp_now_clients_list_t)) {
            ESP_LOGW(TAG, "Ignoring ESP-NOW internal telemetry with unexpected payload length");
            return;
        }
        const db_esp_now_clients_list_t *clients = (const db_esp_now_clients_list_t*) payload;
        ESP_LOGD(TAG, "Received internal telemetry frame containing %i entries", clients->size);
        if (clients->size > DB_ESPNOW_MAX_BROADCAST_PEERS) {
            atomic_fetch_add(&s_rx_rejected, 1);
            db_diag_record(DB_DIAG_RADIO_RX_REJECTED, 0);
            return;
        }
        for (int i = 0; i < clients->size; i++) {
            if (memcmp(LOCAL_MAC_ADDRESS, clients->db_esp_now_bpeer_info[i].broadcast_peer_mac, ESP_NOW_ETH_ALEN) == 0) {
                // found us (this local ESP32 AIR unit) -> update internal telemetry buffer,
                // so it gets sent with next Mavlink RADIO STATUS in case MAVLink radio status is enabled
                db_esp_signal_quality.gnd_noise_floor = clients->gnd_noise_floor;
                db_esp_signal_quality.gnd_rssi = clients->db_esp_now_bpeer_info[i].gnd_rssi;
                db_esp_signal_quality.gnd_rx_packets_lost = clients->db_esp_now_bpeer_info[i].gnd_rx_lost_packets;
                break;
            } else {
                // keep on looking for our MAC
            }
        }
    } else if (info.type != DB_ESP_NOW_PACKET_TYPE_INTERNAL_TELEMETRY) {
        ESP_LOGW(TAG, "Received unknown DroneBridge for ESP32 ESP-NOW packet type");
    }
}

/** Record send completion without placing it behind RX traffic or blocking the high-priority Wi-Fi callback. */
static void db_espnow_send_callback(const uint8_t *mac_addr, esp_now_send_status_t status) {
    (void) mac_addr;
    db_diag_record(status == ESP_NOW_SEND_SUCCESS ? DB_DIAG_RADIO_TX_OK : DB_DIAG_RADIO_TX_FAIL, 0);
    if (status != ESP_NOW_SEND_SUCCESS) atomic_fetch_add(&s_tx_failed, 1);
    atomic_store(&s_send_complete, true);
}

/**
 * ESP-NOW receiving callback function is called in WiFi task. This is the entry point when new data is incoming.
 * Do not do lengthy operations from this task. Instead, post necessary data to a queue and handle it from the control
 * module task
 */
static void db_espnow_receive_callback(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    db_espnow_event_t evt;
    db_espnow_event_recv_cb_t *recv_cb = &evt.info.recv_cb;
    db_espnow_wire_info_t info;
    if (recv_info == NULL || len <= 0 || !db_espnow_wire_inspect(data, (size_t) len, &info) ||
        (info.format == DB_ESPNOW_WIRE_V2 && !s_v2)) {
        atomic_fetch_add(&s_rx_rejected, 1);
        db_diag_record(DB_DIAG_RADIO_RX_REJECTED, 0);
        return;
    }
    uint8_t *src_addr = recv_info->src_addr;
    uint8_t *des_addr = recv_info->des_addr;
    if (src_addr == NULL || des_addr == NULL) {
        atomic_fetch_add(&s_rx_rejected, 1);
        db_diag_record(DB_DIAG_RADIO_RX_REJECTED, 0);
        return;
    }

    if (!IS_BROADCAST_ADDR(des_addr)) {
        ESP_LOGD(TAG, "Receive uni-cast ESP-NOW data. Ignoring");
        return;
    }

    // The header is authenticated later. This early rejection only avoids allocating and queueing known-disallowed traffic.
    if (!db_espnow_origin_is_allowed(info.origin)) {
        ESP_LOGD(TAG, "Receive ESP-NOW data with disallowed origin. Ignoring");
        return;
    }

    evt.id = DB_ESPNOW_RECV_CB;
    memcpy(recv_cb->mac_addr, src_addr, ESP_NOW_ETH_ALEN);
    recv_cb->data = malloc(len);
    if (recv_cb->data == NULL) {
        atomic_fetch_add(&s_rx_queue_dropped, 1);
        db_diag_record(DB_DIAG_RADIO_RX_QUEUE_DROP, (uint32_t) len);
        return;
    }
    memcpy(recv_cb->data, data, len);
    recv_cb->data_len = (uint16_t) len;
    recv_cb->rssi = recv_info->rx_ctrl == NULL ? -127 : recv_info->rx_ctrl->rssi;
    recv_cb->noise_floor = 0;
#if defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32C3) || defined(CONFIG_IDF_TARGET_ESP32C2) || defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32C6)
    if (recv_info->rx_ctrl != NULL) {
        recv_cb->noise_floor = recv_info->rx_ctrl->noise_floor;
    }
#endif
    if (db_espnow_send_recv_callback_queue == NULL || xQueueSend(db_espnow_send_recv_callback_queue, &evt, 0) != pdTRUE) {
        atomic_fetch_add(&s_rx_queue_dropped, 1);
        db_diag_record(DB_DIAG_RADIO_RX_QUEUE_DROP, (uint32_t) len);
        free(recv_cb->data);
    }
}

/**
 *  Init/Create structure containing all ESP-NOW broadcast connection quality information
 *  List is used to keep track of the RSSI and signal quality on GND side.
 * @return Structure containing all ESP-NOW broadcast connection quality information
 */
db_esp_now_clients_list_t *db_espnow_broadcast_peers_list_create() {
    db_esp_now_clients_list_t *client_list = calloc(1, sizeof(db_esp_now_clients_list_t)); // Allocate memory for the list
    if (client_list == NULL) { // Check if the allocation failed
        return NULL; // Return NULL to indicate an error
    }
    client_list->size = 0; // Initialize the size to 0
    return client_list; // Return the pointer to the list
}

/**
 * Destroy structure containing all ESP-NOW broadcast connection quality information
 * @param db_esp_now_clients Structure containing all ESP-NOW broadcast connection quality information
 */
void db_espnow_broadcast_peers_list_destroy(db_esp_now_clients_list_t *esp_now_clients) {
    if (esp_now_clients == NULL) { // Check if the list is NULL
        return; // Do nothing
    }
    free(esp_now_clients); // Free the list
}

/**
 * Init mbedtls aes gcm mode and set encryption key based on the WiFi password specified by the user
 * @param aes_key buffer for saving the generated aes key of len AES_256_KEY_BYTES
 * @return result of mbedtls_gcm_setkey
 */
int init_gcm_encryption_module(uint8_t *aes_key) {
    mbedtls_gcm_init(&aes);
    const char *espnow_secret = strlen(DB_PARAM_ESPNOW_LINK_SECRET) > 0 ? DB_PARAM_ESPNOW_LINK_SECRET : DB_PARAM_PASS;
    generate_pkcs5_key(espnow_secret, aes_key, AES_256_KEY_BYTES);
    int ret = mbedtls_gcm_setkey(&aes, MBEDTLS_CIPHER_ID_AES, aes_key, DB_ESPNOW_AES_KEY_LEN);
    return ret;
}

void deinit_espnow_all(){
    ESP_LOGW(TAG, "De init ESPNOW incl. Queues & AES");
    mbedtls_gcm_free(&aes);
    vSemaphoreDelete(db_espnow_send_recv_callback_queue);
    vSemaphoreDelete(db_espnow_send_queue); // ToDo: Check if that is a good idea since control task might be using it
    vSemaphoreDelete(db_uart_write_queue); // ToDo: Check if that is a good idea since control task might be using it
    db_espnow_broadcast_peers_list_destroy(db_esp_now_clients_list);
    esp_now_deinit();
}

/**
 * Init all relevant structures and Queues for ESP-NOW communication
 * @return ESP_FAIL on failure or ESP_OK on success
 */
esp_err_t db_espnow_init() {
    ESP_LOGI(TAG, "Initializing ESP-NOW parameters");
    db_esp_now_clients_list = db_espnow_broadcast_peers_list_create();
    if (db_esp_now_clients_list == NULL) return ESP_ERR_NO_MEM;
    /* Init Queue for ESP-NOW internal callbacks when packet is finally sent or received */
    db_espnow_send_recv_callback_queue = xQueueCreate(ESPNOW_QUEUE_SIZE, sizeof(db_espnow_event_t));
    if (db_espnow_send_recv_callback_queue == NULL) {
        ESP_LOGE(TAG, "Create db_espnow_send_recv_callback_queue mutex fail");
        return ESP_FAIL;
    }

    /* Init Queues for communication with control task */
    db_espnow_send_queue = xQueueCreate(DB_ESPNOW_SEND_QUEUE_SIZE, sizeof(db_espnow_queue_event_t));
    db_uart_write_queue = xQueueCreate(ESPNOW_QUEUE_SIZE, sizeof(db_espnow_uart_queue_event_t));
    if (db_espnow_send_queue == NULL) {
        ESP_LOGE(TAG, "Create db_espnow_send_queue mutex fail");
        return ESP_FAIL;
    }
    if (db_uart_write_queue == NULL) {
        ESP_LOGE(TAG, "Create db_uart_write_queue mutex fail");
        return ESP_FAIL;
    }

    /* Initialize ESP-NOW and register sending and receiving callback function. */
    ESP_ERROR_CHECK(esp_now_init());
    uint32_t version = 0;
    ESP_ERROR_CHECK(esp_now_get_version(&version));
    s_v2 = DB_PARAM_ESPNOW_V2 != 0;
    if (s_v2 && version < 2U) {
        ESP_LOGE(TAG, "ESP-NOW v2 requested but SDK reports version %lu", (unsigned long) version);
        return ESP_ERR_NOT_SUPPORTED;
    }
    ESP_LOGI(TAG, "SDK ESP-NOW version %lu, selected transport v%u (reboot to change)",
             (unsigned long) version, s_v2 ? 2U : 1U);
    ESP_ERROR_CHECK(esp_now_register_send_cb(db_espnow_send_callback));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(db_espnow_receive_callback));

    /* Add broadcast peer information to peer list. */
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    if (!esp_now_is_peer_exist(BROADCAST_MAC)) ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    s_phy_requested = DB_PARAM_ESPNOW_PHY;
    if (s_phy_requested) {
        s_phy_applied = -1;
        esp_now_rate_config_t rate = {.phymode = WIFI_PHY_MODE_LR,
            .rate = s_phy_requested == 1 ? WIFI_PHY_RATE_LORA_250K : WIFI_PHY_RATE_LORA_500K};
        s_phy_error = esp_now_set_peer_rate_config(BROADCAST_MAC, &rate);
        s_phy_applied = s_phy_error == ESP_OK ? s_phy_requested : -1;
        if (s_phy_error != ESP_OK) {
            ESP_LOGE(TAG, "Explicit ESP-NOW PHY profile %u failed: %s; radio start aborted", s_phy_requested, esp_err_to_name(s_phy_error));
            return s_phy_error;
        }
        ESP_LOGI(TAG, "Explicit ESP-NOW LR PHY applied: %u kbit/s", s_phy_requested == 1 ? 250U : 500U);
    }

    /* Limit payload size to the max we can do */
    if (DB_PARAM_SERIAL_PACK_SIZE > db_espnow_payload_max() || DB_PARAM_SERIAL_PACK_SIZE < 1) {
        DB_PARAM_SERIAL_PACK_SIZE = (uint16_t) (db_espnow_payload_max() < DB_SERIAL_PACK_SIZE_MAX ?
                                                   db_espnow_payload_max() : DB_SERIAL_PACK_SIZE_MAX);
    } else {
        // all good
    }

    /* Init AES GCM encryption module */
    uint8_t aes_key[AES_256_KEY_BYTES];
    int ret = init_gcm_encryption_module(aes_key);
    if (ret != 0) {
        ESP_LOGE(TAG, "mbedtls_gcm_setkey returned an error: %i", ret);
        deinit_espnow_all();
        return ESP_FAIL;
    }
    ESP_ERROR_CHECK(esp_now_set_pmk(aes_key));  // only first 16 bytes will be used

    if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_GND) {
        ESP_LOGI(TAG, "ESP-NOW for DroneBridge init done - acting as ESP-NOW GND station");
    } else {
        ESP_LOGI(TAG, "ESP-NOW for DroneBridge init done - acting as ESP-NOW AIR station");
    }
    return ESP_OK;
}

/**
 * Send ESP-NOW DroneBridge for ESP32 internal telemetry packet containing RSSI and noise floor info from GND to AIR.
 * Used by AIR side to create a RADIO_STATUS MAVLink message sent to GCS.
 * @return true when packet was scheduled for sending, false if it will not be sent
 */
bool db_espnow_schedule_internal_telemetry_packet() {
    if (DB_PARAM_RADIO_MODE != DB_WIFI_MODE_ESPNOW_GND) {
        // Only GND sends internal telemetry. This function was called wrongly
        return false;
    } else {
        // continue
    }
    // ToDo: Split list if longer than max payload size
    if (sizeof(db_esp_now_clients_list_t) > DB_ESPNOW_PAYLOAD_MAXSIZE) {
        ESP_LOGE(TAG, "Size of db_esp_now_clients_list_t is > %i", DB_ESPNOW_PAYLOAD_MAXSIZE);
        return false;
    } else {
        /* continue */
    }
    ESP_LOGD(TAG, "Scheduling int. telem. packet");
    uint8_t payload_size = sizeof(db_esp_now_clients_list_t);

    db_espnow_queue_event_t evt;
    // Set payload of DroneBridge for ESP32 ESP-NOW packet
    evt.data = malloc(payload_size);
    if (evt.data == NULL) return false;
    memcpy(evt.data, db_esp_now_clients_list, payload_size);
    evt.data_len = payload_size;
    evt.packet_type = DB_ESP_NOW_PACKET_TYPE_INTERNAL_TELEMETRY;
    // Never wait here: this runs in the ESP-NOW task, the only task that empties db_espnow_send_queue. Waiting for a
    // free slot blocked the task on itself for 512 ms per sent packet whenever the queue was full (data
    // bursts), which throttled the whole link to ~2 packets/s. If the queue is full, the caller retries later.
    if (xQueueSend(db_espnow_send_queue, &evt, 0) != pdTRUE) {
        ESP_LOGD(TAG, "Send queue full - internal telemetry frame postponed");
        free(evt.data);
        return false;
    } else {
        // all good
        return true;
    }
}

/**
 * GND only: queues one internal telemetry frame when its period has passed (DB_ESPNOW_INTERNAL_TELEMETRY_PERIOD_US).
 *
 * Time based, so the rate stays fixed however much data the GND forwards. Before, a frame followed almost every
 * completed send: ~45 frames/s of 249 bytes (about a third of the LR airtime) while forwarding 20 Hz MAVLink, and none
 * at all while the GND had nothing else to send, so the AIRs kept a stale remote RSSI exactly when the link was quiet
 * or bad. Now it is sent on its timer whatever the link quality and whatever else is sent (broadcast, no ACK, so a bad
 * link never holds it back), also before any AIR is known. A full send queue is retried after
 * DB_ESPNOW_INTERNAL_TELEMETRY_RETRY_US instead of on every loop pass. Called only by the ESP-NOW task, which also
 * owns the peer list, so reading it here needs no lock.
 *
 * @param next_due_us In/out: esp_timer time at which the next frame is due; 0 means at once.
 */
static void db_espnow_schedule_internal_telemetry_if_due(int64_t *next_due_us) {
    const int64_t now_us = esp_timer_get_time();
    if (now_us < *next_due_us) return;
    if (db_esp_now_clients_list == NULL) {      // ESP-NOW init failed: nothing to send from
        *next_due_us = now_us + DB_ESPNOW_INTERNAL_TELEMETRY_PERIOD_US;
        return;
    }
    *next_due_us = now_us + (db_espnow_schedule_internal_telemetry_packet() ? DB_ESPNOW_INTERNAL_TELEMETRY_PERIOD_US
                                                                            : DB_ESPNOW_INTERNAL_TELEMETRY_RETRY_US);
}

/** Remember the most packets ever waiting in the send queue and in the queue to the serial port. */
static void db_espnow_remember_queue_peaks(void) {
    if (db_espnow_send_queue != NULL) {
        const unsigned waiting = (unsigned) uxQueueMessagesWaiting(db_espnow_send_queue);
        if (waiting > atomic_load(&s_send_queue_peak)) atomic_store(&s_send_queue_peak, waiting);
    }
    if (db_uart_write_queue != NULL) {
        const unsigned waiting = (unsigned) uxQueueMessagesWaiting(db_uart_write_queue);
        if (waiting > atomic_load(&s_uart_write_queue_peak)) atomic_store(&s_uart_write_queue_peak, waiting);
    }
}

unsigned db_espnow_send_queue_peak(void) { return atomic_load(&s_send_queue_peak); }
unsigned db_espnow_uart_write_queue_peak(void) { return atomic_load(&s_uart_write_queue_peak); }

/**
 *  Task that handles all ESP-NOW related data processing. Reads ESP-NOW Callback-Queue, Reads ESP-NOW send queue and
 *  writes to UART-WRITE Queue.
 */
_Noreturn void process_espnow_data() {
    esp_err_t err = db_espnow_init();
    if (err == ESP_OK) {
        // all good. continue
    } else {
        ESP_LOGE(TAG, "Failed to init espnow (db_espnow_init()) aborting start of db_espnow task");
        vTaskDelete(NULL);
    }
    db_espnow_event_t evt;
    // indicator that the last ESP-NOW send callback returned -> we can send the next packet
    bool ready_to_send = true; // initially true
    int64_t send_started_us = 0;   // when the packet we are waiting on was handed to ESP-NOW
    int64_t next_internal_telemetry_us = 0;     // GND: when the next internal telemetry frame is due
    int delay_timer_cnt = 0;
    while(1) {
        if (atomic_exchange(&s_send_complete, false)) {
            ready_to_send = true;
        }
        // Safety net: if the "send done" callback never comes, do not wait forever.
        if (!ready_to_send) {
            const int64_t waited_us = esp_timer_get_time() - send_started_us;
            if (waited_us > DB_ESPNOW_SEND_CALLBACK_TIMEOUT_US) {
                db_diag_record(DB_DIAG_RADIO_CALLBACK_TIMEOUT, 0);
                ready_to_send = true;
            }
        }
        if (DB_PARAM_RADIO_MODE == DB_WIFI_MODE_ESPNOW_GND) {
            db_espnow_schedule_internal_telemetry_if_due(&next_internal_telemetry_us);
        }
        db_espnow_log_stats();
        db_espnow_remember_queue_peaks();
        if (db_espnow_send_recv_callback_queue == NULL) ESP_LOGE(TAG, "db_espnow_send_recv_callback_queue is NULL!");
        if(db_espnow_send_recv_callback_queue != NULL && xQueueReceive(db_espnow_send_recv_callback_queue, &evt, 0) == pdTRUE) {
            switch (evt.id) {
                case DB_ESPNOW_RECV_CB: {
                    db_espnow_event_recv_cb_t *recv_cb = &evt.info.recv_cb;
                    db_espnow_process_rcv_data(recv_cb->data, recv_cb->data_len, recv_cb->mac_addr, recv_cb->rssi,
                                                recv_cb->noise_floor);
                    free(recv_cb->data);
                    break;
                }
                default:
                    ESP_LOGE(TAG, "Callback type error: %d", evt.id);
                    break;
            }
        }
        /* process UART -> ESP-NOW */
        if (ready_to_send) {
            // send the next packet if available and set ready_to_send accordingly
            ready_to_send = !db_read_uart_queue_and_send();
            if (!ready_to_send) {
                send_started_us = esp_timer_get_time();
            }
        } else {
            // do nothing - we are not ready for sending another packet
        }

        if (delay_timer_cnt == 5000) {
            /* all actions are non-blocking so allow some delay so that the IDLE task of FreeRTOS and the watchdog can run
            read: https://esp32developer.com/programming-in-c-c/tasks/tasks-vs-co-routines for reference */
            vTaskDelay(10 / portTICK_PERIOD_MS);
            delay_timer_cnt = 0;
        } else {
            delay_timer_cnt++;
        }
    }
    vTaskDelete(NULL);
}

/**
 * Start task that handles ESP-NOW data
 */
void db_start_espnow_module() {
    const BaseType_t created = xTaskCreate(&process_espnow_data, "db_espnow", DB_ESPNOW_TASK_STACK_SIZE, NULL, 5, NULL);
    if (created != pdPASS) {
        // Without this task the radio never sends or receives. Say so loudly and in the status counters;
        // the management console keeps running so the failure can be read over USB.
        ESP_LOGE(TAG, "Radio task NOT started: not enough memory for its stack");
        db_diag_record(DB_DIAG_TASK_START_FAIL, 0);
    }
}
