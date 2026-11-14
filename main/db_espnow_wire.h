/** Authenticated DroneBridge wire envelopes, independent of ESP-IDF and FreeRTOS. */
#ifndef DB_ESPNOW_WIRE_H
#define DB_ESPNOW_WIRE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <mbedtls/gcm.h>

#define DB_ESPNOW_WIRE_LEGACY 1U
#define DB_ESPNOW_WIRE_V2 2U
#define DB_ESPNOW_V2_MAGIC 0xD2U
#define DB_ESPNOW_LEGACY_MAX 250U
#define DB_ESPNOW_V2_MAX 1470U
#define DB_ESPNOW_AES_IV_LEN 12U
#define DB_ESPNOW_AES_TAG_LEN 16U
#define DB_ESPNOW_LEGACY_HEADER_LEN 18U
#define DB_ESPNOW_V2_HEADER_LEN 20U
#define DB_ESPNOW_LEGACY_PAYLOAD_MAX 215U
#define DB_ESPNOW_V2_PAYLOAD_MAX (DB_ESPNOW_V2_MAX - DB_ESPNOW_V2_HEADER_LEN - DB_ESPNOW_AES_TAG_LEN - 2U)

/* Wire layout (all multibyte integers little-endian, lengths exclude the encrypted prefix):
 * legacy: origin:u8, type:u8, sequence:u32, IV:12, tag:16, encrypted(length:u8, payload)
 * v2:     0xD2, 0x02, origin:u8, type:u8, sequence:u32, IV:12, tag:16, encrypted(length:u16, payload)
 * The entire header, including version/origin/type/sequence/IV, is authenticated as GCM AAD.
 * This version marker also makes older receivers reject v2 before attempting legacy decryption.
 */

enum { DB_ESPNOW_ORIGIN_GND = 0, DB_ESPNOW_ORIGIN_AIR = 1 };
typedef enum {
    DB_ESP_NOW_PACKET_TYPE_DATA = 0,
    DB_ESP_NOW_PACKET_TYPE_INTERNAL_TELEMETRY = 1,
    DB_ESP_NOW_PACKET_TYPE_RTCM = 2,
} db_espnow_queue_event_type_t;

/** Parsed envelope metadata. Values remain untrusted until db_espnow_wire_decode succeeds. */
typedef struct {
    uint8_t format;
    uint8_t origin;
    uint8_t type;
    uint32_t sequence;
    size_t header_length;
    size_t length_bytes;
    size_t payload_length;
} db_espnow_wire_info_t;

/** Check envelope bounds/version/type without decryption; safe for a receive callback. */
bool db_espnow_wire_inspect(const uint8_t *wire, size_t length, db_espnow_wire_info_t *info);

/** Encode and authenticate one envelope; caller supplies a fresh 96-bit IV. Returns wire length or zero. */
size_t db_espnow_wire_encode(mbedtls_gcm_context *aes, uint8_t format, uint8_t origin, uint8_t type,
                            uint32_t sequence, const uint8_t iv[DB_ESPNOW_AES_IV_LEN],
                            const uint8_t *payload, size_t length, uint8_t *wire, size_t capacity);

/** Authenticate then decrypt; output needs payload_length + length_bytes bytes. Payload follows length_bytes. */
bool db_espnow_wire_decode(mbedtls_gcm_context *aes, const uint8_t *wire, size_t length,
                          db_espnow_wire_info_t *info, uint8_t *plain, size_t capacity);
#endif
