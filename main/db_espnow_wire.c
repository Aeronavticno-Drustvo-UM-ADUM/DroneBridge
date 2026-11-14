#include "db_espnow_wire.h"
#include <string.h>

/** Accept only supported origins and packet types; complete RTCM bundles are GND-only v2 traffic. */
static bool valid_type(uint8_t format, uint8_t origin, uint8_t type) {
    return origin <= DB_ESPNOW_ORIGIN_AIR &&
           (type <= DB_ESP_NOW_PACKET_TYPE_INTERNAL_TELEMETRY ||
            (format == DB_ESPNOW_WIRE_V2 && origin == DB_ESPNOW_ORIGIN_GND && type == DB_ESP_NOW_PACKET_TYPE_RTCM));
}

/** Read the explicitly little-endian sequence without unaligned accesses. */
static uint32_t read_sequence(const uint8_t *bytes) {
    return (uint32_t) bytes[0] | ((uint32_t) bytes[1] << 8) |
           ((uint32_t) bytes[2] << 16) | ((uint32_t) bytes[3] << 24);
}

/** Validate all lengths before accessing the envelope; does not authenticate its metadata. */
bool db_espnow_wire_inspect(const uint8_t *wire, size_t length, db_espnow_wire_info_t *info) {
    if (wire == NULL || info == NULL || length < DB_ESPNOW_LEGACY_HEADER_LEN + DB_ESPNOW_AES_TAG_LEN + 1U ||
        length > DB_ESPNOW_V2_MAX) return false;
    const bool v2 = wire[0] == DB_ESPNOW_V2_MAGIC;
    const size_t offset = v2 ? 2U : 0U;
    if (v2 && wire[1] != DB_ESPNOW_WIRE_V2) return false;
    info->format = v2 ? DB_ESPNOW_WIRE_V2 : DB_ESPNOW_WIRE_LEGACY;
    info->header_length = v2 ? DB_ESPNOW_V2_HEADER_LEN : DB_ESPNOW_LEGACY_HEADER_LEN;
    info->length_bytes = v2 ? 2U : 1U;
    const size_t overhead = info->header_length + DB_ESPNOW_AES_TAG_LEN + info->length_bytes;
    if (length <= overhead || (!v2 && length > DB_ESPNOW_LEGACY_MAX)) return false;
    info->origin = wire[offset];
    info->type = wire[offset + 1U];
    info->sequence = read_sequence(wire + offset + 2U);
    info->payload_length = length - overhead;
    return valid_type(info->format, info->origin, info->type);
}

/** Serialize a legacy-compatible or v2 envelope and authenticate its complete header and payload. */
size_t db_espnow_wire_encode(mbedtls_gcm_context *aes, uint8_t format, uint8_t origin, uint8_t type,
                            uint32_t sequence, const uint8_t iv[DB_ESPNOW_AES_IV_LEN],
                            const uint8_t *payload, size_t length, uint8_t *wire, size_t capacity) {
    if (aes == NULL || iv == NULL || payload == NULL || wire == NULL || length == 0 ||
        (format != DB_ESPNOW_WIRE_LEGACY && format != DB_ESPNOW_WIRE_V2) || !valid_type(format, origin, type)) return 0;
    const bool v2 = format == DB_ESPNOW_WIRE_V2;
    if (length > (v2 ? DB_ESPNOW_V2_PAYLOAD_MAX : DB_ESPNOW_LEGACY_PAYLOAD_MAX)) return 0;
    const size_t offset = v2 ? 2U : 0U;
    const size_t header = v2 ? DB_ESPNOW_V2_HEADER_LEN : DB_ESPNOW_LEGACY_HEADER_LEN;
    const size_t prefix = v2 ? 2U : 1U;
    const size_t total = header + DB_ESPNOW_AES_TAG_LEN + prefix + length;
    if (capacity < total) return 0;
    if (v2) { wire[0] = DB_ESPNOW_V2_MAGIC; wire[1] = DB_ESPNOW_WIRE_V2; }
    wire[offset] = origin;
    wire[offset + 1U] = type;
    for (size_t i = 0; i < 4U; i++) wire[offset + 2U + i] = (uint8_t) (sequence >> (8U * i));
    memcpy(wire + offset + 6U, iv, DB_ESPNOW_AES_IV_LEN);
    uint8_t *body = wire + header + DB_ESPNOW_AES_TAG_LEN;
    body[0] = (uint8_t) length;
    if (v2) body[1] = (uint8_t) (length >> 8);
    memcpy(body + prefix, payload, length);
    if (mbedtls_gcm_crypt_and_tag(aes, MBEDTLS_GCM_ENCRYPT, prefix + length,
                                iv, DB_ESPNOW_AES_IV_LEN, wire, header, body, body,
                                DB_ESPNOW_AES_TAG_LEN, wire + header) != 0) return 0;
    return total;
}

/** Authenticate before exposing any plaintext and require the encrypted length to match the envelope exactly. */
bool db_espnow_wire_decode(mbedtls_gcm_context *aes, const uint8_t *wire, size_t length,
                          db_espnow_wire_info_t *info, uint8_t *plain, size_t capacity) {
    if (aes == NULL || plain == NULL || !db_espnow_wire_inspect(wire, length, info)) return false;
    const size_t body_length = info->payload_length + info->length_bytes;
    if (capacity < body_length) return false;
    const uint8_t *iv = wire + info->header_length - DB_ESPNOW_AES_IV_LEN;
    if (mbedtls_gcm_auth_decrypt(aes, body_length, iv, DB_ESPNOW_AES_IV_LEN, wire, info->header_length,
                               wire + info->header_length, DB_ESPNOW_AES_TAG_LEN,
                               wire + info->header_length + DB_ESPNOW_AES_TAG_LEN, plain) != 0) return false;
    const size_t declared = (size_t) plain[0] + (info->length_bytes == 2U ? ((size_t) plain[1] << 8) : 0U);
    return declared == info->payload_length;
}
