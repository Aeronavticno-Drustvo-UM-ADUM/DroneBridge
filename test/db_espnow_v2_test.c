#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <mbedtls/gcm.h>
#include "db_espnow_wire.h"
#include "db_rtcm_bundle.h"

#define KEY_LEN 32U
#define TEST_MAX_WIRE DB_ESPNOW_V2_MAX

/** Initialize a deterministic AES-GCM context for repeatable host tests. */
static void init_aes(mbedtls_gcm_context *aes, const uint8_t key[KEY_LEN]) {
    mbedtls_gcm_init(aes);
    assert(mbedtls_gcm_setkey(aes, MBEDTLS_CIPHER_ID_AES, key, 256) == 0);
}

/** Independently construct the original legacy envelope layout and GCM tag. */
static size_t reference_legacy(const uint8_t key[KEY_LEN], uint8_t origin, uint8_t type,
                               uint32_t sequence, const uint8_t iv[12], const uint8_t *payload,
                               size_t length, uint8_t *wire) {
    mbedtls_gcm_context aes;
    init_aes(&aes, key);
    wire[0] = origin; wire[1] = type;
    for (size_t i = 0; i < 4U; ++i) wire[2U + i] = (uint8_t)(sequence >> (8U * i));
    memcpy(wire + 6U, iv, 12U);
    wire[34] = (uint8_t)length;
    memcpy(wire + 35U, payload, length);
    assert(mbedtls_gcm_crypt_and_tag(&aes, MBEDTLS_GCM_ENCRYPT, length + 1U, iv, 12U,
                                     wire, 18U, wire + 34U, wire + 34U, 16U, wire + 18U) == 0);
    mbedtls_gcm_free(&aes);
    return 35U + length;
}

/** Exercise legacy and v2 envelope bounds, authentication, metadata checks, and recovery after rejection. */
static void test_wire(void) {
    const uint8_t key[KEY_LEN] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31};
    const uint8_t other_key[KEY_LEN] = {1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31};
    uint8_t payload[DB_ESPNOW_V2_PAYLOAD_MAX], wire[TEST_MAX_WIRE], reference[TEST_MAX_WIRE];
    uint8_t plain[DB_ESPNOW_V2_PAYLOAD_MAX + 2U], iv[12];
    for (size_t i = 0; i < sizeof(payload); ++i) payload[i] = (uint8_t)(i * 17U + 3U);
    for (size_t i = 0; i < sizeof(iv); ++i) iv[i] = (uint8_t)(0xA0U + i);
    mbedtls_gcm_context aes, wrong;
    init_aes(&aes, key); init_aes(&wrong, other_key);
    const size_t lengths[] = {1U, 127U, 215U, 216U, 255U, 256U, 1024U, DB_ESPNOW_V2_PAYLOAD_MAX};
    for (size_t n = 0; n < sizeof(lengths)/sizeof(lengths[0]); ++n) {
        const size_t len = lengths[n];
        size_t got = db_espnow_wire_encode(&aes, DB_ESPNOW_WIRE_V2, DB_ESPNOW_ORIGIN_GND,
                DB_ESP_NOW_PACKET_TYPE_RTCM, 0x78563412U, iv, payload, len, wire, sizeof(wire));
        assert(got == DB_ESPNOW_V2_HEADER_LEN + DB_ESPNOW_AES_TAG_LEN + 2U + len);
        db_espnow_wire_info_t info;
        assert(db_espnow_wire_decode(&aes, wire, got, &info, plain, sizeof(plain)));
        assert(info.format == DB_ESPNOW_WIRE_V2 && info.payload_length == len && info.sequence == 0x78563412U);
        assert(plain[0] == (uint8_t)len && plain[1] == (uint8_t)(len >> 8));
        assert(memcmp(plain + 2U, payload, len) == 0);
        assert(db_espnow_wire_encode(&aes, DB_ESPNOW_WIRE_V2, DB_ESPNOW_ORIGIN_GND,
               DB_ESP_NOW_PACKET_TYPE_RTCM, 1, iv, payload, len, wire, got - 1U) == 0);
    }
    size_t legacy = reference_legacy(key, DB_ESPNOW_ORIGIN_GND, DB_ESP_NOW_PACKET_TYPE_DATA,
                                     0x10203040U, iv, payload, 215U, reference);
    assert(db_espnow_wire_encode(&aes, DB_ESPNOW_WIRE_LEGACY, DB_ESPNOW_ORIGIN_GND,
           DB_ESP_NOW_PACKET_TYPE_DATA, 0x10203040U, iv, payload, 215U, wire, sizeof(wire)) == legacy);
    assert(memcmp(wire, reference, legacy) == 0);
    assert(db_espnow_wire_encode(&aes, DB_ESPNOW_WIRE_LEGACY, 0, 0, 1, iv, payload, 216, wire, sizeof(wire)) == 0);

    size_t n = db_espnow_wire_encode(&aes, DB_ESPNOW_WIRE_V2, 0, DB_ESP_NOW_PACKET_TYPE_RTCM,
                                     7, iv, payload, 256, wire, sizeof(wire));
    assert(n != 0);
    assert(!db_espnow_wire_decode(&wrong, wire, n, &(db_espnow_wire_info_t){0}, plain, sizeof(plain)));
    uint8_t bad[TEST_MAX_WIRE]; db_espnow_wire_info_t info;
    memcpy(bad, wire, n); bad[n - 1U] ^= 1U;
    assert(!db_espnow_wire_decode(&aes, bad, n, &info, plain, sizeof(plain)));
    memcpy(bad, wire, n); bad[0] ^= 1U;
    assert(!db_espnow_wire_decode(&aes, bad, n, &info, plain, sizeof(plain)));
    memcpy(bad, wire, n); bad[1] = 3;
    assert(!db_espnow_wire_inspect(bad, n, &info));
    memcpy(bad, wire, n); bad[3] = 9;
    assert(!db_espnow_wire_inspect(bad, n, &info));
    memcpy(bad, wire, n); bad[2] = 8;
    assert(!db_espnow_wire_inspect(bad, n, &info));
    assert(!db_espnow_wire_decode(&aes, wire, n - 1U, &info, plain, sizeof(plain)));
    assert(!db_espnow_wire_decode(&aes, wire, n, &info, plain, 1U));
    assert(db_espnow_wire_decode(&aes, wire, n, &info, plain, sizeof(plain)));
    memcpy(bad, wire, n);
    bad[36] = 1U; bad[37] = 0U;
    memcpy(bad + 38U, payload, 256U);
    assert(mbedtls_gcm_crypt_and_tag(&aes, MBEDTLS_GCM_ENCRYPT, 258U, bad + 8U, 12U,
                                     bad, 20U, bad + 36U, bad + 36U, 16U, bad + 20U) == 0);
    assert(!db_espnow_wire_decode(&aes, bad, n, &info, plain, sizeof(plain)));
    mbedtls_gcm_free(&aes); mbedtls_gcm_free(&wrong);
}

/** Build a valid RTCM frame with an accepted message number and a valid CRC-24Q. */
static size_t make_rtcm(uint8_t *frame, size_t length) {
    const size_t payload = length - 6U;
    frame[0] = DB_RTCM3_PREAMBLE;
    frame[1] = (uint8_t)((payload >> 8U) & 3U); frame[2] = (uint8_t)payload;
    for (size_t i = 0; i < payload; ++i) frame[3U + i] = (uint8_t)(i * 11U + 9U);
    frame[3] = 0x43; frame[4] = (uint8_t)((frame[4] & 0x0FU) | 0x20U); /* type 1074 */
    const uint32_t crc = db_rtcm3_crc24q(frame, length - 3U);
    frame[length - 3U] = (uint8_t)(crc >> 16U); frame[length - 2U] = (uint8_t)(crc >> 8U); frame[length - 1U] = (uint8_t)crc;
    return length;
}

/** Return the complete MAVLink 2 frame length for one locally generated #233 packet. */
static size_t mav_packet_length(const uint8_t *packet) { return (size_t)packet[1] + 12U; }

/** Repack one #233 packet with a different source system id while preserving a valid MAVLink checksum. */
static void change_packet_sysid(uint8_t *packet, size_t length, uint8_t sysid) {
    fmav_status_t status = {0}; fmav_result_t result = {0};
    uint8_t parsed[FASTMAVLINK_MSG_GPS_RTCM_DATA_FRAME_LEN_MAX];
    for (size_t i = 0; i < length; ++i) (void)fmav_parse_and_check_to_frame_buf(&result, parsed, &status, packet[i]);
    assert(result.res == FASTMAVLINK_PARSE_RESULT_OK);
    fmav_message_t msg;
    fmav_frame_buf_to_msg(&msg, &result, parsed);
    msg.sysid = sysid;
    assert(fmav_msg_to_frame_buf(packet, &msg) == length);
}

/** Verify complete-frame bundles at part boundaries and reject malformed or non-atomic bundles. */
static void test_bundle(void) {
    const size_t lengths[] = {8U, 180U, 360U, 540U, 720U, 721U, 1029U};
    uint8_t frame[DB_RTCM3_MAX_FRAME_LEN], decoded[DB_RTCM3_MAX_FRAME_LEN];
    uint8_t bundle[DB_RTCM_BUNDLE_MAX], damaged[2U * DB_RTCM_BUNDLE_MAX];
    uint8_t wire[DB_ESPNOW_V2_MAX], recovered[DB_ESPNOW_V2_PAYLOAD_MAX + 2U], iv[12] = {0};
    const uint8_t key[KEY_LEN] = {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31};
    mbedtls_gcm_context aes; init_aes(&aes, key);
    fmav_status_t status = {0}; uint8_t sequence = 17;
    for (size_t i = 0; i < sizeof(lengths)/sizeof(lengths[0]); ++i) {
        make_rtcm(frame, lengths[i]);
        size_t n = db_rtcm_bundle_encode(frame, lengths[i], 1, 2, &sequence, &status, bundle, sizeof(bundle));
        assert(n > 0 && db_rtcm_bundle_decode(bundle, n, decoded, sizeof(decoded)) == lengths[i]);
        assert(memcmp(frame, decoded, lengths[i]) == 0);
        const size_t wire_len = db_espnow_wire_encode(&aes, DB_ESPNOW_WIRE_V2, DB_ESPNOW_ORIGIN_GND,
                DB_ESP_NOW_PACKET_TYPE_RTCM, (uint32_t)i, iv, bundle, n, wire, sizeof(wire));
        assert(wire_len == DB_ESPNOW_V2_HEADER_LEN + DB_ESPNOW_AES_TAG_LEN + 2U + n);
        db_espnow_wire_info_t info;
        assert(db_espnow_wire_decode(&aes, wire, wire_len, &info, recovered, sizeof(recovered)));
        assert(info.type == DB_ESP_NOW_PACKET_TYPE_RTCM && info.payload_length == n);
        assert(memcmp(recovered + 2U, bundle, n) == 0);
        assert(db_rtcm_bundle_decode(bundle, n, decoded, lengths[i] - 1U) == 0);
        assert(db_rtcm_bundle_decode(bundle, n - 1U, decoded, sizeof(decoded)) == 0);
        memcpy(damaged, bundle, n); damaged[n - 1U] ^= 1U;
        assert(db_rtcm_bundle_decode(damaged, n, decoded, sizeof(decoded)) == 0);
        assert(db_rtcm_bundle_decode(bundle, n, decoded, sizeof(decoded)) == lengths[i]);
        memcpy(damaged, bundle, n); damaged[n] = 0;
        assert(db_rtcm_bundle_decode(damaged, n + 1U, decoded, sizeof(decoded)) == 0);
        if (lengths[i] >= 360U) {
            size_t first = mav_packet_length(bundle), second = mav_packet_length(bundle + first);
            assert(first + second < n);
            memcpy(damaged, bundle, first);
            memcpy(damaged + first, bundle + first + second, n - first - second);
            assert(db_rtcm_bundle_decode(damaged, n - second, decoded, sizeof(decoded)) == 0);
            assert(first == second);
            memcpy(damaged, bundle, n);
            memcpy(damaged + n, bundle, first);
            assert(db_rtcm_bundle_decode(damaged, n + first, decoded, sizeof(decoded)) == 0);
            memcpy(damaged, bundle, n);
            memcpy(damaged, bundle + first, first);
            memcpy(damaged + first, bundle, first);
            assert(db_rtcm_bundle_decode(damaged, n, decoded, sizeof(decoded)) == 0);
            memcpy(damaged, bundle, n);
            change_packet_sysid(damaged + first, second, 9U);
            assert(db_rtcm_bundle_decode(damaged, n, decoded, sizeof(decoded)) == 0);
        }
    }
    make_rtcm(frame, 180U); frame[9] ^= 0x80U;
    assert(db_rtcm_bundle_encode(frame, 180U, 1, 2, &sequence, &status, bundle, sizeof(bundle)) == 0);
    make_rtcm(frame, 181U);
    assert(db_rtcm_bundle_encode(frame, 181U, 1, 2, &sequence, &status, bundle, DB_RTCM_BUNDLE_MAX - 1U) == 0);
    assert(db_rtcm_bundle_decode(NULL, 0, decoded, sizeof(decoded)) == 0);
    mbedtls_gcm_free(&aes);
}

typedef struct {
    const uint8_t *bundle[64];
    size_t length[64];
    int count;
} pack_seen_t;

/** Record every bundle a packed payload delivers. */
static void pack_collect(const uint8_t *bundle, size_t length, void *context) {
    pack_seen_t *seen = (pack_seen_t *) context;
    assert(seen->count < 64);
    seen->bundle[seen->count] = bundle;
    seen->length[seen->count] = length;
    seen->count++;
}

/** Verify packing several bundles into one v2 payload, the legacy single-bundle form and malformed length chains. */
static void test_pack(void) {
    const size_t lengths[] = {25U, 156U, 136U, 156U, 176U, 12U};
    enum { COUNT = sizeof(lengths) / sizeof(lengths[0]) };
    uint8_t frames[COUNT][DB_RTCM3_MAX_FRAME_LEN], bundles[COUNT][DB_RTCM_BUNDLE_MAX], decoded[DB_RTCM3_MAX_FRAME_LEN];
    size_t sizes[COUNT];
    uint8_t pack[DB_ESPNOW_V2_PAYLOAD_MAX], damaged[DB_ESPNOW_V2_PAYLOAD_MAX + 1U];
    fmav_status_t status = {0}; uint8_t sequence = 3;
    size_t used = 0;
    for (size_t i = 0; i < COUNT; i++) {
        make_rtcm(frames[i], lengths[i]);
        sizes[i] = db_rtcm_bundle_encode(frames[i], lengths[i], 67, 68, &sequence, &status, bundles[i], DB_RTCM_BUNDLE_MAX);
        assert(sizes[i] > 0);
        const size_t next = db_rtcm_pack_append(pack, used, sizeof(pack), bundles[i], sizes[i]);
        assert(next == used + DB_RTCM_PACK_PREFIX_LEN + sizes[i]);
        used = next;
    }
    pack_seen_t seen = {0};
    assert(db_rtcm_pack_for_each(pack, used, pack_collect, &seen) == COUNT && seen.count == COUNT);
    for (int i = 0; i < COUNT; i++) {
        assert(seen.length[i] == sizes[i] && memcmp(seen.bundle[i], bundles[i], sizes[i]) == 0);
        assert(db_rtcm_bundle_decode(seen.bundle[i], seen.length[i], decoded, sizeof(decoded)) == lengths[i]);
        assert(memcmp(decoded, frames[i], lengths[i]) == 0);
    }
    // A damaged bundle inside an intact length chain is delivered but fails its own check; the others still decode.
    memcpy(damaged, pack, used);
    damaged[DB_RTCM_PACK_PREFIX_LEN + sizes[0] + DB_RTCM_PACK_PREFIX_LEN + 20U] ^= 0x01U;
    seen.count = 0;
    assert(db_rtcm_pack_for_each(damaged, used, pack_collect, &seen) == COUNT);
    for (int i = 0; i < COUNT; i++) {
        assert((db_rtcm_bundle_decode(seen.bundle[i], seen.length[i], decoded, sizeof(decoded)) == 0) == (i == 1));
    }
    // Broken length chains deliver nothing.
    const size_t bad_lengths[] = {used - 1U, used + 1U, 1U, DB_RTCM_PACK_PREFIX_LEN};
    memcpy(damaged, pack, used); damaged[used] = 0;
    for (size_t i = 0; i < sizeof(bad_lengths) / sizeof(bad_lengths[0]); i++) {
        seen.count = 0;
        assert(db_rtcm_pack_for_each(damaged, bad_lengths[i], pack_collect, &seen) == -1 && seen.count == 0);
    }
    memcpy(damaged, pack, used);
    damaged[0] = 0; damaged[1] = 0;     // zero length bundle
    seen.count = 0;
    assert(db_rtcm_pack_for_each(damaged, used, pack_collect, &seen) == -1 && seen.count == 0);
    damaged[0] = (uint8_t) ((DB_RTCM_BUNDLE_MAX + 1U) >> 8); damaged[1] = (uint8_t) (DB_RTCM_BUNDLE_MAX + 1U);
    assert(db_rtcm_pack_for_each(damaged, used, pack_collect, &seen) == -1 && seen.count == 0);
    assert(db_rtcm_pack_for_each(NULL, used, pack_collect, &seen) == -1);
    assert(db_rtcm_pack_for_each(pack, 0, pack_collect, &seen) == -1);
    assert(db_rtcm_pack_for_each(pack, used, NULL, &seen) == -1);
    // Legacy: an unprefixed bundle (starts with 0xFD) is one bundle.
    assert(bundles[1][0] == 0xFDU);
    seen.count = 0;
    assert(db_rtcm_pack_for_each(bundles[1], sizes[1], pack_collect, &seen) == 1);
    assert(seen.count == 1 && seen.bundle[0] == bundles[1] && seen.length[0] == sizes[1]);
    // Appending stops exactly at the capacity and never writes past it.
    used = 0;
    size_t appended = 0;
    for (;;) {
        const size_t next = db_rtcm_pack_append(pack, used, sizeof(pack), bundles[4], sizes[4]);
        if (next == 0) break;
        used = next; appended++;
    }
    assert(appended == sizeof(pack) / (sizes[4] + DB_RTCM_PACK_PREFIX_LEN));
    assert(sizeof(pack) - used < sizes[4] + DB_RTCM_PACK_PREFIX_LEN);
    assert(db_rtcm_pack_append(pack, 0, sizeof(pack), bundles[4], 0) == 0);
    assert(db_rtcm_pack_append(pack, 0, sizeof(pack), bundles[4], DB_RTCM_BUNDLE_MAX + 1U) == 0);
    assert(db_rtcm_pack_append(pack, sizeof(pack) + 1U, sizeof(pack), bundles[4], sizes[4]) == 0);
    // A full-size frame still fits a packet on its own.
    make_rtcm(frames[0], DB_RTCM3_MAX_FRAME_LEN);
    const size_t big = db_rtcm_bundle_encode(frames[0], DB_RTCM3_MAX_FRAME_LEN, 67, 68, &sequence, &status, bundles[0], DB_RTCM_BUNDLE_MAX);
    assert(big > 0 && db_rtcm_pack_append(pack, 0, sizeof(pack), bundles[0], big) == big + DB_RTCM_PACK_PREFIX_LEN);
    // Random payloads: whatever is accepted must be described exactly by its length chain.
    uint32_t rng = 12345U;
    for (unsigned round = 0; round < 200000U; round++) {
        rng = rng * 1103515245U + 12345U;
        const size_t length = 1U + (rng >> 8) % sizeof(damaged);
        for (size_t i = 0; i < length; i++) { rng = rng * 1103515245U + 12345U; damaged[i] = (uint8_t) (rng >> 16); }
        if (round % 3U == 0U) { damaged[0] = 0; damaged[1] = (uint8_t) ((rng >> 4) & 0x7FU); }
        seen.count = 0;
        const int count = db_rtcm_pack_for_each(damaged, length, pack_collect, &seen);
        if (count < 0) { assert(seen.count == 0); continue; }
        assert(count == seen.count);
        if (damaged[0] == 0xFDU) { assert(count == 1 && seen.length[0] == length); continue; }
        size_t total = 0;
        for (int i = 0; i < count; i++) {
            assert(seen.length[i] > 0 && seen.length[i] <= DB_RTCM_BUNDLE_MAX);
            total += DB_RTCM_PACK_PREFIX_LEN + seen.length[i];
        }
        assert(total == length);
    }
}

/** Run the ESP-NOW wire and RTCM bundle regression tests. */
int main(void) {
    test_wire();
    test_bundle();
    test_pack();
    puts("ESP-NOW v2 wire and RTCM bundle tests passed");
    return 0;
}
