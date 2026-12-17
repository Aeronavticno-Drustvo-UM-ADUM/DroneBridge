#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "db_pvt.h"

/** Independently calculate the reference CRC using the bitwise X.25 polynomial. */
static uint16_t reference_crc(const uint8_t *bytes, size_t count, uint8_t extra) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i <= count; i++) {
        crc ^= i == count ? extra : bytes[i];
        for (unsigned j = 0; j < 8; j++) crc = crc & 1 ? (crc >> 1) ^ 0x8408 : crc >> 1;
    }
    return crc;
}

/** Build an unsigned ADUM_GPS_PVT frame with PAYLOAD bytes into FRAME and return its length. */
static size_t make_frame(uint8_t *frame, size_t payload) {
    const uint8_t header[10] = {0xFD, (uint8_t) payload, 0, 0, 9, 42, 1, 0xC8, 0x32, 0};
    memcpy(frame, header, sizeof header);
    for (size_t i = 0; i < payload; i++) frame[10 + i] = (uint8_t) (i * 7 + 1);
    const uint16_t crc = reference_crc(frame + 1, 9 + payload, 116);
    frame[10 + payload] = (uint8_t) crc;
    frame[11 + payload] = (uint8_t) (crc >> 8);
    return payload + 12;
}

/** Exercise CRC, payload lengths (dialect v2 59, v1 57, trimmed), message ID, signature flag and NULL. */
int main(void) {
    uint8_t frame[96];
    const size_t ok_lengths[] = {59, 57, 30, 1};
    for (size_t k = 0; k < sizeof ok_lengths / sizeof ok_lengths[0]; k++) {
        const size_t n = make_frame(frame, ok_lengths[k]);
        assert(db_pvt_frame_valid(frame, n));
        assert(!db_pvt_frame_valid(frame, n - 1));
        assert(!db_pvt_frame_valid(frame, n + 1));
        frame[10] ^= 1; assert(!db_pvt_frame_valid(frame, n)); frame[10] ^= 1;
        frame[n - 1] ^= 1; assert(!db_pvt_frame_valid(frame, n)); frame[n - 1] ^= 1;
        frame[7] ^= 1; assert(!db_pvt_frame_valid(frame, n)); frame[7] ^= 1;
        frame[2] = 1; assert(!db_pvt_frame_valid(frame, n)); frame[2] = 0;
        assert(db_pvt_frame_valid(frame, n));
    }
    size_t n = make_frame(frame, 60);
    assert(!db_pvt_frame_valid(frame, n));                 /* longer than the dialect allows */
    n = make_frame(frame, 0);
    assert(!db_pvt_frame_valid(frame, n));                 /* MAVLink 2 always keeps at least one byte */
    assert(!db_pvt_frame_valid(NULL, 71));
    assert(!db_pvt_frame_valid(frame, 5));
    puts("Custom PVT contract passed");
    return 0;
}
