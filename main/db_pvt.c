#include "db_pvt.h"

/** Accumulate one byte using the MAVLink X.25 CRC update. */
static void db_pvt_crc_accumulate(uint16_t *crc, uint8_t byte) {
    uint8_t tmp = byte ^ (uint8_t) *crc;
    tmp ^= (uint8_t) (tmp << 4);
    *crc = (uint16_t) ((*crc >> 8) ^ ((uint16_t) tmp << 8) ^ ((uint16_t) tmp << 3) ^ ((uint16_t) tmp >> 4));
}

/** Validate only the explicit custom message contract; other custom dialects remain opaque forwarded traffic. */
bool db_pvt_frame_valid(const uint8_t *frame, size_t length) {
    if (!frame || length != 69 || frame[0] != 0xFD || frame[1] != 57 || frame[2] != 0 ||
        frame[7] != 0xC8 || frame[8] != 0x32 || frame[9] != 0) return false;
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < 67; i++) db_pvt_crc_accumulate(&crc, frame[i]);
    db_pvt_crc_accumulate(&crc, 116);
    return frame[67] == (uint8_t) crc && frame[68] == (uint8_t) (crc >> 8);
}
