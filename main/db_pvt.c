#include "db_pvt.h"

/** Accumulate one byte using the MAVLink X.25 CRC update. */
static void db_pvt_crc_accumulate(uint16_t *crc, uint8_t byte) {
    uint8_t tmp = byte ^ (uint8_t) *crc;
    tmp ^= (uint8_t) (tmp << 4);
    *crc = (uint16_t) ((*crc >> 8) ^ ((uint16_t) tmp << 8) ^ ((uint16_t) tmp << 3) ^ ((uint16_t) tmp >> 4));
}

/** Validate only the explicit custom message contract; other custom dialects remain opaque forwarded traffic.
 *  Frame = 10 header bytes + payload + 2 CRC bytes; the payload may be trimmed (MAVLink 2) down to 1 byte. */
bool db_pvt_frame_valid(const uint8_t *frame, size_t length) {
    if (!frame || length < 13) return false;
    const size_t payload = frame[1];
    if (frame[0] != 0xFD || payload < 1 || payload > DB_PVT_MAX_PAYLOAD || length != payload + 12 || frame[2] != 0 ||
        frame[7] != 0xC8 || frame[8] != 0x32 || frame[9] != 0) return false;
    const size_t crc_at = 10 + payload;
    uint16_t crc = 0xFFFF;
    for (size_t i = 1; i < crc_at; i++) db_pvt_crc_accumulate(&crc, frame[i]);
    db_pvt_crc_accumulate(&crc, 116);
    return frame[crc_at] == (uint8_t) crc && frame[crc_at + 1] == (uint8_t) (crc >> 8);
}
