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

/** Exercise CRC, exact length, message ID, signature flag and NULL boundaries for the custom PVT contract. */
int main(void) {
    uint8_t frame[82] = {0xFD, 57, 0, 0, 9, 42, 1, 0xC8, 0x32, 0};
    for (unsigned i = 10; i < 67; i++) frame[i] = (uint8_t) (i * 7);
    const uint16_t crc = reference_crc(frame + 1, 66, 116);
    frame[67] = (uint8_t) crc; frame[68] = (uint8_t) (crc >> 8);
    assert(db_pvt_frame_valid(frame, 69));
    frame[10] ^= 1; assert(!db_pvt_frame_valid(frame, 69)); frame[10] ^= 1;
    assert(!db_pvt_frame_valid(frame, 68));
    assert(!db_pvt_frame_valid(frame, 70));
    frame[7] ^= 1; assert(!db_pvt_frame_valid(frame, 69)); frame[7] ^= 1;
    frame[1] = 56; assert(!db_pvt_frame_valid(frame, 69)); frame[1] = 57;
    frame[2] = 1; assert(!db_pvt_frame_valid(frame, 82));
    assert(!db_pvt_frame_valid(NULL, 69));
    puts("Custom PVT contract passed");
    return 0;
}
