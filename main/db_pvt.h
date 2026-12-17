#ifndef DB_PVT_H
#define DB_PVT_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Largest ADUM_GPS_PVT payload: 57 base bytes + the corr_age extension (ADUM dialect v2). */
#define DB_PVT_MAX_PAYLOAD 59

/** Check an unsigned MAVLink 2 ADUM_GPS_PVT (ID 13000) frame: payload 1..59 bytes (MAVLink 2 trims trailing zero
 *  bytes, and senders of the older dialect send 57), frame length matching it, and CRC with extra 116.
 *  Never authenticates a signature: signed frames are refused. */
bool db_pvt_frame_valid(const uint8_t *frame, size_t length);
#endif
