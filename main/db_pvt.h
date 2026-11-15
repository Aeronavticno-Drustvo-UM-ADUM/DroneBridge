#ifndef DB_PVT_H
#define DB_PVT_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/** Check unsigned ADUM_GPS_PVT MAVLink2 ID13000, exact 57-byte payload and CRC extra116; never authenticates a signature. */
bool db_pvt_frame_valid(const uint8_t *frame, size_t length);
#endif
