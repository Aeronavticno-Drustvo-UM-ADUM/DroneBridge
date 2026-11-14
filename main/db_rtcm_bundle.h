/** One complete CRC-checked RTCM3 frame carried by consecutive standard MAVLink #233 messages. */
#ifndef DB_RTCM_BUNDLE_H
#define DB_RTCM_BUNDLE_H
#include <string.h>
#include "db_rtcm.h"
#include "common/common.h"

#define DB_RTCM_BUNDLE_MAX (DB_RTCM_MAV_MAX_PARTS * FASTMAVLINK_MSG_GPS_RTCM_DATA_FRAME_LEN_MAX)

/** Validate the exact length, preamble, reserved bits, message type and CRC of one RTCM3 frame. */
bool db_rtcm3_frame_valid(const uint8_t *frame, size_t length);

/** Encode one complete frame into a bounded bundle; returns zero on invalid input or insufficient space. */
size_t db_rtcm_bundle_encode(const uint8_t *frame, size_t length, uint8_t sysid, uint8_t compid,
                            uint8_t *sequence, fmav_status_t *status, uint8_t *out, size_t capacity);

/** Decode a bundle atomically; only a nonzero return makes the output valid. No state survives a call. */
size_t db_rtcm_bundle_decode(const uint8_t *bundle, size_t length, uint8_t *frame, size_t capacity);
#endif
