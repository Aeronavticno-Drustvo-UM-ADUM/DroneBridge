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

/*
 * Packed RTCM payload (one ESP-NOW v2 packet): one or more bundles, each preceded by its length as two bytes,
 * big endian. A bundle is at most DB_RTCM_BUNDLE_MAX (1242) bytes, so the first length byte is never 0xFD. A payload
 * that starts with 0xFD is therefore one unprefixed bundle as sent by older firmware.
 */
#define DB_RTCM_PACK_PREFIX_LEN 2U

/** Append one bundle with its length prefix; returns the new used length, or 0 if it does not fit or is invalid. */
size_t db_rtcm_pack_append(uint8_t *pack, size_t used, size_t capacity, const uint8_t *bundle, size_t length);

/** Called once for every bundle of a packed payload. */
typedef void (*db_rtcm_pack_cb_t)(const uint8_t *bundle, size_t length, void *context);

/**
 * Check the length prefixes of a packed payload and call cb for each bundle. Nothing is delivered unless the
 * prefixes describe the payload exactly. Each bundle must still be checked with db_rtcm_bundle_decode.
 * @return number of bundles delivered, -1 if the payload framing is malformed
 */
int db_rtcm_pack_for_each(const uint8_t *pack, size_t length, db_rtcm_pack_cb_t cb, void *context);
#endif
