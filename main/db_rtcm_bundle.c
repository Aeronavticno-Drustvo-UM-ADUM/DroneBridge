#include "db_rtcm_bundle.h"
#include <string.h>

/** Validate one exact RTCM frame without accepting leading/trailing bytes or a partial frame. */
bool db_rtcm3_frame_valid(const uint8_t *frame, size_t length) {
    if (frame == NULL || length < 8U || length > DB_RTCM3_MAX_FRAME_LEN ||
        frame[0] != DB_RTCM3_PREAMBLE || (frame[1] & 0xFCU) != 0) return false;
    const size_t payload = ((size_t) (frame[1] & 3U) << 8) | frame[2];
    if (payload + 6U != length || !db_rtcm3_message_type_is_plausible(db_rtcm3_message_type(frame, (uint16_t) length))) return false;
    const uint32_t crc = ((uint32_t) frame[length - 3U] << 16) |
                         ((uint32_t) frame[length - 2U] << 8) | frame[length - 1U];
    return db_rtcm3_crc24q(frame, length - 3U) == crc;
}

/** Pack all #233 messages for a single validated frame; no other frame shares the bundle. */
size_t db_rtcm_bundle_encode(const uint8_t *frame, size_t length, uint8_t sysid, uint8_t compid,
                            uint8_t *sequence, fmav_status_t *status, uint8_t *out, size_t capacity) {
    if (!db_rtcm3_frame_valid(frame, length) || sequence == NULL || status == NULL || out == NULL ||
        capacity < DB_RTCM_BUNDLE_MAX) return 0;
    db_rtcm_mav_part_t parts[DB_RTCM_MAV_MAX_PARTS];
    const uint8_t count = db_rtcm_mav_split(frame, (uint16_t) length, sequence, parts);
    size_t used = 0;
    for (uint8_t i = 0; i < count; i++) {
        uint8_t data[DB_RTCM_MAV_DATA_LEN] = {0};
        memcpy(data, parts[i].data, parts[i].length);
        used += fmav_msg_gps_rtcm_data_pack_to_frame_buf(out + used, sysid, compid, parts[i].flags,
                                                       parts[i].length, data, status);
    }
    return used;
}

/** Require an exact, ordered bundle of unsigned MAVLink2 #233 messages and a complete valid RTCM frame. */
size_t db_rtcm_bundle_decode(const uint8_t *bundle, size_t length, uint8_t *frame, size_t capacity) {
    if (bundle == NULL || frame == NULL || length == 0 || length > DB_RTCM_BUNDLE_MAX) return 0;
    fmav_status_t status = {0};
    uint8_t mav_frame[FASTMAVLINK_MSG_GPS_RTCM_DATA_FRAME_LEN_MAX];
    uint8_t flags[DB_RTCM_MAV_MAX_PARTS], lengths[DB_RTCM_MAV_MAX_PARTS];
    uint8_t count = 0, sysid = 0, compid = 0;
    size_t used = 0, start = 0;
    for (size_t i = 0; i < length; i++) {
        // This format is generated locally: reject noise, MAVLink1, signatures and unknown incompatibility flags.
        if ((i == start && bundle[i] != 0xFDU) || (i == start + 2U && bundle[i] != 0U) ||
            i - start >= sizeof(mav_frame) || (i == start + 1U && bundle[i] > 182U)) return 0;
        fmav_result_t result = {0};
        if (!fmav_parse_and_check_to_frame_buf(&result, mav_frame, &status, bundle[i])) continue;
        if (result.res != FASTMAVLINK_PARSE_RESULT_OK || result.msgid != FASTMAVLINK_MSG_ID_GPS_RTCM_DATA ||
            result.frame_len != i - start + 1U || count >= DB_RTCM_MAV_MAX_PARTS) return 0;
        fmav_message_t msg;
        fmav_frame_buf_to_msg(&msg, &result, mav_frame);
        if (count != 0 && (msg.sysid != sysid || msg.compid != compid)) return 0;
        sysid = msg.sysid; compid = msg.compid;
        fmav_gps_rtcm_data_t data;
        fmav_msg_gps_rtcm_data_decode(&data, &msg);
        if (data.len > DB_RTCM_MAV_DATA_LEN || used + data.len > capacity ||
            used + data.len > DB_RTCM3_MAX_FRAME_LEN) return 0;
        flags[count] = data.flags; lengths[count] = data.len; count++;
        memcpy(frame + used, data.data, data.len);
        used += data.len;
        start = i + 1U;
    }
    if (start != length || !db_rtcm3_frame_valid(frame, used)) return 0;
    db_rtcm_mav_part_t expected[DB_RTCM_MAV_MAX_PARTS];
    uint8_t sequence = (uint8_t) (flags[0] >> 3);
    if (db_rtcm_mav_split(frame, (uint16_t) used, &sequence, expected) != count) return 0;
    for (uint8_t i = 0; i < count; i++) {
        if (flags[i] != expected[i].flags || lengths[i] != expected[i].length) return 0;
    }
    return used;
}

/** Append one bundle with a big-endian two byte length prefix; never writes past capacity. */
size_t db_rtcm_pack_append(uint8_t *pack, size_t used, size_t capacity, const uint8_t *bundle, size_t length) {
    if (pack == NULL || bundle == NULL || length == 0 || length > DB_RTCM_BUNDLE_MAX || used > capacity ||
        capacity - used < length + DB_RTCM_PACK_PREFIX_LEN) return 0;
    pack[used] = (uint8_t) (length >> 8);
    pack[used + 1U] = (uint8_t) length;
    memcpy(pack + used + DB_RTCM_PACK_PREFIX_LEN, bundle, length);
    return used + DB_RTCM_PACK_PREFIX_LEN + length;
}

/** Validate the complete prefix chain first, then deliver every bundle; accepts the unprefixed legacy form. */
int db_rtcm_pack_for_each(const uint8_t *pack, size_t length, db_rtcm_pack_cb_t cb, void *context) {
    if (pack == NULL || cb == NULL || length == 0) return -1;
    if (pack[0] == 0xFDU) {
        cb(pack, length, context);     // legacy: the whole payload is one bundle
        return 1;
    }
    size_t position = 0;
    int count = 0;
    while (position < length) {
        if (length - position < DB_RTCM_PACK_PREFIX_LEN) return -1;
        const size_t bundle_length = ((size_t) pack[position] << 8) | pack[position + 1U];
        if (bundle_length == 0 || bundle_length > DB_RTCM_BUNDLE_MAX ||
            bundle_length > length - position - DB_RTCM_PACK_PREFIX_LEN) return -1;
        position += DB_RTCM_PACK_PREFIX_LEN + bundle_length;
        count++;
    }
    for (position = 0; position < length;) {
        const size_t bundle_length = ((size_t) pack[position] << 8) | pack[position + 1U];
        cb(pack + position + DB_RTCM_PACK_PREFIX_LEN, bundle_length, context);
        position += DB_RTCM_PACK_PREFIX_LEN + bundle_length;
    }
    return count;
}
