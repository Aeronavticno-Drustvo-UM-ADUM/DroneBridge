#ifndef DB_DIAGNOSTICS_H
#define DB_DIAGNOSTICS_H
#include <stdint.h>
#include <cJSON.h>

/** Pipeline observations are local evidence, never a remote acknowledgement. */
typedef enum {
    DB_DIAG_SERIAL_RX, DB_DIAG_SERIAL_ERROR, DB_DIAG_MAV_VALID, DB_DIAG_MAV_UNKNOWN,
    DB_DIAG_MAV_INVALID, DB_DIAG_PVT_SEEN, DB_DIAG_PVT_VALID,
    DB_DIAG_RTCM_INPUT, DB_DIAG_RTCM_VALID, DB_DIAG_RTCM_SKIPPED,
    DB_DIAG_RADIO_QUEUED, DB_DIAG_RADIO_SUBMITTED, DB_DIAG_RADIO_TX_OK,
    DB_DIAG_RADIO_TX_FAIL, DB_DIAG_RADIO_RX_ACCEPTED, DB_DIAG_RADIO_RX_REJECTED,
    DB_DIAG_RADIO_QUEUE_DROP, DB_DIAG_RTCM_OUTPUT, DB_DIAG_RTCM_OUTPUT_DROP,
    DB_DIAG_RADIO_SUBMIT_FAIL, DB_DIAG_RADIO_MAV_VALID, DB_DIAG_RADIO_MAV_UNKNOWN, DB_DIAG_RADIO_MAV_INVALID,
    DB_DIAG_RADIO_CALLBACK_TIMEOUT, DB_DIAG_TASK_START_FAIL, DB_DIAG_RADIO_RX_QUEUE_DROP,
    DB_DIAG_RADIO_PVT_SEEN, DB_DIAG_RADIO_PVT_VALID,
    DB_DIAG_COUNT
} db_diag_stage_t;

/** Record an observation and its byte count using a short cross-core critical section. */
void db_diag_record(db_diag_stage_t stage, uint32_t bytes);
/** Record the last validated RTCM message type without retaining payload data. */
void db_diag_rtcm_frame(uint16_t type, uint16_t length);
/** Add a coherent local counter snapshot, byte maxima, and per-stage ages to a JSON object. */
void db_diag_json(cJSON *root);
#endif
