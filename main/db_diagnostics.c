#include "db_diagnostics.h"
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <string.h>

/** A compact snapshot of each independently observed pipeline stage. */
typedef struct { uint32_t count, bytes, max_bytes, last_ms; } db_diag_counter_t;
static db_diag_counter_t s_counters[DB_DIAG_COUNT];
#define DB_DIAG_RTCM_TYPES 16U
/** Fixed-size RTCM type inventory, with no payload retention or producer allocation. */
typedef struct { uint16_t type, min_bytes, max_bytes, last_bytes; uint32_t count, last_ms; } db_diag_rtcm_type_t;
static db_diag_rtcm_type_t s_types[DB_DIAG_RTCM_TYPES];
static uint32_t s_type_overflow;
static uint16_t s_rtcm_type;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static const char *const s_names[DB_DIAG_COUNT] = {
    "serial_rx", "serial_error", "mav_valid", "mav_unknown", "mav_invalid", "pvt_13000_seen", "pvt_13000_valid",
    "rtcm_input", "rtcm_valid", "rtcm_skipped", "radio_queued", "radio_submitted", "radio_tx_callback_ok",
    "radio_tx_callback_fail", "radio_rx_accepted", "radio_rx_rejected", "radio_queue_drop", "rtcm_output", "rtcm_output_drop",
    "radio_submit_fail", "radio_mav_valid", "radio_mav_unknown", "radio_mav_invalid",
    "radio_callback_timeout", "task_start_fail", "radio_rx_queue_drop",
    "radio_pvt_13000_seen", "radio_pvt_13000_valid"
};

/** Record local evidence with bounded work and no allocation or logging in a callback. */
void db_diag_record(db_diag_stage_t stage, uint32_t bytes) {
    if (stage >= DB_DIAG_COUNT) return;
    const uint32_t now = (uint32_t) (esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&s_lock);
    db_diag_counter_t *counter = &s_counters[stage];
    counter->count++;
    counter->bytes += bytes;
    if (bytes > counter->max_bytes) counter->max_bytes = bytes;
    counter->last_ms = now;
    portEXIT_CRITICAL(&s_lock);
}

/** Store message type and frame lengths only after CRC validation, in a bounded fixed inventory. */
void db_diag_rtcm_frame(uint16_t type, uint16_t length) {
    const uint32_t now = (uint32_t) (esp_timer_get_time() / 1000);
    portENTER_CRITICAL(&s_lock);
    s_rtcm_type = type;
    unsigned index;
    for (index = 0; index < DB_DIAG_RTCM_TYPES; index++)
        if (s_types[index].type == type || s_types[index].type == 0) break;
    if (index == DB_DIAG_RTCM_TYPES) s_type_overflow++;
    else {
        db_diag_rtcm_type_t *item = &s_types[index];
        item->type = type;
        if (!item->count || length < item->min_bytes) item->min_bytes = length;
        if (length > item->max_bytes) item->max_bytes = length;
        item->last_bytes = length;
        item->count++;
        item->last_ms = now;
    }
    portEXIT_CRITICAL(&s_lock);
}

/** Allocate JSON only after releasing the lock, keeping high-priority producers responsive. */
void db_diag_json(cJSON *root) {
    db_diag_counter_t snapshot[DB_DIAG_COUNT];
    uint16_t rtcm_type;
    db_diag_rtcm_type_t types[DB_DIAG_RTCM_TYPES];
    uint32_t overflow;
    portENTER_CRITICAL(&s_lock);
    memcpy(snapshot, s_counters, sizeof(snapshot));
    rtcm_type = s_rtcm_type;
    memcpy(types, s_types, sizeof(types));
    overflow = s_type_overflow;
    portEXIT_CRITICAL(&s_lock);
    const uint32_t now = (uint32_t) (esp_timer_get_time() / 1000);
    cJSON *stages = cJSON_AddObjectToObject(root, "stages");
    for (unsigned i = 0; i < DB_DIAG_COUNT; i++) {
        cJSON *item = cJSON_AddObjectToObject(stages, s_names[i]);
        cJSON_AddNumberToObject(item, "count", snapshot[i].count);
        cJSON_AddNumberToObject(item, "bytes", snapshot[i].bytes);
        cJSON_AddNumberToObject(item, "max_bytes", snapshot[i].max_bytes);
        if (snapshot[i].count) cJSON_AddNumberToObject(item, "age_ms", (uint32_t) (now - snapshot[i].last_ms));
        else cJSON_AddNullToObject(item, "age_ms");
    }
    cJSON_AddNumberToObject(root, "last_rtcm_type", rtcm_type);
    cJSON_AddNumberToObject(root, "rtcm_type_overflow", overflow);
    cJSON *inventory = cJSON_AddArrayToObject(root, "rtcm_types");
    for (unsigned i = 0; i < DB_DIAG_RTCM_TYPES && types[i].type; i++) {
        cJSON *item = cJSON_CreateObject();
        cJSON_AddNumberToObject(item, "type", types[i].type);
        cJSON_AddNumberToObject(item, "count", types[i].count);
        cJSON_AddNumberToObject(item, "last_bytes", types[i].last_bytes);
        cJSON_AddNumberToObject(item, "min_bytes", types[i].min_bytes);
        cJSON_AddNumberToObject(item, "max_bytes", types[i].max_bytes);
        cJSON_AddNumberToObject(item, "age_ms", (uint32_t) (now - types[i].last_ms));
        cJSON_AddItemToArray(inventory, item);
    }
    cJSON_AddStringToObject(root, "delivery_evidence", "local_only_no_remote_ack");
}
