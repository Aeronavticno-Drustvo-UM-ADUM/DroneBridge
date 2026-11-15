#ifndef DB_MANAGEMENT_H
#define DB_MANAGEMENT_H
#include <esp_err.h>
#include <cJSON.h>
/** Validate the complete prospective port configuration; NULL means resources are compatible. */
const char *db_management_validate_ports(const cJSON *config);
/** Validate a typed REST parameter patch and the resulting whole port configuration. */
const char *db_management_validate_update(const cJSON *params);
/** Snapshot system-reserved GPIOs before DroneBridge opens its UARTs; call once before db_rtcm_uart_init(). */
void db_management_snapshot_reserved_pins(void);
/** Start the optional local DBCTL management worker after loading NVS settings. */
esp_err_t db_management_start(void);
#endif
