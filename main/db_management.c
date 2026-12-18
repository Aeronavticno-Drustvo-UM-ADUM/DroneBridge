#include "db_management.h"
#include "db_parameters.h"
#include "db_diagnostics.h"
#include "db_rtcm_uart.h"
#include "db_esp_now.h"
#include <driver/uart.h>
#include <driver/uart_vfs.h>
#include <esp_app_desc.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_heap_caps.h>
#include <esp_private/esp_gpio_reserve.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <soc/soc_caps.h>
#include <soc/uart_pins.h>
#include <soc/io_mux_reg.h>
#if SOC_USB_SERIAL_JTAG_SUPPORTED
#include <driver/usb_serial_jtag.h>
#include <driver/usb_serial_jtag_vfs.h>
#endif

#if defined(CONFIG_ESP_CONSOLE_UART_TX_GPIO) && CONFIG_ESP_CONSOLE_UART_TX_GPIO >= 0
#define DB_CONSOLE_TX CONFIG_ESP_CONSOLE_UART_TX_GPIO
#else
#define DB_CONSOLE_TX U0TXD_GPIO_NUM
#endif
#if defined(CONFIG_ESP_CONSOLE_UART_RX_GPIO) && CONFIG_ESP_CONSOLE_UART_RX_GPIO >= 0
#define DB_CONSOLE_RX CONFIG_ESP_CONSOLE_UART_RX_GPIO
#else
#define DB_CONSOLE_RX U0RXD_GPIO_NUM
#endif
#define DBCTL_MAX_LINE 2048U
static uint8_t s_mode, s_uart;
static cJSON *s_staged;
static bool s_saved;
static int64_t s_trace_until, s_trace_next;
static char s_line[DBCTL_MAX_LINE + 1];

/** Fetch an integer from a complete, previously type-checked configuration. */
static int db_config_int(const cJSON *config, const char *key) {
    const cJSON *value = cJSON_GetObjectItemCaseSensitive(config, key);
    return value == NULL ? -1 : value->valueint;
}

static uint64_t s_boot_reserved_pins;
static bool s_boot_reserved_valid;

/**
 * Remember which GPIOs the system reserved (flash/PSRAM etc.) before DroneBridge opens its own UARTs.
 * The UART driver reserves the pins it routes (e.g. the C6 UART0 IO MUX pins GPIO16/17 used by the dedicated RTCM
 * UART, and every main UART TX pin). Without this snapshot the port check would reject the running configuration's
 * own pins and disable management or reject every later config update. Call once, before db_rtcm_uart_init().
 */
void db_management_snapshot_reserved_pins(void) {
    uint64_t mask = 0;
    for (int pin = 0; pin < 64; pin++)
        if (GPIO_IS_VALID_GPIO(pin) && esp_gpio_is_reserved(BIT64(pin))) mask |= BIT64(pin);
    s_boot_reserved_pins = mask;
    s_boot_reserved_valid = true;
}

/** Reject flash, reserved, USB and invalid pins before a driver claims the peripheral. */
static bool db_config_pin(int pin, bool output) {
    if (pin < 0 || !GPIO_IS_VALID_GPIO(pin) || (output && !GPIO_IS_VALID_OUTPUT_GPIO(pin))) return false;
    // Pins reserved by the system before DroneBridge drivers started; falls back to the live state if no snapshot.
    if (s_boot_reserved_valid ? (s_boot_reserved_pins & BIT64(pin)) != 0 : esp_gpio_is_reserved(BIT64(pin))) return false;
#if defined(USB_INT_PHY0_DM_GPIO_NUM) && defined(USB_INT_PHY0_DP_GPIO_NUM)
    if (pin == USB_INT_PHY0_DM_GPIO_NUM || pin == USB_INT_PHY0_DP_GPIO_NUM) return false;
#endif
    return true;
}

/** Validate whole prospective port ownership; disabling management preserves existing installations. */
const char *db_management_validate_ports(const cJSON *config) {
    const int mode = db_config_int(config, "mgmt_mode");
    const int rtcm = db_config_int(config, "rtcm_en");
    const int role = db_config_int(config, "esp32_mode");
    if (role < DB_WIFI_MODE_AP || role >= DB_WIFI_MODE_END) return "invalid radio mode";
    const bool rtcm_input = role == DB_WIFI_MODE_ESPNOW_GND;
    const int rtcm_pin = db_config_int(config, rtcm_input ? "rtcm_gpio_rx" : "rtcm_gpio_tx");
#ifndef CONFIG_DB_RTCM_UART
    if (rtcm) return "RTCM UART is unavailable in this build";
#endif
#ifdef CONFIG_DB_SERIAL_OPTION_UART
    const int tx = db_config_int(config, "gpio_tx"), rx = db_config_int(config, "gpio_rx");
    const int rts = db_config_int(config, "gpio_rts"), cts = db_config_int(config, "gpio_cts");
    if (mode || rtcm) {
#if defined(CONFIG_ESP_CONSOLE_UART) && CONFIG_ESP_CONSOLE_UART
        if (CONFIG_ESP_CONSOLE_UART_NUM == UART_NUM_1 || tx == DB_CONSOLE_TX || tx == DB_CONSOLE_RX ||
            rx == DB_CONSOLE_TX || rx == DB_CONSOLE_RX ||
            (rts != cts && (rts == DB_CONSOLE_TX || rts == DB_CONSOLE_RX || cts == DB_CONSOLE_TX || cts == DB_CONSOLE_RX)))
            return "main UART conflicts with console UART";
#endif
        if (tx == rx || !db_config_pin(tx, true) || !db_config_pin(rx, false)) return "invalid main UART pins";
        if (rts != cts && (!db_config_pin(rts, true) || !db_config_pin(cts, false) ||
            rts == tx || rts == rx || cts == tx || cts == rx)) return "invalid main UART flow-control pins";
        if (rtcm && (rtcm_pin == tx || rtcm_pin == rx || (rts != cts && (rtcm_pin == rts || rtcm_pin == cts))))
            return "RTCM pin conflicts with main UART";
    }
#endif
#if defined(CONFIG_ESP_CONSOLE_UART) && CONFIG_ESP_CONSOLE_UART
    if (rtcm && (CONFIG_ESP_CONSOLE_UART_NUM == UART_NUM_0 || rtcm_pin == DB_CONSOLE_TX || rtcm_pin == DB_CONSOLE_RX))
        return "RTCM UART conflicts with console UART";
#endif
    if (rtcm && db_config_int(config, "proto") != DB_SERIAL_PROTOCOL_MAVLINK)
        return "dedicated RTCM UART requires main serial MAVLink mode";
    if (rtcm && (!db_config_pin(rtcm_pin, !rtcm_input) ||
                 (role != DB_WIFI_MODE_ESPNOW_GND && role != DB_WIFI_MODE_ESPNOW_AIR)))
        return "RTCM UART requires a valid pin and ESP-NOW GND or AIR role";
    if (!mode) return NULL;
    if (mode == 1) {
#if !SOC_USB_SERIAL_JTAG_SUPPORTED
        return "USB Serial/JTAG is unavailable on this target";
#endif
#ifdef CONFIG_DB_SERIAL_OPTION_JTAG
        return "USB management conflicts with USB data";
#endif
        return NULL;
    }
    if (mode != 2) return "invalid management mode";
    const int number = db_config_int(config, "mgmt_uart");
    const int mt = db_config_int(config, "mgmt_gpio_tx"), mr = db_config_int(config, "mgmt_gpio_rx");
    if (number < 0 || number >= SOC_UART_HP_NUM) return "management UART is unavailable on this target";
#ifdef CONFIG_DB_SERIAL_OPTION_UART
    if (number == UART_NUM_1) return "management UART conflicts with main UART1";
    if (mt == tx || mt == rx || mr == tx || mr == rx ||
        (rts != cts && (mt == rts || mt == cts || mr == rts || mr == cts))) return "management pins conflict with main UART";
#endif
    if (rtcm && (number == UART_NUM_0 || mt == rtcm_pin || mr == rtcm_pin)) return "management UART conflicts with RTCM UART0";
    if (mt == mr || !db_config_pin(mt, true) || !db_config_pin(mr, false)) return "invalid management UART pins";
#if defined(CONFIG_ESP_CONSOLE_UART) && CONFIG_ESP_CONSOLE_UART
    if (number == CONFIG_ESP_CONSOLE_UART_NUM) {
        if (mt != DB_CONSOLE_TX || mr != DB_CONSOLE_RX ||
            db_config_int(config, "mgmt_baud") != CONFIG_ESP_CONSOLE_UART_BAUDRATE)
            return "console UART management must use the existing console pins and baud";
    } else if (mt == DB_CONSOLE_TX || mt == DB_CONSOLE_RX ||
               mr == DB_CONSOLE_TX || mr == DB_CONSOLE_RX) {
        return "management pins conflict with console UART";
    }
#endif
    return NULL;
}

/** Return a known parameter by its exact NVS key; unknown keys are never silently accepted. */
static db_parameter_t *db_config_param(const char *key) {
    if (!key) return NULL;
    for (unsigned i = 0; i < DB_PARAM_TOTAL_NUM; i++)
        if (strcmp(key, (const char *) db_params[i]->db_name) == 0) return db_params[i];
    return NULL;
}

/** Reuse parameter limits while checking JSON types before any narrowing conversion. */
static bool db_config_value_valid(db_parameter_t *param, const cJSON *value) {
    if (param == NULL) return false;
    if (param->type == STRING) return cJSON_IsString(value) && db_param_is_valid_str(value->valuestring, param);
    if (!cJSON_IsNumber(value) || !isfinite(value->valuedouble) || value->valuedouble != floor(value->valuedouble)) return false;
    const double number = value->valuedouble;
    switch (param->type) {
        case UINT8: return number >= 0 && number <= UINT8_MAX && db_param_is_valid_u8((uint8_t) number, param);
        case UINT16: return number >= 0 && number <= UINT16_MAX && db_param_is_valid_u16((uint16_t) number, param);
        case INT32: return number >= INT32_MIN && number <= INT32_MAX && db_param_is_valid_i32((int32_t) number, param);
        default: return false;
    }
}

/** Copy the active configuration without changing any live parameters or hardware. */
static cJSON *db_config_active(void) {
    cJSON *config = cJSON_CreateObject();
    if (config) db_param_write_all_params_json(config);
    return config;
}

/** Merge a checked JSON patch and reject duplicates before validating the complete resource graph. */
static const char *db_config_merge(cJSON *next, const cJSON *params) {
    if (!cJSON_IsObject(params)) return "params must be an object";
    const cJSON *item;
    cJSON_ArrayForEach(item, params) {
        if (!db_config_value_valid(db_config_param(item->string), item)) return "unknown key or invalid parameter value";
        for (const cJSON *previous = params->child; previous != item; previous = previous->next)
            if (strcmp(previous->string, item->string) == 0) return "duplicate parameter key";
        cJSON *copy = cJSON_Duplicate(item, true);
        if (!copy || !cJSON_ReplaceItemInObjectCaseSensitive(next, item->string, copy)) {
            cJSON_Delete(copy); return "out of memory";
        }
    }
    return db_management_validate_ports(next);
}

/** Validate REST updates using the same typed parameter and resource checks as serial management. */
const char *db_management_validate_update(const cJSON *params) {
    cJSON *next = db_config_active();
    if (!next) return "out of memory";
    const char *error = db_config_merge(next, params);
    cJSON_Delete(next);
    return error;
}

/** Stage a whole valid candidate without touching live radio settings, pins, or NVS. */
static const char *db_config_stage(const cJSON *params) {
    cJSON *next = s_staged ? cJSON_Duplicate(s_staged, true) : db_config_active();
    if (!next) return "out of memory";
    const char *error = db_config_merge(next, params);
    if (error) cJSON_Delete(next);
    else { cJSON_Delete(s_staged); s_staged = next; s_saved = false; }
    return error;
}

/** Persist a checked staged transaction only on an explicit save; telemetry never writes NVS. */
static esp_err_t db_config_save(void) {
    if (!s_staged) return ESP_ERR_INVALID_STATE;
    if (db_management_validate_ports(s_staged)) return ESP_ERR_INVALID_ARG;
    nvs_handle_t handle;
    esp_err_t result = nvs_open("settings", NVS_READWRITE, &handle);
    if (result != ESP_OK) return result;
    for (unsigned i = 0; i < DB_PARAM_TOTAL_NUM && result == ESP_OK; i++) {
        db_parameter_t *param = db_params[i];
        const char *key = (const char *) param->db_name;
        const cJSON *value = cJSON_GetObjectItemCaseSensitive(s_staged, key);
        switch (param->type) {
            case STRING: result = nvs_set_str(handle, key, value->valuestring); break;
            case UINT8: result = nvs_set_u8(handle, key, (uint8_t) value->valueint); break;
            case UINT16: result = nvs_set_u16(handle, key, (uint16_t) value->valueint); break;
            case INT32: result = nvs_set_i32(handle, key, value->valueint); break;
            default: result = ESP_ERR_INVALID_ARG; break;
        }
    }
    if (result == ESP_OK) result = nvs_commit(handle);
    nvs_close(handle);
    s_saved = result == ESP_OK;
    return result;
}

/** Emit a single tagged response using the management worker's exclusively owned port. */
/** Plain name for why the chip last started, so a crash or brown-out shows up in status. */
static const char *db_reset_reason_name(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON:   return "power_on";
        case ESP_RST_EXT:       return "external_pin";
        case ESP_RST_SW:        return "software_restart";
        case ESP_RST_PANIC:     return "crash";
        case ESP_RST_INT_WDT:   return "watchdog_interrupt";
        case ESP_RST_TASK_WDT:  return "watchdog_task";
        case ESP_RST_WDT:       return "watchdog_other";
        case ESP_RST_DEEPSLEEP: return "deep_sleep";
        case ESP_RST_BROWNOUT:  return "brownout";
        case ESP_RST_SDIO:      return "sdio";
        case ESP_RST_USB:       return "usb";
        case ESP_RST_JTAG:      return "jtag";
        default:                return "unknown";
    }
}

/**
 * Add how many bytes of a task's stack were never used since boot. Close to 0 means the task almost overflowed;
 * a big number means its stack could be made smaller to free memory. -1 = the task is not running.
 */
static void db_add_task_stack_free(cJSON *reply, const char *json_name, const char *task_name) {
    TaskHandle_t task = xTaskGetHandle(task_name);
    if (task == NULL) {
        cJSON_AddNumberToObject(reply, json_name, -1);
        return;
    }
    cJSON_AddNumberToObject(reply, json_name, uxTaskGetStackHighWaterMark(task));   // in bytes on ESP-IDF
}

static void db_management_reply(cJSON *reply) {
    char *json = cJSON_PrintUnformatted(reply);
    if (!json) return;
    const size_t size = strlen(json);
    char *wire = malloc(size + 8);
    if (wire) {
        memcpy(wire, "DBCTL ", 6);
        memcpy(wire + 6, json, size);
        wire[size + 6] = '\n';
        if (s_mode == 2) uart_write_bytes(s_uart, wire, size + 7);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        else usb_serial_jtag_write_bytes(wire, size + 7, pdMS_TO_TICKS(100));
#endif
        free(wire);
    }
    free(json);
}

/** Reject deep nesting before calling the recursive JSON parser on untrusted local input. */
static bool db_management_shallow(const char *line) {
    bool quoted = false, escaped = false;
    unsigned depth = 0;
    for (const char *p = line; *p; p++) {
        if (quoted) {
            if (escaped) escaped = false;
            else if (*p == '\\') escaped = true;
            else if (*p == '"') quoted = false;
        } else if (*p == '"') quoted = true;
        else if (*p == '{' || *p == '[') { if (++depth > 4) return false; }
        else if (*p == '}' || *p == ']') { if (!depth) return false; depth--; }
    }
    return !quoted && depth == 0;
}

/** Handle one bounded request; secret material is never included in an error or response. */
static void db_management_command(char *line) {
    if (strncmp(line, "DBCTL ", 6) != 0) return;
    cJSON *request = db_management_shallow(line + 6) ? cJSON_ParseWithOpts(line + 6, NULL, true) : NULL;
    cJSON *reply = cJSON_CreateObject();
    if (!reply) { cJSON_Delete(request); return; }
    const cJSON *id = cJSON_GetObjectItemCaseSensitive(request, "id");
    const cJSON *cmd = cJSON_GetObjectItemCaseSensitive(request, "cmd");
    bool reboot = false;
    const char *error = NULL;
    if (cJSON_IsNumber(id)) cJSON_AddNumberToObject(reply, "id", id->valuedouble);
    else cJSON_AddNullToObject(reply, "id");
    if (!cJSON_IsObject(request) || !cJSON_IsNumber(id) || !isfinite(id->valuedouble) ||
        id->valuedouble < 0 || id->valuedouble > UINT32_MAX || id->valuedouble != floor(id->valuedouble) || !cJSON_IsString(cmd)) error = "invalid request";
    else if (strcmp(cmd->valuestring, "hello") == 0) {
        const esp_app_desc_t *app = esp_app_get_description();
        cJSON_AddStringToObject(reply, "target", CONFIG_IDF_TARGET);
        cJSON_AddStringToObject(reply, "idf", app->idf_ver);
        cJSON_AddStringToObject(reply, "firmware", app->version);
        cJSON_AddNumberToObject(reply, "build", DB_BUILD_VERSION);
        cJSON_AddNumberToObject(reply, "protocol", 1);
    } else if (strcmp(cmd->valuestring, "status") == 0) {
        cJSON_AddNumberToObject(reply, "uptime_ms", esp_timer_get_time() / 1000);
        cJSON_AddNumberToObject(reply, "free_heap", esp_get_free_heap_size());
        cJSON_AddNumberToObject(reply, "min_free_heap", esp_get_minimum_free_heap_size());   // lowest since boot
        cJSON_AddNumberToObject(reply, "largest_free_block", heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        cJSON_AddStringToObject(reply, "reset_reason", db_reset_reason_name(esp_reset_reason()));
        db_add_task_stack_free(reply, "stack_free_radio", "db_espnow");
        db_add_task_stack_free(reply, "stack_free_control", "control_espnow");
        cJSON_AddNumberToObject(reply, "send_queue_peak", db_espnow_send_queue_peak());
        cJSON_AddNumberToObject(reply, "send_queue_size", DB_ESPNOW_SEND_QUEUE_SIZE);
        cJSON_AddNumberToObject(reply, "rx_queue_peak", db_espnow_uart_write_queue_peak());
        cJSON_AddNumberToObject(reply, "rx_queue_size", ESPNOW_QUEUE_SIZE);
        cJSON_AddNumberToObject(reply, "radio_mode", DB_PARAM_RADIO_MODE);
        cJSON_AddNumberToObject(reply, "channel", DB_PARAM_CHANNEL);
        cJSON_AddBoolToObject(reply, "rtcm_uart_active", db_rtcm_uart_is_active());
        cJSON_AddBoolToObject(reply, "rtcm_input_active", db_rtcm_uart_input_active());
        cJSON_AddNumberToObject(reply, "phy_requested", db_espnow_phy_requested());
        cJSON_AddNumberToObject(reply, "phy_applied", db_espnow_phy_applied());
        cJSON_AddStringToObject(reply, "phy_error", esp_err_to_name(db_espnow_phy_error()));
        db_diag_json(reply);
    } else if (strcmp(cmd->valuestring, "trace") == 0) {
        const cJSON *params = cJSON_GetObjectItemCaseSensitive(request, "params");
        const cJSON *duration = cJSON_GetObjectItemCaseSensitive(params, "duration_s");
        if (!cJSON_IsNumber(duration) || duration->valuedouble < 1 || duration->valuedouble > 10 ||
            duration->valuedouble != duration->valueint) error = "trace duration_s must be an integer from 1 to 10";
        else {
            s_trace_next = esp_timer_get_time() + 1000000;
            s_trace_until = s_trace_next + ((int64_t) duration->valueint - 1) * 1000000;
            cJSON_AddNumberToObject(reply, "duration_s", duration->valueint);
        }
    } else if (strcmp(cmd->valuestring, "config_get") == 0) {
        cJSON *config = s_staged ? cJSON_Duplicate(s_staged, true) : db_config_active();
        if (!config) error = "out of memory";
        else {
            cJSON_ReplaceItemInObjectCaseSensitive(config, "wifi_pass", cJSON_CreateString("[redacted]"));
            cJSON_ReplaceItemInObjectCaseSensitive(config, "espnow_secret", cJSON_CreateString("[redacted]"));
            cJSON_AddItemToObject(reply, "config", config);
            cJSON_AddBoolToObject(reply, "pending", s_staged != NULL);
            cJSON_AddBoolToObject(reply, "saved", s_saved);
            cJSON_AddBoolToObject(reply, "reboot_required", s_staged != NULL);
        }
    } else if (strcmp(cmd->valuestring, "config_set") == 0) {
        error = db_config_stage(cJSON_GetObjectItemCaseSensitive(request, "params"));
        if (!error) cJSON_AddBoolToObject(reply, "reboot_required", true);
    } else if (strcmp(cmd->valuestring, "config_save") == 0) {
        if (db_config_save() != ESP_OK) error = "save failed or no staged configuration";
        else cJSON_AddBoolToObject(reply, "reboot_required", true);
    } else if (strcmp(cmd->valuestring, "reboot") == 0) reboot = true;
    else error = "unknown command";
    cJSON_AddBoolToObject(reply, "ok", error == NULL);
    if (error) cJSON_AddStringToObject(reply, "error", error);
    db_management_reply(reply);
    cJSON_Delete(reply);
    cJSON_Delete(request);
    if (reboot) {
        if (s_mode == 2) uart_wait_tx_done(s_uart, pdMS_TO_TICKS(250));
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        else usb_serial_jtag_wait_tx_done(pdMS_TO_TICKS(250));
#endif
        esp_restart();
    }
}

/** Read a limited chunk per cycle; overlong lines are discarded through the next newline. */
static void db_management_task(void *context) {
    (void) context;
    uint8_t input[128];
    size_t used = 0;
    bool overflow = false;
    while (true) {
        int count = 0;
        if (s_mode == 2) count = uart_read_bytes(s_uart, input, sizeof(input), 0);
#if SOC_USB_SERIAL_JTAG_SUPPORTED
        else count = usb_serial_jtag_read_bytes(input, sizeof(input), 0);
#endif
        for (int i = 0; i < count; i++) {
            if (input[i] == '\n') {
                if (!overflow) { s_line[used] = 0; db_management_command(s_line); }
                used = 0; overflow = false;
            } else if (input[i] == 0) {
                overflow = true;
            } else if (input[i] != '\r') {
                if (used < DBCTL_MAX_LINE && !overflow) s_line[used++] = (char) input[i];
                else overflow = true;
            }
        }
        const int64_t now = esp_timer_get_time();
        if (s_trace_until && now >= s_trace_next) {
            cJSON *trace = cJSON_CreateObject();
            if (trace) {
                cJSON_AddStringToObject(trace, "event", "trace");
                cJSON_AddNumberToObject(trace, "uptime_ms", now / 1000);
                db_diag_json(trace);
                db_management_reply(trace);
                cJSON_Delete(trace);
            }
            s_trace_next += 1000000;
            if (s_trace_next > s_trace_until) s_trace_until = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/** Claim an independent management endpoint once, then run all parsing and NVS work outside radio tasks. */
esp_err_t db_management_start(void) {
    if (!DB_PARAM_MGMT_MODE) return ESP_OK;
    cJSON *config = db_config_active();
    if (!config) return ESP_ERR_NO_MEM;
    const char *problem = db_management_validate_ports(config);
    cJSON_Delete(config);
    if (problem) { ESP_LOGE("DBCTL", "Management disabled: %s", problem); return ESP_ERR_INVALID_ARG; }
    s_mode = DB_PARAM_MGMT_MODE;
    s_uart = DB_PARAM_MGMT_UART;
    esp_err_t result = ESP_ERR_NOT_SUPPORTED;
    if (s_mode == 2) {
        if (uart_is_driver_installed(s_uart)) return ESP_ERR_INVALID_STATE;
        const uart_config_t uart = {.baud_rate = DB_PARAM_MGMT_BAUD, .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT};
        result = uart_param_config(s_uart, &uart);
        if (result == ESP_OK) result = uart_set_pin(s_uart, DB_PARAM_MGMT_GPIO_TX, DB_PARAM_MGMT_GPIO_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
        if (result == ESP_OK) result = uart_driver_install(s_uart, 4096, 4096, 0, NULL, 0);
#if defined(CONFIG_ESP_CONSOLE_UART) && CONFIG_ESP_CONSOLE_UART
        if (result == ESP_OK && s_uart == CONFIG_ESP_CONSOLE_UART_NUM) uart_vfs_dev_use_driver(s_uart);
#endif
    }
#if SOC_USB_SERIAL_JTAG_SUPPORTED
    else {
        usb_serial_jtag_driver_config_t usb = {.rx_buffer_size = 4096, .tx_buffer_size = 8192};
        result = usb_serial_jtag_is_driver_installed() ? ESP_OK : usb_serial_jtag_driver_install(&usb);
#ifdef CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
        if (result == ESP_OK) usb_serial_jtag_vfs_use_driver();
#endif
    }
#endif
    if (result != ESP_OK) return result;
    if (xTaskCreate(db_management_task, "dbctl", 8192, NULL, 2, NULL) != pdPASS) return ESP_ERR_NO_MEM;
    ESP_LOGI("DBCTL", "Local management enabled on %s", s_mode == 1 ? "USB Serial/JTAG" : "UART");
    return ESP_OK;
}
