/* ADUM node identity and link reports: see adum_node.h. */
#include "sdkconfig.h"
#include "adum_node.h"
#ifdef CONFIG_ADUM_NODE
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "common/common.h"   /* fastmavlink */

/* DroneBridge main/ symbols, declared here to avoid a main <-> component cycle */
extern void db_send_to_all_radio_clients(uint8_t data[], uint16_t data_length);
extern void write_to_serial(const uint8_t data_buffer[], const unsigned int data_length);
extern uint8_t db_get_mav_sys_id(void);
extern uint8_t db_get_mav_comp_id(void);
extern QueueHandle_t db_espnow_send_queue;

static const char *TAG = "adum_node";

#define AN_PEERS 19              /* same as DB_ESPNOW_MAX_BROADCAST_PEERS */
#define AN_FORGET_MS 10000       /* peers silent for longer are not reported */
#define AN_GAP_MAX 1000          /* larger sequence jumps = peer restart, not loss */
#define AN_RADIO_FREE 3          /* min free ESP-NOW TX queue slots (of 6): reports yield to RTCM */

typedef struct {
    bool used;
    uint8_t mac[6];
    uint8_t id;                  /* 0 = not learned yet */
    uint32_t last_seq;
    int64_t last_ms;
    int32_t rssi_sum;            /* since the last report */
    uint16_t rx, lost;           /* since the last report */
} an_peer_t;

static an_peer_t s_peers[AN_PEERS];
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t s_id;
static bool s_gnd;

uint8_t adum_node_id(void) { return s_id; }

/** Id of the sending node if the packet starts with a MAVLink 2 frame made by the node itself (not by its autopilot/PC), else 0. */
static uint8_t sender_id(const uint8_t *p, uint8_t len)
{
    if (!p || len < 10 || p[0] != 0xFD) return 0;
    return p[6] == MAV_COMP_ID_TELEMETRY_RADIO || p[6] == MAV_COMP_ID_GPS || p[6] == MAV_COMP_ID_GPS2 ? p[5] : 0;
}

void adum_node_on_rx(const uint8_t mac[6], int8_t rssi, uint32_t seq, const uint8_t *payload, uint8_t len)
{
    uint8_t id = sender_id(payload, len);
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&s_lock);
    an_peer_t *p = NULL;
    for (int i = 0; i < AN_PEERS && !p; i++) if (s_peers[i].used && memcmp(s_peers[i].mac, mac, 6) == 0) p = &s_peers[i];
    if (!p) {
        for (int i = 0; i < AN_PEERS && !p; i++) if (!s_peers[i].used) p = &s_peers[i];
        if (p) { memset(p, 0, sizeof(*p)); p->used = true; memcpy(p->mac, mac, 6); p->last_seq = seq - 1; }
    }
    if (p) {
        uint32_t gap = seq - p->last_seq;
        if (gap > 1 && gap <= AN_GAP_MAX) p->lost += gap - 1;
        p->last_seq = seq;
        p->last_ms = now;
        p->rssi_sum += rssi;
        p->rx++;
        if (id) p->id = id;
    }
    portEXIT_CRITICAL(&s_lock);
}

/** Send one text line as STATUSTEXT: radio (all nodes) and, on the GND node, also its own serial port (the PC). */
static void send_line(const char *txt)
{
    static uint8_t buf[FASTMAVLINK_MSG_STATUSTEXT_FRAME_LEN_MAX];
    static fmav_status_t st;
    char t[51] = {0};
    snprintf(t, sizeof(t), "%s", txt);
    uint16_t n = fmav_msg_statustext_pack_to_frame_buf(buf, db_get_mav_sys_id(), db_get_mav_comp_id(), MAV_SEVERITY_INFO, t, 0, 0, &st);
    if (s_gnd) write_to_serial(buf, n);
    if (db_espnow_send_queue && uxQueueSpacesAvailable(db_espnow_send_queue) >= AN_RADIO_FREE) db_send_to_all_radio_clients(buf, n);
}

/** Report task: one block of LK lines per interval. */
static void node_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(CONFIG_ADUM_NODE_REPORT_MS));
        int64_t now = esp_timer_get_time() / 1000;
        char line[64] = "LK";
        size_t o = 2;
        for (int i = 0; i < AN_PEERS; i++) {
            portENTER_CRITICAL(&s_lock);
            an_peer_t p = s_peers[i];
            s_peers[i].rssi_sum = 0; s_peers[i].rx = s_peers[i].lost = 0;
            portEXIT_CRITICAL(&s_lock);
            if (!p.used || now - p.last_ms > AN_FORGET_MS) continue;
            char who[8], rs[8] = "-", tok[32];
            if (p.id) snprintf(who, sizeof(who), "%u", p.id);
            else snprintf(who, sizeof(who), "x%02X%02X%02X", p.mac[3], p.mac[4], p.mac[5]);
            if (p.rx) snprintf(rs, sizeof(rs), "%d", (int)(p.rssi_sum / p.rx));
            size_t n = snprintf(tok, sizeof(tok), " %s:%s:%u/%u", who, rs, p.lost, (unsigned)(p.rx + p.lost));
            if (o + n > 50) { send_line(line); o = 2; line[2] = 0; }
            strcpy(line + o, tok); o += n;
        }
        send_line(line);   /* also without peers: tells the others this node's id */
    }
}

void adum_node_start(bool is_gnd)
{
    s_gnd = is_gnd;
    nvs_handle_t h;
    if (nvs_open("settings", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "adum_id", &s_id); nvs_close(h); }
    ESP_LOGI(TAG, "node id %u%s", s_id, s_id ? "" : " (not set: adopted from the autopilot)");
    if (xTaskCreate(node_task, "adum_node", 3072, NULL, 3, NULL) != pdPASS) ESP_LOGE(TAG, "task creation failed");
}
#else
/** Disabled build. */
void adum_node_start(bool is_gnd) { (void)is_gnd; }
/** Disabled build: no fixed id. */
uint8_t adum_node_id(void) { return 0; }
/** Disabled build. */
void adum_node_on_rx(const uint8_t mac[6], int8_t rssi, uint32_t seq, const uint8_t *payload, uint8_t len)
{
    (void)mac; (void)rssi; (void)seq; (void)payload; (void)len;
}
#endif
