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

/* Airtime of one ESP-NOW frame. 802.11b, long preamble: 192 us preamble + PLCP header, then MAC header 24 + vendor action
 * header 15 + data + FCS 4 bytes at the data rate (IEEE 802.11 clause 15/16; ESP-NOW frame format, ESP-IDF docs).
 * ASSUMPTION for LR (< 1000 kbit/s): preamble scales with the rate; Espressif does not document it. */
#define AN_FRAME_OVERHEAD 43
#define AN_PREAMBLE_US 192
#define AN_SLOT_MS 100           /* slot of the peak value */

static struct {
    uint32_t air_us, tx_us;      /* airtime since the last report: all frames, own frames */
    uint32_t slot_us, peak_us;   /* airtime in the running slot, highest slot since the last report */
    int64_t slot;
    uint32_t heard_us, heard_n;  /* received frames, for the mean airtime of a lost one */
    uint32_t wait_us, wait_max_us, wait_n;
    uint16_t drop_tx, drop_rx;
    int64_t tx_start_us;         /* 0 = nothing under way */
    uint32_t tx_air_us;
} s_nu;                          /* guarded by s_lock */

/** Airtime of a frame with len bytes of ESP-NOW data [us]. */
static uint32_t airtime_us(uint32_t len)
{
    const uint32_t kbps = CONFIG_ADUM_NODE_RATE_KBPS;
    uint32_t pre = kbps < 1000 ? AN_PREAMBLE_US * 1000 / kbps : AN_PREAMBLE_US;
    return pre + (len + AN_FRAME_OVERHEAD) * 8000 / kbps;
}

/** Add airtime to the interval and its 100 ms slot (s_lock held). */
static void add_air(uint32_t us, int64_t now_us)
{
    int64_t slot = now_us / (AN_SLOT_MS * 1000);
    if (slot != s_nu.slot) { s_nu.slot = slot; s_nu.slot_us = 0; }
    s_nu.slot_us += us;
    if (s_nu.slot_us > s_nu.peak_us) s_nu.peak_us = s_nu.slot_us;
    s_nu.air_us += us;
}

void adum_node_on_air_rx(uint16_t len)
{
    uint32_t us = airtime_us(len);
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    add_air(us, now);
    s_nu.heard_us += us; s_nu.heard_n++;
    portEXIT_CRITICAL(&s_lock);
}

void adum_node_on_tx(uint16_t len)
{
    uint32_t us = airtime_us(len);
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    s_nu.tx_start_us = now; s_nu.tx_air_us = us;
    portEXIT_CRITICAL(&s_lock);
}

void adum_node_on_tx_done(bool sent)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_lock);
    if (s_nu.tx_start_us && sent) {
        int64_t w = now - s_nu.tx_start_us - s_nu.tx_air_us;
        uint32_t wait = w > 0 ? (uint32_t)w : 0;
        s_nu.wait_us += wait; s_nu.wait_n++;
        if (wait > s_nu.wait_max_us) s_nu.wait_max_us = wait;
        s_nu.tx_us += s_nu.tx_air_us;
        add_air(s_nu.tx_air_us, now);
    }
    s_nu.tx_start_us = 0;
    portEXIT_CRITICAL(&s_lock);
}

void adum_node_on_drop(bool tx)
{
    portENTER_CRITICAL(&s_lock);
    if (tx) s_nu.drop_tx++; else s_nu.drop_rx++;
    portEXIT_CRITICAL(&s_lock);
}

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
        if (gap > 1 && gap <= AN_GAP_MAX) {
            p->lost += gap - 1;
            if (s_nu.heard_n) s_nu.air_us += (gap - 1) * (s_nu.heard_us / s_nu.heard_n);   /* it was on the air all the same */
        }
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

/** Send the NU line for the interval that just ended (ms long) and start a new one. */
static void send_usage(uint32_t ms)
{
    portENTER_CRITICAL(&s_lock);
    __typeof__(s_nu) n = s_nu;
    s_nu.air_us = s_nu.tx_us = s_nu.peak_us = s_nu.wait_us = s_nu.wait_max_us = s_nu.wait_n = 0;
    s_nu.heard_us = s_nu.heard_n = 0;
    s_nu.drop_tx = s_nu.drop_rx = 0;
    portEXIT_CRITICAL(&s_lock);
    char t[51];
    snprintf(t, sizeof(t), "NU u%.2f p%.1f t%.2f w%.1f/%.1f d%u/%u r%d", n.air_us / (ms * 10.0f), n.peak_us / (AN_SLOT_MS * 10.0f),
             n.tx_us / (ms * 10.0f), n.wait_n ? n.wait_us / 1000.0f / n.wait_n : 0.0f, n.wait_max_us / 1000.0f,
             n.drop_tx, n.drop_rx, CONFIG_ADUM_NODE_RATE_KBPS);
    send_line(t);
}

/** Report task: one block of LK lines and one NU line per interval. */
static void node_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    int64_t last_usage = esp_timer_get_time() / 1000;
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
        now = esp_timer_get_time() / 1000;
        if (now > last_usage) send_usage((uint32_t)(now - last_usage));
        last_usage = now;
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
void adum_node_on_air_rx(uint16_t len) { (void)len; }
/** Disabled build. */
void adum_node_on_tx(uint16_t len) { (void)len; }
/** Disabled build. */
void adum_node_on_tx_done(bool sent) { (void)sent; }
/** Disabled build. */
void adum_node_on_drop(bool tx) { (void)tx; }
/** Disabled build. */
void adum_node_on_rx(const uint8_t mac[6], int8_t rssi, uint32_t seq, const uint8_t *payload, uint8_t len)
{
    (void)mac; (void)rssi; (void)seq; (void)payload; (void)len;
}
#endif
