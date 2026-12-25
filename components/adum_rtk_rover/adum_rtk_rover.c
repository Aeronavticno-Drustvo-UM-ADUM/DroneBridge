/* ADUM RTK rover output (see adum_rtk_rover.h). The radio task only copies MAVLink frames into a queue;
 * this task parses them, reassembles the RTCM3 frames, checks CRC-24Q and writes them to UART0. */
#include "sdkconfig.h"
#ifdef CONFIG_ADUM_RTK_ROVER
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "common/common.h"   /* fastmavlink (components/fmav_c_lib_v2) */
#include "adum_rtk_rover.h"
#include "adum_rtcm_reasm.h"
#include "adum_ubx.h"
#if CONFIG_ADUM_RTK_ROVER_TELEM || defined(CONFIG_ADUM_GNSS_TUNNEL)
extern void db_send_to_all_radio_clients(uint8_t data[], uint16_t data_length);
extern QueueHandle_t db_espnow_send_queue;   /* radio TX queue (main/db_esp_now.c): checked so telemetry/tunnel never block */
#endif
#if CONFIG_ADUM_RTK_ROVER_TELEM
#include <stdio.h>
#include <stdlib.h>
extern uint8_t db_get_mav_sys_id(void);
extern uint8_t db_get_mav_comp_id(void);
#include "../../main/db_esp32_control.h"   /* db_esp_signal_quality_t */
extern db_esp_signal_quality_t db_esp_signal_quality;   /* main/globals.h; read-only here */
#endif
#ifdef CONFIG_ADUM_GNSS_TUNNEL
#include "adum_gnss_tunnel.h"
#endif

static const char *TAG = "rtk_rover";

#define RV_UART UART_NUM_0
#define RV_TX_BUF 2048
#define RV_RX_BUF 512
#define RV_Q_LEN 16
#define RV_FRAME_MAX 300          /* MAVLink 2 GPS_RTCM_DATA frame: 12 + 182 + 13 signature = 207 max */
#define RV_TYPES 16

typedef struct { uint16_t len; uint8_t buf[RV_FRAME_MAX]; } rv_item_t;

static QueueHandle_t s_q;
static volatile uint32_t s_q_full;                       /* hook: queue full, frame lost */
static struct { uint16_t type; uint32_t n; } s_types[RV_TYPES];   /* frames out per type since last stats */
static uint32_t s_bytes_out, s_crc_fail, s_uart_full, s_rx_bytes, s_frames, s_mav_err;
static uint32_t s_tot_frames, s_tot_crc, s_tot_uart_full, s_tot_inc, s_tot_stale;   /* cumulative this boot */
static rr_t s_rr;
static ubx_t s_ubx;
static ubx_pvt_t s_pvt;
static bool s_have_pvt;
static uint32_t s_pvt_ms;                                /* receive time of the latest PVT */
static uint32_t s_pvt_n;                                 /* PVT count since last telemetry */
static uint32_t s_rx_total;                              /* rover bytes since boot */
#define RV_TELEM_TYPES 8
static struct { uint16_t type; uint32_t last_ms; } s_age[RV_TELEM_TYPES];   /* per RTCM type: last frame written */
static uint32_t s_last_frame_ms, s_gap_max_ms;           /* gap between consecutive RTCM frames out */
static uint32_t s_tot_q_full, s_tx_skip, s_tx_skip_total;

/* TX probe: invalid-checksum NMEA command; any "$...Fail/FAIL/$OK" text line from the rover proves TX->rover RX works. */
static uint32_t s_probe_tx, s_probe_rep;
static char s_probe_last[21];
static char s_ln[80];
static uint8_t s_ln_n;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* ---------------------------------------------------------------- GNSS UART tunnel (PC <-> UM626N over SERIAL_CONTROL) */
#define RV_TUN_LOOP_MS 5         /* rover task wait while in passthrough [ms]: below the 20 ms reply flush */
#ifdef CONFIG_ADUM_GNSS_TUNNEL
#define RV_TUN_Q_LEN 16          /* queued tunnel requests (radio task -> rover task) */
#define RV_TUN_RADIO_FREE 2      /* min free ESP-NOW TX queue slots to send a reply (same rule as telemetry) */

static gt_t s_gt;

/** Tunnel chunk -> rover UART0. Called only from the rover task, between RTCM frames (single writer: RTCM frames and
 *  tunnel chunks never interleave). All or nothing, never blocks. */
static int tun_uart_write(const uint8_t *d, uint16_t n)
{
    size_t free_b = 0;
    if (uart_get_tx_buffer_free_size(RV_UART, &free_b) != ESP_OK || free_b < n) return 0;
    return uart_write_bytes(RV_UART, d, n);
}
/** Current UART0 baud [bd]. */
static uint32_t tun_get_baud(void) { uint32_t b = 0; uart_get_baudrate(RV_UART, &b); return b; }
/** Set UART0 baud [bd]. */
static void tun_set_baud(uint32_t b) { uart_set_baudrate(RV_UART, b); }
/** Reply frame -> radio (GND forwards it to the PC on its USB port). Dropped if the radio queue is nearly full. */
static bool tun_send(const uint8_t *f, uint16_t n)
{
    if (!db_espnow_send_queue || uxQueueSpacesAvailable(db_espnow_send_queue) < RV_TUN_RADIO_FREE) return false;
    db_send_to_all_radio_clients((uint8_t *)f, n);
    return true;
}
#define TUN_ACTIVE() gt_active(&s_gt)

bool adum_rtk_rover_on_serial_control(const uint8_t *frame, uint16_t len) { return gt_hook(&s_gt, frame, len, GT_SRC_RADIO); }
#else
#define TUN_ACTIVE() false
/** Tunnel disabled: never consumes a frame. */
bool adum_rtk_rover_on_serial_control(const uint8_t *frame, uint16_t len) { (void)frame; (void)len; return false; }
#endif

void adum_rtk_rover_on_gps_rtcm(const uint8_t *frame, uint16_t len)
{
    if (!s_q || len > RV_FRAME_MAX) return;
    rv_item_t it;
    it.len = len;
    memcpy(it.buf, frame, len);
    if (xQueueSend(s_q, &it, 0) != pdTRUE) { s_q_full++; s_tot_q_full++; }
}

static void count_type(uint16_t t)
{
    for (int i = 0; i < RV_TYPES; i++) {
        if (s_types[i].n && s_types[i].type == t) { s_types[i].n++; return; }
    }
    for (int i = 0; i < RV_TYPES; i++) {
        if (!s_types[i].n) { s_types[i].type = t; s_types[i].n = 1; return; }
    }
}

/** Write one reassembled frame: CRC check, UART TX space check, count. */
static void emit(const uint8_t *f, uint16_t n)
{
    uint16_t type;
    if (!rr_frame_ok(f, n, &type)) { s_crc_fail++; s_tot_crc++; return; }
    size_t free_b = 0;
    if (uart_get_tx_buffer_free_size(RV_UART, &free_b) != ESP_OK || free_b < n) { s_uart_full++; s_tot_uart_full++; return; }
    if (uart_write_bytes(RV_UART, f, n) != (int)n) { s_uart_full++; s_tot_uart_full++; return; }
    s_frames++; s_tot_frames++; s_bytes_out += n;
    count_type(type);
    uint32_t t = now_ms();
    if (s_last_frame_ms && t - s_last_frame_ms > s_gap_max_ms) s_gap_max_ms = t - s_last_frame_ms;
    s_last_frame_ms = t;
    for (int i = 0, free_i = -1; i < RV_TELEM_TYPES; i++) {
        if (s_age[i].last_ms && s_age[i].type == type) { s_age[i].last_ms = t; break; }
        if (!s_age[i].last_ms && free_i < 0) free_i = i;
        if (i == RV_TELEM_TYPES - 1 && free_i >= 0) { s_age[free_i].type = type; s_age[free_i].last_ms = t; }
    }
}

/** Scan rover output bytes for NMEA-style text lines; count probe replies ($Fail / $FAIL / $OK). */
static void line_feed(uint8_t b)
{
    if (b == '\n' || b == '\r') {
        if (s_ln_n > 1 && s_ln[0] == '$') {
            s_ln[s_ln_n] = 0;
            if (strstr(s_ln, "Fail") || strstr(s_ln, "FAIL") || strstr(s_ln, "$OK")) {
                s_probe_rep++;
                memset(s_probe_last, 0, sizeof(s_probe_last));
                memcpy(s_probe_last, s_ln, s_ln_n < sizeof(s_probe_last) - 1 ? s_ln_n : sizeof(s_probe_last) - 1);
                ESP_LOGI(TAG, "probe reply #%lu: %s", (unsigned long)s_probe_rep, s_ln);
            }
        }
        s_ln_n = 0;
    } else if (b < 0x20 || b > 0x7E || s_ln_n >= sizeof(s_ln) - 1 || (s_ln_n == 0 && b != '$')) {
        s_ln_n = 0;                                      /* binary / overlong / not a "$" line: resync */
    } else {
        s_ln[s_ln_n++] = (char)b;
    }
}

#if CONFIG_ADUM_RTK_ROVER_TX_PROBE
static void probe_send(void)
{
    static const char cmd[] = "$CFGNMEA*00\r\n";
    size_t free_b = 0;
    if (uart_get_tx_buffer_free_size(RV_UART, &free_b) != ESP_OK || free_b < sizeof(cmd) - 1) return;
    if (uart_write_bytes(RV_UART, cmd, sizeof(cmd) - 1) == (int)(sizeof(cmd) - 1)) {
        s_probe_tx++;
        ESP_LOGI(TAG, "probe sent #%lu (replies so far %lu)", (unsigned long)s_probe_tx, (unsigned long)s_probe_rep);
    }
}
#endif

/** Decode one queued MAVLink frame and feed GPS_RTCM_DATA to the reassembler. */
static void handle(const rv_item_t *it)
{
    static fmav_status_t st;
    static uint8_t fbuf[RV_FRAME_MAX];
    fmav_result_t res = {0};
    fmav_message_t msg;
    for (uint16_t i = 0; i < it->len; i++) {
        if (fmav_parse_and_check_to_frame_buf(&res, fbuf, &st, it->buf[i]) && res.res == FASTMAVLINK_PARSE_RESULT_OK &&
            res.msgid == FASTMAVLINK_MSG_ID_GPS_RTCM_DATA) {
            fmav_frame_buf_to_msg(&msg, &res, fbuf);
            fmav_gps_rtcm_data_t p;
            fmav_msg_gps_rtcm_data_decode(&p, &msg);
            uint16_t n = 0;
            if (rr_push(&s_rr, p.flags, p.len, p.data, now_ms(), &n) == RR_FRAME) emit(s_rr.buf, n);
            return;
        }
    }
    s_mav_err++;
}

#if CONFIG_ADUM_RTK_ROVER_TELEM
/* Robot telemetry as MAVLink STATUSTEXT lines (<= 50 chars, fixed prefixes RV/RP/RA/RL/RT) sent over the radio. */
static uint32_t s_tl_frames, s_tl_crc, s_tl_inc, s_tl_stale, s_tl_uart, s_tl_q;   /* snapshots of cumulative counters */

static void send_line(const char *txt)
{
    static uint8_t buf[FASTMAVLINK_MSG_STATUSTEXT_FRAME_LEN_MAX];
    static fmav_status_t st;
    if (!db_espnow_send_queue || uxQueueSpacesAvailable(db_espnow_send_queue) < 2) { s_tx_skip++; s_tx_skip_total++; return; }
    char t[51];
    snprintf(t, sizeof(t), "%s", txt);
    uint16_t n = fmav_msg_statustext_pack_to_frame_buf(buf, db_get_mav_sys_id(), db_get_mav_comp_id(), 6, t, 0, 0, &st);
    db_send_to_all_radio_clients(buf, n);
}

static int cmp_u16(const void *a, const void *b) { return (int)*(const uint16_t *)a - (int)*(const uint16_t *)b; }

static void telemetry(uint32_t now, uint32_t dt_ms)
{
    static const char *const fixn[] = {"NO", "DR", "2D", "3D", "GD", "TO"};
    static const char *const carn[] = {"NONE", "FLT", "FIX"};
    char l[64];
    if (!s_have_pvt) {
        snprintf(l, sizeof(l), "RV none rxB%lu", (unsigned long)s_rx_total);
        send_line(l);
    } else {
        const ubx_pvt_t *p = &s_pvt;
        snprintf(l, sizeof(l), "RV %s %s d%u sv%u h%.3f v%.3f p%.1f a%.1f %luHz", p->fix_type < 6 ? fixn[p->fix_type] : "??",
                 p->carr_soln < 3 ? carn[p->carr_soln] : "??", p->diff_soln, p->num_sv, p->h_acc_mm / 1000.0, p->v_acc_mm / 1000.0,
                 p->pdop_e2 / 100.0, (now - s_pvt_ms) / 1000.0 > 99.9 ? 99.9 : (now - s_pvt_ms) / 1000.0,
                 (unsigned long)((s_pvt_n * 1000ULL + dt_ms / 2) / (dt_ms ? dt_ms : 1)));
        send_line(l);
        if (p->fix_type >= 2) {
            snprintf(l, sizeof(l), "RP %.7f %.7f %.2f", p->lat_e7 / 1e7, p->lon_e7 / 1e7, p->hmsl_mm / 1000.0);
            send_line(l);
        }
    }
    s_pvt_n = 0;
    uint16_t ty[RV_TELEM_TYPES];
    int nt = 0;
    for (int i = 0; i < RV_TELEM_TYPES; i++) if (s_age[i].last_ms) ty[nt++] = s_age[i].type;
    qsort(ty, nt, sizeof(ty[0]), cmp_u16);
    char ra[64] = "RA";
    size_t o = 2;
    for (int k = 0; k < nt; k++) {
        uint32_t last = 0;
        for (int i = 0; i < RV_TELEM_TYPES; i++) if (s_age[i].last_ms && s_age[i].type == ty[k]) last = s_age[i].last_ms;
        double age = (now - last) / 1000.0;
        char tok[16];
        if (age > 99.9) snprintf(tok, sizeof(tok), " %u:>99", ty[k]); else snprintf(tok, sizeof(tok), " %u:%.1f", ty[k], age);
        if (o + strlen(tok) > 50) { send_line(ra); strcpy(ra, "RA"); o = 2; }
        strcpy(ra + o, tok); o += strlen(tok);
    }
    if (nt) send_line(ra);
    {
        const db_esp_signal_quality_t *q = &db_esp_signal_quality;
        snprintf(l, sizeof(l), "RL f%lu c%lu i%lu s%lu u%lu q%lu g%.1f ra%d rg%d l%u", (unsigned long)(s_tot_frames - s_tl_frames),
                 (unsigned long)(s_tot_crc - s_tl_crc), (unsigned long)(s_rr.incomplete - s_tl_inc),
                 (unsigned long)(s_rr.stale - s_tl_stale), (unsigned long)(s_tot_uart_full - s_tl_uart),
                 (unsigned long)(s_tot_q_full - s_tl_q), s_gap_max_ms / 1000.0, (int)q->air_rssi, (int)q->gnd_rssi,
                 (unsigned)q->gnd_rx_packets_lost);
        send_line(l);
    }
    snprintf(l, sizeof(l), "RT tx%lu rep%lu last:%s up%lu", (unsigned long)s_probe_tx, (unsigned long)s_probe_rep,
             s_probe_last[0] ? s_probe_last : "-", (unsigned long)(now / 1000));
    send_line(l);
    s_tl_frames = s_tot_frames; s_tl_crc = s_tot_crc; s_tl_inc = s_rr.incomplete; s_tl_stale = s_rr.stale;
    s_tl_uart = s_tot_uart_full; s_tl_q = s_tot_q_full; s_gap_max_ms = 0;
}
#endif

static void stats(uint32_t dt_ms)
{
    char tl[RV_TYPES * 12 + 4] = "";
    size_t o = 0;
    for (int i = 0; i < RV_TYPES; i++) {
        if (s_types[i].n) o += snprintf(tl + o, sizeof(tl) - o, " %u:%lu", s_types[i].type, (unsigned long)s_types[i].n);
    }
    if (!o) strcpy(tl, " none");
    uint32_t inc = s_rr.incomplete, stale = s_rr.stale;
    ESP_LOGI(TAG, "frames %lu [type:n%s] %lu B/s | crc_fail %lu incomplete %lu stale %lu uart_full %lu q_full %lu mav_err %lu | rover rx %lu B"
             " | tot frames %lu crc %lu inc %lu stale %lu uart_full %lu | ubx ok %lu cks_fail %lu other %lu tx_skip %lu",
             (unsigned long)s_frames, tl, (unsigned long)(s_bytes_out * 1000ULL / (dt_ms ? dt_ms : 1)),
             (unsigned long)s_crc_fail, (unsigned long)(inc - s_tot_inc), (unsigned long)(stale - s_tot_stale),
             (unsigned long)s_uart_full, (unsigned long)s_q_full, (unsigned long)s_mav_err, (unsigned long)s_rx_bytes,
             (unsigned long)s_tot_frames, (unsigned long)s_tot_crc, (unsigned long)inc, (unsigned long)stale,
             (unsigned long)s_tot_uart_full,
             (unsigned long)s_ubx.frames, (unsigned long)s_ubx.cks_fail, (unsigned long)s_ubx.other_bytes,
             (unsigned long)s_tx_skip_total);
    s_tot_inc = inc; s_tot_stale = stale;
    memset(s_types, 0, sizeof(s_types));
    s_bytes_out = s_crc_fail = s_uart_full = s_rx_bytes = s_frames = s_mav_err = 0;
    s_q_full = 0; s_tx_skip = 0;
}

static void rover_task(void *arg)
{
    (void)arg;
    uint32_t t_stats = now_ms();
    uint32_t t_tel = t_stats;
    uint32_t t_probe = t_stats, probe_wait = 5000;   /* first probe 5 s after start */
    rv_item_t it;
    uint8_t rxb[64];
    for (;;) {
        /* short wait while tunnelling so replies leave within the flush time */
        if (xQueueReceive(s_q, &it, pdMS_TO_TICKS(TUN_ACTIVE() ? RV_TUN_LOOP_MS : 50)) == pdTRUE) handle(&it);
#ifdef CONFIG_ADUM_GNSS_TUNNEL
        gt_poll(&s_gt);   /* PC -> rover writes happen here, between RTCM frames (same task = single UART writer) */
#endif
        int r;
        /* rover output: UBX parsed, rest counted; drain the RX ring (one 64 B read per loop would cap at ~1.3 kB/s) */
        while ((r = uart_read_bytes(RV_UART, rxb, sizeof(rxb), 0)) > 0) {
            s_rx_bytes += r; s_rx_total += r;
            for (int i = 0; i < r; i++) {
                ubx_pvt_t pv;
                line_feed(rxb[i]);
                if (ubx_feed(&s_ubx, rxb[i], &pv) == UBX_PVT) { s_pvt = pv; s_have_pvt = true; s_pvt_ms = now_ms(); s_pvt_n++; }
            }
#ifdef CONFIG_ADUM_GNSS_TUNNEL
            gt_feed(&s_gt, rxb, r);
#endif
            if (r < (int)sizeof(rxb)) break;
        }
        rr_tick(&s_rr, now_ms());
        uint32_t t = now_ms();
#if CONFIG_ADUM_RTK_ROVER_TX_PROBE
        /* paused in passthrough: the PC owns the rover command channel (and its $Fail reply would land in the tunnel) */
        if (!TUN_ACTIVE() && t - t_probe >= probe_wait) { probe_send(); t_probe = t; probe_wait = CONFIG_ADUM_RTK_ROVER_TX_PROBE_S * 1000u; }
#endif
#if CONFIG_ADUM_RTK_ROVER_TELEM
        if (t - t_tel >= CONFIG_ADUM_RTK_ROVER_TELEM_MS) { telemetry(t, t - t_tel); t_tel = t; }
#endif
        if (t - t_stats >= CONFIG_ADUM_RTK_ROVER_STATS_S * 1000u) { stats(t - t_stats); t_stats = t; }
    }
}

void adum_rtk_rover_start(void)
{
    ubx_init(&s_ubx);
    rr_init(&s_rr, CONFIG_ADUM_RTK_ROVER_STALE_MS);
#ifdef CONFIG_ADUM_GNSS_TUNNEL
    const gt_ops_t ops = {.uart_write = tun_uart_write, .uart_get_baud = tun_get_baud, .uart_set_baud = tun_set_baud,
                          .send_frame = tun_send};
    gt_init(&s_gt, "rover", CONFIG_ADUM_GNSS_TUNNEL_ROVER_COMPID, &ops, RV_TUN_Q_LEN);
#endif
    s_q = xQueueCreate(RV_Q_LEN, sizeof(rv_item_t));
    const uart_config_t cfg = {.baud_rate = CONFIG_ADUM_RTK_ROVER_BAUD, .data_bits = UART_DATA_8_BITS,
                               .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
                               .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(RV_UART, RV_RX_BUF, RV_TX_BUF, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RV_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(RV_UART, CONFIG_ADUM_RTK_ROVER_TX_PIN, CONFIG_ADUM_RTK_ROVER_RX_PIN, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART0 %d bd TX=GPIO%d RX=GPIO%d, stale %d ms", CONFIG_ADUM_RTK_ROVER_BAUD, CONFIG_ADUM_RTK_ROVER_TX_PIN,
             CONFIG_ADUM_RTK_ROVER_RX_PIN, CONFIG_ADUM_RTK_ROVER_STALE_MS);
    if (xTaskCreate(rover_task, "rtk_rover", 4096, NULL, 4, NULL) != pdPASS) ESP_LOGE(TAG, "task creation failed");
}

#else  /* !CONFIG_ADUM_RTK_ROVER */
#include "adum_rtk_rover.h"
void adum_rtk_rover_start(void) {}
void adum_rtk_rover_on_gps_rtcm(const uint8_t *frame, uint16_t len) { (void)frame; (void)len; }
bool adum_rtk_rover_on_serial_control(const uint8_t *frame, uint16_t len) { (void)frame; (void)len; return false; }
#endif
