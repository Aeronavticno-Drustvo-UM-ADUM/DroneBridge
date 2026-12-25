/*
 * ADUM RTK base task: see adum_rtk_base.h. Sequence ported from fixme/esp32/tools/base_setup.py:
 *   MON-VER poll -> signal plan (own VALSET) -> remaining keys -> survey-in -> fixed ECEF (RAM) -> monitor.
 * Key table: rtk_base_cfg_gen.h (generated from adum/nodes/rtk_base.toml by adum/tools/gen_rtk_base_cfg.py).
 */
#include "sdkconfig.h"

#ifdef CONFIG_ADUM_RTK_BASE

#ifndef CONFIG_DB_SERIAL_OPTION_JTAG
#error "CONFIG_ADUM_RTK_BASE uses UART1: it needs the USB-Serial/JTAG data port (CONFIG_DB_SERIAL_OPTION_JTAG, c3_usb/c3_base variant)"
#endif

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "nvs.h"
#ifdef CONFIG_ADUM_RTK_BASE_LOG_VPRINTF
#include "driver/usb_serial_jtag.h"
#endif
#include "adum_rtk_base.h"
#include "rtk_base_cfg_gen.h"
#ifdef CONFIG_ADUM_GNSS_TUNNEL
#include "driver/usb_serial_jtag.h"
#include "adum_gnss_tunnel.h"
#endif
#ifdef CONFIG_ADUM_RTK_BASE_ESPNOW
#include "common/common.h"   /* fastmavlink (components/fmav_c_lib_v2) */
/* DroneBridge main/ symbols (main/db_esp32_control.h, main/db_mavlink_msgs.h); declared here to avoid a main <-> component cycle */
extern void db_send_to_all_radio_clients(uint8_t data[], uint16_t data_length);
extern uint8_t db_get_mav_sys_id(void);
extern uint8_t db_get_mav_comp_id(void);
extern QueueHandle_t db_espnow_send_queue;   /* radio TX queue (main/db_esp_now.c): checked so log/tunnel never block */
#endif

static const char *TAG = "rtk_base";

#define RB_UART UART_NUM_1
#define RB_RX_RING 4096          /* UART driver RX ring [bytes] */
#define RB_TASK_STACK 5120       /* task stack [bytes]; free minimum is logged with the stats */
#define RB_RECHECK_IV 6          /* corrections still missing: read the receiver settings back every 6th interval */
#define RB_FRAME_MAX 1200        /* largest frame the framer keeps (UBX/RTCM) [bytes] */
#define RB_NMEA_MAX 120          /* longest NMEA sentence accepted [bytes] */
#define RB_TX_PAYLOAD_MAX 480    /* VALSET payload limit per message [bytes] */
#define RB_MAX_KEYS_PER_MSG 64   /* u-blox limit for CFG-VALSET */
#define RB_REPLY_TIMEOUT_MS 3000
#define RB_SILENCE_MS 5000       /* no bytes / no NAV-PVT for this long -> receiver reset assumed */
#define RB_CNT_SLOTS 16
#define RB_STATUS_MS 2000        /* BS status line interval [ms] */
#define RB_CMD_ID MAV_CMD_USER_1 /* COMMAND_INT command; param1 = RB_ACT_* (adum_rtk_base.h) */

/* ---------------------------------------------------------------- counters */

typedef struct { uint32_t id; uint32_t cnt; } rb_cnt_t;

typedef struct {
    rb_cnt_t rtcm[RB_CNT_SLOTS];   /* id = message type */
    rb_cnt_t ubx[RB_CNT_SLOTS];    /* id = class<<8 | id */
    rb_cnt_t nmea[RB_CNT_SLOTS];   /* id = 3 chars packed */
    uint32_t overflow;             /* frames not counted because a table was full */
    uint32_t bytes;
} rb_interval_t;

static rb_interval_t s_iv;                       /* counts since the last stats line */
static uint32_t s_ok_ubx, s_ok_nmea, s_ok_rtcm;   /* valid frames since the last baud-search reset */
static uint32_t s_err_ubx, s_err_rtcm, s_err_nmea, s_err_len; /* checksum / length errors, cumulative */

/* ---------------------------------------------------------------- receiver state seen by the framer callback */

static struct {
    uint32_t ack_seq; bool ack_ok; uint8_t ack_cls, ack_id;   /* last ACK/NAK */
    uint32_t ver_seq; uint8_t ver[512]; uint16_t ver_len;     /* MON-VER payload */
    uint32_t valget_seq; uint8_t valget[256]; uint16_t valget_len;
    uint32_t svin_seq; uint8_t svin[40]; bool svin_ok;        /* NAV-SVIN payload */
    uint8_t pvt[92]; bool pvt_ok; int64_t pvt_ms;             /* last NAV-PVT */
    int64_t rx_ms;                                            /* last time bytes arrived */
    uint32_t r1005_seq; int64_t r1005_xyz[3];                 /* last RTCM 1005 ECEF X/Y/Z [0.1 mm] */
} s_rx;

static bool s_ready;          /* BASE READY reached in this session */
static const rtk_profile_t *s_prof = &RTK_PROFILES[RTK_PROFILE_DEFAULT];       /* receiver config of the running session */
static const rtk_profile_t *s_prof_next = &RTK_PROFILES[RTK_PROFILE_DEFAULT];  /* selected; taken over at session start */
static const char *s_state = "START";   /* session state for the BS status line */
static bool s_restart;        /* remote command: end the running session and start a new one */
static bool s_survey_req;     /* survey even if a stored position exists; kept in NVS until a survey succeeded */
static bool s_force_reset;    /* next session must start with CFG-RST: fallback after a d/e failure, or restart command */
static uint8_t s_missing;     /* RB_MISS_*: correction types missing in 2 consecutive intervals; reported in the BS line */
static uint32_t s_auto_n;     /* set-ups started without a command since boot (reported, never silent) */
static char s_auto_why;       /* reason of the last one: s receiver silent, p no NAV-PVT, c settings lost, f set-up step failed */
#define RB_MISS_POS 1         /* 1005 */
#define RB_MISS_GPS 2         /* 107x */
#define RB_MISS_GAL 4         /* 109x */
#define RB_MISS_BDS 8         /* 112x */
#define RB_MISS_GLO 16        /* 108x, 1230 */
static uint32_t s_svin_max_s;       /* survey time limit [s] (set in rtk_base_task) */
static uint32_t s_svin_acc_01mm = RTK_SVIN_ACC_LIMIT_01MM;   /* survey accuracy limit [0.1 mm] */

static uint8_t s_rxbuf[256];
static uint8_t s_txbuf[RB_TX_PAYLOAD_MAX + 8];

/* Task clock: real time minus the time spent in GNSS tunnel passthrough. While the PC owns the receiver the
 * sequence is frozen inside pump(); subtracting the pause lets every running timeout (ACK wait, survey, silence
 * detection) continue where it stopped instead of failing at once after the tunnel ends. */
static int64_t s_pause_ms;

/** Return milliseconds since boot, minus the time spent in tunnel passthrough (task clock). */
static int64_t now_ms(void) { return esp_timer_get_time() / 1000 - s_pause_ms; }

static bool s_tun_hold;      /* PC owns the receiver (tunnel passthrough): receiver replies must not drive the sequence */

/** Count one frame with identifier id in a counter table; table full -> overflow counter. */
static void cnt_inc(rb_cnt_t *tab, uint32_t id)
{
    for (int i = 0; i < RB_CNT_SLOTS; i++) {
        if (tab[i].cnt == 0 && tab[i].id == 0) { tab[i].id = id; tab[i].cnt = 1; return; }
        if (tab[i].id == id) { tab[i].cnt++; return; }
    }
    s_iv.overflow++;
}

/* ---------------------------------------------------------------- stream framer: UBX, RTCM3, NMEA */

typedef enum { FR_IDLE, FR_UBX, FR_RTCM, FR_NMEA } fr_mode_t;
static struct { fr_mode_t mode; uint16_t n; uint16_t need; uint8_t buf[RB_FRAME_MAX]; } s_fr;

/** CRC-24Q (RTCM3, poly 0x1864CFB, init 0) over len bytes. */
static uint32_t crc24q(const uint8_t *p, uint16_t len)
{
    uint32_t crc = 0;
    while (len--) {
        crc ^= (uint32_t)(*p++) << 16;
        for (int i = 0; i < 8; i++) {
            crc <<= 1;
            if (crc & 0x1000000u) crc ^= 0x1864CFBu;
        }
    }
    return crc & 0xFFFFFFu;
}

/** Read len (<= 38) bits starting at bit position pos of p as a signed two's complement number. */
static int64_t get_bits_s(const uint8_t *p, uint32_t pos, uint32_t len)
{
    uint64_t v = 0;
    for (uint32_t i = 0; i < len; i++) v = (v << 1) | ((p[(pos + i) >> 3] >> (7 - ((pos + i) & 7))) & 1u);
    if (v & (1ull << (len - 1))) v |= ~0ull << len;
    return (int64_t)v;
}

/** Store ECEF X/Y/Z (DF025/026/027, 0.1 mm) of a CRC-verified RTCM 1005 frame (buf = D3..CRC, n bytes). */
static void on_rtcm1005(const uint8_t *b, uint16_t n)
{
    if (n < 3 + 19 + 3) return;
    const uint8_t *p = b + 3;   /* payload: type 12, station 12, 6+1+1+1+1 flags, X 38, 1+1, Y 38, 2, Z 38 bits */
    s_rx.r1005_xyz[0] = get_bits_s(p, 34, 38);
    s_rx.r1005_xyz[1] = get_bits_s(p, 74, 38);
    s_rx.r1005_xyz[2] = get_bits_s(p, 114, 38);
    s_rx.r1005_seq++;
}

/** Handle a complete, checksum-verified UBX frame (buf = sync..checksum). */
static void on_ubx(const uint8_t *b, uint16_t n)
{
    uint8_t cls = b[2], id = b[3];
    uint16_t len = n - 8;
    const uint8_t *p = b + 6;
    cnt_inc(s_iv.ubx, ((uint32_t)cls << 8) | id);
    /* In passthrough the PC's polls produce ACK/VALGET/MON-VER/SVIN replies: keep them away from the paused sequence
     * (only NAV-PVT, which the silence check watches, is still taken). */
    if (s_tun_hold && !(cls == 0x01 && id == 0x07)) return;
    if (cls == 0x05 && len >= 2) {
        s_rx.ack_ok = (id == 0x01); s_rx.ack_cls = p[0]; s_rx.ack_id = p[1]; s_rx.ack_seq++;
    } else if (cls == 0x0A && id == 0x04) {
        s_rx.ver_len = len < sizeof(s_rx.ver) ? len : sizeof(s_rx.ver);
        memcpy(s_rx.ver, p, s_rx.ver_len); s_rx.ver_seq++;
    } else if (cls == 0x06 && id == 0x8B) {
        s_rx.valget_len = len < sizeof(s_rx.valget) ? len : sizeof(s_rx.valget);
        memcpy(s_rx.valget, p, s_rx.valget_len); s_rx.valget_seq++;
    } else if (cls == 0x01 && id == 0x3B && len >= 40) {
        memcpy(s_rx.svin, p, 40); s_rx.svin_ok = true; s_rx.svin_seq++;
    } else if (cls == 0x01 && id == 0x07 && len >= 92) {
        memcpy(s_rx.pvt, p, 92); s_rx.pvt_ok = true; s_rx.pvt_ms = now_ms();
    }
}

/* ---------------------------------------------------------------- RTCM -> MAVLink GPS_RTCM_DATA -> ESP-NOW */

#ifdef CONFIG_ADUM_RTK_BASE_ESPNOW
#define RB_RTCM_CHUNK 180        /* GPS_RTCM_DATA data field [bytes] */
#define RB_RTCM_MAX (4 * RB_RTCM_CHUNK)

static struct { uint32_t frames, msgs, bytes, dropped; } s_fw;   /* forwarded since the last stats line */
static struct { uint32_t frames, msgs, dropped; } s_fw_tot;      /* cumulative this boot */
static uint8_t s_fw_seq_id;                                      /* MAVLink RTCM sequence id (5 bit), per RTCM frame */
static fmav_status_t s_fw_status;                                /* private MAVLink packet sequence */
static uint8_t s_fw_buf[FASTMAVLINK_MSG_GPS_RTCM_DATA_FRAME_LEN_MAX];

/** Send one GPS_RTCM_DATA message (flags, len, up to 180 data bytes) to the radio. */
static void fw_send(uint8_t flags, const uint8_t *data, uint8_t len)
{
    uint8_t d[RB_RTCM_CHUNK] = {0};
    memcpy(d, data, len);
    uint16_t n = fmav_msg_gps_rtcm_data_pack_to_frame_buf(s_fw_buf, db_get_mav_sys_id(), db_get_mav_comp_id(),
                                                          flags, len, d, &s_fw_status);
    db_send_to_all_radio_clients(s_fw_buf, n);
    s_fw.msgs++; s_fw_tot.msgs++; s_fw.bytes += n;
}

/** Forward one CRC-valid RTCM3 frame (unmodified) as 1..4 GPS_RTCM_DATA messages; frames > 720 B are dropped and counted. */
static void fw_rtcm(const uint8_t *f, uint16_t n)
{
    if (!s_ready) return;
    if (n > RB_RTCM_MAX) { s_fw.dropped++; s_fw_tot.dropped++; return; }
    s_fw.frames++; s_fw_tot.frames++;
    if (n <= RB_RTCM_CHUNK) { fw_send(0, f, (uint8_t)n); return; }
    uint8_t sid = s_fw_seq_id++ & 0x1F;
    uint8_t nfrag = (uint8_t)((n + RB_RTCM_CHUNK - 1) / RB_RTCM_CHUNK);
    if (n % RB_RTCM_CHUNK == 0 && nfrag < 4) nfrag++;   /* a full last fragment needs a terminating short (empty) one */
    for (uint8_t i = 0; i < nfrag; i++) {
        uint16_t off = (uint16_t)(i * RB_RTCM_CHUNK);
        uint8_t len = off >= n ? 0 : (uint8_t)((n - off) < RB_RTCM_CHUNK ? (n - off) : RB_RTCM_CHUNK);
        fw_send((uint8_t)(1 | (i << 1) | (sid << 3)), f + off, len);
    }
}
#else
/** Forwarding disabled. */
static void fw_rtcm(const uint8_t *f, uint16_t n) { (void)f; (void)n; }
#endif

/** Feed one received byte to the framer; verified frames go to the counters/handlers, bad ones to error counts. */
static void fr_push(uint8_t b)
{
    for (;;) {   /* loop only to reprocess a byte as a new frame start */
        switch (s_fr.mode) {
        case FR_IDLE:
            if (b == 0xB5) { s_fr.mode = FR_UBX; s_fr.n = 1; s_fr.buf[0] = b; }
            else if (b == 0xD3) { s_fr.mode = FR_RTCM; s_fr.n = 1; s_fr.buf[0] = b; }
            else if (b == '$') { s_fr.mode = FR_NMEA; s_fr.n = 1; s_fr.buf[0] = b; }
            return;
        case FR_UBX:
            if (s_fr.n == 1 && b != 0x62) { s_fr.mode = FR_IDLE; continue; }
            s_fr.buf[s_fr.n++] = b;
            if (s_fr.n == 6) {
                uint16_t len = s_fr.buf[4] | (s_fr.buf[5] << 8);
                s_fr.need = len + 8;
                if (s_fr.need > RB_FRAME_MAX) { s_err_len++; s_fr.mode = FR_IDLE; }
            } else if (s_fr.n > 6 && s_fr.n == s_fr.need) {
                uint8_t a = 0, c = 0;
                for (uint16_t i = 2; i < s_fr.n - 2; i++) { a += s_fr.buf[i]; c += a; }
                if (a == s_fr.buf[s_fr.n - 2] && c == s_fr.buf[s_fr.n - 1]) { s_ok_ubx++; on_ubx(s_fr.buf, s_fr.n); }
                else s_err_ubx++;
                s_fr.mode = FR_IDLE;
            }
            return;
        case FR_RTCM:
            s_fr.buf[s_fr.n++] = b;
            if (s_fr.n == 2 && (b & 0xFC)) { s_fr.mode = FR_IDLE; return; }   /* reserved bits must be 0: false sync */
            if (s_fr.n == 3) {
                s_fr.need = (((s_fr.buf[1] & 3) << 8) | s_fr.buf[2]) + 6;
                if (s_fr.need > RB_FRAME_MAX) { s_err_len++; s_fr.mode = FR_IDLE; }
            } else if (s_fr.n > 3 && s_fr.n == s_fr.need) {
                uint32_t crc = crc24q(s_fr.buf, s_fr.n - 3);
                uint32_t rx = ((uint32_t)s_fr.buf[s_fr.n - 3] << 16) | (s_fr.buf[s_fr.n - 2] << 8) | s_fr.buf[s_fr.n - 1];
                if (crc == rx) {
                    s_ok_rtcm++;
                    fw_rtcm(s_fr.buf, s_fr.n);
                    if (s_fr.n >= 5) {
                        uint32_t type = (s_fr.buf[3] << 4) | (s_fr.buf[4] >> 4);
                        cnt_inc(s_iv.rtcm, type);
                        if (type == 1005) on_rtcm1005(s_fr.buf, s_fr.n);
                    }
                } else s_err_rtcm++;
                s_fr.mode = FR_IDLE;
            }
            return;
        case FR_NMEA:
            if (b != '\r' && b != '\n' && (b < 0x20 || b > 0x7E)) { s_err_nmea++; s_fr.mode = FR_IDLE; continue; }
            if (s_fr.n >= RB_NMEA_MAX) { s_err_nmea++; s_fr.mode = FR_IDLE; return; }
            s_fr.buf[s_fr.n++] = b;
            if (b == '\n') {
                uint16_t n = s_fr.n;   /* "$....*hh\r\n" */
                bool ok = n >= 11 && s_fr.buf[n - 2] == '\r' && s_fr.buf[n - 5] == '*';
                if (ok) {
                    uint8_t x = 0;
                    for (uint16_t i = 1; i < n - 5; i++) x ^= s_fr.buf[i];
                    char hex[3] = {(char)s_fr.buf[n - 4], (char)s_fr.buf[n - 3], 0};
                    ok = (strtoul(hex, NULL, 16) == x);
                }
                if (ok) s_ok_nmea++;
                if (ok) cnt_inc(s_iv.nmea, ((uint32_t)s_fr.buf[3] << 16) | (s_fr.buf[4] << 8) | s_fr.buf[5]);
                else s_err_nmea++;
                s_fr.mode = FR_IDLE;
            }
            return;
        }
    }
}

/* ---------------------------------------------------------------- task log over the radio */

#ifdef CONFIG_ADUM_RTK_BASE_RADIO_LOG
#define RL_RING 3072             /* log text waiting for the radio [bytes]; one stats block is ~0.9 kB */
#define RL_CHUNK 50              /* STATUSTEXT text field [bytes] */
#define RL_QUEUE_FREE 4          /* min free ESP-NOW TX queue slots (of 6): the log yields to RTCM and tunnel */

static bool s_rl_on;             /* AIR mode */
static TaskHandle_t s_rl_task;   /* only this task's lines are sent: ring and state need no lock */
static char s_rl[RL_RING];
static uint16_t s_rl_head, s_rl_n;     /* oldest byte, fill level */
static uint16_t s_rl_id = 1;           /* STATUSTEXT id of the current line, never 0 */
static uint8_t s_rl_seq;               /* chunk_seq within the line */
static uint32_t s_rl_drop;             /* lines dropped: ring full */

/** Queue one log line (colour codes and control characters removed); dropped as a whole if it does not fit. */
static void rlog_put(const char *l)
{
    if (!s_rl_on || xTaskGetCurrentTaskHandle() != s_rl_task) return;
    if (strlen(l) + 1 > (size_t)(RL_RING - s_rl_n)) { s_rl_drop++; return; }
    bool esc = false;
    for (; *l; l++) {
        if (esc) { esc = *l != 'm'; continue; }
        if (*l == 0x1B) { esc = true; continue; }
        if (*l < 0x20 || *l > 0x7E) continue;
        s_rl[(s_rl_head + s_rl_n++) % RL_RING] = *l;
    }
    s_rl[(s_rl_head + s_rl_n++) % RL_RING] = '\n';
}

/** Send at most one STATUSTEXT chunk (sender compid = base tunnel id) if the radio queue has room. Never blocks.
 *  A line is a run of chunks with the same id; the first chunk shorter than 50 characters ends it. */
static void rlog_send(void)
{
    static uint8_t buf[FASTMAVLINK_MSG_STATUSTEXT_FRAME_LEN_MAX];
    static fmav_status_t st;
    if (!s_rl_on || !s_rl_n || !db_espnow_send_queue || uxQueueSpacesAvailable(db_espnow_send_queue) < RL_QUEUE_FREE) return;
    char t[RL_CHUNK + 1] = {0};
    bool end = false;
    for (int i = 0; i < RL_CHUNK && !end; ) {
        char c = s_rl[s_rl_head];
        s_rl_head = (s_rl_head + 1) % RL_RING; s_rl_n--;
        if (c == '\n') end = true; else t[i++] = c;
    }
    uint16_t n = fmav_msg_statustext_pack_to_frame_buf(buf, db_get_mav_sys_id(), CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID,
                                                       MAV_SEVERITY_INFO, t, s_rl_id, s_rl_seq, &st);
    db_send_to_all_radio_clients(buf, n);
    s_rl_seq++;
    if (end) { s_rl_seq = 0; if (++s_rl_id == 0) s_rl_id = 1; }
}
#else
/** Radio log disabled. */
static void rlog_put(const char *l) { (void)l; }
/** Radio log disabled. */
static void rlog_send(void) {}
#endif

/* ---------------------------------------------------------------- UART helpers */

static void tun_check(void);
static void cmd_poll(bool allow);
static void status_poll(void);

/** Read bytes for up to timeout_ms (returns after the first chunk) and run them through the framer.
 *  Every wait of the sequence goes through here, so this is also where a GNSS tunnel request takes over (tun_check). */
static void pump(uint32_t timeout_ms)
{
    tun_check();
    cmd_poll(true);
    status_poll();
    rlog_send();
    int n = uart_read_bytes(RB_UART, s_rxbuf, sizeof(s_rxbuf), pdMS_TO_TICKS(timeout_ms));
    if (n <= 0) return;
    s_rx.rx_ms = now_ms();
    s_iv.bytes += n;
    for (int i = 0; i < n; i++) fr_push(s_rxbuf[i]);
}

/** Keep reading (and framing) for ms milliseconds so the RX ring does not overflow during a pause. */
static void pump_for(uint32_t ms)
{
    int64_t end = now_ms() + ms;
    while (now_ms() < end) pump(20);
}

/** Send one UBX frame (sync, class, id, length, payload, Fletcher checksum). */
static void ubx_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
    s_txbuf[0] = 0xB5; s_txbuf[1] = 0x62; s_txbuf[2] = cls; s_txbuf[3] = id;
    s_txbuf[4] = len & 0xFF; s_txbuf[5] = len >> 8;
    if (len) memmove(s_txbuf + 6, payload, len);
    uint8_t a = 0, b = 0;
    for (uint16_t i = 2; i < 6 + len; i++) { a += s_txbuf[i]; b += a; }
    s_txbuf[6 + len] = a; s_txbuf[7 + len] = b;
    uart_write_bytes(RB_UART, s_txbuf, len + 8);
    uart_wait_tx_done(RB_UART, pdMS_TO_TICKS(500));
}

/** Wait for ACK/NAK of message (cls,id). Return true only for ACK; false for NAK or timeout (*nak tells which). */
static bool wait_ack(uint8_t cls, uint8_t id, uint32_t timeout_ms, bool *nak)
{
    int64_t end = now_ms() + timeout_ms;
    uint32_t seen = s_rx.ack_seq;
    *nak = false;
    while (now_ms() < end) {
        pump(20);
        if (s_rx.ack_seq != seen) {
            seen = s_rx.ack_seq;
            if (s_rx.ack_cls == cls && s_rx.ack_id == id) { *nak = !s_rx.ack_ok; return s_rx.ack_ok; }
        }
    }
    return false;
}

/* ---------------------------------------------------------------- GNSS UART tunnel (PC <-> X20P over SERIAL_CONTROL) */

#ifdef CONFIG_ADUM_GNSS_TUNNEL
#define RB_TUN_Q_LEN 16          /* queued tunnel requests (USB input task -> this task) */
#define RB_TUN_READ_MS 5         /* UART read wait in passthrough [ms]: well below the 20 ms reply flush */
#define RB_TUN_RADIO_FREE 2      /* min free ESP-NOW TX queue slots (of 6) to send a reply, same rule as the rover */
#define RB_TUN_RADIO_WAIT_MS 50  /* max wait for such slots per reply [ms]; the 4 kB UART ring covers it */
#define RB_TUN_USB_TIMEOUT_MS 20 /* max wait for space in the USB TX ring per reply [ms] */

static gt_t s_gt;

/** Tunnel -> receiver UART1 (called only from this task: single writer). */
static int tun_uart_write(const uint8_t *d, uint16_t n) { return uart_write_bytes(RB_UART, d, n); }
/** Current UART1 baud [bd]. */
static uint32_t tun_get_baud(void) { uint32_t b = 0; uart_get_baudrate(RB_UART, &b); return b; }
/** Set UART1 baud [bd]. */
static void tun_set_baud(uint32_t b) { uart_set_baudrate(RB_UART, b); }
/** Reply frame -> PC on the link the request came in on: own USB port, or radio (the GND node forwards it to its USB port).
 *  Radio: dropped if the ESP-NOW TX queue stays nearly full, so RTCM never waits for tunnel data. */
static bool tun_send(const uint8_t *f, uint16_t n)
{
#ifdef CONFIG_ADUM_RTK_BASE_ESPNOW
    if (s_gt.src == GT_SRC_RADIO) {
        if (!db_espnow_send_queue) return false;
        int64_t end = esp_timer_get_time() + RB_TUN_RADIO_WAIT_MS * 1000;
        while (uxQueueSpacesAvailable(db_espnow_send_queue) < RB_TUN_RADIO_FREE) {
            if (esp_timer_get_time() >= end) return false;
            vTaskDelay(1);
        }
        db_send_to_all_radio_clients((uint8_t *)f, n);
        return true;
    }
#endif
    return usb_serial_jtag_write_bytes(f, n, pdMS_TO_TICKS(RB_TUN_USB_TIMEOUT_MS)) == n;
}

/** Passthrough: the sequence is frozen here; receiver bytes keep going through the framer (RTCM forwarding to
 *  ESP-NOW continues if BASE READY) and to the PC; PC bytes go to the receiver. Returns when the tunnel ends. */
static void tun_hold(void)
{
    int64_t t0 = esp_timer_get_time() / 1000;
    s_tun_hold = true;
    ESP_LOGI(TAG, "GNSS tunnel: sequence paused, receiver owned by the PC (RTCM forwarding %s)", s_ready ? "on" : "off (not ready)");
    while (gt_poll(&s_gt)) {
        cmd_poll(false);
        status_poll();
        rlog_send();
        int n = uart_read_bytes(RB_UART, s_rxbuf, sizeof(s_rxbuf), pdMS_TO_TICKS(RB_TUN_READ_MS));
        if (n <= 0) continue;
        s_iv.bytes += n;
        for (int i = 0; i < n; i++) fr_push(s_rxbuf[i]);
        gt_feed(&s_gt, s_rxbuf, n);
    }
    s_tun_hold = false;
    int64_t paused = esp_timer_get_time() / 1000 - t0;
    s_pause_ms += paused;
    /* NAV-PVT / byte times stamped during the pause lie "in the future" of the shifted clock: pull them back. */
    int64_t now = now_ms();
    s_rx.rx_ms = now;
    if (s_rx.pvt_ms > now) s_rx.pvt_ms = now;
    ESP_LOGI(TAG, "GNSS tunnel: sequence resumed after %lld ms (receiver config may have changed: monitor/verify will catch it)",
             (long long)paused);
}

/** Take queued tunnel requests; enter passthrough when one asks for it. */
static void tun_check(void)
{
    if (!s_tun_hold && gt_poll(&s_gt)) tun_hold();
}

bool adum_rtk_base_on_serial_control(const uint8_t *frame, uint16_t len, bool from_radio)
{
    return gt_hook(&s_gt, frame, len, from_radio ? GT_SRC_RADIO : GT_SRC_USB);
}
#else
/** Tunnel disabled. */
static void tun_check(void) {}
bool adum_rtk_base_on_serial_control(const uint8_t *frame, uint16_t len, bool from_radio)
{
    (void)frame; (void)len; (void)from_radio;
    return false;
}
#endif

/** Wait ms without touching the receiver, but let a tunnel request take over (replaces a plain vTaskDelay). */
static void idle_wait_ms(uint32_t ms)
{
    int64_t end = now_ms() + ms;
    while (now_ms() < end && !s_restart) { tun_check(); cmd_poll(true); status_poll(); rlog_send(); vTaskDelay(pdMS_TO_TICKS(20)); }
}

/* ---------------------------------------------------------------- CFG-VALSET / VALGET */

/** Write n keys in one CFG-VALSET (layer RAM). On NAK/timeout split in halves recursively; return number of rejected keys. */
static int write_chunk(const rtk_cfg_key_t *k, size_t n)
{
    uint8_t pl[RB_TX_PAYLOAD_MAX];
    size_t p = 4;
    pl[0] = 0; pl[1] = 0x01; pl[2] = 0; pl[3] = 0;   /* version, layers = RAM, transaction none, reserved */
    for (size_t i = 0; i < n; i++) {
        for (int b = 0; b < 4; b++) pl[p++] = (k[i].key_id >> (8 * b)) & 0xFF;
        for (int b = 0; b < k[i].size_bytes; b++) pl[p++] = (k[i].value >> (8 * b)) & 0xFF;
    }
    ubx_send(0x06, 0x8A, pl, p);
    bool nak;
    if (wait_ack(0x06, 0x8A, RB_REPLY_TIMEOUT_MS, &nak)) return 0;
    if (n == 1) {
        ESP_LOGE(TAG, "key rejected (%s): %s 0x%08lx = %lu", nak ? "NAK" : "no ACK", k[0].name,
                 (unsigned long)k[0].key_id, (unsigned long)k[0].value);
        return 1;
    }
    size_t half = n / 2;
    ESP_LOGW(TAG, "VALSET of %u keys %s: splitting", (unsigned)n, nak ? "NAK" : "no ACK");
    return write_chunk(k, half) + write_chunk(k + half, n - half);
}

/** Write a key list in VALSET chunks (<= 64 keys, payload <= RB_TX_PAYLOAD_MAX). Return number of rejected keys. */
static int write_keys(const rtk_cfg_key_t *k, size_t n)
{
    int rejected = 0;
    size_t i = 0;
    while (i < n) {
        size_t cnt = 0, bytes = 4;
        while (i + cnt < n && cnt < RB_MAX_KEYS_PER_MSG && bytes + 4 + k[i + cnt].size_bytes <= RB_TX_PAYLOAD_MAX) {
            bytes += 4 + k[i + cnt].size_bytes; cnt++;
        }
        rejected += write_chunk(k + i, cnt);
        i += cnt;
    }
    return rejected;
}

/** Read back a 1-byte key from RAM (VALGET). Return the value, or -1 if no reply. */
static int read_key_u8(uint32_t key_id)
{
    uint8_t pl[8] = {0, 0, 0, 0, key_id & 0xFF, (key_id >> 8) & 0xFF, (key_id >> 16) & 0xFF, key_id >> 24};
    uint32_t seen = s_rx.valget_seq;
    ubx_send(0x06, 0x8B, pl, 8);
    int64_t end = now_ms() + RB_REPLY_TIMEOUT_MS;
    while (now_ms() < end) {
        pump(20);
        if (s_rx.valget_seq != seen) return s_rx.valget_len >= 9 ? s_rx.valget[8] : -1;
    }
    return -1;
}

/* ---------------------------------------------------------------- verification helpers */

#ifdef CONFIG_ADUM_RTK_BASE_TEST_SURVEY_MAX_S
#define RB_SVIN_MAX_S ((CONFIG_ADUM_RTK_BASE_TEST_SURVEY_MAX_S) > 0 ? (CONFIG_ADUM_RTK_BASE_TEST_SURVEY_MAX_S) : RTK_SVIN_MAX_TIME_S)
#else
#define RB_SVIN_MAX_S RTK_SVIN_MAX_TIME_S
#endif
#define RB_VALGET_CHUNK 24       /* keys per VALGET poll (reply must fit s_rx.valget) */
#define RB_PHASE_TIMEOUT_MS 5000 /* survey-start / 1005 verification windows */
#define RB_RESET_TIMEOUT_MS 10000

static char s_reason[112];       /* failure reason of the step that just failed */

/** Log "step X OK/FAIL (reason, ms)" for a step that started at t0_ms; return ok. */
static bool step_result(const char *step, bool ok, int64_t t0_ms)
{
    if (ok) ESP_LOGI(TAG, "step %s OK (%lld ms)", step, (long long)(now_ms() - t0_ms));
    else ESP_LOGE(TAG, "step %s FAIL (%s, %lld ms)", step, s_reason, (long long)(now_ms() - t0_ms));
    return ok;
}

/** Value size [bytes] encoded in a CFG key id (bits 28..30). */
static uint8_t key_size(uint32_t id)
{
    switch ((id >> 28) & 7) { case 1: case 2: return 1; case 3: return 2; case 4: return 4; default: return 8; }
}

/** Mask selecting the low size_bytes bytes of a value. */
static uint32_t size_mask(uint8_t size_bytes) { return size_bytes >= 4 ? 0xFFFFFFFFu : ((1u << (8 * size_bytes)) - 1u); }

/** VALGET (RAM) read-back of keys k[0..n) (n <= RB_VALGET_CHUNK) compared with their values. Return mismatch/missing count. */
static int verify_chunk(const rtk_cfg_key_t *k, size_t n)
{
    uint8_t pl[4 + 4 * RB_VALGET_CHUNK] = {0, 0, 0, 0};   /* version 0, layer RAM, position 0 */
    for (size_t i = 0; i < n; i++)
        for (int b = 0; b < 4; b++) pl[4 + 4 * i + b] = (k[i].key_id >> (8 * b)) & 0xFF;
    uint32_t seen = s_rx.valget_seq;
    ubx_send(0x06, 0x8B, pl, 4 + 4 * n);
    int64_t end = now_ms() + RB_REPLY_TIMEOUT_MS;
    while (now_ms() < end && s_rx.valget_seq == seen) pump(20);
    if (s_rx.valget_seq == seen) { ESP_LOGE(TAG, "VALGET: no reply for %u keys", (unsigned)n); return (int)n; }
    int bad = 0;
    for (size_t i = 0; i < n; i++) {
        bool found = false; uint32_t v = 0;
        for (uint16_t o = 4; o + 4 <= s_rx.valget_len;) {
            uint32_t id = s_rx.valget[o] | (s_rx.valget[o + 1] << 8) | (s_rx.valget[o + 2] << 16) | ((uint32_t)s_rx.valget[o + 3] << 24);
            uint8_t sz = key_size(id);
            if (o + 4 + sz > s_rx.valget_len) break;
            if (id == k[i].key_id) {
                found = true; v = 0;
                for (int b = 0; b < sz && b < 4; b++) v |= (uint32_t)s_rx.valget[o + 4 + b] << (8 * b);
            }
            o += 4 + sz;
        }
        uint32_t m = size_mask(k[i].size_bytes);
        if (!found) { ESP_LOGE(TAG, "VALGET: %s missing in reply", k[i].name); bad++; }
        else if ((v & m) != (k[i].value & m)) {
            ESP_LOGE(TAG, "VALGET mismatch %s: read %lu, wanted %lu", k[i].name, (unsigned long)(v & m), (unsigned long)(k[i].value & m));
            bad++;
        }
    }
    return bad;
}

/** Read back all keys k[0..n) in chunks and compare. Return number of mismatching or missing keys. */
static int verify_keys(const rtk_cfg_key_t *k, size_t n)
{
    int bad = 0;
    for (size_t i = 0; i < n; i += RB_VALGET_CHUNK) bad += verify_chunk(k + i, n - i < RB_VALGET_CHUNK ? n - i : RB_VALGET_CHUNK);
    return bad;
}

/** Value of table key with the given name, or def if absent. */
static uint32_t table_value(const char *name, uint32_t def)
{
    for (size_t i = 0; i < s_prof->n; i++) if (strcmp(s_prof->keys[i].name, name) == 0) return s_prof->keys[i].value;
    return def;
}

/* ---------------------------------------------------------------- sequence steps */

/* ---------------------------------------------------------------- auto-baud */

#define RB_BAUD_LISTEN_MS 1000   /* passive listening per baud [ms] */
#define RB_BAUD_POLL_MS 300      /* extra listening after the MON-VER poll [ms] */
#define RB_BAUD_HIT_FRAMES 2     /* valid frames needed for a hit */

/** Candidate bauds in search order: 115200 (target), 38400 (receiver default), then the sweep. */
static const uint32_t s_baud_list[] = {115200, 38400, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600};

/** Count of valid frames (any protocol) seen since the counters were cleared. */
static uint32_t valid_frames(void) { return s_ok_ubx + s_ok_nmea + s_ok_rtcm; }

/** Try one baud: set it, listen, poll MON-VER, listen again. Return true on a hit; *kind names the evidence. */
static bool baud_try(uint32_t bd, const char **kind)
{
    uart_set_baudrate(RB_UART, bd);
    uart_flush_input(RB_UART);
    s_fr.mode = FR_IDLE;
    s_ok_ubx = s_ok_nmea = s_ok_rtcm = 0;
    uint32_t ver0 = s_rx.ver_seq;
    int64_t end = now_ms() + RB_BAUD_LISTEN_MS;
    bool polled = false;
    for (;;) {
        pump(20);
        if (s_rx.ver_seq != ver0) { *kind = "mon-ver"; return true; }
        if (valid_frames() >= RB_BAUD_HIT_FRAMES) {
            *kind = (s_ok_ubx >= s_ok_nmea && s_ok_ubx >= s_ok_rtcm) ? "ubx" : (s_ok_nmea >= s_ok_rtcm ? "nmea" : "rtcm");
            return true;
        }
        if (now_ms() >= end) {
            if (polled) return false;
            polled = true;
            ubx_send(0x0A, 0x04, NULL, 0);
            end = now_ms() + RB_BAUD_POLL_MS;
        }
    }
}

/** Tell the receiver to use the target baud on UART2 (VALSET, RAM, no ACK expected), switch the ESP and confirm with MON-VER. */
static bool baud_switch(uint32_t from_bd)
{
    const uint32_t target = CONFIG_ADUM_RTK_BASE_BAUD;
    uint32_t id = RTK_KEY_UART2_BAUDRATE_ID;
    uint8_t pl[12] = {0x00, 0x01, 0, 0, id & 0xFF, (id >> 8) & 0xFF, (id >> 16) & 0xFF, id >> 24,
                      target & 0xFF, (target >> 8) & 0xFF, (target >> 16) & 0xFF, target >> 24};
    ubx_send(0x06, 0x8A, pl, sizeof(pl));
    uart_set_baudrate(RB_UART, target);
    vTaskDelay(pdMS_TO_TICKS(100));
    uart_flush_input(RB_UART);
    s_fr.mode = FR_IDLE;
    for (int i = 0; i < 3; i++) {
        uint32_t seen = s_rx.ver_seq;
        ubx_send(0x0A, 0x04, NULL, 0);
        int64_t end = now_ms() + 500;
        while (now_ms() < end && s_rx.ver_seq == seen) pump(20);
        if (s_rx.ver_seq != seen) { ESP_LOGI(TAG, "baud switched %lu -> %lu", (unsigned long)from_bd, (unsigned long)target); return true; }
    }
    ESP_LOGW(TAG, "baud switch %lu -> %lu not confirmed by MON-VER: searching again", (unsigned long)from_bd, (unsigned long)target);
    return false;
}

/** Search the receiver baud (list order, repeated until found) and bring the link to the target baud. Blocks until done. */
static void baud_search(void)
{
    int64_t t0 = now_ms();
    for (unsigned pass = 1;; pass++) {
        for (size_t i = 0; i < sizeof(s_baud_list) / sizeof(s_baud_list[0]); i++) {
            const char *kind = "";
            if (!baud_try(s_baud_list[i], &kind)) continue;
            uint32_t bd = s_baud_list[i];
            ESP_LOGI(TAG, "baud search: found %lu bd (hit: %s, %lld ms)", (unsigned long)bd, kind, (long long)(now_ms() - t0));
            if (bd == CONFIG_ADUM_RTK_BASE_BAUD || baud_switch(bd)) return;
        }
        ESP_LOGW(TAG, "baud search: pass %u found nothing (%lld ms), repeating", pass, (long long)(now_ms() - t0));
    }
}

/** Step a (second half): poll MON-VER (3 attempts, 1 s each); log SW/HW/extension strings. Return false if no reply. */
static bool step_mon_ver(void)
{
    bool got = false;
    for (int attempt = 1; attempt <= 3 && !got; attempt++) {
        uint32_t seen = s_rx.ver_seq;
        ubx_send(0x0A, 0x04, NULL, 0);
        int64_t end = now_ms() + 1000;
        while (now_ms() < end && s_rx.ver_seq == seen) pump(20);
        got = s_rx.ver_seq != seen;
        if (!got) ESP_LOGW(TAG, "no MON-VER reply (attempt %d): wiring/baud?", attempt);
    }
    if (!got) { snprintf(s_reason, sizeof(s_reason), "no MON-VER reply"); return false; }
    char sw[31] = {0}, hw[11] = {0};
    memcpy(sw, s_rx.ver, s_rx.ver_len >= 30 ? 30 : s_rx.ver_len);
    if (s_rx.ver_len >= 40) memcpy(hw, s_rx.ver + 30, 10);
    ESP_LOGI(TAG, "MON-VER SW: %s", sw);
    ESP_LOGI(TAG, "MON-VER HW: %s", hw);
    for (uint16_t o = 40; o + 30 <= s_rx.ver_len; o += 30) {
        char ext[31] = {0};
        memcpy(ext, s_rx.ver + o, 30);
        ESP_LOGI(TAG, "MON-VER ext: %s", ext);
    }
    return true;
}

/** Step b: UBX-CFG-RST hot start, controlled software reset (no ACK); wait for MON-VER again (500 ms polls, 10 s). */
static bool step_reset(void)
{
    static const uint8_t rst[4] = {0x00, 0x00, 0x01, 0x00};   /* navBbrMask 0 (hot), resetMode 1, reserved */
    int64_t t0 = now_ms();
    ubx_send(0x06, 0x04, rst, 4);
    pump_for(500);   /* receiver is going down */
    while (now_ms() - t0 < RB_RESET_TIMEOUT_MS) {
        uint32_t seen = s_rx.ver_seq;
        ubx_send(0x0A, 0x04, NULL, 0);
        int64_t end = now_ms() + 500;
        while (now_ms() < end && s_rx.ver_seq == seen) pump(20);
        if (s_rx.ver_seq != seen) {
            ESP_LOGI(TAG, "receiver reset took %lld ms", (long long)(now_ms() - t0));
            return true;
        }
    }
    snprintf(s_reason, sizeof(s_reason), "no MON-VER within %d ms after CFG-RST", RB_RESET_TIMEOUT_MS);
    return false;
}

/** Write the signal plan alone; accept a late ACK via VALGET read-back; then wait 2 s. Return rejected count. */
static int step_plan(void)
{
    int rej = write_keys(&s_prof->plan, 1);
    if (rej) {
        int v = read_key_u8(s_prof->plan.key_id);
        if (v == (int)s_prof->plan.value) { ESP_LOGW(TAG, "signal plan: no ACK in time, read back OK (%d)", v); rej = 0; }
        else ESP_LOGE(TAG, "signal plan read back %d, wanted %lu", v, (unsigned long)s_prof->plan.value);
    } else {
        ESP_LOGI(TAG, "signal plan %lu ACKed", (unsigned long)s_prof->plan.value);
    }
    pump_for(2000);   /* a plan change restarts tracking */
    return rej;
}

/** Step c: signal plan, then all keys. True if every key was accepted. */
static bool step_config(void)
{
    int rej = step_plan();
    rej += write_keys(s_prof->keys, s_prof->n);
    if (rej) snprintf(s_reason, sizeof(s_reason), "%d key(s) rejected", rej);
    else pump_for(500);
    return rej == 0;
}

/** Step d: VALGET read-back of the plan and all keys. True only if all equal the table. */
static bool step_verify_cfg(void)
{
    int bad = 0;
    bad += verify_keys(&s_prof->plan, 1);
    bad += verify_keys(s_prof->keys, s_prof->n);
    if (bad) snprintf(s_reason, sizeof(s_reason), "%d key(s) differ from the table", bad);
    return bad == 0;
}

/** Step b': read back plan + all keys; return true if every key equals the table (mismatches are logged). */
static bool step_verify_cfg_quiet(void)
{
    return step_verify_cfg();
}

/** Extract NAV-SVIN fields from the stored payload. */
static void svin_fields(uint32_t *dur, uint32_t *acc, uint32_t *obs, uint8_t *valid, uint8_t *active)
{
    const uint8_t *p = s_rx.svin;
    memcpy(dur, p + 8, 4); memcpy(acc, p + 28, 4); memcpy(obs, p + 32, 4);
    *valid = p[36]; *active = p[37];
}

static void log_stats(uint32_t ms);

/** Step e: start survey-in (MODE=0 alone, then min dur / acc limit / MODE=1) and verify NAV-SVIN active with a fresh duration. */
static bool step_survey_start(void)
{
    rtk_cfg_key_t k[RTK_SVIN_START_KEYS_N];
    memcpy(k, RTK_SVIN_START_KEYS, sizeof(k));
    for (int i = 0; i < RTK_SVIN_START_KEYS_N; i++) if (strcmp(k[i].name, "CFG_TMODE_SVIN_ACC_LIMIT") == 0) k[i].value = s_svin_acc_01mm;
    if (write_keys(k, 1) || (pump_for(1500), 0) || write_keys(k + 1, RTK_SVIN_START_KEYS_N - 1)) {
        snprintf(s_reason, sizeof(s_reason), "receiver rejected the survey-in settings");
        return false;
    }
    int64_t t_mode1 = now_ms();
    uint32_t seen = s_rx.svin_seq;
    bool stale = false;
    while (now_ms() - t_mode1 < RB_PHASE_TIMEOUT_MS) {
        pump(20);
        if (s_rx.svin_seq == seen) continue;
        seen = s_rx.svin_seq;
        uint32_t dur, acc, obs; uint8_t valid, active;
        svin_fields(&dur, &acc, &obs, &valid, &active);
        if (!active) continue;
        uint32_t since = (uint32_t)((now_ms() - t_mode1) / 1000);
        if (dur > since + 2) {   /* possibly a NAV-SVIN sent before the restart: keep looking until the window ends */
            snprintf(s_reason, sizeof(s_reason), "NAV-SVIN dur=%lu s but MODE=1 only %lu s ago (old survey kept)", (unsigned long)dur,
                     (unsigned long)since);
            stale = true;
            continue;
        }
        ESP_LOGI(TAG, "survey started: NAV-SVIN active dur=%lu s (%lu s after MODE=1)", (unsigned long)dur, (unsigned long)since);
        return true;
    }
    if (!stale) snprintf(s_reason, sizeof(s_reason), "no NAV-SVIN with active=1 within %d ms", RB_PHASE_TIMEOUT_MS);
    return false;
}

static int64_t s_fix_xyz[3];   /* written fixed position [0.1 mm] */
static uint32_t s_fix_acc;     /* written position accuracy [0.1 mm] */
static rtk_cfg_key_t s_fix_keys[9];

/** Write fixed ECEF mode (RAM): position m[] [cm] + hp[] [0.1 mm] + accuracy [0.1 mm]; also kept in s_fix_*. True if all keys were accepted. */
static bool write_fixed(const int32_t m[3], const int8_t hp[3], uint32_t acc)
{
    static const uint32_t ids[9] = {RTK_KEY_TMODE_POS_TYPE_ID, RTK_KEY_TMODE_ECEF_X_ID, RTK_KEY_TMODE_ECEF_X_HP_ID,
        RTK_KEY_TMODE_ECEF_Y_ID, RTK_KEY_TMODE_ECEF_Y_HP_ID, RTK_KEY_TMODE_ECEF_Z_ID, RTK_KEY_TMODE_ECEF_Z_HP_ID,
        RTK_KEY_TMODE_FIXED_POS_ACC_ID, RTK_KEY_TMODE_MODE_ID};
    static const uint8_t szs[9] = {RTK_KEY_TMODE_POS_TYPE_SZ, RTK_KEY_TMODE_ECEF_X_SZ, RTK_KEY_TMODE_ECEF_X_HP_SZ,
        RTK_KEY_TMODE_ECEF_Y_SZ, RTK_KEY_TMODE_ECEF_Y_HP_SZ, RTK_KEY_TMODE_ECEF_Z_SZ, RTK_KEY_TMODE_ECEF_Z_HP_SZ,
        RTK_KEY_TMODE_FIXED_POS_ACC_SZ, RTK_KEY_TMODE_MODE_SZ};
    static const char *names[9] = {"CFG_TMODE_POS_TYPE", "CFG_TMODE_ECEF_X", "CFG_TMODE_ECEF_X_HP", "CFG_TMODE_ECEF_Y",
        "CFG_TMODE_ECEF_Y_HP", "CFG_TMODE_ECEF_Z", "CFG_TMODE_ECEF_Z_HP", "CFG_TMODE_FIXED_POS_ACC", "CFG_TMODE_MODE"};
    const uint32_t vals[9] = {0, (uint32_t)m[0], (uint32_t)(int32_t)hp[0], (uint32_t)m[1], (uint32_t)(int32_t)hp[1],
        (uint32_t)m[2], (uint32_t)(int32_t)hp[2], acc, 2};
    for (int i = 0; i < 9; i++) s_fix_keys[i] = (rtk_cfg_key_t){ids[i], szs[i], vals[i], names[i]};
    for (int i = 0; i < 3; i++) s_fix_xyz[i] = (int64_t)m[i] * 100 + hp[i];
    s_fix_acc = acc;
    ESP_LOGI(TAG, "fixing base at ECEF cm X=%ld Y=%ld Z=%ld (+HP 0.1 mm %d/%d/%d)", (long)m[0], (long)m[1], (long)m[2],
             hp[0], hp[1], hp[2]);
    return write_keys(s_fix_keys, 9) == 0;
}

/** Write fixed ECEF mode (RAM) from the NAV-SVIN mean position. True if all keys were accepted. */
static bool write_fixed_from_svin(void)
{
    const uint8_t *p = s_rx.svin;
    int32_t m[3]; uint32_t acc;
    memcpy(&m[0], p + 12, 4); memcpy(&m[1], p + 16, 4); memcpy(&m[2], p + 20, 4); memcpy(&acc, p + 28, 4);
    const int8_t hp[3] = {(int8_t)p[24], (int8_t)p[25], (int8_t)p[26]};
    return write_fixed(m, hp, acc);
}

/* ---------------------------------------------------------------- stored base position (ESP NVS) */

#define RB_NVS_NS "adum_rtk"     /* NVS namespace of the stored base position */
#define RB_NVS_KEY "base_pos"    /* blob key */
#define RB_POS_MAGIC 0x52544B42u /* "RTKB" */
#define RB_POS_VERSION 1u

/** Stored base position blob: ECEF [cm] + high-precision part [0.1 mm] + accuracy [0.1 mm]. */
typedef struct {
    uint32_t magic;
    uint32_t version;
    int32_t xyz_cm[3];
    int32_t hp_01mm[3];
    uint32_t acc_01mm;
} rb_pos_t;

static int32_t s_surv_cm[3];    /* last survey result (set by step_survey_end) [cm] */
static int8_t s_surv_hp[3];     /* [0.1 mm] */

/** True if the blob has the right magic/version and plausible values (not all zero, HP within +-99, accuracy > 0). */
static bool pos_valid(const rb_pos_t *r)
{
    if (r->magic != RB_POS_MAGIC || r->version != RB_POS_VERSION) return false;
    if (r->acc_01mm == 0) return false;
    if (r->xyz_cm[0] == 0 && r->xyz_cm[1] == 0 && r->xyz_cm[2] == 0) return false;
    for (int i = 0; i < 3; i++) if (r->hp_01mm[i] < -99 || r->hp_01mm[i] > 99) return false;
    return true;
}

/** Erase the stored base position (namespace key). */
static void pos_erase(void)
{
    nvs_handle_t h;
    if (nvs_open(RB_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_erase_key(h, RB_NVS_KEY);
    nvs_commit(h);
    nvs_close(h);
}

/** Load the stored position. Return true if present and valid; corrupt data is logged and erased. */
static bool pos_load(rb_pos_t *r)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open(RB_NVS_NS, NVS_READONLY, &h);
    if (e != ESP_OK) return false;   /* namespace absent: no stored position */
    size_t len = sizeof(*r);
    e = nvs_get_blob(h, RB_NVS_KEY, r, &len);
    nvs_close(h);
    if (e == ESP_ERR_NVS_NOT_FOUND) return false;
    if (e != ESP_OK || len != sizeof(*r) || !pos_valid(r)) {
        ESP_LOGW(TAG, "stored base position invalid (err %d, len %u): erased, will survey", (int)e, (unsigned)len);
        pos_erase();
        return false;
    }
    return true;
}

/** Store the position in NVS (commit + read-back compare). Return true on success. */
static bool pos_store(const rb_pos_t *r)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open(RB_NVS_NS, NVS_READWRITE, &h);
    if (e == ESP_OK) { e = nvs_set_blob(h, RB_NVS_KEY, r, sizeof(*r)); if (e == ESP_OK) e = nvs_commit(h); nvs_close(h); }
    if (e != ESP_OK) { ESP_LOGE(TAG, "storing base position failed: err %d", (int)e); return false; }
    rb_pos_t back;
    if (!pos_load(&back) || memcmp(&back, r, sizeof(*r)) != 0) { ESP_LOGE(TAG, "stored base position read-back differs"); return false; }
    return true;
}

#define RB_NVS_PROFILE "profile"     /* u8: rtk_profile_t.id */
#define RB_NVS_SURVEY "survey_req"   /* u8: 1 = survey requested and not finished yet */

/** Store one u8 setting in the adum_rtk namespace. Return true on success. */
static bool setting_store(const char *key, uint8_t v)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open(RB_NVS_NS, NVS_READWRITE, &h);
    if (e == ESP_OK) { e = nvs_set_u8(h, key, v); if (e == ESP_OK) e = nvs_commit(h); nvs_close(h); }
    if (e != ESP_OK) ESP_LOGE(TAG, "storing %s failed: err %d", key, (int)e);
    return e == ESP_OK;
}

/** Profile with this id, or NULL. */
static const rtk_profile_t *profile_by_id(uint32_t id)
{
    for (int i = 0; i < RTK_PROFILES_N; i++) if (RTK_PROFILES[i].id == id) return &RTK_PROFILES[i];
    return NULL;
}

/** Load profile and pending survey request from NVS (absent: defaults). */
static void settings_load(void)
{
    nvs_handle_t h;
    if (nvs_open(RB_NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    uint8_t v = 0;
    if (nvs_get_u8(h, RB_NVS_PROFILE, &v) == ESP_OK) {
        const rtk_profile_t *p = profile_by_id(v);
        if (p) s_prof_next = p; else ESP_LOGW(TAG, "stored profile id %u unknown: using %s", v, s_prof_next->name);
    }
    v = 0;
    if (nvs_get_u8(h, RB_NVS_SURVEY, &v) == ESP_OK) s_survey_req = v != 0;
    nvs_close(h);
}

/* ---------------------------------------------------------------- remote commands (MAVLink COMMAND_INT) and status line */

typedef struct { fmav_command_int_t c; uint8_t sysid, compid; } rb_cmd_t;
static QueueHandle_t s_cmd_q;

bool adum_rtk_base_on_command(const uint8_t *frame, uint16_t len)
{
    if (!s_cmd_q || len < 12 || frame[0] != 0xFD || frame[7] != FASTMAVLINK_MSG_ID_COMMAND_INT || frame[8] || frame[9]) return false;
    rb_cmd_t m = {.sysid = frame[5], .compid = frame[6]};
    uint8_t n = frame[1];
    if ((uint16_t)10 + n + 2 > len) return false;
    memcpy(&m.c, frame + 10, n < sizeof(m.c) ? n : sizeof(m.c));   /* MAVLink 2 strips trailing zeros: rest stays 0 */
    if (m.c.command != RB_CMD_ID || m.c.target_component != CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID ||
        m.c.target_system != db_get_mav_sys_id()) return false;    /* the id must match: never act on a broadcast */
    xQueueSend(s_cmd_q, &m, 0);                                    /* full: no ACK, the PC repeats the command */
    return true;
}

/** Send one MAVLink frame to the PC: own USB port and, in AIR mode, the radio (dropped if the queue is nearly full). */
static void out_frame(uint8_t *f, uint16_t n)
{
    usb_serial_jtag_write_bytes(f, n, 0);
#ifdef CONFIG_ADUM_RTK_BASE_RADIO_LOG
    if (s_rl_on && db_espnow_send_queue && uxQueueSpacesAvailable(db_espnow_send_queue) >= RB_TUN_RADIO_FREE) db_send_to_all_radio_clients(f, n);
#endif
}

/** WGS84 geodetic [1e-7 deg, ellipsoidal height m] -> stored position record (ECEF). */
static rb_pos_t pos_from_llh(int32_t lat_e7, int32_t lon_e7, double h, double acc_m)
{
    const double a = 6378137.0, e2 = 6.69437999014e-3, d2r = M_PI / 180e7;
    double la = lat_e7 * d2r, lo = lon_e7 * d2r, n = a / sqrt(1 - e2 * sin(la) * sin(la));
    const double x[3] = {(n + h) * cos(la) * cos(lo), (n + h) * cos(la) * sin(lo), (n * (1 - e2) + h) * sin(la)};
    rb_pos_t r = {.magic = RB_POS_MAGIC, .version = RB_POS_VERSION, .acc_01mm = (uint32_t)(acc_m * 1e4)};
    for (int i = 0; i < 3; i++) {
        int64_t v = llround(x[i] * 1e4);
        r.xyz_cm[i] = (int32_t)(v / 100); r.hp_01mm[i] = (int32_t)(v % 100);
    }
    return r;
}

/** Execute one command. Return the MAV_RESULT for the acknowledge. */
static uint8_t cmd_exec(const fmav_command_int_t *c)
{
    rb_pos_t r;
    switch ((int)c->param1) {
        case RB_ACT_SURVEY:
            if (!(c->param2 >= 0 && c->param2 <= 86400) || !(c->param3 >= 0 && c->param3 <= 100)) return MAV_RESULT_DENIED;
            if (!setting_store(RB_NVS_SURVEY, 1)) return MAV_RESULT_FAILED;
            s_svin_max_s = c->param2 >= 1 ? (uint32_t)c->param2 : RB_SVIN_MAX_S;
            s_svin_acc_01mm = c->param3 > 0 ? (uint32_t)(c->param3 * 1e4f) : RTK_SVIN_ACC_LIMIT_01MM;
            s_survey_req = true;
            ESP_LOGI(TAG, "command: survey, max %lu s, accuracy limit %lu x0.1mm", (unsigned long)s_svin_max_s, (unsigned long)s_svin_acc_01mm);
            break;
        case RB_ACT_FIX_AT:
            if (c->x < -900000000 || c->x > 900000000 || c->y < -1800000000 || c->y > 1800000000 || (c->x == 0 && c->y == 0) ||
                !(c->z > -1000 && c->z < 10000) || !(c->param2 >= 0.0001f && c->param2 <= 100)) return MAV_RESULT_DENIED;
            r = pos_from_llh(c->x, c->y, c->z, c->param2);
            if (!pos_store(&r)) return MAV_RESULT_FAILED;
            /* fall through */
        case RB_ACT_FIX_STORED:
            if (!pos_load(&r)) return MAV_RESULT_DENIED;
            if (!setting_store(RB_NVS_SURVEY, 0)) return MAV_RESULT_FAILED;
            s_survey_req = false;
            ESP_LOGI(TAG, "command: fix at the stored position");
            break;
        case RB_ACT_PROFILE: {
            const rtk_profile_t *p = c->param2 >= 1 && c->param2 <= 255 ? profile_by_id((uint32_t)c->param2) : NULL;
            if (!p) return MAV_RESULT_DENIED;
            if (!setting_store(RB_NVS_PROFILE, p->id)) return MAV_RESULT_FAILED;
            s_prof_next = p;
            ESP_LOGI(TAG, "command: rover profile %s", p->name);
            break;
        }
        case RB_ACT_RESTART:
            s_force_reset = true;
            s_auto_n = 0;
            ESP_LOGI(TAG, "command: restart the GNSS receiver");
            break;
        default: return MAV_RESULT_UNSUPPORTED;
    }
    s_restart = true;
    return MAV_RESULT_ACCEPTED;
}

/** Take queued commands (base task). allow = false (GNSS tunnel active, PC owns the receiver): answered with "temporarily rejected". */
static void cmd_poll(bool allow)
{
    static uint8_t buf[FASTMAVLINK_MSG_COMMAND_ACK_FRAME_LEN_MAX];
    static fmav_status_t st;
    static rb_cmd_t m;
    if (!s_cmd_q || xQueueReceive(s_cmd_q, &m, 0) != pdTRUE) return;
    uint8_t res = allow ? cmd_exec(&m.c) : MAV_RESULT_TEMPORARILY_REJECTED;
    if (res != MAV_RESULT_ACCEPTED) ESP_LOGW(TAG, "command %d refused (MAV_RESULT %u)", (int)m.c.param1, res);
    uint16_t n = fmav_msg_command_ack_pack_to_frame_buf(buf, db_get_mav_sys_id(), CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID, m.c.command, res,
                                                        0, (int32_t)m.c.param1, m.sysid, m.compid, &st);
    out_frame(buf, n);
}

/** Every RB_STATUS_MS one STATUSTEXT "BS <state> <profile> a<accuracy m> sv<satellites> r<RTCM frames sent since the last line>",
 *  then only if there is something to report: " x<P|G|E|C|R..>" = missing corrections (position, GPS, Galileo, BeiDou, GLONASS),
 *  " n<count><reason>" = set-ups started without a command (s_auto_n, s_auto_why). */
static void status_poll(void)
{
    static uint8_t buf[FASTMAVLINK_MSG_STATUSTEXT_FRAME_LEN_MAX];
    static fmav_status_t st;
    static int64_t last;
    static uint32_t frames;
    int64_t now = esp_timer_get_time() / 1000;
    if (now - last < RB_STATUS_MS) return;
    last = now;
    uint32_t acc = s_fix_acc;
    if (strcmp(s_state, "SURVEY") == 0) memcpy(&acc, s_rx.svin + 28, 4);
    char t[51] = {0};
    snprintf(t, sizeof(t), "BS %s %s a%.2f sv%u r%lu", s_tun_hold ? "TUNNEL" : s_state, s_prof->name, acc / 1e4,
             s_rx.pvt_ok ? s_rx.pvt[23] : 0, (unsigned long)(s_fw_tot.frames - frames));
    size_t l = strlen(t);
    if (s_missing) {
        l += snprintf(t + l, sizeof(t) - l, " x");
        for (int i = 0; i < 5 && l + 1 < sizeof(t); i++) if (s_missing >> i & 1) t[l++] = "PGECR"[i];
    }
    if (s_auto_n && l < sizeof(t)) snprintf(t + l, sizeof(t) - l, " n%lu%c", (unsigned long)(s_auto_n > 999 ? 999 : s_auto_n), s_auto_why);
    frames = s_fw_tot.frames;
    out_frame(buf, fmav_msg_statustext_pack_to_frame_buf(buf, db_get_mav_sys_id(), CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID, MAV_SEVERITY_INFO,
                                                         t, 0, 0, &st));
}

/** True if the latest NAV-PVT reports a valid solution (gnssFixOK; in fixed base mode: time solution). Without one the
 *  receiver has no usable satellites and sends no RTCM. */
static bool sat_fix_ok(void) { return s_rx.pvt_ok && s_rx.pvt[20] != 0 && (s_rx.pvt[21] & 0x01); }

/** Wait until the receiver has a satellite solution (cold start, bad reception). It is alive and configured, so it is
 *  left alone: a reset would only restart its satellite search. No time limit. False: receiver silent or remote command. */
static bool wait_sat(void)
{
    if (sat_fix_ok()) return true;
    const char *prev = s_state;
    int64_t t0 = now_ms(), last_log = t0;
    s_state = "WAIT-SAT";
    s_rx.pvt_ms = t0;
    ESP_LOGW(TAG, "no satellite solution yet (numSV=%u): waiting, no receiver reset", s_rx.pvt_ok ? s_rx.pvt[23] : 0);
    while (!sat_fix_ok()) {
        pump(20);
        int64_t now = now_ms();
        if (s_restart) { snprintf(s_reason, sizeof(s_reason), "stopped by remote command"); return false; }
        if (now - s_rx.pvt_ms > RB_SILENCE_MS) { snprintf(s_reason, sizeof(s_reason), "no NAV-PVT for 5 s while waiting for satellites"); return false; }
        if (now - last_log >= 30000) {
            last_log = now;
            ESP_LOGI(TAG, "waiting for satellites: %lld s, numSV=%u", (long long)((now - t0) / 1000), s_rx.pvt[23]);
        }
    }
    ESP_LOGI(TAG, "satellite solution after %lld ms, numSV=%u", (long long)(now_ms() - t0), s_rx.pvt[23]);
    s_state = prev;
    return true;
}

/** Verify the fixed mode just written (s_fix_keys): VALGET read-back, NAV-SVIN active=0, RTCM 1005 equal to s_fix_xyz (+-1 x 0.1 mm). */
static bool verify_fixed(void)
{
    pump_for(300);
    int bad = verify_keys(s_fix_keys, 9);
    if (bad) { snprintf(s_reason, sizeof(s_reason), "%d fixed-mode key(s) differ on read-back", bad); return false; }
    uint32_t svin_seen = s_rx.svin_seq, r_seen = s_rx.r1005_seq;
    bool svin_off = false;
    int64_t t0 = now_ms();
    while (now_ms() - t0 < RB_PHASE_TIMEOUT_MS) {
        if (!sat_fix_ok()) {   /* the time limit counts only while the receiver could send 1005 */
            if (!wait_sat()) return false;
            t0 = now_ms();
        }
        pump(20);
        if (s_rx.svin_seq != svin_seen) {
            svin_seen = s_rx.svin_seq;
            uint32_t dur, acc, obs; uint8_t valid, active;
            svin_fields(&dur, &acc, &obs, &valid, &active);
            svin_off = !active;
        }
        if (s_rx.r1005_seq != r_seen) {
            r_seen = s_rx.r1005_seq;
            int64_t d0 = s_rx.r1005_xyz[0] - s_fix_xyz[0], d1 = s_rx.r1005_xyz[1] - s_fix_xyz[1], d2 = s_rx.r1005_xyz[2] - s_fix_xyz[2];
            if (d0 >= -1 && d0 <= 1 && d1 >= -1 && d1 <= 1 && d2 >= -1 && d2 <= 1) {
                if (!svin_off) { snprintf(s_reason, sizeof(s_reason), "NAV-SVIN still active=1 in fixed mode"); return false; }
                ESP_LOGI(TAG, "fixed base ECEF [0.1 mm] X=%lld Y=%lld Z=%lld, 1005 matches (diff %lld/%lld/%lld)",
                         (long long)s_fix_xyz[0], (long long)s_fix_xyz[1], (long long)s_fix_xyz[2], (long long)d0, (long long)d1, (long long)d2);
                return true;
            }
            ESP_LOGW(TAG, "1005 differs from written position: diff %lld/%lld/%lld x0.1mm", (long long)d0, (long long)d1, (long long)d2);
        }
    }
    snprintf(s_reason, sizeof(s_reason), "no matching RTCM 1005 within %d ms", RB_PHASE_TIMEOUT_MS);
    /* Diagnostics: receiver state while 1005 is missing (fix, satellites, RTCM types seen since the last stats line). */
    if (s_rx.pvt_ok) {
        uint32_t tacc; memcpy(&tacc, s_rx.pvt + 12, 4);
        ESP_LOGW(TAG, "diag: NAV-PVT age %lld ms fixType=%u flags=0x%02x numSV=%u valid=0x%02x tAcc=%lu ns",
                 (long long)(now_ms() - s_rx.pvt_ms), s_rx.pvt[20], s_rx.pvt[21], s_rx.pvt[23], s_rx.pvt[11], (unsigned long)tacc);
    } else {
        ESP_LOGW(TAG, "diag: no NAV-PVT received");
    }
    char types[160]; int n = 0;
    for (int i = 0; i < RB_CNT_SLOTS && s_iv.rtcm[i].cnt && n < (int)sizeof(types) - 16; i++)
        n += snprintf(types + n, sizeof(types) - n, " %lu=%lu", (unsigned long)s_iv.rtcm[i].id, (unsigned long)s_iv.rtcm[i].cnt);
    ESP_LOGW(TAG, "diag: RTCM types since last stats:%s", n ? types : " none");
    return false;
}

/** Step e/f (stored): fix the base at the position stored in NVS and verify the fixed mode. */
static bool step_fixed_stored(const rb_pos_t *r)
{
    ESP_LOGI(TAG, "using stored base position (accuracy %lu.%04lu m)", (unsigned long)(r->acc_01mm / 10000), (unsigned long)(r->acc_01mm % 10000));
    int8_t hp[3] = {(int8_t)r->hp_01mm[0], (int8_t)r->hp_01mm[1], (int8_t)r->hp_01mm[2]};
    if (!write_fixed(r->xyz_cm, hp, r->acc_01mm)) { snprintf(s_reason, sizeof(s_reason), "receiver rejected the stored fixed position"); return false; }
    return verify_fixed();
}

/** Store the last survey result (s_surv_*, s_fix_acc) in NVS and log it. */
static void store_surveyed(void)
{
    rb_pos_t r = {RB_POS_MAGIC, RB_POS_VERSION, {s_surv_cm[0], s_surv_cm[1], s_surv_cm[2]},
                  {s_surv_hp[0], s_surv_hp[1], s_surv_hp[2]}, s_fix_acc};
    if (!pos_store(&r)) return;
    ESP_LOGI(TAG, "base position stored (accuracy %lu.%04lu m)", (unsigned long)(s_fix_acc / 10000), (unsigned long)(s_fix_acc % 10000));
    s_survey_req = false;
    setting_store(RB_NVS_SURVEY, 0);
}

/** Step f: wait for survey end (valid, or active and dur >= max time), fix the base at the mean and verify the fixed mode. */
static bool step_survey_end(void)
{
    ESP_LOGI(TAG, "survey-in: until valid (<= %lu x0.1mm) or %lu s of observations", (unsigned long)s_svin_acc_01mm, (unsigned long)s_svin_max_s);
    const uint32_t epoch_ms = table_value("CFG_RATE_MEAS", 1000) * table_value("CFG_RATE_NAV", 1);
    int64_t started = now_ms(), last_log = 0;
    for (;;) {
        uint32_t seen = s_rx.svin_seq;
        int64_t end = now_ms() + 3000;
        while (now_ms() < end && s_rx.svin_seq == seen) pump(20);
        if (s_restart) { snprintf(s_reason, sizeof(s_reason), "stopped by remote command"); return false; }
        if (s_rx.svin_seq == seen) { snprintf(s_reason, sizeof(s_reason), "no NAV-SVIN message for 3 s"); return false; }
        uint32_t dur, acc, obs; uint8_t valid, active;
        svin_fields(&dur, &acc, &obs, &valid, &active);
        int64_t now = now_ms();
        if (now - last_log >= 5000) {
            ESP_LOGI(TAG, "NAV-SVIN dur=%lu s obs=%lu meanAcc=%lu.%04lu m active=%u valid=%u", (unsigned long)dur, (unsigned long)obs,
                     (unsigned long)(acc / 10000), (unsigned long)(acc % 10000), active, valid);
            last_log = now;
        }
        if (valid) { ESP_LOGI(TAG, "survey valid after %lu s", (unsigned long)dur); break; }
        /* time limit counts only epochs with a position observation (cold start: none for ~30 s, run 093345Z) */
        uint32_t obs_s = (uint32_t)(((uint64_t)obs * epoch_ms) / 1000u);
        if (active && obs_s >= s_svin_max_s) {
            ESP_LOGI(TAG, "survey time limit reached (%lu s with observations, %lu s total, %lu observations, meanAcc %lu.%04lu m)",
                     (unsigned long)obs_s, (unsigned long)dur, (unsigned long)obs, (unsigned long)(acc / 10000), (unsigned long)(acc % 10000));
            break;
        }
        if ((!active || obs == 0) && (now - started) > (int64_t)RTK_SVIN_START_TIMEOUT_S * 1000) {
            snprintf(s_reason, sizeof(s_reason), "survey inactive or no observations after %d s (no fix?)", RTK_SVIN_START_TIMEOUT_S); return false;
        }
    }
    /* always fix at the mean (also after "valid"): one deterministic end state, MODE=2 */
    {
        const uint8_t *p = s_rx.svin;
        memcpy(&s_surv_cm[0], p + 12, 4); memcpy(&s_surv_cm[1], p + 16, 4); memcpy(&s_surv_cm[2], p + 20, 4);
        for (int i = 0; i < 3; i++) s_surv_hp[i] = (int8_t)p[24 + i];
    }
    if (!write_fixed_from_svin()) { snprintf(s_reason, sizeof(s_reason), "receiver rejected the fixed position"); return false; }
    return verify_fixed();
}

/* ---------------------------------------------------------------- run state */

/** Format a 1e-7 degree value as "-12.3456789" into out. */
static void fmt_deg(char *out, size_t sz, int32_t e7)
{
    int64_t v = e7;
    snprintf(out, sz, "%s%ld.%07ld", v < 0 ? "-" : "", (long)((v < 0 ? -v : v) / 10000000), (long)((v < 0 ? -v : v) % 10000000));
}

/** Append "name=count " pairs of one counter table to line; names via fmt (0 = number, 1 = 3 chars, 2 = hex cls/id). */
static void append_table(char *line, size_t sz, const rb_cnt_t *tab, int fmt)
{
    size_t l = strlen(line);
    for (int i = 0; i < RB_CNT_SLOTS && tab[i].cnt && l + 24 < sz; i++) {
        if (fmt == 0) l += snprintf(line + l, sz - l, "%lu=%lu ", (unsigned long)tab[i].id, (unsigned long)tab[i].cnt);
        else if (fmt == 1) l += snprintf(line + l, sz - l, "%c%c%c=%lu ", (char)(tab[i].id >> 16), (char)(tab[i].id >> 8),
                                         (char)tab[i].id, (unsigned long)tab[i].cnt);
        else l += snprintf(line + l, sz - l, "%02lX-%02lX=%lu ", (unsigned long)(tab[i].id >> 8),
                           (unsigned long)(tab[i].id & 0xFF), (unsigned long)tab[i].cnt);
    }
}

/** Log one statistics block for the interval that just ended (ms long), then clear the interval counters. */
static void log_stats(uint32_t ms)
{
    static char line[200];
    line[0] = 0; append_table(line, sizeof(line), s_iv.rtcm, 0);
    ESP_LOGI(TAG, "stats %lu ms: RTCM %s", (unsigned long)ms, line);
    line[0] = 0; append_table(line, sizeof(line), s_iv.ubx, 2);
    ESP_LOGI(TAG, "stats UBX(cls-id) %s", line);
    line[0] = 0; append_table(line, sizeof(line), s_iv.nmea, 1);
    ESP_LOGI(TAG, "stats NMEA %s", line);
    ESP_LOGI(TAG, "stats %lu B/s, checksum errors ubx=%lu rtcm=%lu nmea=%lu (cumulative), len errors %lu, table overflow %lu, "
             "stack free min %u B", (unsigned long)(s_iv.bytes * 1000ull / ms), (unsigned long)s_err_ubx, (unsigned long)s_err_rtcm,
             (unsigned long)s_err_nmea, (unsigned long)s_err_len, (unsigned long)s_iv.overflow,
             (unsigned)uxTaskGetStackHighWaterMark(NULL));
#ifdef CONFIG_ADUM_RTK_BASE_ESPNOW
    ESP_LOGI(TAG, "espnow fwd: %lu RTCM frames, %lu MAVLink msgs, %lu B/s to radio, dropped %lu (>720 B) (total %lu frames, %lu msgs, %lu dropped)",
             (unsigned long)s_fw.frames, (unsigned long)s_fw.msgs, (unsigned long)(s_fw.bytes * 1000ull / ms), (unsigned long)s_fw.dropped,
             (unsigned long)s_fw_tot.frames, (unsigned long)s_fw_tot.msgs, (unsigned long)s_fw_tot.dropped);
#ifdef CONFIG_ADUM_RTK_BASE_RADIO_LOG
    if (s_rl_drop) ESP_LOGW(TAG, "radio log: %lu lines dropped (cumulative)", (unsigned long)s_rl_drop);
#endif
    memset(&s_fw, 0, sizeof(s_fw));
#endif
    if (s_rx.pvt_ok) {
        int32_t lon, lat; uint32_t hacc;
        memcpy(&lon, s_rx.pvt + 24, 4); memcpy(&lat, s_rx.pvt + 28, 4); memcpy(&hacc, s_rx.pvt + 40, 4);
        char slat[20], slon[20];
        fmt_deg(slat, sizeof(slat), lat); fmt_deg(slon, sizeof(slon), lon);
        ESP_LOGI(TAG, "NAV-PVT fixType=%u numSV=%u hAcc=%lu mm lat=%s lon=%s deg", s_rx.pvt[20], s_rx.pvt[23],
                 (unsigned long)hacc, slat, slon);
    } else {
        ESP_LOGW(TAG, "no NAV-PVT yet");
    }
    memset(&s_iv, 0, sizeof(s_iv));
}

/** RB_MISS_* bit of an RTCM message type. */
static uint8_t miss_bit(uint32_t type)
{
    if (type == 1005 || type == 1006) return RB_MISS_POS;
    if (type >= 1071 && type <= 1077) return RB_MISS_GPS;
    if (type >= 1091 && type <= 1097) return RB_MISS_GAL;
    if (type >= 1121 && type <= 1127) return RB_MISS_BDS;
    return RB_MISS_GLO;
}

/** Check the RTCM counts of the interval that just ended against the table (types with rate > 0). Return RB_MISS_* of the bad types. */
static uint8_t check_rtcm_interval(uint32_t ms)
{
    const uint32_t epoch_ms = table_value("CFG_RATE_MEAS", 1000) * table_value("CFG_RATE_NAV", 1);
    static const char pfx[] = "CFG_MSGOUT_RTCM_3X_TYPE";
    uint8_t bad = 0;
    for (size_t i = 0; i < s_prof->n; i++) {
        const rtk_cfg_key_t *k = &s_prof->keys[i];
        if (k->value == 0 || strncmp(k->name, pfx, sizeof(pfx) - 1) != 0) continue;
        uint32_t type = (uint32_t)atoi(k->name + sizeof(pfx) - 1), cnt = 0;
        for (int j = 0; j < RB_CNT_SLOTS; j++) if (s_iv.rtcm[j].cnt && s_iv.rtcm[j].id == type) cnt = s_iv.rtcm[j].cnt;
        /* expect >= 0.8 * interval / (epoch * divisor) */
        if ((uint64_t)cnt * 10u * epoch_ms * k->value < (uint64_t)8u * ms) {
            ESP_LOGW(TAG, "RTCM %lu: %lu frames in %lu ms (expected >= %lu)", (unsigned long)type, (unsigned long)cnt, (unsigned long)ms,
                     (unsigned long)((uint64_t)8u * ms / (10u * epoch_ms * k->value)));
            bad |= miss_bit(type);
        }
    }
    return bad;
}

/** Read back profile and fixed position while corrections keep flowing. True only if two read-backs in a row differ or stay
 *  unanswered (one lost reply is not enough to interrupt the corrections). */
static bool settings_lost(void)
{
    for (int i = 0; i < 2; i++) {
        if (step_verify_cfg_quiet() && verify_keys(s_fix_keys, 9) == 0) return false;
        if (s_restart) return false;
    }
    return true;
}

/** A new set-up starts without a command: count it for the BS line. */
static void auto_setup(char why)
{
    s_auto_n++;
    s_auto_why = why;
}

/** Monitor the stream with periodic stats and RTCM checks. Missing correction types (usually satellites that are not received)
 *  are only reported: a new set-up would interrupt the others and not bring them back. Returns, for a new set-up, only when
 *  the receiver is silent, was reset or lost its settings (auto_setup() reports it) or on a remote command. */
static void run_monitor(void)
{
    int64_t t0 = now_ms(), last_stats = t0;
    int bad_iv = 0;
    uint8_t bad_prev = 0;
    s_rx.pvt_ms = t0; s_rx.rx_ms = t0;
    memset(&s_iv, 0, sizeof(s_iv));
    for (;;) {
        pump(100);
        if (s_restart) { ESP_LOGI(TAG, "remote command: restarting sequence"); return; }
        int64_t now = now_ms();
        if (now - s_rx.rx_ms > RB_SILENCE_MS) { ESP_LOGW(TAG, "no bytes from the receiver for 5 s: restarting sequence"); auto_setup('s'); return; }
        if (now - s_rx.pvt_ms > RB_SILENCE_MS) { ESP_LOGW(TAG, "bytes arrive but no NAV-PVT for 5 s (receiver reset?): restarting sequence"); auto_setup('p'); return; }
        if (now - last_stats >= CONFIG_ADUM_RTK_BASE_STATS_S * 1000) {
            uint32_t ms = (uint32_t)(now - last_stats);
            uint8_t bad = check_rtcm_interval(ms);
            if (s_rx.pvt_ok && s_rx.pvt[20] != 5) ESP_LOGW(TAG, "NAV-PVT fixType=%u, expected 5 (time only) in fixed base mode", s_rx.pvt[20]);
            log_stats(ms);
            last_stats = now;
            bad_iv = bad ? bad_iv + 1 : 0;
            s_missing = bad & bad_prev;
            bad_prev = bad;
            if (bad_iv >= 2 && (bad_iv - 2) % RB_RECHECK_IV == 0) {
                if (settings_lost()) {
                    ESP_LOGE(TAG, "corrections missing and receiver settings lost: new set-up");
                    auto_setup('c');
                    return;
                }
                if (s_restart) continue;
                ESP_LOGW(TAG, "corrections missing (mask 0x%02x), receiver settings OK: reported, no restart", s_missing);
            }
        }
    }
}

static unsigned s_fails;      /* consecutive failed sessions */

static int64_t s_kick_ms;     /* TEST: time of the last receiver baud kick, 0 = none pending */

/** TEST ONLY: once per BASE READY (max 2) set the receiver UART2 baud to a wrong value; the ESP baud is not changed. */
static void test_kick(void)
{
#if defined(CONFIG_ADUM_RTK_BASE_TEST_KICK_BAUD) && CONFIG_ADUM_RTK_BASE_TEST_KICK_BAUD > 0
    static unsigned n_kick;
    const uint32_t list[2] = {CONFIG_ADUM_RTK_BASE_TEST_KICK_BAUD, CONFIG_ADUM_RTK_BASE_TEST_KICK_BAUD_2};
    if (n_kick >= 2 || list[n_kick] == 0) return;
    uint32_t bd = list[n_kick++], id = RTK_KEY_UART2_BAUDRATE_ID;
    uint8_t pl[12] = {0x00, 0x01, 0, 0, id & 0xFF, (id >> 8) & 0xFF, (id >> 16) & 0xFF, id >> 24,
                      bd & 0xFF, (bd >> 8) & 0xFF, (bd >> 16) & 0xFF, bd >> 24};
    ESP_LOGW(TAG, "TEST kick receiver to %lu bd", (unsigned long)bd);
    s_kick_ms = now_ms();
    ubx_send(0x06, 0x8A, pl, sizeof(pl));
#endif
}

/** Full session a..g; returns when a restart is needed (any failure goes back to step a). */
static void run_session(void)
{
    int64_t t_sess = now_ms(), t;
    s_ready = false;
    s_restart = false;
    s_missing = 0;
    s_prof = s_prof_next;
    s_state = "SEARCH";
    uart_flush_input(RB_UART);
    s_fr.mode = FR_IDLE;
    ESP_LOGI(TAG, "step a: baud search + MON-VER");
    t = now_ms(); baud_search();
    if (!step_result("a", step_mon_ver(), t)) return;
    s_state = "CONFIG";
    ESP_LOGI(TAG, "rover profile %s", s_prof->name);
    bool need_cfg = true;
    if (s_force_reset || s_fails >= 2) {
        ESP_LOGW(TAG, "path: receiver reset (%s)", s_force_reset ? "restart command, or d/e failed before" : "2nd failed session");
        s_force_reset = false;
        t = now_ms(); if (!step_result("b", step_reset(), t)) return;
        s_err_ubx = s_err_rtcm = s_err_nmea = s_err_len = 0;   /* count errors from the reset on */
    } else {
        t = now_ms();
        need_cfg = !step_verify_cfg_quiet();
        ESP_LOGI(TAG, "path: %s", need_cfg ? "config written" : "config already OK, no reset");
        step_result("b'", true, t);   /* b' = read-back of all keys, no reset */
    }
    if (need_cfg) {
        t = now_ms(); if (!step_result("c", step_config(), t)) { s_force_reset = true; return; }
        t = now_ms(); if (!step_result("d", step_verify_cfg(), t)) { s_force_reset = true; return; }
    }
    if (s_restart) return;
    rb_pos_t stored;
    if (!s_survey_req && pos_load(&stored)) {
        s_state = "FIXING";
        t = now_ms(); if (!step_result("f", step_fixed_stored(&stored), t)) return;   /* no survey */
    } else {
        s_state = "SURVEY";
        t = now_ms(); if (!step_result("e", step_survey_start(), t)) { s_force_reset = true; return; }
        t = now_ms(); if (!step_result("f", step_survey_end(), t)) return;
        store_surveyed();
    }
    s_ready = true;
    s_state = "READY";
    ESP_LOGI(TAG, "BASE READY ECEF [0.1 mm] X=%lld Y=%lld Z=%lld, accuracy %lu.%04lu m, %lld ms since session start, %lld ms since boot",
             (long long)s_fix_xyz[0], (long long)s_fix_xyz[1], (long long)s_fix_xyz[2], (unsigned long)(s_fix_acc / 10000),
             (unsigned long)(s_fix_acc % 10000), (long long)(now_ms() - t_sess), (long long)(esp_timer_get_time() / 1000));
    if (s_kick_ms) { ESP_LOGI(TAG, "TEST kick -> BASE READY %lld ms", (long long)(now_ms() - s_kick_ms)); s_kick_ms = 0; }
    test_kick();
    ESP_LOGI(TAG, "step g: monitoring, stats every %d s", CONFIG_ADUM_RTK_BASE_STATS_S);
    run_monitor();
}

#ifdef CONFIG_ADUM_RTK_BASE_LOG_VPRINTF
/** esp_log vprintf hook: write the log line straight to the USB-Serial/JTAG port and queue it for the radio. */
static int usb_vprintf(const char *fmt, va_list ap)
{
    static char line[256];
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    if (n > (int)sizeof(line) - 1) n = sizeof(line) - 1;
    if (n > 0) { usb_serial_jtag_write_bytes(line, n, 0); rlog_put(line); }
    return n;
}
#endif

/** Task body: set up UART1, then run the sequence forever. */
static void rtk_base_task(void *arg)
{
    (void)arg;
#ifdef CONFIG_ADUM_RTK_BASE_RADIO_LOG
    s_rl_task = xTaskGetCurrentTaskHandle();
#endif
    const uart_config_t cfg = {.baud_rate = CONFIG_ADUM_RTK_BASE_BAUD, .data_bits = UART_DATA_8_BITS,
                               .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
                               .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(RB_UART, RB_RX_RING, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RB_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(RB_UART, CONFIG_ADUM_RTK_BASE_TX_PIN, CONFIG_ADUM_RTK_BASE_RX_PIN, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
#if defined(CONFIG_ADUM_RTK_BASE_TEST_SURVEY_MAX_S) && CONFIG_ADUM_RTK_BASE_TEST_SURVEY_MAX_S > 0
    ESP_LOGW(TAG, "TEST survey max %d s", CONFIG_ADUM_RTK_BASE_TEST_SURVEY_MAX_S);
#endif
    ESP_LOGI(TAG, "UART1 %d bd, TX=GPIO%d RX=GPIO%d, %lu keys + plan", CONFIG_ADUM_RTK_BASE_BAUD,
             CONFIG_ADUM_RTK_BASE_TX_PIN, CONFIG_ADUM_RTK_BASE_RX_PIN, (unsigned long)s_prof->n);
    s_svin_max_s = RB_SVIN_MAX_S;
    settings_load();
    static const uint32_t backoff_s[] = {2, 5, 10, 30};   /* retry delays; last value stays */
    unsigned fails = 0;
    for (;;) {
        run_session();
        if (s_restart) { s_fails = 0; continue; }
        s_state = "WAIT";
        if (!s_ready) auto_setup('f');
        s_fails = s_ready ? 1 : s_fails + 1; fails = s_fails;
        uint32_t d = backoff_s[fails - 1 < 3 ? fails - 1 : 3];
        ESP_LOGW(TAG, "session ended, retry from step a in %lu s", (unsigned long)d);
        idle_wait_ms(d * 1000);
    }
}

void adum_rtk_base_start(bool radio_is_air)
{
#ifdef CONFIG_ADUM_RTK_BASE_RADIO_LOG
    s_rl_on = radio_is_air;
#else
    (void)radio_is_air;
#endif
#ifdef CONFIG_ADUM_RTK_BASE_LOG_VPRINTF
    esp_log_set_vprintf(usb_vprintf);
#endif
#ifdef CONFIG_ADUM_GNSS_TUNNEL
    const gt_ops_t ops = {.uart_write = tun_uart_write, .uart_get_baud = tun_get_baud, .uart_set_baud = tun_set_baud,
                          .send_frame = tun_send};
    gt_init(&s_gt, "base", CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID, &ops, RB_TUN_Q_LEN);
#endif
    s_cmd_q = xQueueCreate(4, sizeof(rb_cmd_t));
    if (xTaskCreate(rtk_base_task, "rtk_base", RB_TASK_STACK, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "task creation failed");
    }
}

#else  /* !CONFIG_ADUM_RTK_BASE */
#include "adum_rtk_base.h"
/** Disabled build: nothing to start. */
void adum_rtk_base_start(bool radio_is_air) { (void)radio_is_air; }
/** Disabled build: never consumes a frame. */
bool adum_rtk_base_on_command(const uint8_t *frame, uint16_t len) { (void)frame; (void)len; return false; }
/** Disabled build: no tunnel, never consumes a frame. */
bool adum_rtk_base_on_serial_control(const uint8_t *frame, uint16_t len, bool from_radio)
{
    (void)frame; (void)len; (void)from_radio;
    return false;
}
#endif
