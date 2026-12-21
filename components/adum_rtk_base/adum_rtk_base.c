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

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#ifdef CONFIG_ADUM_RTK_BASE_LOG_VPRINTF
#include "driver/usb_serial_jtag.h"
#endif
#include "adum_rtk_base.h"
#include "rtk_base_cfg_gen.h"

static const char *TAG = "rtk_base";

#define RB_UART UART_NUM_1
#define RB_RX_RING 4096          /* UART driver RX ring [bytes] */
#define RB_TASK_STACK 5120       /* task stack [bytes]; free minimum is logged with the stats */
#define RB_FRAME_MAX 1200        /* largest frame the framer keeps (UBX/RTCM) [bytes] */
#define RB_NMEA_MAX 120          /* longest NMEA sentence accepted [bytes] */
#define RB_TX_PAYLOAD_MAX 480    /* VALSET payload limit per message [bytes] */
#define RB_MAX_KEYS_PER_MSG 64   /* u-blox limit for CFG-VALSET */
#define RB_REPLY_TIMEOUT_MS 3000
#define RB_SILENCE_MS 5000       /* no bytes / no NAV-PVT for this long -> receiver reset assumed */
#define RB_CNT_SLOTS 16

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
static uint32_t s_err_ubx, s_err_rtcm, s_err_nmea, s_err_len; /* checksum / length errors, cumulative */

/* ---------------------------------------------------------------- receiver state seen by the framer callback */

static struct {
    uint32_t ack_seq; bool ack_ok; uint8_t ack_cls, ack_id;   /* last ACK/NAK */
    uint32_t ver_seq; uint8_t ver[512]; uint16_t ver_len;     /* MON-VER payload */
    uint32_t valget_seq; uint8_t valget[32]; uint16_t valget_len;
    uint32_t svin_seq; uint8_t svin[40]; bool svin_ok;        /* NAV-SVIN payload */
    uint8_t pvt[92]; bool pvt_ok; int64_t pvt_ms;             /* last NAV-PVT */
    int64_t rx_ms;                                            /* last time bytes arrived */
} s_rx;

static uint8_t s_rxbuf[256];
static uint8_t s_txbuf[RB_TX_PAYLOAD_MAX + 8];

/** Return milliseconds since boot. */
static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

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

/** Handle a complete, checksum-verified UBX frame (buf = sync..checksum). */
static void on_ubx(const uint8_t *b, uint16_t n)
{
    uint8_t cls = b[2], id = b[3];
    uint16_t len = n - 8;
    const uint8_t *p = b + 6;
    cnt_inc(s_iv.ubx, ((uint32_t)cls << 8) | id);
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
                if (a == s_fr.buf[s_fr.n - 2] && c == s_fr.buf[s_fr.n - 1]) on_ubx(s_fr.buf, s_fr.n);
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
                    if (s_fr.n >= 5) cnt_inc(s_iv.rtcm, (s_fr.buf[3] << 4) | (s_fr.buf[4] >> 4));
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
                if (ok) cnt_inc(s_iv.nmea, ((uint32_t)s_fr.buf[3] << 16) | (s_fr.buf[4] << 8) | s_fr.buf[5]);
                else s_err_nmea++;
                s_fr.mode = FR_IDLE;
            }
            return;
        }
    }
}

/* ---------------------------------------------------------------- UART helpers */

/** Read bytes for up to timeout_ms (returns after the first chunk) and run them through the framer. */
static void pump(uint32_t timeout_ms)
{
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

/* ---------------------------------------------------------------- sequence steps */

/** Poll MON-VER every second until the receiver answers; log SW/HW/extension strings. */
static void step_mon_ver(void)
{
    for (int attempt = 1;; attempt++) {
        uint32_t seen = s_rx.ver_seq;
        ubx_send(0x0A, 0x04, NULL, 0);
        int64_t end = now_ms() + 1000;
        while (now_ms() < end && s_rx.ver_seq == seen) pump(20);
        if (s_rx.ver_seq != seen) break;
        ESP_LOGW(TAG, "no MON-VER reply (attempt %d): wiring/baud?", attempt);
    }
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
}

/** Write the signal plan alone; accept a late ACK via VALGET read-back; then wait 2 s. Return rejected count. */
static int step_plan(void)
{
#if RTK_HAS_PLAN
    int rej = write_keys(&RTK_PLAN_KEY, 1);
    if (rej) {
        int v = read_key_u8(RTK_PLAN_KEY.key_id);
        if (v == (int)RTK_PLAN_KEY.value) { ESP_LOGW(TAG, "signal plan: no ACK in time, read back OK (%d)", v); rej = 0; }
        else ESP_LOGE(TAG, "signal plan read back %d, wanted %lu", v, (unsigned long)RTK_PLAN_KEY.value);
    } else {
        ESP_LOGI(TAG, "signal plan %lu ACKed", (unsigned long)RTK_PLAN_KEY.value);
    }
    pump_for(2000);   /* a plan change restarts tracking */
    return rej;
#else
    return 0;
#endif
}

/** Extract NAV-SVIN fields from the stored payload. */
static void svin_fields(uint32_t *dur, uint32_t *acc, uint32_t *obs, uint8_t *valid, uint8_t *active)
{
    const uint8_t *p = s_rx.svin;
    memcpy(dur, p + 8, 4); memcpy(acc, p + 28, 4); memcpy(obs, p + 32, 4);
    *valid = p[36]; *active = p[37];
}

/** Write fixed ECEF mode (RAM) from the NAV-SVIN mean position. Return true if all keys were accepted. */
static bool write_fixed_from_svin(void)
{
    const uint8_t *p = s_rx.svin;
    int32_t mx, my, mz; uint32_t acc;
    memcpy(&mx, p + 12, 4); memcpy(&my, p + 16, 4); memcpy(&mz, p + 20, 4); memcpy(&acc, p + 28, 4);
    rtk_cfg_key_t k[] = {
        {RTK_KEY_TMODE_POS_TYPE_ID, RTK_KEY_TMODE_POS_TYPE_SZ, 0, "CFG_TMODE_POS_TYPE"},
        {RTK_KEY_TMODE_ECEF_X_ID, RTK_KEY_TMODE_ECEF_X_SZ, (uint32_t)mx, "CFG_TMODE_ECEF_X"},
        {RTK_KEY_TMODE_ECEF_X_HP_ID, RTK_KEY_TMODE_ECEF_X_HP_SZ, (uint32_t)(int32_t)(int8_t)p[24], "CFG_TMODE_ECEF_X_HP"},
        {RTK_KEY_TMODE_ECEF_Y_ID, RTK_KEY_TMODE_ECEF_Y_SZ, (uint32_t)my, "CFG_TMODE_ECEF_Y"},
        {RTK_KEY_TMODE_ECEF_Y_HP_ID, RTK_KEY_TMODE_ECEF_Y_HP_SZ, (uint32_t)(int32_t)(int8_t)p[25], "CFG_TMODE_ECEF_Y_HP"},
        {RTK_KEY_TMODE_ECEF_Z_ID, RTK_KEY_TMODE_ECEF_Z_SZ, (uint32_t)mz, "CFG_TMODE_ECEF_Z"},
        {RTK_KEY_TMODE_ECEF_Z_HP_ID, RTK_KEY_TMODE_ECEF_Z_HP_SZ, (uint32_t)(int32_t)(int8_t)p[26], "CFG_TMODE_ECEF_Z_HP"},
        {RTK_KEY_TMODE_FIXED_POS_ACC_ID, RTK_KEY_TMODE_FIXED_POS_ACC_SZ, acc, "CFG_TMODE_FIXED_POS_ACC"},
        {RTK_KEY_TMODE_MODE_ID, RTK_KEY_TMODE_MODE_SZ, 2, "CFG_TMODE_MODE"},
    };
    ESP_LOGI(TAG, "fixing base at ECEF cm X=%ld Y=%ld Z=%ld (+HP 0.1 mm %d/%d/%d)", (long)mx, (long)my, (long)mz,
             (int8_t)p[24], (int8_t)p[25], (int8_t)p[26]);
    return write_keys(k, sizeof(k) / sizeof(k[0])) == 0;
}

static void log_stats(uint32_t ms);

/** Survey-in as run_survey(): stop when valid, or active and dur >= max time (then fix at the mean). True on success. */
static bool step_survey(void)
{
    ESP_LOGI(TAG, "survey-in: until valid (<= %lu x0.1mm) or %lu s", (unsigned long)RTK_SVIN_ACC_LIMIT_01MM,
             (unsigned long)RTK_SVIN_MAX_TIME_S);
    /* TMODE_MODE=0 alone first (restarts a running survey), then min dur / acc limit / MODE=1 */
    if (write_keys(RTK_SVIN_START_KEYS, 1) || (pump_for(300), 0) ||
        write_keys(RTK_SVIN_START_KEYS + 1, RTK_SVIN_START_KEYS_N - 1)) {
        ESP_LOGE(TAG, "receiver rejected the survey-in settings");
        return false;
    }
    int64_t started = now_ms(), last_log = 0;
    for (;;) {
        uint32_t seen = s_rx.svin_seq;
        int64_t end = now_ms() + 3000;
        while (now_ms() < end && s_rx.svin_seq == seen) pump(20);
        if (s_rx.svin_seq == seen) {
            ESP_LOGE(TAG, "no NAV-SVIN message");
            log_stats((uint32_t)(now_ms() - started));
            return false;
        }
        uint32_t dur, acc, obs; uint8_t valid, active;
        svin_fields(&dur, &acc, &obs, &valid, &active);
        int64_t now = now_ms();
        if (now - last_log >= 5000) {
            ESP_LOGI(TAG, "NAV-SVIN dur=%lu s obs=%lu meanAcc=%lu.%04lu m active=%u valid=%u", (unsigned long)dur,
                     (unsigned long)obs, (unsigned long)(acc / 10000), (unsigned long)(acc % 10000), active, valid);
            last_log = now;
        }
        if (valid) {
            ESP_LOGI(TAG, "survey valid after %lu s: base is in fixed mode", (unsigned long)dur);
            return true;
        }
        if (active && dur >= RTK_SVIN_MAX_TIME_S) {
            ESP_LOGI(TAG, "survey time limit reached (%lu s)", (unsigned long)dur);
            return write_fixed_from_svin();
        }
        if (!active && (now - started) > (int64_t)RTK_SVIN_START_TIMEOUT_S * 1000) {
            ESP_LOGE(TAG, "survey did not start (no fix?)");
            return false;
        }
    }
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

/** Monitor the stream with periodic stats; return when the receiver seems reset (silence / no NAV-PVT for 5 s). */
static void run_monitor(void)
{
    int64_t t0 = now_ms(), last_stats = t0;
    s_rx.pvt_ms = t0; s_rx.rx_ms = t0;
    memset(&s_iv, 0, sizeof(s_iv));
    for (;;) {
        pump(100);
        int64_t now = now_ms();
        if (now - s_rx.rx_ms > RB_SILENCE_MS) { ESP_LOGW(TAG, "no bytes from the receiver for 5 s: restarting sequence"); return; }
        if (now - s_rx.pvt_ms > RB_SILENCE_MS) { ESP_LOGW(TAG, "bytes arrive but no NAV-PVT for 5 s (receiver reset?): restarting sequence"); return; }
        if (now - last_stats >= CONFIG_ADUM_RTK_BASE_STATS_S * 1000) {
            log_stats((uint32_t)(now - last_stats));
            last_stats = now;
        }
    }
}

/** Full sequence a..f; returns when a restart is needed. */
static void run_session(void)
{
    uart_flush_input(RB_UART);
    s_fr.mode = FR_IDLE;
    ESP_LOGI(TAG, "step a: MON-VER");
    step_mon_ver();
    ESP_LOGI(TAG, "step b: signal plan");
    int rejected = step_plan();
    ESP_LOGI(TAG, "step c: %d keys", RTK_BASE_KEYS_N);
    rejected += write_keys(RTK_BASE_KEYS, RTK_BASE_KEYS_N);
    if (rejected) {
        ESP_LOGE(TAG, "receiver rejected %d key(s): no survey-in, monitoring only", rejected);
    } else {
        ESP_LOGI(TAG, "plan + %d keys: all ACKed", RTK_BASE_KEYS_N);
        pump_for(2000);
        ESP_LOGI(TAG, "step d: survey-in");
        if (!step_survey()) {
            ESP_LOGE(TAG, "survey failed: retrying from step a");
            return;
        }
    }
    ESP_LOGI(TAG, "step e: monitoring, stats every %d s", CONFIG_ADUM_RTK_BASE_STATS_S);
    run_monitor();
}

#ifdef CONFIG_ADUM_RTK_BASE_LOG_VPRINTF
/** esp_log vprintf hook: write the log line straight to the USB-Serial/JTAG port. */
static int usb_vprintf(const char *fmt, va_list ap)
{
    static char line[256];
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    if (n > (int)sizeof(line) - 1) n = sizeof(line) - 1;
    if (n > 0) usb_serial_jtag_write_bytes(line, n, 0);
    return n;
}
#endif

/** Task body: set up UART1, then run the sequence forever. */
static void rtk_base_task(void *arg)
{
    (void)arg;
    const uart_config_t cfg = {.baud_rate = CONFIG_ADUM_RTK_BASE_BAUD, .data_bits = UART_DATA_8_BITS,
                               .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
                               .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(RB_UART, RB_RX_RING, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RB_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(RB_UART, CONFIG_ADUM_RTK_BASE_TX_PIN, CONFIG_ADUM_RTK_BASE_RX_PIN, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART1 %d bd, TX=GPIO%d RX=GPIO%d, %lu keys + plan", CONFIG_ADUM_RTK_BASE_BAUD,
             CONFIG_ADUM_RTK_BASE_TX_PIN, CONFIG_ADUM_RTK_BASE_RX_PIN, (unsigned long)RTK_BASE_KEYS_N);
    for (;;) {
        run_session();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void adum_rtk_base_start(void)
{
#ifdef CONFIG_ADUM_RTK_BASE_LOG_VPRINTF
    esp_log_set_vprintf(usb_vprintf);
#endif
    if (xTaskCreate(rtk_base_task, "rtk_base", RB_TASK_STACK, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "task creation failed");
    }
}

#else  /* !CONFIG_ADUM_RTK_BASE */
#include "adum_rtk_base.h"
/** Disabled build: nothing to start. */
void adum_rtk_base_start(void) {}
#endif
