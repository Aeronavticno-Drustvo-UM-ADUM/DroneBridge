/* Minimal UBX stream parser: frames (sync B5 62, Fletcher-8) and UBX-NAV-PVT decode. Pure C, host-testable. */
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define UBX_PVT_LEN 92

typedef struct {
    uint32_t itow_ms;
    uint8_t fix_type;       /* 0 none, 1 DR, 2 2D, 3 3D, 4 GNSS+DR, 5 time only */
    bool fix_ok;            /* flags bit0 gnssFixOK */
    uint8_t diff_soln;      /* flags bit1 diffSoln */
    uint8_t carr_soln;      /* flags bits 6-7: 0 none, 1 float, 2 fixed */
    uint8_t num_sv;
    int32_t lon_e7, lat_e7; /* 1e-7 deg */
    int32_t hmsl_mm;
    uint32_t h_acc_mm, v_acc_mm;
    int32_t gspeed_mms;
    uint16_t pdop_e2;       /* 0.01 */
} ubx_pvt_t;

typedef struct {
    uint8_t st, cls, id, ca, cb;
    uint16_t len, n;
    uint8_t pl[UBX_PVT_LEN];
    uint32_t cks_fail;      /* frames dropped: checksum or implausible length */
    uint32_t other_bytes;   /* bytes outside UBX frames (NMEA, noise) */
    uint32_t frames;        /* valid UBX frames */
} ubx_t;

typedef enum { UBX_NONE = 0, UBX_PVT, UBX_OTHER } ubx_ev_t;

void ubx_init(ubx_t *u);
/** Feed one byte. UBX_PVT: *pvt filled from a checksum-valid NAV-PVT; UBX_OTHER: another valid frame. */
ubx_ev_t ubx_feed(ubx_t *u, uint8_t b, ubx_pvt_t *pvt);
