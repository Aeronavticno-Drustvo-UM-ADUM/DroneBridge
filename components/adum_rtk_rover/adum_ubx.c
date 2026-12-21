#include <string.h>
#include "adum_ubx.h"

#define MAX_LEN 1200   /* longer frames (e.g. NAV-SAT) are skipped by length, not kept */

void ubx_init(ubx_t *u) { memset(u, 0, sizeof(*u)); }

static uint32_t u4(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

static void decode(const uint8_t *p, ubx_pvt_t *o)
{
    o->itow_ms = u4(p + 0);
    o->fix_type = p[20];
    o->fix_ok = p[21] & 1;
    o->diff_soln = (p[21] >> 1) & 1;
    o->carr_soln = (p[21] >> 6) & 3;
    o->num_sv = p[23];
    o->lon_e7 = (int32_t)u4(p + 24);
    o->lat_e7 = (int32_t)u4(p + 28);
    o->hmsl_mm = (int32_t)u4(p + 36);
    o->h_acc_mm = u4(p + 40);
    o->v_acc_mm = u4(p + 44);
    o->gspeed_mms = (int32_t)u4(p + 60);
    o->pdop_e2 = p[76] | (p[77] << 8);
}

enum { S_SYNC1, S_SYNC2, S_CLS, S_ID, S_LEN1, S_LEN2, S_PL, S_CKA, S_CKB };

static void ck(ubx_t *u, uint8_t b) { u->ca += b; u->cb += u->ca; }

ubx_ev_t ubx_feed(ubx_t *u, uint8_t b, ubx_pvt_t *pvt)
{
    switch (u->st) {
    case S_SYNC1:
        if (b == 0xB5) u->st = S_SYNC2; else u->other_bytes++;
        break;
    case S_SYNC2:
        if (b == 0x62) { u->st = S_CLS; u->ca = u->cb = 0; }
        else if (b == 0xB5) u->other_bytes++;          /* previous B5 was noise; this one may start a frame */
        else { u->other_bytes += 2; u->st = S_SYNC1; }
        break;
    case S_CLS: u->cls = b; ck(u, b); u->st = S_ID; break;
    case S_ID: u->id = b; ck(u, b); u->st = S_LEN1; break;
    case S_LEN1: u->len = b; ck(u, b); u->st = S_LEN2; break;
    case S_LEN2:
        u->len |= (uint16_t)b << 8; ck(u, b); u->n = 0;
        if (u->len > MAX_LEN) { u->cks_fail++; u->st = S_SYNC1; }
        else u->st = u->len ? S_PL : S_CKA;
        break;
    case S_PL:
        ck(u, b);
        if (u->n < UBX_PVT_LEN) u->pl[u->n] = b;
        if (++u->n >= u->len) u->st = S_CKA;
        break;
    case S_CKA:
        if (b == u->ca) u->st = S_CKB; else { u->cks_fail++; u->st = S_SYNC1; }
        break;
    case S_CKB:
        u->st = S_SYNC1;
        if (b != u->cb) { u->cks_fail++; break; }
        u->frames++;
        if (u->cls == 0x01 && u->id == 0x07 && u->len == UBX_PVT_LEN) { decode(u->pl, pvt); return UBX_PVT; }
        return UBX_OTHER;
    }
    return UBX_NONE;
}
