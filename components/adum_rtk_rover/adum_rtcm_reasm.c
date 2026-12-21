/* GPS_RTCM_DATA reassembly (MAVLink spec: flags bit0 fragmented, bits1-2 fragment id, bits3-7 sequence id;
 * a frame ends with a fragment shorter than 180 B). See adum_rtcm_reasm.h. */
#include <string.h>
#include "adum_rtcm_reasm.h"

void rr_init(rr_t *r, uint32_t stale_ms)
{
    memset(r, 0, sizeof(*r));
    r->stale_ms = stale_ms;
}

uint32_t rr_crc24q(const uint8_t *p, uint16_t len)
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

bool rr_frame_ok(const uint8_t *f, uint16_t n, uint16_t *type)
{
    if (n < 6 || f[0] != 0xD3 || (f[1] & 0xFC)) return false;
    uint16_t plen = (uint16_t)(((f[1] & 3) << 8) | f[2]);
    if (n != plen + 6u) return false;
    uint32_t crc = ((uint32_t)f[n - 3] << 16) | ((uint32_t)f[n - 2] << 8) | f[n - 1];
    if (rr_crc24q(f, n - 3) != crc) return false;
    if (type) *type = plen >= 2 ? (uint16_t)((f[3] << 4) | (f[4] >> 4)) : 0;
    return true;
}

static void drop_pending(rr_t *r)
{
    if (r->active) r->incomplete++;
    r->active = false;
}

rr_ev_t rr_push(rr_t *r, uint8_t flags, uint8_t len, const uint8_t *data, uint32_t now_ms, uint16_t *n)
{
    if (len > RR_CHUNK) return RR_NONE;
    rr_tick(r, now_ms);
    if (!(flags & 1)) {                          /* single message = whole frame */
        drop_pending(r);
        if (len == 0) return RR_NONE;
        memcpy(r->buf, data, len);
        *n = len;
        return RR_FRAME;
    }
    uint8_t fid = (flags >> 1) & 3, sid = flags >> 3;
    if (fid == 0) {
        drop_pending(r);
        r->active = true; r->sid = sid; r->next = 0; r->n = 0; r->t0_ms = now_ms;
    } else if (!r->active || sid != r->sid) {    /* continuation without matching start */
        drop_pending(r);
        return RR_NONE;
    }
    if (fid != r->next) { drop_pending(r); return RR_NONE; }   /* missing / duplicate fragment */
    if (r->n + len > RR_MAX) { drop_pending(r); return RR_NONE; }
    memcpy(r->buf + r->n, data, len);
    r->n += len;
    if (len < RR_CHUNK || fid == 3) {            /* short fragment ends the frame; fragment 3 is the last possible (720 B frame) */
        r->active = false;
        *n = r->n;
        return RR_FRAME;
    }
    r->next++;
    return RR_NONE;
}

void rr_tick(rr_t *r, uint32_t now_ms)
{
    if (r->active && (uint32_t)(now_ms - r->t0_ms) > r->stale_ms) {
        r->stale++;
        r->active = false;
    }
}
