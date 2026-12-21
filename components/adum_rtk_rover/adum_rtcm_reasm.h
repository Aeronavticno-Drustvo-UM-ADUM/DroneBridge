/* GPS_RTCM_DATA fragment reassembly + RTCM3 frame check. Pure C, no ESP-IDF dependency (host-testable). */
#pragma once
#include <stdint.h>
#include <stdbool.h>

#define RR_CHUNK 180                 /* GPS_RTCM_DATA data field [bytes] */
#define RR_MAX (4 * RR_CHUNK)        /* max reassembled frame [bytes] */

typedef struct {
    bool active;                     /* a fragmented frame is being collected */
    uint8_t sid;                     /* sequence id (5 bit) of that frame */
    uint8_t next;                    /* expected fragment id */
    uint16_t n;                      /* bytes collected */
    uint32_t t0_ms;                  /* arrival of its first fragment */
    uint32_t stale_ms;               /* timeout [ms] from first fragment to completion */
    uint8_t buf[RR_MAX];
    uint32_t incomplete;             /* reassemblies dropped: missing fragment / seq change / overflow */
    uint32_t stale;                  /* reassemblies dropped: older than stale_ms */
} rr_t;

typedef enum { RR_NONE = 0, RR_FRAME } rr_ev_t;

void rr_init(rr_t *r, uint32_t stale_ms);
/** Feed one GPS_RTCM_DATA message. RR_FRAME: r->buf[0..*n) holds one complete (unchecked) frame candidate. */
rr_ev_t rr_push(rr_t *r, uint8_t flags, uint8_t len, const uint8_t *data, uint32_t now_ms, uint16_t *n);
/** Drop a pending reassembly older than stale_ms (call periodically). */
void rr_tick(rr_t *r, uint32_t now_ms);
/** CRC-24Q (poly 0x1864CFB, init 0). */
uint32_t rr_crc24q(const uint8_t *p, uint16_t len);
/** true if f[0..n) is exactly one RTCM3 frame with valid length field and CRC; *type = 12-bit message number. */
bool rr_frame_ok(const uint8_t *f, uint16_t n, uint16_t *type);
