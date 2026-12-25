/* ADUM GNSS UART tunnel over MAVLink SERIAL_CONTROL (msg 126), not part of upstream DroneBridge.
 *
 * Protocol (PC <-> node), all messages MAVLink 2 (target fields are extension fields):
 *   PC -> node: device = SERIAL_CONTROL_DEV_GPS1, target_component = tunnel compid of the node
 *               (CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID / _ROVER_COMPID), target_system = 0 or the node's sysid.
 *               flags EXCLUSIVE: enter / stay in passthrough; data[0..count) is written to the receiver UART.
 *               flags without EXCLUSIVE: data written, then passthrough ends (UART baud restored).
 *               baudrate != 0: set the receiver UART baud (ESP side) to this value.
 *               RESPOND with count 0: keep-alive; the node answers with an empty reply (link check).
 *   node -> PC: flags REPLY (| EXCLUSIVE while in passthrough), sender compid = tunnel compid, receiver bytes in
 *               data (<= 70 B), sent when 70 B are collected or CONFIG_ADUM_GNSS_TUNNEL_FLUSH_MS after the first byte.
 *               An empty reply is sent on enter, on exit and to a RESPOND keep-alive.
 *   Passthrough also ends after CONFIG_ADUM_GNSS_TUNNEL_IDLE_S without any request.
 *
 * Threading: gt_hook() may run in any task (it only copies the request into a queue). All other functions run in
 * the single task that owns the receiver UART, so that task stays the only writer to the UART (RTCM frames and
 * tunnel chunks never interleave mid-write).
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "sdkconfig.h"

#ifdef CONFIG_ADUM_GNSS_TUNNEL
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "common/common.h"   /* fastmavlink */

#define GT_DATA_MAX 70           /* SERIAL_CONTROL data field [bytes] */

/** Link a request came in on; the node sends the replies back on the same link (gt_t.src). */
typedef enum { GT_SRC_RADIO = 0, GT_SRC_USB } gt_src_t;

/** Node specific I/O, all called from the owner task. */
typedef struct {
    /** Write n bytes to the receiver UART; return bytes accepted (fewer = dropped, counted). */
    int (*uart_write)(const uint8_t *d, uint16_t n);
    /** Current receiver UART baud [bd]. */
    uint32_t (*uart_get_baud)(void);
    /** Set receiver UART baud [bd]. */
    void (*uart_set_baud)(uint32_t baud);
    /** Send one complete MAVLink frame towards the PC; return false if it was dropped (counted). */
    bool (*send_frame)(const uint8_t *frame, uint16_t len);
} gt_ops_t;

/** One request copied by the hook (owner task reads it from the queue). */
typedef struct {
    uint32_t baud;               /* requested receiver baud [bd], 0 = keep */
    uint8_t flags;               /* SERIAL_CONTROL_FLAG_* */
    uint8_t count;               /* valid bytes in data */
    uint8_t src;                 /* gt_src_t */
    uint8_t data[GT_DATA_MAX];
} gt_req_t;

typedef struct {
    /* set by gt_init */
    const char *name;            /* log tag suffix ("base" / "rover") */
    uint8_t compid;              /* tunnel component id (target_component to match, sender compid of replies) */
    gt_ops_t ops;
    QueueHandle_t q;
    /* owner task state */
    bool active;                 /* in passthrough */
    gt_src_t src;                /* link of the latest request */
    int64_t last_req_ms;         /* last request taken from the queue [ms since boot] */
    int64_t enter_ms;            /* start of the current passthrough [ms since boot] */
    uint32_t orig_baud;          /* receiver UART baud before entering [bd], restored on exit */
    uint8_t out[GT_DATA_MAX];    /* receiver bytes not yet sent */
    uint8_t out_n;
    int64_t out_t0_ms;           /* arrival of out[0] [ms since boot] */
    fmav_status_t tx_status;     /* MAVLink sequence of the replies */
    uint8_t tx_buf[FASTMAVLINK_MSG_SERIAL_CONTROL_FRAME_LEN_MAX];
    /* counters (cumulative since boot); req_q_full is written by the hook task */
    volatile uint32_t req_q_full;   /* requests lost: queue full */
    uint32_t reqs, bytes_to_rx, bytes_to_rx_drop, bytes_from_rx, replies, replies_drop, sessions, idle_exits;
} gt_t;

/** Initialise t (queue of queue_len requests). Returns false if the queue could not be created (tunnel then off). */
bool gt_init(gt_t *t, const char *name, uint8_t compid, const gt_ops_t *ops, unsigned queue_len);

/**
 * Hook for the MAVLink input path (any task, never blocks): frame = one complete, CRC-checked MAVLink frame.
 * Returns true if it is a SERIAL_CONTROL (MAVLink 2, device GPS1) addressed to this tunnel: the caller must then
 * not forward or process it further. Requests are queued for the owner task. src = link the frame came in on.
 */
bool gt_hook(gt_t *t, const uint8_t *frame, uint16_t len, gt_src_t src);

/**
 * Owner task: process queued requests (enter/exit, baud, writes to the receiver), the idle timeout and the reply
 * flush timer. Call at least every CONFIG_ADUM_GNSS_TUNNEL_FLUSH_MS / 2 while active. Returns t->active.
 */
bool gt_poll(gt_t *t);

/** Owner task: receiver output bytes; buffered and sent as replies while active, ignored otherwise. */
void gt_feed(gt_t *t, const uint8_t *d, int n);

/** true while in passthrough (owner task view). */
static inline bool gt_active(const gt_t *t) { return t->active; }

#endif /* CONFIG_ADUM_GNSS_TUNNEL */
