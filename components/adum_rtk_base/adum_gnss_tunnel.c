/* ADUM GNSS UART tunnel over MAVLink SERIAL_CONTROL: see adum_gnss_tunnel.h. */
#include "sdkconfig.h"
#ifdef CONFIG_ADUM_GNSS_TUNNEL
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "adum_gnss_tunnel.h"

/* DroneBridge main/ symbol (main/db_mavlink_msgs.h), declared here to avoid a main <-> component cycle. */
extern uint8_t db_get_mav_sys_id(void);

static const char *TAG = "gnss_tunnel";

#define GT_MAV2_STX 0xFD             /* MAVLink 2 start byte; MAVLink 1 SERIAL_CONTROL has no target fields */
#define GT_MAV2_HDR 10               /* MAVLink 2 header length [bytes]; payload starts here */
#define GT_PL_MAX FASTMAVLINK_MSG_SERIAL_CONTROL_PAYLOAD_LEN_MAX   /* 81 B incl. target extension fields */

/** Milliseconds since boot (real time, not affected by any caller's paused clock). */
static int64_t gt_now_ms(void) { return esp_timer_get_time() / 1000; }

bool gt_init(gt_t *t, const char *name, uint8_t compid, const gt_ops_t *ops, unsigned queue_len)
{
    memset(t, 0, sizeof(*t));
    t->name = name;
    t->compid = compid;
    t->ops = *ops;
    t->q = xQueueCreate(queue_len, sizeof(gt_req_t));
    if (!t->q) { ESP_LOGE(TAG, "%s: queue creation failed, tunnel off", name); return false; }
    ESP_LOGI(TAG, "%s: SERIAL_CONTROL dev GPS1 -> target compid %u, idle exit %d s", name, compid, CONFIG_ADUM_GNSS_TUNNEL_IDLE_S);
    return true;
}

bool gt_hook(gt_t *t, const uint8_t *frame, uint16_t len, gt_src_t src)
{
    if (!t->q || len < GT_MAV2_HDR + 2 || frame[0] != GT_MAV2_STX) return false;
    uint32_t msgid = frame[7] | ((uint32_t)frame[8] << 8) | ((uint32_t)frame[9] << 16);
    if (msgid != FASTMAVLINK_MSG_ID_SERIAL_CONTROL) return false;
    /* MAVLink 2 strips trailing zero bytes of the payload: zero-extend to the full length before decoding. */
    uint8_t pl[GT_PL_MAX] = {0};
    uint8_t n = frame[1];
    if ((uint16_t)GT_MAV2_HDR + n + 2 > len) return false;
    memcpy(pl, frame + GT_MAV2_HDR, n < GT_PL_MAX ? n : GT_PL_MAX);
    if (pl[FASTMAVLINK_MSG_SERIAL_CONTROL_FIELD_DEVICE_OFS] != SERIAL_CONTROL_DEV_GPS1) return false;
    if (pl[FASTMAVLINK_MSG_SERIAL_CONTROL_FIELD_TARGET_COMPONENT_OFS] != t->compid) return false;
    uint8_t tsys = pl[FASTMAVLINK_MSG_SERIAL_CONTROL_FIELD_TARGET_SYSTEM_OFS];
    if (tsys != 0 && tsys != db_get_mav_sys_id()) return false;
    uint8_t flags = pl[FASTMAVLINK_MSG_SERIAL_CONTROL_FIELD_FLAGS_OFS];
    if (flags & SERIAL_CONTROL_FLAG_REPLY) return true;   /* a reply addressed to us (loop): swallow, never act on it */
    gt_req_t r;
    const uint8_t *b = pl + FASTMAVLINK_MSG_SERIAL_CONTROL_FIELD_BAUDRATE_OFS;
    r.baud = b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    r.flags = flags;
    r.src = src;
    r.count = pl[FASTMAVLINK_MSG_SERIAL_CONTROL_FIELD_COUNT_OFS];
    if (r.count > GT_DATA_MAX) r.count = GT_DATA_MAX;
    memcpy(r.data, pl + FASTMAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_OFS, r.count);
    if (xQueueSend(t->q, &r, 0) != pdTRUE) t->req_q_full++;
    return true;
}

/** Send out[0..out_n) (may be empty) as one SERIAL_CONTROL reply towards the PC. */
static void send_reply(gt_t *t)
{
    uint8_t flags = SERIAL_CONTROL_FLAG_REPLY | (t->active ? SERIAL_CONTROL_FLAG_EXCLUSIVE : 0);
    uint8_t d[GT_DATA_MAX] = {0};
    memcpy(d, t->out, t->out_n);
    uint16_t n = fmav_msg_serial_control_pack_to_frame_buf(t->tx_buf, db_get_mav_sys_id(), t->compid, SERIAL_CONTROL_DEV_GPS1,
                                                           flags, 0, 0, t->out_n, d, 0, 0, &t->tx_status);
    if (t->ops.send_frame(t->tx_buf, n)) t->replies++;
    else t->replies_drop++;
    t->out_n = 0;
}

/** Leave passthrough: flush pending bytes, restore the receiver baud, confirm with an empty reply. */
static void leave(gt_t *t, const char *why)
{
    if (t->out_n) send_reply(t);
    uint32_t bd = t->ops.uart_get_baud();
    if (bd != t->orig_baud) t->ops.uart_set_baud(t->orig_baud);
    t->active = false;
    send_reply(t);
    ESP_LOGI(TAG, "%s: passthrough end (%s) after %lld ms, baud %lu -> %lu | to rx %lu B (drop %lu), from rx %lu B, replies %lu "
                  "(drop %lu), req q_full %lu", t->name, why, (long long)(gt_now_ms() - t->enter_ms), (unsigned long)bd,
             (unsigned long)t->orig_baud, (unsigned long)t->bytes_to_rx, (unsigned long)t->bytes_to_rx_drop,
             (unsigned long)t->bytes_from_rx, (unsigned long)t->replies, (unsigned long)t->replies_drop,
             (unsigned long)t->req_q_full);
}

/** Apply one request in the owner task. */
static void apply(gt_t *t, const gt_req_t *r)
{
    int64_t now = gt_now_ms();
    t->reqs++;
    bool excl = r->flags & SERIAL_CONTROL_FLAG_EXCLUSIVE;
    if (!t->active) {
        if (!excl) return;                                /* not in passthrough and not asked to enter: ignore */
        t->active = true;
        t->src = r->src;
        t->sessions++;
        t->enter_ms = now;
        t->orig_baud = t->ops.uart_get_baud();
        t->out_n = 0;
        ESP_LOGI(TAG, "%s: passthrough start (#%lu), receiver UART %lu bd", t->name, (unsigned long)t->sessions,
                 (unsigned long)t->orig_baud);
        send_reply(t);                                    /* empty reply = "entered" */
    }
    t->last_req_ms = now;
    t->src = r->src;
    if (r->baud && r->baud != t->ops.uart_get_baud()) {
        ESP_LOGI(TAG, "%s: receiver UART baud -> %lu", t->name, (unsigned long)r->baud);
        t->ops.uart_set_baud(r->baud);
    }
    if (r->count) {
        int w = t->ops.uart_write(r->data, r->count);
        if (w < 0) w = 0;
        t->bytes_to_rx += (uint32_t)w;
        t->bytes_to_rx_drop += r->count - (uint32_t)w;
    }
    if (!excl) { leave(t, "flags without EXCLUSIVE"); return; }
    if ((r->flags & SERIAL_CONTROL_FLAG_RESPOND) && r->count == 0 && t->out_n == 0) send_reply(t);   /* keep-alive answer */
}

bool gt_poll(gt_t *t)
{
    if (!t->q) return false;
    gt_req_t r;
    while (xQueueReceive(t->q, &r, 0) == pdTRUE) apply(t, &r);
    if (!t->active) return false;
    int64_t now = gt_now_ms();
    if (t->out_n && now - t->out_t0_ms >= CONFIG_ADUM_GNSS_TUNNEL_FLUSH_MS) send_reply(t);
    if (now - t->last_req_ms >= CONFIG_ADUM_GNSS_TUNNEL_IDLE_S * 1000LL) { t->idle_exits++; leave(t, "idle timeout"); }
    return t->active;
}

void gt_feed(gt_t *t, const uint8_t *d, int n)
{
    if (!t->active || n <= 0) return;
    t->bytes_from_rx += (uint32_t)n;
    for (int i = 0; i < n; i++) {
        if (t->out_n == 0) t->out_t0_ms = gt_now_ms();
        t->out[t->out_n++] = d[i];
        if (t->out_n == GT_DATA_MAX) send_reply(t);
    }
}

#endif /* CONFIG_ADUM_GNSS_TUNNEL */
