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

static const char *TAG = "rtk_rover";

#define RV_UART UART_NUM_0
#define RV_TX_BUF 2048
#define RV_RX_BUF 256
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

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

void adum_rtk_rover_on_gps_rtcm(const uint8_t *frame, uint16_t len)
{
    if (!s_q || len > RV_FRAME_MAX) return;
    rv_item_t it;
    it.len = len;
    memcpy(it.buf, frame, len);
    if (xQueueSend(s_q, &it, 0) != pdTRUE) s_q_full++;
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
}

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
             " | tot frames %lu crc %lu inc %lu stale %lu uart_full %lu",
             (unsigned long)s_frames, tl, (unsigned long)(s_bytes_out * 1000ULL / (dt_ms ? dt_ms : 1)),
             (unsigned long)s_crc_fail, (unsigned long)(inc - s_tot_inc), (unsigned long)(stale - s_tot_stale),
             (unsigned long)s_uart_full, (unsigned long)s_q_full, (unsigned long)s_mav_err, (unsigned long)s_rx_bytes,
             (unsigned long)s_tot_frames, (unsigned long)s_tot_crc, (unsigned long)inc, (unsigned long)stale,
             (unsigned long)s_tot_uart_full);
    s_tot_inc = inc; s_tot_stale = stale;
    memset(s_types, 0, sizeof(s_types));
    s_bytes_out = s_crc_fail = s_uart_full = s_rx_bytes = s_frames = s_mav_err = 0;
    s_q_full = 0;
}

static void rover_task(void *arg)
{
    (void)arg;
    uint32_t t_stats = now_ms();
    rv_item_t it;
    uint8_t rxb[64];
    for (;;) {
        if (xQueueReceive(s_q, &it, pdMS_TO_TICKS(50)) == pdTRUE) handle(&it);
        int r = uart_read_bytes(RV_UART, rxb, sizeof(rxb), 0);   /* rover output: count and discard */
        if (r > 0) s_rx_bytes += r;
        rr_tick(&s_rr, now_ms());
        uint32_t t = now_ms();
        if (t - t_stats >= CONFIG_ADUM_RTK_ROVER_STATS_S * 1000u) { stats(t - t_stats); t_stats = t; }
    }
}

void adum_rtk_rover_start(void)
{
    rr_init(&s_rr, CONFIG_ADUM_RTK_ROVER_STALE_MS);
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
#endif
