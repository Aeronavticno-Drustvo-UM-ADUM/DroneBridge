/* ADUM RTK rover output: GPS_RTCM_DATA (MAVLink msg 233) received from the radio -> raw RTCM3 on UART0.
 * Enabled by CONFIG_ADUM_RTK_ROVER. */
#pragma once
#include <stdint.h>

/** Create the queue, install UART0 and start the task. */
void adum_rtk_rover_start(void);
/** Hook for db_parse_mavlink_from_radio(): frame = one complete MAVLink frame (msgid 233) incl. header and CRC.
 *  Copies into a queue and returns at once; never blocks. */
void adum_rtk_rover_on_gps_rtcm(const uint8_t *frame, uint16_t len);
