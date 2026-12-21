/* ADUM RTK rover output: GPS_RTCM_DATA (MAVLink msg 233) received from the radio -> raw RTCM3 on UART0.
 * Enabled by CONFIG_ADUM_RTK_ROVER. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/** Create the queue, install UART0 and start the task. */
void adum_rtk_rover_start(void);
/** Hook for db_parse_mavlink_from_radio(): frame = one complete MAVLink frame (msgid 233) incl. header and CRC.
 *  Copies into a queue and returns at once; never blocks. */
void adum_rtk_rover_on_gps_rtcm(const uint8_t *frame, uint16_t len);
/** Hook for db_parse_mavlink_from_radio() (frames from the GND only): frame = one complete, CRC-checked MAVLink frame.
 *  Returns true if it is a GNSS tunnel request (SERIAL_CONTROL, device GPS1, target_component
 *  CONFIG_ADUM_GNSS_TUNNEL_ROVER_COMPID): consumed here, the caller must not forward it to the robot computer. Never blocks. */
bool adum_rtk_rover_on_serial_control(const uint8_t *frame, uint16_t len);
