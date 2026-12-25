/*
 * ADUM RTK base task (not part of upstream DroneBridge).
 * Configures a u-blox ZED-X20P on UART1 as RTK base (same sequence as fixme/esp32/tools/base_setup.py), then
 * monitors the receiver stream and logs statistics. Enabled by CONFIG_ADUM_RTK_BASE.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/**
 * Start the RTK base task (one FreeRTOS task, UART1). Call once after the DroneBridge control module started.
 * Does nothing visible to DroneBridge: all work and logging happens inside the task.
 * radio_is_air: node runs in ESP-NOW AIR mode, i.e. the PC is behind a separate GND node: the task log is then also
 * sent over the radio (STATUSTEXT, CONFIG_ADUM_RTK_BASE_RADIO_LOG).
 */
void adum_rtk_base_start(bool radio_is_air);

/**
 * Hook for MAVLink input from the local USB port (from_radio = false, before frames are forwarded over the radio) or from
 * the GND node (from_radio = true, before frames are written to USB); replies use the same link. frame = one complete,
 * CRC-checked MAVLink frame. Returns true if it is a GNSS tunnel request (SERIAL_CONTROL, device GPS1, target_component
 * CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID): it is then consumed here and must not be forwarded. Never blocks.
 */
bool adum_rtk_base_on_serial_control(const uint8_t *frame, uint16_t len, bool from_radio);

/** Remote actions: MAVLink COMMAND_INT, command MAV_CMD_USER_1, param1 = action, target_system = id of this base,
 *  target_component = CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID. Answered with COMMAND_ACK, then the base sequence restarts.
 *  All selections are kept in NVS. PC side: adum/tools/adum_ctl.py. */
enum {
    RB_ACT_SURVEY = 1,       /* new survey: param2 = max time [s], param3 = accuracy limit [m] (0 = rtk_base.toml values).
                              * The old stored position is replaced only when the survey succeeded. */
    RB_ACT_FIX_STORED = 2,   /* use the stored position (denied if there is none) */
    RB_ACT_FIX_AT = 3,       /* store and use a given position: x/y = lat/lon [1e-7 deg], z = ellipsoidal height [m],
                              * param2 = accuracy [m] */
    RB_ACT_PROFILE = 4,      /* receiver config for a rover type: param2 = profile id (rtk_base.toml [profiles.*]) */
    RB_ACT_RESTART = 5,      /* restart the GNSS receiver (UBX-CFG-RST, hot start), then the normal set-up; stored settings stay */
};

/**
 * Hook for COMMAND_INT frames (complete, CRC-checked) from the local USB port or the GND node. Returns true if the frame
 * is for this base: it is queued for the base task and must not be forwarded. Never blocks.
 */
bool adum_rtk_base_on_command(const uint8_t *frame, uint16_t len);
