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
 */
void adum_rtk_base_start(void);

/**
 * Hook for the GND serial (USB) MAVLink input, before frames are forwarded over the radio. frame = one complete,
 * CRC-checked MAVLink frame. Returns true if it is a GNSS tunnel request (SERIAL_CONTROL, device GPS1, target_component
 * CONFIG_ADUM_GNSS_TUNNEL_BASE_COMPID): it is then consumed here and must not be forwarded. Never blocks.
 */
bool adum_rtk_base_on_serial_control(const uint8_t *frame, uint16_t len);
