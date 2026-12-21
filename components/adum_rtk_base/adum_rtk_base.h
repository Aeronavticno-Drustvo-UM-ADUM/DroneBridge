/*
 * ADUM RTK base task (not part of upstream DroneBridge).
 * Configures a u-blox ZED-X20P on UART1 as RTK base (same sequence as fixme/esp32/tools/base_setup.py), then
 * monitors the receiver stream and logs statistics. Enabled by CONFIG_ADUM_RTK_BASE.
 */
#pragma once

/**
 * Start the RTK base task (one FreeRTOS task, UART1). Call once after the DroneBridge control module started.
 * Does nothing visible to DroneBridge: all work and logging happens inside the task.
 */
void adum_rtk_base_start(void);
