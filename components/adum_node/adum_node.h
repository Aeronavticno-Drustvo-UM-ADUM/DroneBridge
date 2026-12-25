/* ADUM node identity and link reports (not part of upstream DroneBridge), all ESP-NOW nodes (GND and AIR).
 *
 * Id: MAVLink system id from NVS key "adum_id" (u8, namespace "settings", written by adum/tools/flash_node.py from
 * nodes.toml `id`). 0 / absent = DroneBridge default (id adopted from the local autopilot heartbeat, e.g. aircraft).
 * Link report: every CONFIG_ADUM_NODE_REPORT_MS one or more STATUSTEXT lines (compid 68)
 *   "LK <peer>:<mean RSSI dBm>:<lost>/<expected> ..."   peer = its id, or x<last 3 MAC bytes> while the id is unknown
 * i.e. how THIS node receives each peer. RSSI "-" = nothing received in the interval. Peers silent for 10 s are left out.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/** Read the id from NVS and start the report task. Call once, after the radio and serial modules were started. */
void adum_node_start(bool is_gnd);

/** Configured id, 0 = none. */
uint8_t adum_node_id(void);

/**
 * Hook for every authenticated ESP-NOW packet (radio task, never blocks). seq = sender's packet counter;
 * payload/len = MAVLink bytes of a data packet (used to learn the peer's id), NULL for other packet types.
 */
void adum_node_on_rx(const uint8_t mac[6], int8_t rssi, uint32_t seq, const uint8_t *payload, uint8_t len);
