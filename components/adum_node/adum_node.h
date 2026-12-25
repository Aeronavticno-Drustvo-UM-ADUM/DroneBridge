/* ADUM node identity and link reports (not part of upstream DroneBridge), all ESP-NOW nodes (GND and AIR).
 *
 * Id: MAVLink system id from NVS key "adum_id" (u8, namespace "settings", written by adum/tools/flash_node.py from
 * nodes.toml `id`). 0 / absent = DroneBridge default (id adopted from the local autopilot heartbeat, e.g. aircraft).
 * Link report: every CONFIG_ADUM_NODE_REPORT_MS one or more STATUSTEXT lines (compid 68)
 *   "LK <peer>:<mean RSSI dBm>:<lost>/<expected> ..."   peer = its id, or x<last 3 MAC bytes> while the id is unknown
 * i.e. how THIS node receives each peer. RSSI "-" = nothing received in the interval. Peers silent for 10 s are left out.
 * Channel use, same interval, own line:
 *   "NU u<%> p<%> t<%> w<ms>/<ms> d<n>/<n> r<kbit/s>"
 *   u = airtime of all ESP-NOW frames sent + heard here + estimate for lost ones, p = highest u within one 100 ms slot,
 *   t = part sent by this node, w = mean/max wait of an own packet for the free channel (send call to callback minus airtime,
 *   so it includes foreign Wi-Fi), d = packets dropped inside this node: before sending (queue full) / after receiving,
 *   r = radio speed assumed (Kconfig). Frames of ordinary Wi-Fi are not in u, p, t.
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

/** Hook for every received ESP-NOW frame, also foreign or rejected ones (Wi-Fi task, never blocks). len = ESP-NOW data [bytes]. */
void adum_node_on_air_rx(uint16_t len);

/** Hook directly before esp_now_send() (radio task). len = ESP-NOW data [bytes]. One packet at a time is under way. */
void adum_node_on_tx(uint16_t len);

/** Hook in the ESP-NOW send callback, or after esp_now_send() failed: sent = the frame was on the air. */
void adum_node_on_tx_done(bool sent);

/** Hook where a packet is lost inside this node: tx = before sending (send queue full), else after receiving. */
void adum_node_on_drop(bool tx);
