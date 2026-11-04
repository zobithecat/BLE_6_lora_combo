#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * Persistent node identity, stored via the settings subsystem (NVS on RRAM).
 *
 * Two separate identities, easy to confuse:
 *   node_id    the mesh address used by the relay layer for dedup and
 *              forwarding — role letter + hex, e.g. "P10". Must be unique
 *              across the whole mesh.
 *   sender_id  the human-facing name shown next to a received message. Free
 *              text, UTF-8, purely cosmetic.
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Byte counts, not character counts — one Hangul syllable costs 3 bytes. */
#define NODE_ID_MAX_BYTES   7
#define SENDER_ID_MAX_BYTES 24

/* Loads saved values, falling back to the CONFIG_APP_* defaults. Call once,
 * before anything that transmits.
 */
int node_cfg_init(void);

const char *node_cfg_node_id(void);
const char *node_cfg_sender_id(void);

/* Both persist immediately. Return -EINVAL on an empty or oversized value. */
int node_cfg_set_node_id(const char *id);
int node_cfg_set_sender_id(const char *id);

/* Channel Sounding distance calibration: centimetres to SUBTRACT from the
 * phase-based estimates (ifft, phase slope) — measured minus true, taken with
 * two nodes at a known distance (BLE_LINK v1.3 CSCAL / `pager cscal`).
 * 0 = uncalibrated. Persisted like the ids.
 */
int node_cfg_cs_cal_cm(void);
int node_cfg_set_cs_cal_cm(int cm);

/* LoRa relay role (PROTOCOL.md §6), persisted; default
 * CONFIG_APP_LORA_RELAY_DEFAULT.
 */
bool node_cfg_relay(void);
int node_cfg_set_relay(bool on);

/* ttl this node originates its relayable frames with, 1..3 (receivers drop
 * ttl > 3 as damage, §4). Persisted; default CONFIG_APP_LORA_MESH_TTL.
 */
uint8_t node_cfg_mesh_ttl(void);
int node_cfg_set_mesh_ttl(uint8_t ttl);

/* LoRa TX power in dBm, 0..NODE_CFG_PWR_MAX (BLE_LINK v1.5 PWR). Persisted;
 * default CONFIG_APP_LORA_TX_POWER. Applies from the next frame.
 */
#define NODE_CFG_PWR_MAX 22 /* LLCC68 maximum */
int8_t node_cfg_tx_power(void);
int node_cfg_set_tx_power(int dbm);

/* §6 v1.26 forward grid: this node's slot r (0..fwd_n-1, -1 = not a
 * forwarder) and R, the forwarders deployed (1..NODE_CFG_FWD_N_MAX, 0 = never
 * configured). Persisted as a pair (BLE_LINK v1.5 GRID / `pager grid`).
 */
#define NODE_CFG_FWD_N_MAX 4
int node_cfg_slot(void);
uint8_t node_cfg_fwd_n(void);
int node_cfg_set_grid(int slot, uint8_t fwd_n);

/* §5 v1.27 `!MSG` mid: the next per-node counter value, persisted before it
 * is returned so a reboot never reuses a live id. Wraps at 36^4 - 1.
 */
#define NODE_CFG_MID_MAX 1679615u
uint32_t node_cfg_next_mid(void);

/* Channel Sounding mode (cs_ranging.h enum cs_mode), persisted as its name.
 * -1 = never set: the build's default applies.
 */
int node_cfg_cs_mode(void);
int node_cfg_set_cs_mode(int mode);
