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

#include <stddef.h>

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
