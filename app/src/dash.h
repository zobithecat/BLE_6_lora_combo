#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * BLE dashboard — the protocol half of gopher-over-lora/lora/BLE_LINK.md
 * Profile B ("PAGER-<id>", NUS, JSON lines) for the ME25LS02 anchors, so the
 * native phone app (v-mesh-coordinator) attaches to them exactly as it does
 * to the vehicle pager and the XIAO combo node. Ported from
 * BLE_6_lora_combo-seeeed/app/src/dash.c onto this repo's older lora_link
 * API: no per-frame envelope info reaches us here, so received chat carries
 * the link's last RSSI/SNR and a hop count derived from the last ttl.
 *
 *   node → phone   hello · st · nodes/node×n · msg · al · txdone · err
 *                  · cs   one finished Channel Sounding visit (+ raw ifft)
 *                  · cfg  reply to NODEID / CSCAL
 *   phone → node   GET · MSG <text> · ID <name> · BCN (HB now)
 *                  · NODEID <id>        routing id, persisted
 *                  · CSCAL <m> | clear  distance calibration (BLE v1.3)
 *                  · EVAC <id> | off    evac target (as "SYS EVAC" over LoRa)
 *                  · TAG on | off       tag mode (dual builds)
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdbool.h>
#include <stdint.h>

#include "cs_ranging.h"

#if defined(CONFIG_APP_DASH)

int dash_start(void);
void dash_on_lora_msg(const char *text);
void dash_on_cs_result(const struct cs_sweep_result *r);
void dash_on_mesh_msg(uint16_t from, const char *text);
/* Our MMSG's fate: one per receipt (delivered, from = receiver), or once
 * when the resends give up (!delivered).
 */
void dash_on_mesh_receipt(uint16_t id, uint16_t from, bool delivered);

#else

static inline int dash_start(void)
{
	return 0;
}
static inline void dash_on_lora_msg(const char *text)
{
	(void)text;
}
static inline void dash_on_cs_result(const struct cs_sweep_result *r)
{
	(void)r;
}
static inline void dash_on_mesh_msg(uint16_t from, const char *text)
{
	(void)from;
	(void)text;
}
static inline void dash_on_mesh_receipt(uint16_t id, uint16_t from, bool delivered)
{
	(void)id;
	(void)from;
	(void)delivered;
}

#endif
