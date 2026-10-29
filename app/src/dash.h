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
 *   phone → node   GET · MSG <text> · MSG @<id> <text> (v1.27, receipts)
 *                  · MSG @cancel <mid> · PING <dst> [n] [s] | PING stop
 *                  · GRID <r|-> <R> · PWR <dBm> · TX <run> <seq> …
 *                  · EM / SOS -> err (no SOS profile on the LLCC68)
 *                  · ID <name> · BCN (HB now)
 *                  · NODEID <id>        routing id, persisted
 *                  · CSCAL <m> | clear  distance calibration (BLE v1.3)
 *                  · EVAC <id> | off    evac target (as "SYS EVAC" over LoRa)
 *                  · TAG on | off       tag mode (dual builds)
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdbool.h>
#include <stdint.h>

#include "cs_ranging.h"
#include "lora_link.h"

#if defined(CONFIG_APP_DASH)

int dash_start(void);
void dash_on_lora_msg(const char *text);
void dash_on_cs_result(const struct cs_sweep_result *r);
void dash_on_mesh_msg(uint16_t from, const char *text);
/* A peer's receipt for our mesh chat #id, and the give-up after the last
 * resend (mesh_stub.c) - the phone turns "awaiting receipt" into delivered
 * or failed on these.
 */
void dash_on_mesh_ack(uint16_t from, uint16_t id);
void dash_on_mesh_fail(uint16_t id);
/* PROTOCOL v1.26 / v1.27, BLE_LINK v1.5 / v1.6 (ported from the seeeed dash) */
void dash_on_sos(const char *args);
void dash_on_amsg_rx(const char *mid, const char *text, const struct lora_rx_info *info);
void dash_on_amsg_state(const char *dst, const char *mid, uint8_t tries, const char *state);
void dash_on_rng(const struct lora_rng_row *r);
void dash_on_pong(int seq, const char *from, int16_t rssi, int8_t snr);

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
static inline void dash_on_mesh_ack(uint16_t from, uint16_t id)
{
	(void)from;
	(void)id;
}
static inline void dash_on_mesh_fail(uint16_t id)
{
	(void)id;
}
static inline void dash_on_sos(const char *args)
{
	(void)args;
}
static inline void dash_on_amsg_rx(const char *mid, const char *text,
				   const struct lora_rx_info *info)
{
	(void)mid;
	(void)text;
	(void)info;
}
static inline void dash_on_amsg_state(const char *dst, const char *mid, uint8_t tries,
				      const char *state)
{
	(void)dst;
	(void)mid;
	(void)tries;
	(void)state;
}
static inline void dash_on_rng(const struct lora_rng_row *r)
{
	(void)r;
}
static inline void dash_on_pong(int seq, const char *from, int16_t rssi, int8_t snr)
{
	(void)seq;
	(void)from;
	(void)rssi;
	(void)snr;
}

#endif
