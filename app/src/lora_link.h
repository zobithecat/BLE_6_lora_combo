#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * LoRa messaging link — port of pager-lora-seeeed/lora.{h,cpp} to Zephyr's
 * LoRa driver API, keeping the on-air format byte-identical so this node talks
 * to the existing pager / T-Deck / Heltec relay mesh unchanged.
 *
 * On-air, one protocol line is one LoRa packet, and every line is wrapped in
 * the relay envelope (see relay.h):
 *
 *   send:  [SOF] → body chunks (<=60 B, split on UTF-8 boundaries, '\n' sent
 *          as the literal "[NL]") → [EOF]
 *   recv:  the same sequence is reassembled and handed to the message callback
 *   HB:    "HB\t<id>\trssi=<v>" broadcast periodically; receiving one refreshes
 *          the neighbour table and the link-up state
 *   range: "PING\t<seq>" is answered with "PONG\t<seq>\t<id>" after a delay
 *
 * Call lora_link_init() once. Everything after that runs in this module's own
 * threads — the caller never blocks on the radio.
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Longest body chunk carried in one packet. Plus the relay header this stays
 * well inside the 255-byte LoRa maximum.
 */
#define LORA_MAX_LINE_BYTES 60

/* Longest single message this node will transmit. */
#define LORA_MSG_MAX_BYTES 512

/* Longest message this node will reassemble from received chunks. */
#define LORA_RX_MSG_MAX_BYTES 1024

/* A complete message arrived. Runs on the link's RX thread, not an ISR, but
 * keep it short — the radio is not listening while this runs.
 */
typedef void (*lora_msg_cb)(const char *text);

/* Link came up (first beacon heard) or went down (beacon timeout). */
typedef void (*lora_conn_cb)(bool connected);

/* Brings up the LLCC68, applies the lora_rf.h PHY, and starts the RX, TX and
 * housekeeping threads. Returns 0, or -ENODEV if the radio is not ready.
 */
int lora_link_init(void);

void lora_link_set_callbacks(lora_msg_cb on_msg, lora_conn_cb on_conn);

/* Queues a message and returns immediately. The transmit itself takes several
 * seconds at SF9 and runs on the TX thread. Returns -ENOMSG if the queue is
 * full, -EMSGSIZE if the text exceeds LORA_MSG_MAX_BYTES.
 */
int lora_link_send(const char *text);

/* Transmits one short protocol line as a single unframed packet — no
 * [SOF]/[EOF], so a peer treats it as a one-shot message (the pagers display
 * it with this node's id). Blocks for the packet's time on air, so call it
 * from a thread that can afford ~200 ms, not from a callback. The line must
 * fit LORA_MAX_LINE_BYTES and must not contain '\n'.
 */
int lora_link_send_line(const char *line);

/* Same, but with an explicit ttl (1..RELAY_TTL_MESH). The edge router sizes
 * a reply from the requester's distance — hops = RELAY_TTL_MESH −
 * lora_link_last_ttl(), reply ttl = hops + 1 — so a directly reachable
 * requester costs the mesh one transmission instead of three
 * (PROTOCOL.md v1.8 §8, hop-adaptive reply ttl). Returns -EINVAL on a ttl
 * outside the range.
 */
int lora_link_send_line_ttl(const char *line, uint8_t ttl);

/* ttl the most recently accepted packet arrived with — the hop estimate for
 * sizing replies. 0 until something has been received.
 */
uint8_t lora_link_last_ttl(void);
/* Envelope src (origin id) of the last frame delivered; "" before the first. */
const char *lora_link_last_src(void);

/* What arrived with the frame being delivered (the seeeed port's
 * lora_rx_info). `hops` is §10's RELAY_TTL_MESH - ttl. Valid inside the
 * message callback, which runs on the RX thread before the next frame.
 */
#define LORA_ID_MAX 3
struct lora_rx_info {
	char src[LORA_ID_MAX + 1]; /* envelope origin - never the forwarder */
	int16_t rssi;              /* of the last hop */
	int8_t snr;
	uint8_t ttl;
	int8_t hops;
};
void lora_link_last_info(struct lora_rx_info *info);

/* True once lora_link_init() succeeded. */
bool lora_link_ready(void);

/* ── §10 link check (BLE_LINK v1.5 PING / t:"rng") ────────────────────────
 * One row per seq: when the PONG for it arrives, or at its deadline with
 * ok = false. A PONG after the deadline is a second row, late = true; it
 * never undoes the miss, so okn counts on-time answers only.
 */
struct lora_rng_row {
	uint32_t seq;
	char dst[LORA_ID_MAX + 1];
	bool ok;
	bool late;
	int16_t rssi;      /* the PONG at us - valid when ok */
	int8_t snr;
	bool p_valid;      /* the responder sent its pair (§10 v1.26) */
	int16_t prssi;     /* the PING at them */
	int8_t psnr;
	int8_t hops;
	uint8_t ttl;
	uint32_t rtt_ms;   /* PING on the air to PONG received */
	uint32_t n;        /* PINGs sent so far */
	uint32_t okn;      /* answered on time */
};
typedef void (*lora_rng_cb)(const struct lora_rng_row *row);
/* We answered an addressed PING: who pinged, and how we heard it. */
typedef void (*lora_pong_cb)(int seq, const char *from, int16_t rssi, int8_t snr);
void lora_link_set_ping_callbacks(lora_rng_cb on_rng, lora_pong_cb on_pong);

/* `n` PINGs to `dst`, `cadence_s` apart. -EINVAL (dst not a routing id, or
 * us), -ERANGE (cadence below the grid's round trip), -ENODEV. Replaces a
 * test already running.
 */
int lora_link_ping_start(const char *dst, uint16_t n, uint16_t cadence_s);
void lora_link_ping_stop(void);
bool lora_link_ping_running(void);
uint16_t lora_link_ping_floor_s(void);

/* ── §6 v1.26 forward grid ────────────────────────────────────────────────
 * slot r of R forwarders (-1 = no slot: forward at once, as before the grid).
 * With a slot, a frame heard at ttl 3 is forwarded 1.5 x ToA x r after it
 * ended, one already forwarded (ttl 2) 1.5 x ToA x (R - 1 + r); a stronger
 * (>= -90 dBm) lower-ttl copy of it heard first cancels ours. Addressed
 * frames (!MSG / !ACK) wait one grid longer when we have not heard the
 * destination directly in 10 min, and any copy cancels them (v1.27).
 */
void lora_link_set_grid(int slot, uint8_t fwd_n);
int lora_link_grid_slot(void);
uint8_t lora_link_grid_fwd_n(void);
void lora_link_fwd_stats(uint32_t *suppressed);
/* Frames that passed the envelope grammar, ours and duplicates excluded. */
uint32_t lora_link_heard_count(void);

/* True while beacons from at least one peer are arriving. */
bool lora_link_connected(void);

/* RSSI (dBm) and SNR (dB) of the most recent received packet.
 * False if nothing has been received yet.
 */
bool lora_link_last_signal(int16_t *rssi, int8_t *snr);

/* Time on air in milliseconds for a payload of this size, under the compiled
 * PHY. This is the number that governs everything else: inter-packet pacing,
 * the deferred-PONG hold, and the frame reassembly timeout.
 */
uint32_t lora_link_toa_ms(uint16_t payload_bytes);

/* Neighbour table iteration. `cb` is called once per live entry. */
struct lora_neighbor {
	const char *id;
	uint32_t age_ms;
	int16_t rssi_reported;
	bool rssi_valid;
};

typedef void (*lora_neighbor_cb)(const struct lora_neighbor *n, void *user_data);

void lora_link_foreach_neighbor(lora_neighbor_cb cb, void *user_data);

/* Publishes the latest Channel Sounding distance so the next beacon can carry
 * it. Pass valid=false to clear. Only meaningful on an initiator build.
 */
void lora_link_set_cs_distance(float metres, bool valid);

/* Forces a beacon on the next housekeeping pass instead of waiting out the
 * interval. Used by the shell.
 */
void lora_link_beacon_now(void);

/* §8a beacon yield (protocol v1.15): defer the autonomous beacons (HB and
 * the CS report) while someone else's stream holds the channel. The edge
 * daemon computes the reservation from !VA/!GR/!BR and calls `pager hold`.
 */
void lora_link_hold_beacons(int32_t ms);

/* True when an autonomous TX with period `period_ms`, last sent at
 * `last_ms`, must stay quiet at `now`. Never true once the send is a full
 * own-period overdue — announces are unauthenticated, so that cap is the
 * DoS boundary (a fake-!VA barrage cannot silence telemetry for more than
 * one period). Exception: our own open chat frame (below), which has no
 * cap because it is bounded by our own work and is a §5 MUST. */
bool lora_link_beacon_deferred(int64_t now, int64_t last_ms, int32_t period_ms);

/* §5 frame exclusivity (protocol v1.19, MUST): true while this node's own
 * [SOF]…[EOF] chat frame is on the air. Nothing else may be transmitted
 * meanwhile — inside an open frame a bare line is user text by definition,
 * so an interleaved HB/CS/PONG is delivered to the reader as part of the
 * message and no receiver can undo it. lora_link_beacon_deferred() already
 * honours this; lora_link_send_line*() parks the line for transmission right
 * after the EOF (returning 0 — accepted, not yet sent); check it directly
 * only for a TX path that uses neither. */
bool lora_link_frame_open(void);

/* Relay role (PROTOCOL.md §6): when on, every new frame from another node
 * that passed the §4 grammar and arrived with ttl > 1 is forwarded at
 * ttl - 1, src and pktid kept, after a CAD (§8 "relay LBT") and without a
 * pre-forward hold. It waits out our own [SOF]..[EOF] (§5 v1.19). Off = a
 * plain endpoint.
 */
void lora_link_set_relay(bool on);
bool lora_link_relay(void);
void lora_link_relay_stats(uint32_t *fwd, uint32_t *dropped, uint32_t *lbt_defers);

/* Cap on the ttl of every frame this node originates (1..3): a line asked
 * for at ttl t goes out at min(t, cap). HB (ttl 1) and lower hop-adaptive
 * reply ttls are unaffected; forwards are always ttl - 1 of what arrived.
 * Below 3, receivers' §10 hop arithmetic reads our direct frames as relayed.
 */
void lora_link_set_mesh_ttl(uint8_t ttl);
uint8_t lora_link_mesh_ttl(void);

/* TX power, 0..LORA_PWR_MAX dBm (BLE_LINK v1.5 PWR): programmed into the
 * modem before every transmit, so a change takes effect on the next frame.
 * Boot value from node_cfg_tx_power(). hello.pwr_max = LORA_PWR_MAX.
 */
#define LORA_PWR_MAX 22 /* LLCC68 */
void lora_link_set_tx_power(int8_t dbm);
int8_t lora_link_tx_power(void);
