/*
 * LoRa messaging link — see lora_link.h.
 *
 * Ported from pager-lora-seeeed/lora.cpp (RadioLib on ESP32/Arduino) to
 * Zephyr's LoRa driver API. The on-air format is unchanged; what changed is
 * everything underneath it.
 *
 * Three things about Zephyr's LoRa driver shape the design here:
 *
 *  1. The modem is a single exclusive resource. `lora_recv_async()` holds it
 *     for as long as reception is armed, so `lora_send()` returns -EBUSY
 *     unless RX is cancelled first. Every transmit therefore has to stop
 *     listening, retune, send, retune back, and re-arm.
 *  2. `lora_config()` programs either the TX or the RX parameter set depending
 *     on `config.tx`, so switching direction is a config call, not a flag.
 *  3. `lora_send()` blocks for the whole time on air — multiple seconds at
 *     SF9. That is why transmits live on their own thread behind a queue.
 */

#include "lora_link.h"
#include "lora_rf.h"
#include "node_cfg.h"
#include "relay.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/random/random.h>

LOG_MODULE_REGISTER(lora_link, CONFIG_APP_LOG_LEVEL);

BUILD_ASSERT(LLCC68_SF_IS_LEGAL,
	     "RF_SF/RF_BW_HZ are outside what the LLCC68 supports (SF5..SF11, "
	     "and SF10/SF11 need BW >= 250 kHz)");

/* ── Sizing ─────────────────────────────────────────────────────────────── */

/* One wrapped protocol line: "R|<src>|<pktid>|<ttl>|" is at most ~20 bytes on
 * top of a 60-byte chunk.
 */
#define LINE_BUF_SZ 128

#define TX_QUEUE_DEPTH 4
#define RX_QUEUE_DEPTH 8

#define TX_THREAD_STACK 2048
#define RX_THREAD_STACK 2048
#define HK_THREAD_STACK 2048 /* + the link check and grid forwards (v1.26) */

#define TX_THREAD_PRIO 6
#define RX_THREAD_PRIO 6
#define HK_THREAD_PRIO 8

/* Housekeeping tick. Fine-grained enough for the deferred PONG and the frame
 * reassembly timeout, both of which are on the order of a second.
 */
/* 20, not 100: the deferred PONG fires on this tick, and a 100 ms
 * granularity ate the whole guard between two §8 reply slots.
 */
#define HK_TICK_MS 20

struct tx_item {
	char text[LORA_MSG_MAX_BYTES];
};

struct rx_item {
	uint16_t len;
	int16_t rssi;
	int8_t snr;
	char data[LINE_BUF_SZ];
};

K_MSGQ_DEFINE(tx_q, sizeof(struct tx_item), TX_QUEUE_DEPTH, 4);
K_MSGQ_DEFINE(rx_q, sizeof(struct rx_item), RX_QUEUE_DEPTH, 4);

/* Relay role: frames waiting for their forward, already re-wrapped at
 * ttl - 1. With a §6 v1.26 grid slot each waits for its slot, staying in
 * receive meanwhile so a nearby relay's copy can cancel ours (overhear
 * suppression). Without a slot the forward is due at once, as before the
 * grid, and one that sat FWD_MAX_AGE_MS behind our own chat frame is
 * dropped - by then the sender's next chunk is on the air. fwd_mtx.
 */
#define FWD_PEND_N        6
#define FWD_MAX_AGE_MS    5000
#define FWD_SUPPRESS_DBM  (-90) /* §6: a copy this strong covers what we cover */

struct fwd_pend {
	bool used;
	char src[4];
	uint32_t pktid;
	uint8_t ttl_in;
	int64_t at_ms;      /* next attempt (moves on a busy CAD) */
	int64_t give_up_ms; /* the next slot's start */
	uint32_t toa_ms;    /* of the frame as received */
	bool any_copy;      /* §6 v1.27 directed wait: any overheard copy cancels */
	char data[LINE_BUF_SZ];
};

static struct fwd_pend fwdp[FWD_PEND_N];
static K_MUTEX_DEFINE(fwd_mtx);
static atomic_t relay_on;
static atomic_t mesh_ttl = ATOMIC_INIT(RELAY_TTL_MESH);
static atomic_t grid_slot = ATOMIC_INIT(-1); /* r; -1 = no slot */
static atomic_t grid_n;                      /* R; 0 = never configured */
static uint32_t fwd_count, fwd_drops, fwd_supp, lbt_defer_count, heard_count;
static bool ready;

/* §6 v1.27: nodes whose own HB (never relayed, so heard directly) we caught,
 * by envelope src - the routing id, which is not always the HB's text id.
 */
#define DIRECT_N        16
#define DIRECT_FRESH_MS (10 * 60 * 1000)

static struct {
	char src[4];
	int64_t ms;
} direct[DIRECT_N];

/* Forwarders in the deployment (§6 grid R); 1 until the grid is configured. */
static uint8_t grid_r_n(void)
{
	return (uint8_t)MAX(atomic_get(&grid_n), 1);
}

/* Serialises every radio operation. The RX callback deliberately does NOT take
 * it — it runs in the driver's context and only copies bytes into rx_q.
 */
static K_MUTEX_DEFINE(radio_mtx);

static const struct device *lora_dev;
static struct lora_modem_config tx_cfg;
static struct lora_modem_config rx_cfg;
static bool rx_armed;

static lora_msg_cb cb_msg;
static lora_conn_cb cb_conn;

/* ── State ──────────────────────────────────────────────────────────────── */

static bool link_connected;
static int64_t last_hb_rx_ms;
static int64_t last_hb_tx_ms;
static bool beacon_forced;
static int64_t hold_until_ms; /* §8a: beacons yield to a stream until then */

/* §5 (v1.19, MUST): between our own [SOF] and [EOF] this node transmits
 * nothing else. Inside an open frame a bare line *is* user text by §5's own
 * classification rule, so a stray HB/CS/PONG is handed to the reader as part
 * of the message and there is no receiver-side repair. Observed 2026-09-07,
 * this node's own CS telemetry firing mid-message and arriving as
 *   "CS ifft=0.80m ps=0.80m rtt=12.08m고고"
 * The frame is ours, so the rule is ours to keep.
 */
static atomic_t my_frame_open;
static int64_t my_frame_open_ms;
/* A frame is bounded by tx_thread's own work (SOF + chunks + EOF, a few
 * seconds at SF9). Anything longer means that thread died holding the gate,
 * and a gate that never opens mutes this radio for good — worse than the
 * interleaving it prevents.
 */
#define FRAME_OPEN_MAX_MS 30000
/* Unframed lines that arrived while our frame was open. tx_thread drains
 * this right after its EOF, in arrival order. Eight is generous: a frame is
 * a few seconds and the daemon paces its streams at one line per airtime.
 */
struct line_item {
	char line[LORA_MAX_LINE_BYTES + 1];
	uint8_t ttl;
};
K_MSGQ_DEFINE(line_q, sizeof(struct line_item), 8, 4);

static int16_t last_rssi;
static int8_t last_snr;
static char last_rx_src[8]; /* envelope src of the last frame dispatched */
static bool signal_valid;

static float cs_distance_m;
static bool cs_distance_valid;

/* Frame reassembly */
static char rx_msg[LORA_RX_MSG_MAX_BYTES];
static size_t rx_msg_len;
static bool in_frame;
static char frame_src[8]; /* whose [SOF] opened it: another node's lines are not part of it */
static uint16_t rx_chunk_count;
static int64_t rx_sof_ms;
static int64_t rx_last_line_ms;
static uint32_t eof_timeout_ms = 500;

/* Deferred range PONG */
static bool pong_pending;
static int64_t pong_due_ms;
static int16_t pong_rssi; /* the PING's signal, echoed in the PONG (v1.26) */
static int8_t pong_snr;
/* §10 v1.21: a broadcast PING is answered by infrastructure only - the nodes
 * that emit !RB (router beacon) or !RS (relay status). This radio is the
 * edge router's when the daemon sends !RB through it, so the node learns
 * its class from what it transmits rather than from a flag nobody sets.
 */
static int64_t infra_until_ms;
#define INFRA_HOLD_MS (10 * 60 * 1000)
static int32_t range_last_seq;
static lora_rng_cb cb_rng;
static lora_pong_cb cb_pong;

/* Our own §10 link check (BLE_LINK v1.5 PING). ping_mtx. */
#define PING_PEND_N 4

struct ping_pend {
	bool used;
	bool missed;
	uint32_t seq;
	int64_t tx_ms;
	int64_t deadline_ms;
};

static struct {
	bool on;
	char dst[4];
	uint32_t n;
	uint32_t sent;
	uint32_t okn;
	uint32_t cadence_ms;
	int64_t next_ms;
	struct ping_pend pend[PING_PEND_N];
} pt;
static K_MUTEX_DEFINE(ping_mtx);

static struct relay_seen relay_seen_state;
static uint8_t last_rx_ttl;   /* ttl of the most recent accepted packet */
static uint16_t last_rx_len;  /* its full on-air length, for §8 "4 x ToA of
			       * the received frame" */

/* Neighbours */
struct neighbor {
	char id[NODE_ID_MAX_BYTES + 1];
	int64_t last_seen_ms;
	int16_t rssi_reported;
	bool rssi_valid;
	bool valid;
};

static struct neighbor neighbors[CONFIG_APP_LORA_NEIGHBOR_MAX];

/* ── Time on air ────────────────────────────────────────────────────────── */

/* Semtech's airtime formula, same arithmetic as the RadioLib-side node so both
 * ends derive identical pacing. Integer ceil on the payload-symbol term.
 */
uint32_t lora_link_toa_ms(uint16_t payload_bytes)
{
	const uint8_t sf = RF_SF;
	const uint32_t bw = RF_BW_HZ;
	const uint8_t cr = RF_CR_DENOM - 4; /* 1..4 */
	const bool low_dr = (sf >= 11 && bw <= 125000);

	float t_sym_ms = (float)(1UL << sf) * 1000.0f / (float)bw;
	float t_pre_ms = ((float)RF_PREAMBLE + 4.25f) * t_sym_ms;

	int crc_bit = RF_CRC_ON ? 1 : 0;
	int de = low_dr ? 1 : 0;
	int h = 0; /* explicit header */

	int num = 8 * (int)payload_bytes - 4 * sf + 28 + 16 * crc_bit - 20 * h;
	int den = 4 * (sf - 2 * de);
	int ceil_term = (num + (den > 0 ? den - 1 : 0)) / den;

	if (ceil_term < 0) {
		ceil_term = 0;
	}

	int n_pay = 8 + ceil_term * (cr + 4);
	float total_ms = t_pre_ms + (float)n_pay * t_sym_ms;

	return (uint32_t)(total_ms + 0.5f);
}

/* Gap between packets of a multi-chunk frame (all ttl 3). The receiver has
 * to finish its own RX, run the relay dedup, and re-arm between packets, and
 * every relay's forward must land before our next chunk starts (§6 v1.26
 * pacing): a ttl-3 frame must clear hop 2 too, (2 + 4.5 x (R - 1)) x ToA,
 * with 30 % margin. Never under the pre-grid 2 x ToA + 50 ms.
 */
static uint32_t packet_delay_ms(size_t bytes)
{
	uint32_t toa = lora_link_toa_ms((uint16_t)bytes);
	uint32_t grid = toa * (20 + 45 * (grid_r_n() - 1)) * 13 / 100;

	return MAX(MAX(grid, toa * 2 + 50), 300u);
}

/* ── Radio direction switching ──────────────────────────────────────────── */

static void rx_callback(const struct device *dev, uint8_t *data, uint16_t size, int16_t rssi,
			int8_t snr, void *user_data);

/* Caller must hold radio_mtx. */
static int rx_disarm(void)
{
	if (!rx_armed) {
		return 0;
	}

	int err = lora_recv_async(lora_dev, NULL, NULL);

	if (err && err != -EINVAL) {
		LOG_ERR("could not cancel async RX (err %d)", err);
		return err;
	}

	rx_armed = false;
	return 0;
}

/* Caller must hold radio_mtx. */
static int rx_arm(void)
{
	if (rx_armed) {
		return 0;
	}

	int err = lora_config(lora_dev, &rx_cfg);

	if (err) {
		LOG_ERR("RX config failed (err %d)", err);
		return err;
	}

	err = lora_recv_async(lora_dev, rx_callback, NULL);
	if (err) {
		LOG_ERR("could not arm async RX (err %d)", err);
		return err;
	}

	rx_armed = true;
	return 0;
}

/* The SX126x latches DIO1 high until its IRQ status register is cleared. If a
 * packet finishes arriving in the gap where reception is disarmed for a
 * transmit, nobody services that IRQ: DIO1 sticks high, the edge-triggered
 * GPIOTE never fires again, and from then on every TX times out (err -11)
 * while RX goes deaf — permanently, until reboot. Confirmed on hardware
 * 2026-08-06 (chip alive on SPI, GetStatus "data available", nbr table empty).
 * Clearing the latch drops DIO1 so edges work again; the caller then re-arms
 * RX as usual. The HAL function is a plain global in the loramac-node glue,
 * same trick as shell_cmds.c's radioreg.
 */
void SX126xClearIrqStatus(uint16_t irq);

/* CAD, for the relay role's listen-before-talk (§8: a relay senses before
 * every forward). Same SX126x HAL route as the IRQ latch above; neither LoRa
 * backend in NCS v3.4 implements the API's CAD. Port of
 * BLE_6_lora_combo-seeeed's lbt_busy_locked().
 */
uint16_t SX126xGetIrqStatus(void);
void SX126xSetDioIrqParams(uint16_t irq_mask, uint16_t dio1_mask, uint16_t dio2_mask,
			   uint16_t dio3_mask);
void SX126xSetCadParams(uint8_t symbols, uint8_t det_peak, uint8_t det_min, uint8_t exit_mode,
			uint32_t timeout);
void SX126xSetCad(void);
void SX126xSetStandby(uint8_t mode);

#define SX_IRQ_CAD_DONE     0x0080
#define SX_IRQ_CAD_DETECTED 0x0100
#define SX_CAD_04_SYMBOL    0x02
#define SX_CAD_ONLY         0x00
#define SX_STDBY_RC         0x00

#define LBT_BACKOFF_MIN_MS  15
#define LBT_BACKOFF_SPAN_MS 85
#define LBT_MAX_DEFERS      20 /* a busy (or broken) CAD must not mute us */

/* One CAD on the RX parameter set; RX must be disarmed and radio_mtx held.
 * True = activity. DIO1 stays unmapped for the CAD IRQs and the status is
 * polled (4 symbols at SF9 is ~16 ms). A CAD that never reports done counts
 * as clear. Any command after the driver's sleep turns the antenna switch
 * back on (SX126xCheckDeviceReady), so P0.03 is up for the CAD too.
 */
static bool lbt_busy_locked(void)
{
	if (lora_config(lora_dev, &rx_cfg) != 0) {
		return false;
	}

	SX126xSetDioIrqParams(SX_IRQ_CAD_DONE | SX_IRQ_CAD_DETECTED, 0, 0, 0);
	SX126xClearIrqStatus(0xFFFF);
	SX126xSetCadParams(SX_CAD_04_SYMBOL, RF_SF + 14, 10, SX_CAD_ONLY, 0);
	SX126xSetCad();

	uint16_t irq = 0;

	for (int i = 0; i < 30; i++) {
		k_sleep(K_MSEC(2));
		irq = SX126xGetIrqStatus();
		if (irq & SX_IRQ_CAD_DONE) {
			break;
		}
	}

	SX126xClearIrqStatus(0xFFFF);
	SX126xSetStandby(SX_STDBY_RC);

	return (irq & SX_IRQ_CAD_DONE) && (irq & SX_IRQ_CAD_DETECTED);
}

static void radio_unwedge(void)
{
	SX126xClearIrqStatus(0xFFFF);
	LOG_WRN("radio IRQ latch cleared (DIO1 unwedge)");
}

/* Transmits one already-wrapped line. Caller must hold radio_mtx and must have
 * disarmed RX. Paces afterwards when `pace` is set.
 */
static int emit_raw(const char *line, bool pace)
{
	/* The pager fleet parses each LoRa payload as a text line and needs the
	 * trailing '\n' to terminate it (their lora_emit appends one, and their
	 * RX loop only completes a line on '\n'/'\r'). Without it our packets
	 * reach the DX-LR02 silicon but sit forever in the pager's line buffer
	 * — proven on hardware 2026-08-06 at point-blank range.
	 */
	static char frame[LINE_BUF_SZ + 1];
	size_t len = strlen(line);

	memcpy(frame, line, len);
	frame[len++] = '\n';

	int err = lora_send(lora_dev, (uint8_t *)frame, len);

	if (err) {
		LOG_ERR("transmit failed (err %d): %s", err, line);
		if (err == -EAGAIN) {
			/* TxDone never arrived. Clearing the chip-side latch
			 * (below) is sometimes enough, but on hardware the MCU
			 * side of the DIO1 interrupt can be wedged too, and the
			 * only reliable recovery observed is a reboot — see
			 * consecutive-failure handling in emit_line().
			 */
			radio_unwedge();
		}
		return err;
	}

	LOG_DBG(">>> %s", line);

	if (pace) {
		k_sleep(K_MSEC(packet_delay_ms(len)));
	}
	return 0;
}

/* Reboot when transmission has failed this many times in a row. The wedge
 * that motivates this (DIO1 interrupt dead at the MCU level, radio deaf-mute,
 * chip itself healthy on SPI) survives every chip-side recovery we tried and
 * only a reset clears it. Node ids live in NVS and the CS peer re-connects on
 * its own (both verified on hardware 2026-08-06), so a 2-second reboot is far
 * cheaper than a silently dead radio in a 15-node fleet.
 */
#define TX_FAILURES_BEFORE_REBOOT 3

/* Wraps a protocol line in the relay envelope and transmits it. Handles the
 * whole listen → transmit → listen cycle, so it is safe to call from any
 * thread that is not already holding radio_mtx.
 */
static int emit_wrapped(const char *wrapped, bool pace, bool lbt);

static int emit_line(const char *line, uint8_t ttl, bool pace)
{
	char wrapped[LINE_BUF_SZ];

	ttl = MIN(ttl, (uint8_t)atomic_get(&mesh_ttl));

	k_mutex_lock(&radio_mtx, K_FOREVER);

	int err = relay_wrap(wrapped, sizeof(wrapped), line, ttl);

	k_mutex_unlock(&radio_mtx);

	if (err < 0) {
		LOG_ERR("line too long to wrap: %s", line);
		return err;
	}
	if (strncmp(line, "!RB\t", 4) == 0 || strncmp(line, "!RS\t", 4) == 0) {
		infra_until_ms = k_uptime_get() + INFRA_HOLD_MS; /* §10 v1.21 */
	}
	return emit_wrapped(wrapped, pace, false);
}

/* Transmits one already-enveloped frame: our own (from emit_line) or a
 * forward. `lbt` runs a CAD first, with non-persistent backoff - the relay
 * role's §8 rule; this firmware's own lines keep their old no-CAD path.
 */
static int emit_wrapped(const char *wrapped, bool pace, bool lbt)
{
	int err;

	k_mutex_lock(&radio_mtx, K_FOREVER);

	rx_disarm();

	for (int defers = 0; lbt && defers < LBT_MAX_DEFERS && lbt_busy_locked(); defers++) {
		lbt_defer_count++;
		rx_arm(); /* the backoff listens */
		k_sleep(K_MSEC(LBT_BACKOFF_MIN_MS + sys_rand32_get() % LBT_BACKOFF_SPAN_MS));
		rx_disarm();
	}

	/* A packet that finished arriving between disarm and here leaves its IRQ
	 * latched with nobody listening; clear it so TxDone starts from a clean
	 * slate instead of a stuck-high DIO1. Silent — this runs on every
	 * transmit; the loud variant is reserved for the failure path.
	 */
	SX126xClearIrqStatus(0xFFFF);

	err = lora_config(lora_dev, &tx_cfg);
	if (err) {
		LOG_ERR("TX config failed (err %d)", err);
		goto out;
	}

	err = emit_raw(wrapped, pace);

out:
	rx_arm();
	k_mutex_unlock(&radio_mtx);

	static int consecutive_tx_failures;

	/* Any failure counts, not only the TxDone timeout: a radio that came
	 * up half-alive fails `lora_config` with -EIO instead, and no -EAGAIN
	 * ever arrives to reboot it.
	 */
	if (err != 0) {
		consecutive_tx_failures++;
		if (consecutive_tx_failures >= TX_FAILURES_BEFORE_REBOOT) {
			LOG_ERR("radio wedged (%d TX failures in a row) — rebooting",
				consecutive_tx_failures);
			LOG_PANIC(); /* flush the log ring before we vanish */
			sys_reboot(SYS_REBOOT_COLD);
		}
	} else if (err == 0) {
		consecutive_tx_failures = 0;
	}
	return err;
}

/* ── Transmit path ──────────────────────────────────────────────────────── */

/* Splits `body` into chunks of at most max_bytes, never cutting a UTF-8
 * sequence in half — a chunk that ended mid-codepoint would render as a
 * replacement character on the far side and corrupt the reassembled string.
 */
static void send_chunked(const char *body, size_t len, size_t max_bytes)
{
	size_t i = 0;

	while (i < len) {
		size_t end = i;
		size_t bytes = 0;

		while (end < len) {
			uint8_t b = (uint8_t)body[end];
			int sz = 1;

			if ((b & 0xE0) == 0xC0) {
				sz = 2;
			} else if ((b & 0xF0) == 0xE0) {
				sz = 3;
			} else if ((b & 0xF8) == 0xF0) {
				sz = 4;
			}

			if (bytes + sz > max_bytes) {
				break;
			}
			if (end + sz > len) {
				break;
			}
			bytes += sz;
			end += sz;
		}

		/* Malformed input: no whole codepoint fit. Emit one byte so the
		 * loop cannot stall.
		 */
		if (end == i) {
			end = i + 1;
		}

		char chunk[LORA_MAX_LINE_BYTES + 1];
		size_t n = end - i;

		memcpy(chunk, body + i, n);
		chunk[n] = '\0';

		emit_line(chunk, RELAY_TTL_MESH, true);
		i = end;
	}
}

/* Replaces newlines with the literal "[NL]" and trims. Returns the new
 * length, or (size_t)-1 if the escaped form does not fit.
 */
static size_t escape_newlines(const char *src, char *dst, size_t dst_sz)
{
	/* Trim leading and trailing whitespace, like the C++ String::trim(). */
	while (*src == ' ' || *src == '\t' || *src == '\r' || *src == '\n') {
		src++;
	}

	size_t src_len = strlen(src);

	while (src_len > 0 && (src[src_len - 1] == ' ' || src[src_len - 1] == '\t' ||
			       src[src_len - 1] == '\r' || src[src_len - 1] == '\n')) {
		src_len--;
	}

	size_t o = 0;

	for (size_t i = 0; i < src_len; i++) {
		if (src[i] == '\n') {
			if (o + 4 >= dst_sz) {
				return (size_t)-1;
			}
			memcpy(dst + o, "[NL]", 4);
			o += 4;
		} else {
			if (o + 1 >= dst_sz) {
				return (size_t)-1;
			}
			dst[o++] = src[i];
		}
	}

	dst[o] = '\0';
	return o;
}

static void tx_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	static struct tx_item item;
	/* Worst case every byte is a newline and becomes the 4-byte "[NL]". */
	static char body[LORA_MSG_MAX_BYTES * 4 + 1];

	while (true) {
		k_msgq_get(&tx_q, &item, K_FOREVER);

		size_t body_len = escape_newlines(item.text, body, sizeof(body));

		if (body_len == (size_t)-1) {
			LOG_ERR("message too long after [NL] escaping, dropped");
			continue;
		}

		/* §5 (v1.19): the gate closes before the SOF leaves and opens
		 * after the EOF has, so every other originator on this node —
		 * housekeeping, the CS bridge, the shell — sees one frame, not
		 * a window between packets.
		 */
		my_frame_open_ms = k_uptime_get();
		atomic_set(&my_frame_open, 1);

		LOG_INF(">>> SOF (%zu bytes)", body_len);
		emit_line("[SOF]", RELAY_TTL_MESH, true);

		if (body_len == 0) {
			/* Empty message: the SOF/EOF pair alone. */
		} else if (body_len > LORA_MAX_LINE_BYTES) {
			send_chunked(body, body_len, LORA_MAX_LINE_BYTES);
		} else {
			emit_line(body, RELAY_TTL_MESH, true);
		}

		emit_line("[EOF]", RELAY_TTL_MESH, true);
		atomic_set(&my_frame_open, 0);
		LOG_INF(">>> EOF");

		/* Anything the shell parked during the frame goes out now, before
		 * the next queued message can open another one. Paced like the
		 * chunks were: back-to-back packets are what the relay drops.
		 */
		struct line_item parked;

		while (k_msgq_get(&line_q, &parked, K_NO_WAIT) == 0) {
			emit_line(parked.line, parked.ttl, true);
			LOG_INF(">>> (parked) %s", parked.line);
		}

		/* Our own transmission proves the radio works; treat it as a
		 * beacon for pacing purposes.
		 */
		last_hb_tx_ms = k_uptime_get();
	}
}

int lora_link_send(const char *text)
{
	if (strlen(text) >= LORA_MSG_MAX_BYTES) {
		return -EMSGSIZE;
	}

	static struct tx_item item;

	strncpy(item.text, text, sizeof(item.text) - 1);
	item.text[sizeof(item.text) - 1] = '\0';

	if (k_msgq_put(&tx_q, &item, K_NO_WAIT) != 0) {
		LOG_WRN("TX queue full, message dropped");
		return -ENOMSG;
	}

	return 0;
}

int lora_link_send_line(const char *line)
{
	return lora_link_send_line_ttl(line, RELAY_TTL_MESH);
}

int lora_link_send_line_ttl(const char *line, uint8_t ttl)
{
	if (strlen(line) > LORA_MAX_LINE_BYTES || strchr(line, '\n') != NULL) {
		return -EMSGSIZE;
	}
	if (ttl < 1 || ttl > RELAY_TTL_MESH) {
		return -EINVAL;
	}

	/* §5 (v1.19): this is where a host-side originator meets the rule. The
	 * edge-router daemon injects its L1 (!RB, !GA, !BC…) through the shell
	 * and has no idea a chat frame is in flight — the node is two processes
	 * but one transmitter. The line is parked for tx_thread to send the
	 * moment its EOF is out. Not waited for: this runs on the shell thread,
	 * and a shell that sleeps stops draining the UART ring (64 B), so the
	 * daemon's *next* line would be the casualty instead.
	 */
	if (lora_link_frame_open()) {
		struct line_item item = { .ttl = ttl };

		strncpy(item.line, line, sizeof(item.line) - 1);
		if (k_msgq_put(&line_q, &item, K_NO_WAIT) != 0) {
			LOG_WRN("own frame open and the line queue is full, "
				"dropped: %s", line);
			return -EAGAIN;
		}
		LOG_INF("own frame open — parked until EOF: %s", line);
		return 0;
	}

	return emit_line(line, ttl, false);
}

uint8_t lora_link_last_ttl(void)
{
	return last_rx_ttl;
}

/* ── Neighbour table ────────────────────────────────────────────────────── */

static void neighbor_seen(const char *id, int16_t rssi, bool rssi_valid)
{
	int64_t now = k_uptime_get();
	int free_slot = -1;

	for (int i = 0; i < CONFIG_APP_LORA_NEIGHBOR_MAX; i++) {
		if (neighbors[i].valid && strcmp(neighbors[i].id, id) == 0) {
			neighbors[i].last_seen_ms = now;
			if (rssi_valid) {
				neighbors[i].rssi_reported = rssi;
				neighbors[i].rssi_valid = true;
			}
			return;
		}
		if (!neighbors[i].valid && free_slot < 0) {
			free_slot = i;
		}
	}

	if (free_slot < 0) {
		return;
	}

	strncpy(neighbors[free_slot].id, id, NODE_ID_MAX_BYTES);
	neighbors[free_slot].id[NODE_ID_MAX_BYTES] = '\0';
	neighbors[free_slot].last_seen_ms = now;
	neighbors[free_slot].rssi_reported = rssi;
	neighbors[free_slot].rssi_valid = rssi_valid;
	neighbors[free_slot].valid = true;

	LOG_INF("new neighbour \"%s\" (reported rssi %d dBm)", id, rssi);
}

static void neighbor_purge_stale(int64_t now)
{
	for (int i = 0; i < CONFIG_APP_LORA_NEIGHBOR_MAX; i++) {
		if (neighbors[i].valid &&
		    (now - neighbors[i].last_seen_ms) > CONFIG_APP_LORA_HB_TIMEOUT_S * 1000) {
			LOG_INF("neighbour \"%s\" timed out", neighbors[i].id);
			neighbors[i].valid = false;
		}
	}
}

void lora_link_foreach_neighbor(lora_neighbor_cb cb, void *user_data)
{
	int64_t now = k_uptime_get();

	for (int i = 0; i < CONFIG_APP_LORA_NEIGHBOR_MAX; i++) {
		if (!neighbors[i].valid) {
			continue;
		}

		struct lora_neighbor n = {
			.id = neighbors[i].id,
			.age_ms = (uint32_t)(now - neighbors[i].last_seen_ms),
			.rssi_reported = neighbors[i].rssi_reported,
			.rssi_valid = neighbors[i].rssi_valid,
		};

		cb(&n, user_data);
	}
}

/* ── Receive path ───────────────────────────────────────────────────────── */

static void rx_callback(const struct device *dev, uint8_t *data, uint16_t size, int16_t rssi,
			int8_t snr, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(user_data);

	struct rx_item item;

	if (size == 0) {
		return;
	}

	item.len = MIN(size, (uint16_t)(sizeof(item.data) - 1));
	memcpy(item.data, data, item.len);
	item.data[item.len] = '\0';
	item.rssi = rssi;
	item.snr = snr;

	if (k_msgq_put(&rx_q, &item, K_NO_WAIT) != 0) {
		LOG_WRN("RX queue full, packet dropped");
	}
}

/* Turns every "[NL]" back into a newline, in place. */
static void unescape_newlines(char *s)
{
	char *r = s;
	char *w = s;

	while (*r) {
		if (strncmp(r, "[NL]", 4) == 0) {
			*w++ = '\n';
			r += 4;
		} else {
			*w++ = *r++;
		}
	}
	*w = '\0';
}

static void deliver_message(const char *reason)
{
	if (rx_msg_len == 0) {
		return;
	}

	rx_msg[rx_msg_len] = '\0';
	unescape_newlines(rx_msg);

	LOG_INF("<<< MSG (%zu bytes, %u chunks)%s", strlen(rx_msg), rx_chunk_count, reason);

	if (cb_msg) {
		cb_msg(rx_msg);
	}

	rx_msg_len = 0;
	rx_chunk_count = 0;
}

static void frame_reset(int64_t now)
{
	rx_msg_len = 0;
	in_frame = true;
	strncpy(frame_src, last_rx_src, sizeof(frame_src) - 1);
	rx_sof_ms = now;
	rx_chunk_count = 0;
	rx_last_line_ms = now;
}

static void mark_link_alive(int64_t now)
{
	last_hb_rx_ms = now;

	if (!link_connected) {
		link_connected = true;
		if (cb_conn) {
			cb_conn(true);
		}
	}
}

/* ── §8a autonomous observation (v1.15) ──────────────────────────────────
 *
 * The edge daemon computes reservations and pushes `pager hold`, but a
 * daemon-less node (P11, any bare reflector) has nobody to push for it.
 * So the firmware also observes stream announces and chunks directly and
 * sets the same hold — the two paths meet in lora_link_hold_beacons(),
 * which keeps the max.  The one-own-period cap in beacon_deferred() stays
 * the DoS boundary either way.
 */
#define NAV_TOA_VOICE_MS 1260  /* 215 B voice chunk @ SF9 */
#define NAV_TOA_TEXT_MS   530  /* ~79 B text stream frame @ SF9 */
#define NAV_RESERVE_MAX_MS (60 * 1000)

static uint32_t voice_chunks_heard;

/* Field-bounded base36 (uppercase) — must stop at the tab: v1.13 appends a
 * free-text caption as !VA's 7th field, and a parser that ran to end of
 * line would eat it. */
static long nav_field_b36(const char *line, int field)
{
	const char *p = line;

	while (field-- > 0) {
		p = strchr(p, '\t');
		if (p == NULL) {
			return -1;
		}
		p++;
	}

	long v = 0;
	bool any = false;

	for (; *p != '\0' && *p != '\t'; p++) {
		int d;

		if (*p >= '0' && *p <= '9') {
			d = *p - '0';
		} else if (*p >= 'A' && *p <= 'Z') {
			d = *p - 'A' + 10;
		} else {
			return -1;
		}
		v = v * 36 + d;
		any = true;
		if (v > 0xFFFF) {
			return -1;
		}
	}
	return any ? v : -1;
}

static void nav_hold(int64_t ms)
{
	if (ms > NAV_RESERVE_MAX_MS) {
		ms = NAV_RESERVE_MAX_MS;
	}
	if (ms > 0) {
		lora_link_hold_beacons((int32_t)ms);
	}
}

static void nav_observe(const char *line, uint8_t ttl)
{
	long n;

	/* reserve ≈ n × ToA(max frame) × (1 + 1.3 × ttl) */
	if (strncmp(line, "!VA\t", 4) == 0) {
		n = nav_field_b36(line, 3);
		if (n > 0) {
			nav_hold(n * NAV_TOA_VOICE_MS * (10 + 13 * ttl) / 10);
		}
	} else if (strncmp(line, "!GR\t", 4) == 0) {
		n = nav_field_b36(line, 2);
		if (n > 0) {
			nav_hold(n * NAV_TOA_TEXT_MS * (10 + 13 * ttl) / 10);
		}
	} else if (strncmp(line, "!BR\t", 4) == 0) {
		n = nav_field_b36(line, 3);
		if (n > 0) {
			nav_hold(n * NAV_TOA_TEXT_MS * (10 + 13 * ttl) / 10);
		}
	} else if (strncmp(line, "!GD\t", 4) == 0 || strncmp(line, "!BD\t", 4) == 0 ||
		   strncmp(line, "!VT\t", 4) == 0) {
		nav_hold(3 * NAV_TOA_TEXT_MS);
	}
}

/* 32-bit FNV-1a, the hash the whole fleet derives reply slots from (§8) —
 * the same function relay.c keeps private for dedup keys; relay.h is
 * byte-identical across repos, so it is not exported from there.
 */
static uint32_t fnv1a32(const char *s)
{
	uint32_t h = 2166136261u;

	for (; *s != '\0'; s++) {
		h ^= (uint8_t)*s;
		h *= 16777619u;
	}
	return h;
}

/* ── §10 link check (BLE_LINK v1.5 PING) ───────────────────────────────── */

/* A wrapped PING, for the airtime sums: "R|P10|4294967295|3|PING\t<seq>\t<id>\t<dst>". */
static uint32_t ping_toa_ms(void)
{
	return lora_link_toa_ms((uint16_t)(20 + 10 + strlen(node_cfg_node_id()) + 4));
}

/* Two hops out over the grid, the PONG hold (§8: 4 x ToA), two hops back. */
static uint32_t ping_rtt_floor_ms(void)
{
	uint32_t toa = ping_toa_ms();
	uint32_t two_hops = toa * (20 + 45 * (grid_r_n() - 1)) / 10;

	return 2 * two_hops + 4 * toa;
}

uint16_t lora_link_ping_floor_s(void)
{
	return (uint16_t)((ping_rtt_floor_ms() + 999) / 1000);
}

/* Deadline per seq (§10): (1 + 4 + 3 x (S - 1) + 1) x ToA_ping - an
 * infrastructure responder (router, anchor) answers in its slot of the §8
 * reply grid, S = 8 - or the grid round trip if that is longer; plus one
 * frame the responder may have parked the PONG behind (§5 v1.19), and slack.
 */
#define PING_REPLY_SLOTS 8

static int64_t ping_deadline_ms(int64_t tx_ms)
{
	uint32_t grid = (6 + 3 * (PING_REPLY_SLOTS - 1)) * ping_toa_ms();

	return tx_ms + MAX(ping_rtt_floor_ms(), grid) + 2 * lora_link_toa_ms(80) + 1000;
}

int lora_link_ping_start(const char *dst, uint16_t n, uint16_t cadence_s)
{
	if (!ready) {
		return -ENODEV;
	}
	if (!relay_src_valid(dst) || strcmp(dst, node_cfg_node_id()) == 0 || n == 0) {
		return -EINVAL;
	}
	if (cadence_s < lora_link_ping_floor_s()) {
		return -ERANGE;
	}

	k_mutex_lock(&ping_mtx, K_FOREVER);
	memset(&pt, 0, sizeof(pt));
	strcpy(pt.dst, dst);
	pt.n = n;
	pt.cadence_ms = (uint32_t)cadence_s * 1000;
	pt.next_ms = k_uptime_get();
	pt.on = true;
	k_mutex_unlock(&ping_mtx);

	LOG_INF("link check: %u PINGs to %s every %u s", n, dst, cadence_s);
	return 0;
}

void lora_link_ping_stop(void)
{
	k_mutex_lock(&ping_mtx, K_FOREVER);
	pt.on = false;
	k_mutex_unlock(&ping_mtx);
	LOG_INF("link check stopped");
}

bool lora_link_ping_running(void)
{
	return pt.on;
}

/* A signed decimal that fills its whole field, within +-lim. */
static bool field_int(const char *s, int lim, int *out)
{
	char *end;
	long v = strtol(s, &end, 10);

	if (end == s || *end != '\0' || v < -lim || v > lim) {
		return false;
	}
	*out = (int)v;
	return true;
}

/* PONG\t<seq>\t<id>[\t<rssi>\t<snr>] - §10 v1.26: the pair is optional and a
 * two-field PONG stays valid. Ours only when the envelope origin is the node
 * under test and the seq is one we sent; the id field may be a display name.
 */
static void ping_on_pong(const char *line, int64_t now)
{
	char buf[LORA_MAX_LINE_BYTES + 1];
	char *field[5] = { 0 };
	int nf = 0;

	strncpy(buf, line, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';
	for (char *p = buf; p != NULL && nf < 5;) {
		field[nf++] = p;
		p = strchr(p, '\t');
		if (p != NULL) {
			*p++ = '\0';
		}
	}

	int seq;

	if (nf < 3 || !field_int(field[1], 1000000, &seq) || seq < 1) {
		return;
	}

	struct lora_rng_row row = { .seq = (uint32_t)seq, .ok = true };
	int prssi, psnr;

	if (nf == 5 && field_int(field[3], 200, &prssi) && field_int(field[4], 50, &psnr)) {
		row.p_valid = true;
		row.prssi = (int16_t)prssi;
		row.psnr = (int8_t)psnr;
	}

	bool ours = false;

	k_mutex_lock(&ping_mtx, K_FOREVER);
	if (pt.dst[0] != '\0' && strcmp(last_rx_src, pt.dst) == 0) {
		for (int i = 0; i < PING_PEND_N; i++) {
			struct ping_pend *pp = &pt.pend[i];

			if (!pp->used || pp->seq != row.seq) {
				continue;
			}
			ours = true;
			row.late = pp->missed;
			row.rtt_ms = (uint32_t)(now - pp->tx_ms);
			pp->used = false; /* one row per (dst, seq): relayed copies are deduped */
			if (!row.late) {
				pt.okn++;
			}
			break;
		}
		strcpy(row.dst, pt.dst);
		row.n = pt.sent;
		row.okn = pt.okn;
	}
	k_mutex_unlock(&ping_mtx);

	if (!ours) {
		return;
	}

	row.rssi = last_rssi;
	row.snr = last_snr;
	row.ttl = last_rx_ttl;
	row.hops = (int8_t)(RELAY_TTL_MESH - last_rx_ttl);

	LOG_INF("PONG #%u from %s%s: here %d dBm / %d dB, there %s%d dBm / %d dB, hops %d, "
		"rtt %u ms", row.seq, row.dst, row.late ? " (late)" : "", row.rssi, row.snr,
		row.p_valid ? "" : "~", row.prssi, row.psnr, row.hops, row.rtt_ms);
	if (cb_rng) {
		cb_rng(&row);
	}
}

/* Misses whose deadline passed, and the end of the test. ping_mtx held;
 * rows are reported by the caller after unlocking.
 */
static int ping_expire_locked(int64_t now, struct lora_rng_row *rows, int max)
{
	int k = 0;

	for (int i = 0; i < PING_PEND_N && k < max; i++) {
		struct ping_pend *pp = &pt.pend[i];

		if (!pp->used || pp->missed || pp->deadline_ms == 0 || now < pp->deadline_ms) {
			continue;
		}
		pp->missed = true; /* kept: a PONG after this is late, not noise */
		rows[k] = (struct lora_rng_row){ .seq = pp->seq, .n = pt.sent, .okn = pt.okn,
						 .hops = -1 };
		strcpy(rows[k].dst, pt.dst);
		k++;
	}

	if (pt.on && pt.sent >= pt.n) {
		bool open = false;

		for (int i = 0; i < PING_PEND_N; i++) {
			open |= pt.pend[i].used && !pt.pend[i].missed;
		}
		if (!open) {
			pt.on = false;
			LOG_INF("link check %s done: %u of %u answered on time", pt.dst, pt.okn,
				pt.sent);
		}
	}
	return k;
}

/* A slot for the seq about to go out: a free one, else the oldest. */
static struct ping_pend *ping_slot_locked(void)
{
	struct ping_pend *best = &pt.pend[0];

	for (int i = 0; i < PING_PEND_N; i++) {
		if (!pt.pend[i].used) {
			return &pt.pend[i];
		}
		if (pt.pend[i].tx_ms < best->tx_ms) {
			best = &pt.pend[i];
		}
	}
	return best;
}

/* One housekeeping step of the link check: report misses, send the next
 * PING when due. Not inside our own frame (§5 v1.19).
 */
static void ping_tick(int64_t now)
{
	struct lora_rng_row misses[PING_PEND_N];
	char line[LORA_MAX_LINE_BYTES + 1];
	struct ping_pend *ping = NULL;

	k_mutex_lock(&ping_mtx, K_FOREVER);
	int nmiss = ping_expire_locked(now, misses, ARRAY_SIZE(misses));

	if (pt.on && pt.sent < pt.n && now >= pt.next_ms && !lora_link_frame_open()) {
		pt.sent++;
		pt.next_ms = now + pt.cadence_ms;
		ping = ping_slot_locked();
		*ping = (struct ping_pend){ .used = true, .seq = pt.sent };
		snprintf(line, sizeof(line), "PING\t%u\t%s\t%s", (unsigned int)pt.sent,
			 node_cfg_node_id(), pt.dst);
	}
	k_mutex_unlock(&ping_mtx);

	for (int i = 0; i < nmiss; i++) {
		LOG_INF("PING #%u to %s: no PONG by the deadline", misses[i].seq, misses[i].dst);
		if (cb_rng) {
			cb_rng(&misses[i]);
		}
	}

	if (ping != NULL) {
		(void)emit_line(line, RELAY_TTL_MESH, false);
		LOG_INF(">>> %s", line);
		/* scored from when it left the radio, not when it was due */
		int64_t t = k_uptime_get() - lora_link_toa_ms((uint16_t)(strlen(line) + 20));

		k_mutex_lock(&ping_mtx, K_FOREVER);
		ping->tx_ms = t;
		ping->deadline_ms = ping_deadline_ms(t);
		k_mutex_unlock(&ping_mtx);
	}
}

static void process_rx_line(const char *line)
{
	int64_t now = k_uptime_get();

	if (strcmp(line, "[SOF]") == 0) {
		/* A new SOF while still mid-frame means the previous EOF was
		 * lost. Flush what we have rather than discarding it.
		 */
		if (in_frame && rx_chunk_count > 0) {
			LOG_WRN("new SOF mid-frame, forcing EOF on the previous message");
			deliver_message(" [forced]");
		}
		frame_reset(now);
		LOG_DBG(">>> SOF received");
		mark_link_alive(now);
		return;
	}

	if (strcmp(line, "[EOF]") == 0) {
		in_frame = false;
		if (rx_msg_len > 0) {
			LOG_DBG("frame took %lld ms", now - rx_sof_ms);
			deliver_message("");
		} else {
			LOG_DBG("<<< EOF on an empty frame (SOF probably dropped)");
		}
		mark_link_alive(now);
		return;
	}

	/* Range test: answer a PING with a PONG carrying the same sequence.
	 *
	 * The reply is deliberately delayed. A relay within earshot is
	 * forwarding this same PING right now; replying immediately collides
	 * with that forward and is missed by the half-duplex relay, which in
	 * practice loses every single PONG whenever a relay is present. Waiting
	 * roughly four airtimes lets the forwarding finish so the PONG lands on
	 * a clear channel. With no relay around it just arrives slightly later,
	 * still well inside the 5 s range-test interval.
	 */
	if (strncmp(line, "PING\t", 5) == 0) {
		/* PING\t<seq>[\t<from>[\t<dst>]] - §10 v1.21. Addressed: only
		 * <dst> answers. Broadcast: only infrastructure answers. Every
		 * other node stays silent - on 2026-10-14 P51's PING to P50 got
		 * a PONG from this anchor instead, and our reply plus the relay's
		 * forward of it took the channel from the pair under test.
		 */
		char pbuf[LORA_MAX_LINE_BYTES + 1];
		char *field[4] = { 0 };
		int nf = 0;

		strncpy(pbuf, line, sizeof(pbuf) - 1);
		pbuf[sizeof(pbuf) - 1] = '\0';
		for (char *p = pbuf; p != NULL && nf < 4;) {
			field[nf++] = p;
			p = strchr(p, '\t');
			if (p != NULL) {
				*p++ = '\0';
			}
		}

		long seq = strtol(field[1] ? field[1] : "0", NULL, 10);
		bool addressed = nf >= 4 && field[3][0] != '\0' && field[3][0] != '-';

		if (addressed) {
			if (strcmp(field[3], node_cfg_node_id()) != 0 &&
			    strcmp(field[3], node_cfg_sender_id()) != 0) {
				LOG_DBG("PING #%ld for %s, not us", seq, field[3]);
				mark_link_alive(now);
				return;
			}
		} else if (now >= infra_until_ms) {
			LOG_DBG("broadcast PING #%ld: not infrastructure, staying quiet", seq);
			mark_link_alive(now);
			return;
		}

		range_last_seq = (int32_t)seq;
		pong_rssi = last_rssi;
		pong_snr = last_snr;

		/* §8: 4 x ToA of the frame we actually received, then OUR slot.
		 *
		 * The slot is what was missing: two of these boards on one desk
		 * held for the identical 4 x ToA(40) and answered on the same
		 * tick, every time, and the T-Deck decoded neither (1 PONG in
		 * 22, 2026-09-10). The one PING P10 did hear P11 answer was the
		 * one PING P10 itself failed to parse and so stayed quiet for.
		 *
		 * A 1 x ToA grid (FNV-1a mod 4, the router formula) did not fix
		 * it: slots one airtime apart minus a PONG minus the 100 ms
		 * housekeeping tick left no guard, and three receivers agreed —
		 * T-Deck P10 6/54 P11 1/54, E01 P10 2/27 P11 0/27, P10 hearing
		 * P11 1/54.
		 *
		 * 2 x ToA (2026-09-11 13:05, PING 47) fixed P10 (34 = E01's 34)
		 * and not P11 (9/47), and the cross-tab named the killer: P11
		 * survived only the PINGs F00 did not answer (F00 yes: 2 of 33;
		 * F00 no: 7 of 14). F00's PONG ends at 1.68 s, RBB forwards it
		 * at once, and that copy lands at ~2.0 s — inside P11's slot.
		 * A slot must therefore clear the previous reply AND the relay's
		 * forward of it: 3 x ToA. mod 8 stays so seven responders do
		 * not share four slots (mod 4 puts P11, F00 and RBB in one).
		 *
		 * ToA is of the frame actually received — a 30 B PING, so one
		 * unit is 255 ms: P11 (slot 1) answers ~2.0 s after the PING
		 * starts, P10 (slot 6) ~6.1 s, slot 7 ~6.9 s. A receiver's
		 * deadline must be ~7.5 s at 30 B and scale with ToA.
		 * v1.20 candidate; E01 (mod 4, 1 x ToA) stays until it lands.
		 */
		uint32_t toa = lora_link_toa_ms(last_rx_len ? last_rx_len : 40);
		uint32_t slot = fnv1a32(node_cfg_node_id()) % 8;
		uint32_t hold = toa * 4 + toa * 3 * slot;

		hold = MAX(hold, 600u);
		pong_due_ms = now + hold;
		pong_pending = true;

		LOG_INF("PING #%ld, replying in %u ms (slot %u)", seq, hold, slot);
		if (cb_pong) {
			cb_pong((int)seq, last_rx_src, last_rssi, last_snr);
		}
		mark_link_alive(now);
		return;
	}

	if (strncmp(line, "PONG\t", 5) == 0) {
		ping_on_pong(line, now);
		/* falls through: still delivered as a one-shot line, the edge
		 * daemon reads every PONG from the console
		 */
	}

	/* Beacon. Three historical shapes, all still accepted:
	 *   "HB"                        oldest, no id
	 *   "HB\t<id>"                  id only
	 *   "HB\t<id>\trssi=<v>"        id plus the sender's last RX RSSI
	 * This node also appends "\tcs=<metres>" when it has a Channel Sounding
	 * fix; older parsers stop at the rssi field and ignore the rest.
	 */
	if (strcmp(line, "HB") == 0 || strncmp(line, "HB\t", 3) == 0) {
		mark_link_alive(now);

		const char *p1 = strchr(line, '\t');

		if (p1 == NULL) {
			return;
		}

		char id[NODE_ID_MAX_BYTES + 1];
		const char *p2 = strchr(p1 + 1, '\t');
		size_t id_len = (p2 != NULL) ? (size_t)(p2 - (p1 + 1)) : strlen(p1 + 1);

		if (id_len == 0) {
			return;
		}
		id_len = MIN(id_len, (size_t)NODE_ID_MAX_BYTES);
		memcpy(id, p1 + 1, id_len);
		id[id_len] = '\0';

		/* The Seeed pager terminates its beacon with a newline, which
		 * would otherwise become part of the id and corrupt the
		 * neighbour table display and dedup key.
		 */
		while (id_len > 0 && (id[id_len - 1] == '\n' || id[id_len - 1] == '\r' ||
				      id[id_len - 1] == ' ')) {
			id[--id_len] = '\0';
		}
		if (id_len == 0) {
			return;
		}

		int16_t rssi = 0;
		bool has_rssi = false;

		if (p2 != NULL && strncmp(p2 + 1, "rssi=", 5) == 0) {
			rssi = (int16_t)strtol(p2 + 6, NULL, 10);
			has_rssi = true;
		}

		neighbor_seen(id, rssi, has_rssi);

		if (has_rssi) {
			LOG_INF("<<< beacon from \"%s\" (reported rssi %d dBm)", id, rssi);
		} else {
			LOG_INF("<<< beacon from \"%s\"", id);
		}
		return;
	}

	/* Inside a frame a bare line is that frame's text (§5) - but only a
	 * line from the node whose [SOF] opened it. Another node's one-shot
	 * (an !MSG, a PONG) arriving meanwhile is its own message, not a chunk.
	 */
	if (in_frame && strcmp(last_rx_src, frame_src) == 0) {
		size_t n = strlen(line);

		if (rx_msg_len + n < sizeof(rx_msg)) {
			memcpy(rx_msg + rx_msg_len, line, n);
			rx_msg_len += n;
			rx_chunk_count++;
			rx_last_line_ms = now;
			LOG_DBG("chunk #%u (+%zu B)", rx_chunk_count, n);
		} else {
			LOG_WRN("reassembly buffer full, chunk dropped");
		}
	} else {
		/* An unframed one-off line. Deliver it as its own message. */
		static char one_shot[LINE_BUF_SZ];

		strncpy(one_shot, line, sizeof(one_shot) - 1);
		one_shot[sizeof(one_shot) - 1] = '\0';
		unescape_newlines(one_shot);

		if (cb_msg) {
			cb_msg(one_shot);
		}
	}

	mark_link_alive(now);
}

/* ── §6 forward grid (v1.26) and directed forwarding (v1.27) ───────────── */

static void direct_note(const char *src, int64_t now)
{
	int slot = 0;

	for (int i = 0; i < DIRECT_N; i++) {
		if (strcmp(direct[i].src, src) == 0) {
			slot = i;
			break;
		}
		if (direct[i].ms < direct[slot].ms) {
			slot = i; /* the oldest, if src is new */
		}
	}
	strncpy(direct[slot].src, src, sizeof(direct[slot].src) - 1);
	direct[slot].ms = now;
}

static bool heard_direct(const char *id, int64_t now)
{
	for (int i = 0; i < DIRECT_N; i++) {
		if (direct[i].ms != 0 && strcmp(direct[i].src, id) == 0) {
			return now - direct[i].ms < DIRECT_FRESH_MS;
		}
	}
	return false;
}

/* §6 v1.26 overhear suppression: another relay's forward of a frame we hold
 * for our slot (same key, lower ttl), heard strongly enough that its
 * coverage is ours, cancels our copy. A weak copy is a distant relay with
 * different coverage - that is why there are two - and does not. A
 * directed wait (v1.27) is cancelled by any copy.
 */
static void fwd_overheard(const struct relay_hdr *hdr, int16_t rssi)
{
	k_mutex_lock(&fwd_mtx, K_FOREVER);
	for (int i = 0; i < FWD_PEND_N; i++) {
		struct fwd_pend *p = &fwdp[i];

		if (p->used && p->pktid == hdr->pktid && strcmp(p->src, hdr->src) == 0 &&
		    (p->any_copy || (hdr->ttl < p->ttl_in && rssi >= FWD_SUPPRESS_DBM))) {
			p->used = false;
			fwd_supp++;
			LOG_INF("fwd %s/%u cancelled: overheard at ttl %u, %d dBm", p->src,
				(unsigned int)p->pktid, hdr->ttl, rssi);
		}
	}
	k_mutex_unlock(&fwd_mtx);
}

/* !MSG / !ACK carry their destination in the first field. */
static bool addressed_dst(const char *orig, char dst[4])
{
	if ((strncmp(orig, "!MSG\t", 5) != 0 && strncmp(orig, "!ACK\t", 5) != 0) ||
	    strlen(orig) < 9 || orig[8] != '\t') {
		return false;
	}
	memcpy(dst, orig + 5, 3);
	dst[3] = '\0';
	return true;
}

/* Schedule the forward into our grid slot. Never blocks - it leaves from
 * the housekeeping thread (§8 v1.26: a scheduled slot is not a hold).
 *
 * Addressed frames (§6 v1.27): if we are the destination there is nobody
 * further to reach, so no forward. If we heard the destination's HB in the
 * last 10 min, our own slot as usual; if not, slot r + R - after the whole
 * grid, still a slot nobody else holds - and any copy heard before then
 * cancels ours, because someone nearer the destination is carrying it.
 */
static void fwd_schedule(const struct relay_hdr *hdr, size_t frame_bytes, int64_t t_rx)
{
	char dst[4];
	bool addressed = addressed_dst(hdr->orig, dst);

	if (addressed && strcmp(dst, node_cfg_node_id()) == 0) {
		return;
	}

	struct fwd_pend f = { .used = true, .pktid = hdr->pktid, .ttl_in = hdr->ttl };

	if (relay_forward(f.data, sizeof(f.data), hdr) <= 0) {
		fwd_drops++;
		return;
	}
	strncpy(f.src, hdr->src, sizeof(f.src) - 1);
	f.toa_ms = lora_link_toa_ms((uint16_t)frame_bytes);

	int r = (int)atomic_get(&grid_slot);
	uint32_t slot_ms = f.toa_ms * 3 / 2;

	/* A relay outside the grid forwards at once, as before it (§6):
	 * giving it slot R would put it on the slot-0 relay's directed slot.
	 */
	if (addressed && r >= 0 && !heard_direct(dst, t_rx)) {
		int k = (hdr->ttl >= RELAY_TTL_MESH ? 0 : grid_r_n() - 1) + r + grid_r_n();

		f.any_copy = true;
		f.at_ms = t_rx + (int64_t)slot_ms * k;
		f.give_up_ms = f.at_ms + slot_ms;
	} else if (r < 0) {
		f.at_ms = t_rx;
		f.give_up_ms = t_rx + FWD_MAX_AGE_MS;
	} else {
		/* Arrived already forwarded: the hop-1 slots may still be
		 * pending, so wait them out before ours.
		 */
		int k = hdr->ttl >= RELAY_TTL_MESH ? r : grid_r_n() - 1 + r;

		f.at_ms = t_rx + (int64_t)slot_ms * k;
		f.give_up_ms = f.at_ms + slot_ms;
	}

	k_mutex_lock(&fwd_mtx, K_FOREVER);
	struct fwd_pend *slot = NULL;

	for (int i = 0; i < FWD_PEND_N && slot == NULL; i++) {
		slot = fwdp[i].used ? NULL : &fwdp[i];
	}
	if (slot != NULL) {
		*slot = f;
	} else {
		fwd_drops++;
	}
	k_mutex_unlock(&fwd_mtx);
}

/* The earliest forward whose slot has come. With a grid slot: one CAD at
 * the slot (§6 v1.26); busy backs off up to ToA_rx / 2 and listens again,
 * and a forward that cannot start before the next slot is dropped. Without
 * one: the pre-grid CAD with backoff (§8 relay LBT). Not inside our own
 * [SOF]..[EOF] (§5 v1.19). One forward per tick.
 */
static void fwd_tick(int64_t now)
{
	static struct fwd_pend f;
	struct fwd_pend *due = NULL;

	if (lora_link_frame_open()) {
		return;
	}

	k_mutex_lock(&fwd_mtx, K_FOREVER);
	for (int i = 0; i < FWD_PEND_N; i++) {
		struct fwd_pend *p = &fwdp[i];

		if (!p->used) {
			continue;
		}
		if (now >= p->give_up_ms) {
			p->used = false;
			fwd_drops++;
			LOG_INF("fwd %s/%u dropped: missed its slot", p->src, (unsigned int)p->pktid);
			continue;
		}
		if (now >= p->at_ms && (due == NULL || p->at_ms < due->at_ms)) {
			due = p;
		}
	}
	if (due != NULL) {
		f = *due;
		due->used = false;
	}
	k_mutex_unlock(&fwd_mtx);

	if (due == NULL) {
		return;
	}

	if (atomic_get(&grid_slot) >= 0) {
		k_mutex_lock(&radio_mtx, K_FOREVER);
		rx_disarm();
		bool busy = lbt_busy_locked();

		rx_arm();
		k_mutex_unlock(&radio_mtx);

		if (busy) {
			lbt_defer_count++;
			f.at_ms = k_uptime_get() + sys_rand32_get() % MAX(f.toa_ms / 2, 1u);
			if (f.at_ms < f.give_up_ms) {
				k_mutex_lock(&fwd_mtx, K_FOREVER);
				int i = 0;

				while (i < FWD_PEND_N && fwdp[i].used) {
					i++;
				}
				if (i < FWD_PEND_N) {
					fwdp[i] = f;
				} else {
					fwd_drops++;
				}
				k_mutex_unlock(&fwd_mtx);
			} else {
				fwd_drops++;
				LOG_INF("fwd %s/%u dropped: channel busy to the next slot", f.src,
					(unsigned int)f.pktid);
			}
			return;
		}
		if (emit_wrapped(f.data, false, false) == 0) {
			fwd_count++;
			LOG_INF(">>> fwd %.60s", f.data);
		}
		return;
	}

	if (emit_wrapped(f.data, false, true) == 0) {
		fwd_count++;
		LOG_INF(">>> fwd %.60s", f.data);
	}
}

void lora_link_set_grid(int slot, uint8_t fwd_n)
{
	atomic_set(&grid_n, fwd_n);
	atomic_set(&grid_slot, (slot >= 0 && slot < fwd_n) ? slot : -1);
	if (slot >= 0 && slot < fwd_n) {
		LOG_INF("forward grid: slot %d of %u", slot, (unsigned int)fwd_n);
	} else {
		LOG_INF("forward grid: no slot, %u forwarder(s) deployed", (unsigned int)fwd_n);
	}
}

int lora_link_grid_slot(void)
{
	return (int)atomic_get(&grid_slot);
}

uint8_t lora_link_grid_fwd_n(void)
{
	return (uint8_t)atomic_get(&grid_n);
}

void lora_link_fwd_stats(uint32_t *suppressed)
{
	*suppressed = fwd_supp;
}

uint32_t lora_link_heard_count(void)
{
	return heard_count;
}

void lora_link_set_ping_callbacks(lora_rng_cb on_rng, lora_pong_cb on_pong)
{
	cb_rng = on_rng;
	cb_pong = on_pong;
}

void lora_link_last_info(struct lora_rx_info *info)
{
	memset(info, 0, sizeof(*info));
	strncpy(info->src, last_rx_src, sizeof(info->src) - 1);
	info->rssi = last_rssi;
	info->snr = last_snr;
	info->ttl = last_rx_ttl;
	info->hops = (last_rx_ttl >= 1 && last_rx_ttl <= RELAY_TTL_MESH)
			     ? (int8_t)(RELAY_TTL_MESH - last_rx_ttl)
			     : -1;
}

bool lora_link_ready(void)
{
	return ready;
}

/* Strips the relay envelope, drops our own echoes and duplicates, then
 * processes the original line.
 *
 * An untagged line is not legacy traffic here — it is RF corruption. All real
 * traffic on this mesh is wrapped, and with CRC configured off on the older
 * nodes a mangled packet can and does surface as a plausible-looking string.
 * Dropping it keeps garbage out of the [SOF]..[EOF] reassembly.
 */
static void rx_dispatch(const char *line)
{
	struct relay_hdr hdr;

	if (!relay_parse(line, &hdr)) {
		LOG_DBG("dropping untagged line (RF corruption): %s", line);
		return;
	}

	if (strcmp(hdr.src, node_cfg_node_id()) == 0) {
		return; /* our own packet, relayed back */
	}

	if (relay_seen_check(&relay_seen_state, hdr.src, hdr.pktid)) {
		/* already handled, direct or via a relay - but another relay's
		 * copy may cancel the forward we hold for our slot
		 */
		fwd_overheard(&hdr, last_rssi);
		return;
	}

	int64_t t_rx = k_uptime_get();

	heard_count++;

	if (strncmp(hdr.orig, "HB", 2) == 0) {
		direct_note(hdr.src, t_rx); /* HB is never relayed: heard directly */
	}

	/* Remember the arrival ttl alongside rssi/snr: hops = RELAY_TTL_MESH −
	 * ttl, which is how the edge router sizes a reply's ttl instead of
	 * flooding every answer at 3 (PROTOCOL.md v1.8 §8).
	 */
	last_rx_ttl = hdr.ttl;
	last_rx_len = (uint16_t)strlen(line);
	/* And the origin: the envelope keeps it across relay hops (§4), and
	 * the v1.26/v1.27 planes (!TX, !MSG/!ACK) name no sender inside the
	 * line - the edge daemon needs it from here.
	 */
	strncpy(last_rx_src, hdr.src, sizeof(last_rx_src) - 1);
	last_rx_src[sizeof(last_rx_src) - 1] = '\0';

	/* §6 relay loop, fourth step (grammar, own echo, dedup are above):
	 * forward first, then consume. Only frames that pass the §4 grammar.
	 */
	if (atomic_get(&relay_on) && hdr.ttl > 1 && relay_hdr_valid(&hdr)) {
		fwd_schedule(&hdr, strlen(line), t_rx);
	}

	nav_observe(hdr.orig, hdr.ttl);
	process_rx_line(hdr.orig);
}

const char *lora_link_last_src(void)
{
	return last_rx_src;
}

void lora_link_set_tx_power(int8_t dbm)
{
	/* tx_cfg is programmed under radio_mtx before every transmit, so the
	 * new value rides the next frame; rx_cfg keeps its own copy (unused
	 * for power) and is left alone.
	 */
	k_mutex_lock(&radio_mtx, K_FOREVER);
	tx_cfg.tx_power = CLAMP(dbm, 0, LORA_PWR_MAX);
	k_mutex_unlock(&radio_mtx);
	LOG_INF("LoRa TX power %d dBm", (int)tx_cfg.tx_power);
}

int8_t lora_link_tx_power(void)
{
	return tx_cfg.tx_power;
}

static void rx_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	static struct rx_item item;

	while (true) {
		k_msgq_get(&rx_q, &item, K_FOREVER);

		last_rssi = item.rssi;
		last_snr = item.snr;
		signal_valid = true;

		/* Every pager (and emit_raw above) ends a frame with '\n' so the
		 * older line-based receivers complete it. It is a terminator, not
		 * content: left on, the last field of every line carried it, so
		 * "PING ... P12\n" was never addressed to P12 and the "2\n" in a
		 * receipt never matched mid 2 (2026-10-23, P10 <-> P12).
		 */
		size_t dl = strlen(item.data);

		while (dl > 0 && (item.data[dl - 1] == '\n' || item.data[dl - 1] == '\r')) {
			item.data[--dl] = '\0';
		}

		LOG_DBG("<<< [%d dBm / %d dB] %s", item.rssi, item.snr, item.data);

		/* Voice chunk (VOICE.md §4.2): binary, undecodable here (pre-v2.1
		 * relay), but hearing one reserves the air (§8a) — and it must
		 * not pollute the corruption stats.  Branch on the first byte
		 * BEFORE any string handling.
		 */
		if ((uint8_t)item.data[0] == 0xC2) {
			voice_chunks_heard++;
			nav_hold(3 * NAV_TOA_VOICE_MS);
			LOG_DBG("voice chunk heard (%u B, #%u) — nav refresh",
				item.len, voice_chunks_heard);
			continue;
		}

		rx_dispatch(item.data);
	}
}

bool lora_link_last_signal(int16_t *rssi, int8_t *snr)
{
	if (!signal_valid) {
		return false;
	}
	if (rssi) {
		*rssi = last_rssi;
	}
	if (snr) {
		*snr = last_snr;
	}
	return true;
}

/* ── Housekeeping ───────────────────────────────────────────────────────── */

void lora_link_hold_beacons(int32_t ms)
{
	int64_t until = k_uptime_get() + ms;

	if (until > hold_until_ms) {
		hold_until_ms = until;
	}
}

bool lora_link_frame_open(void)
{
	if (!atomic_get(&my_frame_open)) {
		return false;
	}

	if ((k_uptime_get() - my_frame_open_ms) > FRAME_OPEN_MAX_MS) {
		LOG_ERR("own frame open for over %d ms — releasing the TX gate",
			FRAME_OPEN_MAX_MS);
		atomic_set(&my_frame_open, 0);
		return false;
	}

	return true;
}

bool lora_link_beacon_deferred(int64_t now, int64_t last_ms, int32_t period_ms)
{
	/* §5 (v1.19) comes first and has no escape hatch. The §8a cap below
	 * exists because an un-authenticated peer must not be able to mute us
	 * indefinitely; our own frame is not a peer, it is bounded by our own
	 * work, and punching through it corrupts the message it lands in.
	 */
	if (lora_link_frame_open()) {
		return true;
	}

	/* MUST (§8a): a beacon is never deferred past one of its own
	 * periods, i.e. it fires at the latest one period late. */
	if ((now - last_ms) >= 2 * (int64_t)period_ms) {
		return false;
	}
	return now < hold_until_ms;
}


static void send_beacon(void)
{
	char hb[LORA_MAX_LINE_BYTES + 1];
	int n = snprintf(hb, sizeof(hb), "HB\t%s", node_cfg_node_id());

	if (signal_valid && n > 0 && n < (int)sizeof(hb)) {
		n += snprintf(hb + n, sizeof(hb) - n, "\trssi=%d", last_rssi);
	}

	if (cs_distance_valid && n > 0 && n < (int)sizeof(hb)) {
		snprintf(hb + n, sizeof(hb) - n, "\tcs=%.2f", (double)cs_distance_m);
	}

	/* TTL 1: a beacon describes this node's immediate neighbourhood, so
	 * relaying it would be actively wrong.
	 */
	emit_line(hb, RELAY_TTL_LOCAL, false);
	LOG_INF(">>> %s", hb);
}

static void housekeeping_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sleep(K_MSEC(HK_TICK_MS));

		int64_t now = k_uptime_get();

		/* Relay forwards first when their slot comes and never yield
		 * (§8a is for beacons): a relay that waits past its slot is a
		 * relay whose sender has moved on.
		 */
		fwd_tick(now);

		/* Our own link check (BLE_LINK v1.5 PING). */
		ping_tick(now);

		/* Deferred range PONG. §5 (v1.19): a reply is no more entitled
		 * to our own open frame than a beacon is, so slide it rather
		 * than dropping it — the requester's window is seconds wide.
		 */
		if (pong_pending && now >= pong_due_ms && lora_link_frame_open()) {
			pong_due_ms = now + HK_TICK_MS;
		}
		if (pong_pending && now >= pong_due_ms) {
			char pong[LORA_MAX_LINE_BYTES + 1];

			pong_pending = false;
			/* PONG\t<seq>\t<id>\t<rssi>\t<snr> - §10 v1.26: how the PING
			 * reached us, so the tester sees both directions.
			 */
			snprintf(pong, sizeof(pong), "PONG\t%d\t%s\t%d\t%d", range_last_seq,
				 node_cfg_node_id(), (int)pong_rssi, (int)pong_snr);
			emit_line(pong, RELAY_TTL_MESH, false);
			LOG_INF(">>> PONG #%d (%d dBm / %d dB)", range_last_seq, (int)pong_rssi,
				(int)pong_snr);
		}

		/* Frame reassembly timeout: chunks stopped arriving, so the EOF
		 * was lost. Synthesise one rather than waiting for the next SOF
		 * and losing the whole message.
		 */
		if (in_frame && rx_chunk_count > 0 && (now - rx_last_line_ms) > eof_timeout_ms) {
			LOG_WRN("EOF timeout after %lld ms idle, synthesising EOF",
				now - rx_last_line_ms);
			deliver_message(" [recovered]");
			in_frame = false;
		}

		/* Beacon. The frame gate is checked out here as well because a
		 * forced beacon bypasses lora_link_beacon_deferred() entirely,
		 * and §5 (v1.19) admits no such bypass.
		 */
		if (!lora_link_frame_open() &&
		    (beacon_forced ||
		     ((now - last_hb_tx_ms) >= CONFIG_APP_LORA_HB_INTERVAL_S * 1000 &&
		      !lora_link_beacon_deferred(now, last_hb_tx_ms,
						 CONFIG_APP_LORA_HB_INTERVAL_S * 1000)))) {
			beacon_forced = false;
			last_hb_tx_ms = now;
			send_beacon();
		}

		neighbor_purge_stale(now);

		/* Link watchdog. */
		if (link_connected &&
		    (now - last_hb_rx_ms) > CONFIG_APP_LORA_HB_TIMEOUT_S * 1000) {
			link_connected = false;
			if (cb_conn) {
				cb_conn(false);
			}
		}
	}
}

void lora_link_set_relay(bool on)
{
	atomic_set(&relay_on, on ? 1 : 0);
	if (!on) {
		k_mutex_lock(&fwd_mtx, K_FOREVER);
		memset(fwdp, 0, sizeof(fwdp));
		k_mutex_unlock(&fwd_mtx);
	}
	LOG_INF("LoRa relay %s", on ? "ON - forwarding ttl > 1 at ttl - 1" : "off");
}

bool lora_link_relay(void)
{
	return atomic_get(&relay_on) != 0;
}

void lora_link_relay_stats(uint32_t *fwd, uint32_t *dropped, uint32_t *lbt_defers)
{
	*fwd = fwd_count;
	*dropped = fwd_drops;
	*lbt_defers = lbt_defer_count;
}

void lora_link_set_mesh_ttl(uint8_t ttl)
{
	atomic_set(&mesh_ttl, CLAMP(ttl, 1, RELAY_TTL_MESH));
	LOG_INF("originated frames: ttl <= %u", (unsigned int)atomic_get(&mesh_ttl));
}

uint8_t lora_link_mesh_ttl(void)
{
	return (uint8_t)atomic_get(&mesh_ttl);
}

void lora_link_beacon_now(void)
{
	beacon_forced = true;
}

bool lora_link_connected(void)
{
	return link_connected;
}

void lora_link_set_callbacks(lora_msg_cb on_msg, lora_conn_cb on_conn)
{
	cb_msg = on_msg;
	cb_conn = on_conn;
}

void lora_link_set_cs_distance(float metres, bool valid)
{
	cs_distance_m = metres;
	cs_distance_valid = valid;
}

/* ── Init ───────────────────────────────────────────────────────────────── */

K_THREAD_STACK_DEFINE(tx_stack, TX_THREAD_STACK);
K_THREAD_STACK_DEFINE(rx_stack, RX_THREAD_STACK);
K_THREAD_STACK_DEFINE(hk_stack, HK_THREAD_STACK);

static struct k_thread tx_thread_data;
static struct k_thread rx_thread_data;
static struct k_thread hk_thread_data;

static void modem_config_init(void)
{
	tx_cfg.frequency = RF_FREQ_HZ;
	tx_cfg.bandwidth = BW_125_KHZ;
	tx_cfg.datarate = SF_9;
	tx_cfg.coding_rate = CR_4_6;
	tx_cfg.preamble_len = RF_PREAMBLE;
	tx_cfg.tx_power = node_cfg_tx_power(); /* persisted PWR, else Kconfig */
	tx_cfg.tx = true;
	tx_cfg.iq_inverted = false;
	/* false selects the private sync word 0x12, matching RF_SYNC_WORD. */
	tx_cfg.public_network = false;
	/* Explicit rather than Zephyr's default (on): RF_CRC_ON is also what
	 * lora_link_toa_ms() counts, so the two cannot drift apart again.
	 */
	tx_cfg.packet_crc_disable = !RF_CRC_ON;

	rx_cfg = tx_cfg;
	rx_cfg.tx = false;

	BUILD_ASSERT(RF_BW_HZ == 125000UL, "modem_config_init() hardcodes BW_125_KHZ");
	BUILD_ASSERT(RF_SF == 9, "modem_config_init() hardcodes SF_9");
	BUILD_ASSERT(RF_CR_DENOM == 6, "modem_config_init() hardcodes CR_4_6");
	BUILD_ASSERT(RF_SYNC_WORD == 0x12, "public_network=false means sync word 0x12");
}

int lora_link_init(void)
{
	lora_dev = DEVICE_DT_GET(DT_ALIAS(lora0));

	if (!device_is_ready(lora_dev)) {
		LOG_ERR("LLCC68 not ready — check the SPI wiring first, "
			"MOSI/MISO in particular (see HARDWARE.md)");
		return -ENODEV;
	}

	modem_config_init();
	relay_init();

	k_mutex_lock(&radio_mtx, K_FOREVER);
	int err = rx_arm();

	k_mutex_unlock(&radio_mtx);

	if (err) {
		return err;
	}

	/* Absorbs one or two dropped chunks before giving up on a frame; a
	 * following SOF force-completes it anyway.
	 */
	uint32_t toa = lora_link_toa_ms(LORA_MAX_LINE_BYTES + 20);

	eof_timeout_ms = toa * 6;

	int64_t now = k_uptime_get();

	last_hb_rx_ms = now;
	last_hb_tx_ms = now;

	k_thread_create(&rx_thread_data, rx_stack, RX_THREAD_STACK, rx_thread, NULL, NULL, NULL,
			RX_THREAD_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&rx_thread_data, "lora_rx");

	k_thread_create(&tx_thread_data, tx_stack, TX_THREAD_STACK, tx_thread, NULL, NULL, NULL,
			TX_THREAD_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&tx_thread_data, "lora_tx");

	k_thread_create(&hk_thread_data, hk_stack, HK_THREAD_STACK, housekeeping_thread, NULL,
			NULL, NULL, HK_THREAD_PRIO, 0, K_NO_WAIT);
	k_thread_name_set(&hk_thread_data, "lora_hk");
	ready = true;

	LOG_INF("SF%u BW%lu CR4/%u freq=%lu Hz power=%d dBm -> ToA(80B)=%u ms, eof_timeout=%u ms",
		RF_SF, (unsigned long)RF_BW_HZ, RF_CR_DENOM, (unsigned long)RF_FREQ_HZ,
		CONFIG_APP_LORA_TX_POWER, toa, eof_timeout_ms);

	return 0;
}
