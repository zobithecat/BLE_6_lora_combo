/*
 * ME25LS02 — LoRa pager + Bluetooth Channel Sounding.
 *
 * Two radios with complementary weaknesses. LoRa reaches kilometres but can
 * only tell you a peer is "somewhere out there" with an RSSI that multipath
 * makes nearly meaningless as a distance. Channel Sounding measures distance
 * to well under a metre but only while the peer is in Bluetooth range. This
 * node runs both and, on an initiator build, folds the CS distance into its
 * LoRa beacons so the rest of the mesh learns how far apart two locally-paired
 * nodes actually are.
 */

#include "amsg.h"
#include "app_probe.h"
#include "app_time.h"
#include "cs_ranging.h"
#include "dash.h"
#include "lora_link.h"
#include "node_cfg.h"
#include "relay.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/random/random.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(main, CONFIG_APP_LOG_LEVEL);

/* How often the CS distance is copied into the beacon payload. Beacons go out
 * once a minute by default, so sampling every few seconds is plenty.
 */
#define CS_BRIDGE_INTERVAL_MS 5000

/* ── Field-test probe: !TX (PROTOCOL.md §5 v1.26) ──────────────────────── */

bool app_probe_run_valid(const char *run)
{
	size_t n = 0;

	for (; run[n] != '\0'; n++) {
		char c = run[n];

		if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z'))) {
			return false;
		}
	}
	return n >= 1 && n <= 8;
}

/* One frame, never an L2 chat: the 2026-10-13 run sent it as [SOF]·body·
 * [EOF] and lost most probes to the three-frame structure (§5 v1.26).
 */
int app_probe_send(struct app_probe *p)
{
	if (!app_probe_run_valid(p->run) || p->seq == 0) {
		return -EINVAL;
	}

	int64_t ep;
	char src;
	uint32_t age;

	if (app_time_get(&ep, &src, &age)) {
		snprintf(p->ts, sizeof(p->ts), "%lld", (long long)ep);
	} else {
		strcpy(p->ts, "-");
	}
	/* This board holds no position of its own (hello.pos:false): only what
	 * the phone passed in goes out.
	 */
	if (p->lat[0] == '\0' || p->lon[0] == '\0') {
		strcpy(p->lat, "-");
		strcpy(p->lon, "-");
	}
	if (p->pwr[0] == '\0') {
		snprintf(p->pwr, sizeof(p->pwr), "%d", lora_link_tx_power());
	}

	char line[LORA_MAX_LINE_BYTES + 1];
	int n = snprintf(line, sizeof(line), "!TX\t%s\t%u\t%s\t%s\t%s\t%s", p->run,
			 (unsigned int)p->seq, p->ts, p->lat, p->lon, p->pwr);

	if (n < 0 || n >= (int)sizeof(line)) {
		return -EMSGSIZE;
	}

	int err = lora_link_send_line_ttl(line, RELAY_TTL_MESH);

	LOG_INF("probe %s: %s", err ? "refused" : "queued", line);
	return err;
}

static void on_lora_message(const char *text)
{
	int16_t rssi;
	int8_t snr;

	if (lora_link_last_signal(&rssi, &snr)) {
		/* ttl is logged so the edge daemon can size its reply from the
		 * requester's hop distance (PROTOCOL.md v1.8 §8). Appended
		 * inside the bracket — the daemon's pattern takes it as
		 * optional, so an older board still parses.
		 */
		/* ... and the origin id (v1.26/v1.27 planes carry none in the
		 * line). Also optional in the daemon's pattern.
		 */
		LOG_INF("message [%d dBm / %d dB / ttl %u / from %s]: %s", rssi, snr,
			lora_link_last_ttl(), lora_link_last_src(), text);
	} else {
		LOG_INF("message: %s", text);
	}

	/* PROTOCOL v1.26 / v1.27 L1 planes this node acts on. The console line
	 * above is what the edge daemon reads; these feed the phone and the
	 * receipt machinery.
	 */
	struct lora_rx_info info;

	lora_link_last_info(&info);
	if (strncmp(text, "!MSG\t", 5) == 0) {
		amsg_on_msg(text + 5, &info);
	} else if (strncmp(text, "!ACK\t", 5) == 0) {
		amsg_on_ack(text + 5, &info);
	} else if (strncmp(text, "!SOS\t", 5) == 0) {
		LOG_WRN("!SOS from %s: %s", info.src, text + 5);
		dash_on_sos(text + 5);
	} else if (strncmp(text, "!EM\t", 4) == 0) {
		/* §2 v1.26: a fleet is moving to the SOS profile. The LLCC68 cannot
		 * follow (no SF12 at BW125) - logged, nothing else.
		 */
		LOG_WRN("!EM from %s (no SOS profile on LLCC68, staying): %s", info.src, text + 4);
	}
	dash_on_lora_msg(text);

	/* System broadcasts: operational commands carried as ordinary LoRa
	 * messages, so the dashboard (or any pager) can retune the whole fleet
	 * with one send. Deliberately unauthenticated for the bench — anyone on
	 * the private-sync-word mesh is trusted. Revisit before production.
	 *
	 *   "SYS CSRATE <connected_s> <gap_s>"  — sweep timing (initiators)
	 */
	unsigned int a, b;

	if (sscanf(text, "SYS CSRATE %u %u", &a, &b) == 2) {
		cs_ranging_set_sweep(a, b);
	}

	/*   "SYS EVAC <id>" / "SYS EVAC OFF"  — every mask starts (stops) being
	 *   guided to that node. One LoRa line turns the whole fleet.
	 */
	char evac_id[8];

	if (sscanf(text, "SYS EVAC %7s", evac_id) == 1) {
		cs_ranging_set_target(evac_id);
	}

	/*   "SYS CALIB <s>"  — room anchors (CONFIG_APP_CS_ANCHOR) measure each
	 *   other for <s> seconds (0 = stop); the edge router turns the rounds
	 *   into per-anchor offsets. Ignored by every other build.
	 */
	unsigned int calib_s;

	if (sscanf(text, "SYS CALIB %u", &calib_s) == 1) {
		cs_ranging_anchor_calibrate(calib_s);
	}
}

static void on_lora_connection(bool connected)
{
	LOG_INF("LoRa mesh %s", connected ? "up" : "down");
}

#if defined(CONFIG_APP_CS_BRIDGE_TO_LORA)
/* "3.42m", or "-" when this estimator produced nothing this round. Integer
 * maths so it does not depend on libc float formatting.
 */
static void fmt_metres(char *out, size_t out_sz, float m)
{
	if (m != m) { /* NAN */
		(void)snprintf(out, out_sz, "-");
		return;
	}

	/* Sign apart: -0.73 m used to print "0.-73m" (P11, 2026-11-05). */
	int cm = (int)(m * 100.0f + (m < 0 ? -0.5f : 0.5f));
	unsigned int a = cm < 0 ? (unsigned int)-cm : (unsigned int)cm;

	(void)snprintf(out, out_sz, "%s%u.%02um", cm < 0 ? "-" : "", a / 100, a % 100);
}

static void cs_bridge_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int64_t last_report_ms = 0;

	while (true) {
		k_sleep(K_MSEC(CS_BRIDGE_INTERVAL_MS));

		float metres;
		bool have_fix = cs_ranging_connected() && cs_ranging_best_distance(&metres);

		lora_link_set_cs_distance(have_fix ? metres : 0.0f, have_fix);

		/* Full measurement line as a one-shot LoRa message, so anyone on
		 * the pager mesh can watch the ranging live without a debugger.
		 */
#if defined(CONFIG_BT_MESH)
		/* Sweep mode: one line per finished visit, tagged with the
		 * reflector it measured — "CS ifft=… ps=… rtt=… peer=P12". The
		 * old 10 s timer knew nothing about visits: with several
		 * reflectors it reported some twice, some never, and none of
		 * them by name. The deferral check comes first because taking
		 * the result consumes it; a deferred result simply waits, and
		 * is superseded if the next visit finishes meanwhile.
		 */
		struct cs_sweep_result r;
		static struct cs_sweep_result pending;
		static bool have_pending;

		/* Take each visit once: the phone gets it at once, the LoRa
		 * report when the channel allows (a deferred one waits, and is
		 * superseded if the next visit finishes meanwhile).
		 */
		if (cs_ranging_take_result(&r)) {
			dash_on_cs_result(&r);
			pending = r;
			have_pending = true;
		}
		if (have_pending && CONFIG_APP_CS_LORA_REPORT_INTERVAL_S > 0 &&
		    !lora_link_beacon_deferred(
			    k_uptime_get(), last_report_ms,
			    (int32_t)CONFIG_APP_CS_LORA_REPORT_INTERVAL_S * 1000) &&
		    (r = pending, have_pending = false, true)) {
			char ifft[16], ps[16], rtt[16], mn[16];
			char line[LORA_MAX_LINE_BYTES + 1];

			fmt_metres(ifft, sizeof(ifft), r.d.ifft);
			fmt_metres(ps, sizeof(ps), r.d.phase_slope);
			fmt_metres(rtt, sizeof(rtt), r.d.rtt);
			fmt_metres(mn, sizeof(mn), r.ifft_min);
			/* min= since 2026-11-05: the visit's floor, for the edge
			 * router's multipath filter. Before peer= so a parser that
			 * stops at rtt= still reads the rest.
			 */
			(void)snprintf(line, sizeof(line), "CS ifft=%s ps=%s rtt=%s min=%s peer=%s",
				       ifft, ps, rtt, mn, r.peer);

			if (lora_link_send_line(line) == 0) {
				last_report_ms = k_uptime_get();
			}
		}
#else
		{
			struct cs_sweep_result dr;

			if (cs_ranging_take_result(&dr)) {
				dash_on_cs_result(&dr);
			}
		}
		if (CONFIG_APP_CS_LORA_REPORT_INTERVAL_S > 0 && have_fix &&
		    (k_uptime_get() - last_report_ms) >=
			    (int64_t)CONFIG_APP_CS_LORA_REPORT_INTERVAL_S * 1000 &&
		    !lora_link_beacon_deferred(
			    k_uptime_get(), last_report_ms,
			    (int32_t)CONFIG_APP_CS_LORA_REPORT_INTERVAL_S * 1000)) {
			struct cs_distance d;

			if (cs_ranging_distance(&d)) {
				char ifft[16], ps[16], rtt[16];
				char line[LORA_MAX_LINE_BYTES + 1];

				fmt_metres(ifft, sizeof(ifft), d.ifft);
				fmt_metres(ps, sizeof(ps), d.phase_slope);
				fmt_metres(rtt, sizeof(rtt), d.rtt);
				(void)snprintf(line, sizeof(line), "CS ifft=%s ps=%s rtt=%s",
					       ifft, ps, rtt);

				if (lora_link_send_line(line) == 0) {
					last_report_ms = k_uptime_get();
				}
			}
		}
#endif
	}
}

K_THREAD_DEFINE(cs_bridge_tid, 2048, cs_bridge_thread, NULL, NULL, NULL, 9, 0, 0);
#endif /* CONFIG_APP_CS_BRIDGE_TO_LORA */

/* ── Time plane: !TM (PROTOCOL.md §5 v1.25) ────────────────────────────── */

static void tm_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int64_t last_tx_ms = -300000;
	int64_t next_ms = INT64_MAX;

	BUILD_ASSERT(CONFIG_APP_TM_BEACON_S == 0 || CONFIG_APP_TM_BEACON_S >= 300,
		     "PROTOCOL §5: !TM never below 300 s");
	BUILD_ASSERT(CONFIG_APP_TM_BEACON_DIRECT_S == 0 || CONFIG_APP_TM_BEACON_DIRECT_S >= 300,
		     "PROTOCOL §5: !TM never below 300 s");

	while (true) {
		k_sleep(K_SECONDS(1));

		int64_t now = k_uptime_get();
		bool due = false;

		if (app_time_consume_beacon_now()) {
			if (now - last_tx_ms >= 60000) {
				due = true;
			} else {
				next_ms = MIN(next_ms, last_tx_ms + 60000);
			}
		} else if (now >= next_ms) {
			due = true;
		}
		if (!due) {
			continue;
		}
		/* §5 v1.31: 300 s for a direct clock (G, N), 600 s otherwise */
		char src = APP_TIME_SRC_NONE;

		(void)app_time_get(NULL, &src, NULL);
		int32_t period_s = app_time_src_direct(src) ? CONFIG_APP_TM_BEACON_DIRECT_S
							    : CONFIG_APP_TM_BEACON_S;

		/* §8a: a beacon yields to announced streams, at most one own period. */
		if (lora_link_beacon_deferred(now, last_tx_ms, (int32_t)MAX(period_s, 60) * 1000)) {
			next_ms = now + 5000;
			continue;
		}

		char line[LORA_MAX_LINE_BYTES + 1];

		if (!app_time_tm_line(line, sizeof(line), node_cfg_node_id())) {
			next_ms = INT64_MAX;
			continue;
		}
		if (lora_link_send_line_ttl(line, RELAY_TTL_MESH) == 0) {
			last_tx_ms = k_uptime_get();
			next_ms = period_s > 0 ? last_tx_ms + (int64_t)period_s * 1000 +
							 sys_rand32_get() % 10000
					       : INT64_MAX;
			LOG_INF("sent %s", line);
		} else {
			next_ms = now + 10000;
		}
	}
}

K_THREAD_DEFINE(tm_tid, 1536, tm_thread, NULL, NULL, NULL, 10, 0, 0);

/* !RS while we hold a forward slot (§6 v1.26, BLE_LINK v1.5 GRID): ttl 1,
 * so a phone or the edge daemon can count the forwarders against R.
 *   !RS\t<id>\t<up_s>\t<heard>\t<fwd>\t<drop>
 */
#define RS_PERIOD_S 180

static void rs_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sleep(K_SECONDS(RS_PERIOD_S + sys_rand32_get() % 10));
		if (!lora_link_relay() || lora_link_grid_slot() < 0) {
			continue;
		}

		uint32_t fwd, dropped, lbt;
		char line[LORA_MAX_LINE_BYTES + 1];

		lora_link_relay_stats(&fwd, &dropped, &lbt);
		snprintf(line, sizeof(line), "!RS\t%s\t%u\t%u\t%u\t%u", node_cfg_node_id(),
			 (unsigned int)(k_uptime_get() / 1000), lora_link_heard_count(), fwd, dropped);
		(void)lora_link_send_line_ttl(line, RELAY_TTL_LOCAL);
	}
}

K_THREAD_DEFINE(rs_tid, 1024, rs_thread, NULL, NULL, NULL, 12, 0, 1000);

int main(void)
{
	LOG_INF("ME25LS02 LoRa pager starting");

	/* Best effort: a settings failure just means we run on the compiled-in
	 * defaults, which is far better than refusing to boot.
	 */
	(void)node_cfg_init();

	lora_link_set_callbacks(on_lora_message, on_lora_connection);
	lora_link_set_relay(node_cfg_relay());
	lora_link_set_mesh_ttl(node_cfg_mesh_ttl());
	lora_link_set_grid(node_cfg_slot(), node_cfg_fwd_n());
	lora_link_set_ping_callbacks(dash_on_rng, dash_on_pong);

	int err = lora_link_init();

	/* A radio that failed to come up gets one reboot per power-up. P16,
	 * 2026-11-05: switched back on from a tired battery, it ran Bluetooth
	 * and the mesh but never LoRa - for two hours, on a wall - and a reset
	 * over SWD brought the radio straight back. The marker lives in RAM
	 * that a reboot keeps and a power cycle scrambles, so a radio that is
	 * truly dead costs one reboot, not a loop.
	 */
	static __noinit uint32_t lora_retry_mark;
	const uint32_t LORA_RETRY_MARK = 0x4C524131; /* "LRA1" */

	if (err && lora_retry_mark != LORA_RETRY_MARK) {
		lora_retry_mark = LORA_RETRY_MARK;
		LOG_ERR("LoRa init failed (err %d) — rebooting once to retry it", err);
		LOG_PANIC();
		k_sleep(K_MSEC(200));
		sys_reboot(SYS_REBOOT_COLD);
	}
	lora_retry_mark = 0;
	if (err) {
		LOG_ERR("LoRa init failed again (err %d) — continuing without it", err);
	}

	err = cs_ranging_start();
	if (node_cfg_cs_mode() >= 0) {
		cs_ranging_set_mode((enum cs_mode)node_cfg_cs_mode());
	}
	if (err) {
		LOG_ERR("Channel Sounding start failed (err %d)", err);
	}

#if defined(CONFIG_APP_MESH_STUB)
	{
		/* Needs the Bluetooth stack, which cs_ranging_start brought up.
		 * Must run BEFORE the dashboard: mesh-test builds carry
		 * BT_SETTINGS, and the host does not flag itself ready until
		 * settings_load() - which this does - so an advertiser created
		 * earlier fails with -EAGAIN (P10 dual, 2026-10-08: "adv set
		 * create failed (err -11)", no PAGER-P10 on the phone).
		 */
		extern int mesh_stub_start(void);

		err = mesh_stub_start();
		if (err) {
			LOG_ERR("mesh stub start failed (err %d)", err);
		}
	}
#endif

	/* Phone dashboard (BLE_LINK Profile B) — needs the Bluetooth stack
	 * cs_ranging_start brought up; on a lora-only build it is compiled out.
	 */
	err = dash_start();
	if (err) {
		LOG_ERR("dashboard start failed (err %d)", err);
	}

	LOG_INF("node \"%s\" ready", node_cfg_node_id());

	/* Everything runs on the link and ranging threads from here. */
	return 0;
}
