/* BLE dashboard protocol — see dash.h. */

#include "dash.h"
#include "app_time.h"
#include "ble_dash.h"
#include "cs_ranging.h"
#include "lora_link.h"
#include "lora_rf.h"
#include "node_cfg.h"
#include "relay.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(dash, CONFIG_APP_LOG_LEVEL);

#define DASH_FW_VERSION  "me25ls02-dash-1.0"
#define DASH_PROTO       "1.15" /* what this repo's lora_link implements */
#define ST_PERIOD_MS     5000   /* BLE_LINK §3.2 */
#define NODES_REFRESH_MS 20000
#define TICK_MS          8
#define TEXT_ESC_MAX     641
#define LINE_MAX         1200
#define ESC_MAX          1024
#define HIST_BODY_MAX    784

/* ── JSON helpers (as in the seeeed port) ──────────────────────────────── */

static bool json_esc(char *dst, size_t dst_sz, const char *src)
{
	size_t o = 0;

	for (size_t i = 0; src[i] != '\0'; i++) {
		uint8_t c = (uint8_t)src[i];
		char e[8];
		size_t n;

		if (c == '"' || c == '\\') {
			e[0] = '\\';
			e[1] = (char)c;
			n = 2;
		} else if (c == '\n') {
			memcpy(e, "\\n", 2);
			n = 2;
		} else if (c == '\t') {
			memcpy(e, "\\t", 2);
			n = 2;
		} else if (c == '\r') {
			memcpy(e, "\\r", 2);
			n = 2;
		} else if (c < 0x20) {
			n = (size_t)snprintf(e, sizeof(e), "\\u%04x", c);
		} else {
			e[0] = (char)c;
			n = 1;
		}
		if (o + n >= dst_sz) {
			if ((c & 0xC0) == 0x80) {
				while (o > 0 && ((uint8_t)dst[o - 1] & 0xC0) == 0x80) {
					o--;
				}
				if (o > 0) {
					o--;
				}
			}
			dst[o] = '\0';
			return false;
		}
		memcpy(dst + o, e, n);
		o += n;
	}
	dst[o] = '\0';
	return true;
}

static const char *num(char *buf, size_t sz, float v, int decimals)
{
	if (isnan(v) || isinf(v)) {
		return "null";
	}
	snprintf(buf, sz, "%.*f", decimals, (double)v);
	return buf;
}

/* ── Output ─────────────────────────────────────────────────────────────── */

static K_MUTEX_DEFINE(fmt_mtx);
static char line[LINE_MAX];
static char esc[ESC_MAX];
static char dline[LINE_MAX];
static char desc[ESC_MAX];

static K_THREAD_STACK_DEFINE(dash_stack, 3072);
static struct k_thread dash_thread_data;

static void emit(const char *json)
{
	if (k_current_get() != &dash_thread_data) {
		(void)ble_dash_send_line(json);
		return;
	}
	for (int i = 0; i < 250 && ble_dash_ready(); i++) {
		if (ble_dash_send_line(json)) {
			return;
		}
		ble_dash_tick();
		k_sleep(K_MSEC(TICK_MS));
	}
}

/* ── History (BLE_LINK §3.4) ────────────────────────────────────────────── */

struct hist {
	char body[HIST_BODY_MAX];
	int64_t ms;
};
static struct hist hist[CONFIG_APP_DASH_HISTORY];
static uint8_t hist_head, hist_count;
static K_MUTEX_DEFINE(hist_mtx);

static void event(const char *body)
{
	k_mutex_lock(&hist_mtx, K_FOREVER);
	struct hist *h = &hist[(hist_head + hist_count) % CONFIG_APP_DASH_HISTORY];

	if (strlen(body) < sizeof(h->body)) {
		strcpy(h->body, body);
		h->ms = k_uptime_get();
		if (hist_count < CONFIG_APP_DASH_HISTORY) {
			hist_count++;
		} else {
			hist_head = (hist_head + 1) % CONFIG_APP_DASH_HISTORY;
		}
	}
	k_mutex_unlock(&hist_mtx);

	static char out[LINE_MAX + 32];

	snprintf(out, sizeof(out), "{%s,\"age\":0}", body);
	(void)ble_dash_send_line(out);
}

static void send_history(void)
{
	int64_t now = k_uptime_get();
	static char out[HIST_BODY_MAX + 32];

	k_mutex_lock(&hist_mtx, K_FOREVER);
	uint8_t n = hist_count;
	k_mutex_unlock(&hist_mtx);

	for (uint8_t i = 0; i < n; i++) {
		k_mutex_lock(&hist_mtx, K_FOREVER);
		const struct hist *h = &hist[(hist_head + i) % CONFIG_APP_DASH_HISTORY];

		snprintf(out, sizeof(out), "{%s,\"age\":%u}", h->body,
			 (unsigned int)((now - h->ms) / 1000));
		k_mutex_unlock(&hist_mtx);
		emit(out);
	}
}

/* ── Objects ────────────────────────────────────────────────────────────── */

static const char *cs_role(void)
{
	return IS_ENABLED(CONFIG_APP_CS_ROLE_DUAL)        ? "dual"
	       : IS_ENABLED(CONFIG_APP_CS_ROLE_INITIATOR) ? "initiator"
	       : IS_ENABLED(CONFIG_APP_CS_ROLE_REFLECTOR) ? "reflector"
							  : "none";
}

static void send_hello(void)
{
	json_esc(desc, sizeof(desc), node_cfg_sender_id());
	/* The vehicle keys first (§3.2), then ours. kind = "anchor": a fixed CS
	 * anchor / mask node — the app draws the CS card and skips the cabin.
	 */
	snprintf(dline, sizeof(dline),
		 "{\"t\":\"hello\",\"id\":\"%s\",\"name\":\"%s\",\"fw\":\"" DASH_FW_VERSION
		 "\",\"proto\":\"" DASH_PROTO "\",\"freq\":%u.%u,\"sf\":%d,\"dbm\":%d"
		 ",\"bcn_s\":%d,\"warn_c\":null,\"sleep_s\":0"
		 ",\"kind\":\"anchor\",\"pos\":false,\"time\":true,\"cs_cal_cm\":%d"
		 ",\"board\":\"me25ls02\",\"cs\":\"%s\",\"mesh\":%s,\"evac\":%s,\"relay\":%s,\"ttl\":%u}",
		 node_cfg_node_id(), desc, (unsigned int)(RF_FREQ_HZ / 1000000),
		 (unsigned int)(RF_FREQ_HZ / 100000 % 10), RF_SF, CONFIG_APP_LORA_TX_POWER,
		 CONFIG_APP_LORA_HB_INTERVAL_S, cs_ranging_cal_cm(), cs_role(),
		 IS_ENABLED(CONFIG_APP_MESH_STUB) ? "true" : "false",
		 IS_ENABLED(CONFIG_APP_CS_ROLE_NONE) ? "false" : "true",
		 lora_link_relay() ? "true" : "false", (unsigned int)lora_link_mesh_ttl());
	emit(dline);
}

static void count_cb(const struct lora_neighbor *n, void *user_data)
{
	ARG_UNUSED(n);
	(*(int *)user_data)++;
}

static int neighbour_count(void)
{
	int n = 0;

	lora_link_foreach_neighbor(count_cb, &n);
	return n;
}

static void send_status(void)
{
	struct cs_sweep_result cs;
	int16_t rssi = 0;
	int8_t snr = 0;
	char b1[16], b2[16], tgt[8], cs_status[80], time_json[64] = "null";
	int64_t tep;
	char tsrc;
	uint32_t tage;
	bool have_rssi = lora_link_last_signal(&rssi, &snr);
	uint32_t fwd, fwd_drop, lbt;

	lora_link_relay_stats(&fwd, &fwd_drop, &lbt);

	if (app_time_get(&tep, &tsrc, &tage)) {
		snprintf(time_json, sizeof(time_json), "{\"epoch\":%lld,\"src\":\"%c\",\"age\":%u}",
			 (long long)tep, tsrc, (unsigned int)tage);
	}
	bool have_cs = cs_ranging_last_result(&cs);
	bool have_tgt = cs_ranging_target(tgt, sizeof(tgt));

	cs_ranging_status(cs_status, sizeof(cs_status));
	json_esc(desc, sizeof(desc), cs_status);

	snprintf(dline, sizeof(dline),
		 "{\"t\":\"st\",\"parked\":false,\"sensor\":\"none\",\"temp\":null,\"hum\":null"
		 ",\"hpa\":null,\"hot\":false,\"vbat\":null,\"bpct\":null,\"blow\":false"
		 ",\"up\":%u,\"awake\":null,\"nodes\":%d,\"link\":%s,\"radio\":0,\"rssi\":%s"
		 ",\"rx\":0,\"dup\":0,\"bad\":0,\"tx\":0,\"lbt\":0,\"bcn_n\":0,\"bcn_in\":null"
		 ",\"cs\":\"%.160s\",\"cslink\":%s,\"cspeer\":%s%s%s,\"csd\":%s,\"cscal\":%d"
		 ",\"evac\":%s%s%s,\"tag\":%s,\"mesh\":%s,\"phone_mtu\":%u,\"pos\":null,\"time\":%s"
		 ",\"relay\":%s,\"fwd\":%u,\"ttl\":%u}",
		 (unsigned int)(k_uptime_get() / 1000), neighbour_count(),
		 lora_link_connected() ? "true" : "false",
		 have_rssi ? (snprintf(b1, sizeof(b1), "%d", rssi), b1) : "null", desc,
		 cs_ranging_connected() ? "true" : "false", have_cs ? "\"" : "",
		 have_cs ? cs.peer : "null", have_cs ? "\"" : "",
		 num(b2, sizeof(b2), have_cs ? cs.d.ifft : NAN, 2), cs_ranging_cal_cm(),
		 have_tgt ? "\"" : "", have_tgt ? tgt : "null", have_tgt ? "\"" : "",
		 cs_ranging_tag() ? "true" : "false",
		 IS_ENABLED(CONFIG_APP_MESH_STUB) ? "true" : "false", ble_dash_mtu(), time_json,
		 lora_link_relay() ? "true" : "false", fwd, (unsigned int)lora_link_mesh_ttl());
	emit(dline);
}

struct node_emit_ctx {
	int n;
};

static void node_cb(const struct lora_neighbor *nb, void *user_data)
{
	ARG_UNUSED(user_data);
	char ps[16];

	if (nb->rssi_valid) {
		snprintf(ps, sizeof(ps), "%d", nb->rssi_reported);
	} else {
		strcpy(ps, "null");
	}
	/* HB is ttl 1 → direct. The old table keeps what THEY heard US at
	 * (prssi) and no own-RSSI per peer.
	 */
	snprintf(dline, sizeof(dline),
		 "{\"t\":\"node\",\"id\":\"%.3s\",\"name\":\"\",\"last\":\"HB\",\"it\":\"\",\"info\":\"\""
		 ",\"rssi\":null,\"snr\":null,\"prssi\":%s,\"hops\":0,\"age\":%u,\"frames\":0}",
		 nb->id, ps, (unsigned int)(nb->age_ms / 1000));
	emit(dline);
}

static void send_nodes(void)
{
	char hdr[32];
	int n = neighbour_count();

	snprintf(hdr, sizeof(hdr), "{\"t\":\"nodes\",\"n\":%d}", n);
	emit(hdr);
	lora_link_foreach_neighbor(node_cb, NULL);
}

static void send_everything(void)
{
	send_hello();
	send_status();
	send_nodes();
	send_history();
}

/* ── Events from the other threads ──────────────────────────────────────── */

static void rx_meta(char *out, size_t sz)
{
	int16_t rssi = 0;
	int8_t snr = 0;
	bool have = lora_link_last_signal(&rssi, &snr);
	uint8_t ttl = lora_link_last_ttl();
	int hops = ttl >= 1 && ttl <= RELAY_TTL_MESH ? RELAY_TTL_MESH - ttl : -1;

	/* The old link hands us the text only: no envelope src here. */
	if (have) {
		snprintf(out, sz, "\"from\":\"?\",\"rssi\":%d,\"snr\":%d,\"hops\":%d,\"ttl\":%u", rssi,
			 snr, hops, ttl);
	} else {
		snprintf(out, sz, "\"from\":\"?\",\"rssi\":null,\"snr\":null,\"hops\":%d,\"ttl\":%u",
			 hops, ttl);
	}
}

void dash_on_lora_msg(const char *text)
{
	char meta[96];

	rx_meta(meta, sizeof(meta));

	k_mutex_lock(&fmt_mtx, K_FOREVER);
	if (strncmp(text, "!AL\t", 4) == 0) {
		(void)json_esc(esc, TEXT_ESC_MAX, text + 4);
		snprintf(line, sizeof(line), "\"t\":\"al\",%s,\"args\":\"%s\"", meta, esc);
		event(line);
	} else if (text[0] == '!' && text[1] != '!') {
		/* some other L1 system line that leaked through the old classifier */
	} else {
		bool whole = json_esc(esc, TEXT_ESC_MAX, text);

		snprintf(line, sizeof(line),
			 "\"t\":\"msg\",\"dir\":\"rx\",%s,\"partial\":false,\"text\":\"%s\"%s", meta, esc,
			 whole ? "" : ",\"cut\":true");
		event(line);
	}
	k_mutex_unlock(&fmt_mtx);
}

void dash_on_cs_result(const struct cs_sweep_result *r)
{
	char a[16], b[16], c[16], d[16];

	k_mutex_lock(&fmt_mtx, K_FOREVER);
	snprintf(line, sizeof(line),
		 "{\"t\":\"cs\",\"peer\":\"%s\",\"ifft\":%s,\"ps\":%s,\"rtt\":%s,\"raw\":%s}", r->peer,
		 num(a, sizeof(a), r->d.ifft, 2), num(b, sizeof(b), r->d.phase_slope, 2),
		 num(c, sizeof(c), r->d.rtt, 2), num(d, sizeof(d), r->raw.ifft, 2));
	(void)ble_dash_send_line(line);
	k_mutex_unlock(&fmt_mtx);
}

void dash_on_mesh_msg(uint16_t from, const char *text)
{
	k_mutex_lock(&fmt_mtx, K_FOREVER);
	(void)json_esc(esc, TEXT_ESC_MAX, text);
	snprintf(line, sizeof(line), "\"t\":\"mesh\",\"dir\":\"rx\",\"from\":\"0x%04X\",\"text\":\"%s\"",
		 from, esc);
	event(line);
	k_mutex_unlock(&fmt_mtx);
}

void dash_on_mesh_ack(uint16_t from, uint16_t id)
{
	k_mutex_lock(&fmt_mtx, K_FOREVER);
	snprintf(line, sizeof(line), "\"t\":\"mesh\",\"dir\":\"ack\",\"from\":\"0x%04X\",\"id\":%u",
		 from, id);
	event(line);
	k_mutex_unlock(&fmt_mtx);
}

void dash_on_mesh_fail(uint16_t id)
{
	k_mutex_lock(&fmt_mtx, K_FOREVER);
	snprintf(line, sizeof(line), "\"t\":\"mesh\",\"dir\":\"fail\",\"id\":%u", id);
	event(line);
	k_mutex_unlock(&fmt_mtx);
}

/* ── Commands (BLE_LINK §3.3 + ours) ────────────────────────────────────── */

static void send_err(const char *s)
{
	char out[96];

	snprintf(out, sizeof(out), "{\"t\":\"err\",\"s\":\"%s\"}", s);
	emit(out);
}

static void set_display_id(const char *raw)
{
	char clean[BLE_DASH_CMD_MAX + 1];
	size_t o = 0;

	for (; *raw != '\0' && o < sizeof(clean) - 1; raw++) {
		uint8_t c = (uint8_t)*raw;

		if (c >= 0x20 && c != '[' && c != ']' && c != '|') {
			clean[o++] = (char)c;
		}
	}
	clean[o] = '\0';

	const char *start = clean;

	while (*start == ' ') {
		start++;
	}
	char *end = clean + strlen(clean);

	while (end > start && end[-1] == ' ') {
		*--end = '\0';
	}
	if (*start == '\0') {
		return;
	}
	/* ≤ 24 B on a character boundary */
	size_t n = strlen(start);

	if (n > SENDER_ID_MAX_BYTES) {
		n = SENDER_ID_MAX_BYTES;
		while (n > 0 && ((uint8_t)start[n] & 0xC0) == 0x80) {
			n--;
		}
	}
	char cut[SENDER_ID_MAX_BYTES + 1];

	memcpy(cut, start, n);
	cut[n] = '\0';
	(void)node_cfg_set_sender_id(cut);
}

static void handle_command(const char *cmd)
{
	LOG_INF("dash cmd: %.40s", cmd);

	if (strcmp(cmd, "GET") == 0) {
		send_everything();
	} else if (strncmp(cmd, "MSG ", 4) == 0) {
		/* "[<name>] text", as every pager does, cut to the link's maximum */
		static char body[LORA_MSG_MAX_BYTES + 1];
		int n = snprintf(body, sizeof(body), "[%s] %s", node_cfg_sender_id(), cmd + 4);

		if (n >= (int)sizeof(body)) {
			size_t k = sizeof(body) - 1;

			while (k > 0 && ((uint8_t)body[k] & 0xC0) == 0x80) {
				k--;
			}
			body[k] = '\0';
		}
		int err = lora_link_send(body);

		if (err) {
			send_err(err == -ENOMSG ? "tx queue full" : err == -EMSGSIZE ? "too long" : "not sent");
			return;
		}
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		(void)json_esc(esc, TEXT_ESC_MAX, cmd + 4);
		snprintf(line, sizeof(line), "\"t\":\"msg\",\"dir\":\"tx\",\"text\":\"%s\"", esc);
		event(line);
		k_mutex_unlock(&fmt_mtx);
		/* the old link reports no completion; the queue accepting it is the ack */
		(void)ble_dash_send_line("{\"t\":\"txdone\"}");
	} else if (strncmp(cmd, "MMSG ", 5) == 0) {
		/* Bluetooth Mesh group chat. Queued: the send itself can block
		 * on TX starvation, and mesh_stub.c then resends it each
		 * window until a peer's receipt (dir "ack") or a give-up
		 * (dir "fail") comes back through dash_on_mesh_*.
		 */
#if defined(CONFIG_APP_MESH_STUB)
		int mesh_stub_send_text_async(const char *text);
		int err = mesh_stub_send_text_async(cmd + 5);
#else
		int err = -ENOSYS;
#endif

		if (err) {
			send_err(err == -EMSGSIZE   ? "mesh text > 87 B"
				 : err == -ENOTCONN ? "mesh not provisioned"
				 : err == -ENOMSG   ? "mesh queue full"
						    : "mesh not built");
			return;
		}
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		(void)json_esc(esc, TEXT_ESC_MAX, cmd + 5);
		snprintf(line, sizeof(line), "\"t\":\"mesh\",\"dir\":\"tx\",\"text\":\"%s\"", esc);
		event(line);
		k_mutex_unlock(&fmt_mtx);
	} else if (strncmp(cmd, "ID ", 3) == 0) {
		set_display_id(cmd + 3);
		send_hello();
	} else if (strcmp(cmd, "BCN") == 0) {
		lora_link_beacon_now();
	} else if (strncmp(cmd, "TIME ", 5) == 0) {
		long long e = strtoll(cmd + 5, NULL, 10);

		if (app_time_set(e, APP_TIME_SRC_PHONE) != 0) {
			send_err("TIME <unix seconds>");
		}
	} else if (strncmp(cmd, "CSCAL", 5) == 0) {
		const char *arg = cmd + 5;
		float true_m = -1.0f;

		while (*arg == ' ') {
			arg++;
		}
		if (*arg == '\0') {
			send_err("CSCAL <true_m> | clear");
			return;
		}
		if (strcmp(arg, "clear") != 0) {
			true_m = strtof(arg, NULL);
		}

		char peer[8] = "";
		int n = 0, cm = 0;
		int err = cs_ranging_calibrate(true_m, peer, sizeof(peer), &n, &cm);

		if (err) {
			send_err(err == -ENODATA ? "no CS visit yet"
				 : err == -EAGAIN  ? "need one more CS visit"
				 : err == -EINVAL  ? "true distance 0.1..100 m"
				 : err == -ENOTSUP ? "this node does not measure"
						   : "calibration not saved");
			return;
		}
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		snprintf(line, sizeof(line),
			 "{\"t\":\"cfg\",\"cs_cal_cm\":%d,\"samples\":%d,\"peer\":\"%s\",\"applied\":\"now\"}",
			 cm, n, peer);
		emit(line);
		k_mutex_unlock(&fmt_mtx);
		send_hello();
	} else if (strncmp(cmd, "RELAY ", 6) == 0) {
		/* RELAY 1 | RELAY 0 - the §6 relay role, persisted, applied at once. */
		const char *v = cmd + 6;
		bool on = strcmp(v, "1") == 0 || strcmp(v, "on") == 0;

		if (!on && strcmp(v, "0") != 0 && strcmp(v, "off") != 0) {
			send_err("RELAY 1 | RELAY 0");
			return;
		}
		if (node_cfg_set_relay(on) != 0) {
			send_err("RELAY not saved");
			return;
		}
		lora_link_set_relay(on);
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		snprintf(line, sizeof(line), "{\"t\":\"cfg\",\"relay\":%s,\"applied\":\"now\"}",
			 on ? "true" : "false");
		emit(line);
		k_mutex_unlock(&fmt_mtx);
	} else if (strncmp(cmd, "TTL ", 4) == 0) {
		/* TTL <1-3> - ttl of the frames this node originates, persisted.
		 * 3 is the ceiling: receivers drop ttl > 3 as damage (§4).
		 */
		int t = cmd[4] - '0';

		if (t < 1 || t > 3 || cmd[5] != '\0') {
			send_err("TTL <1-3>");
			return;
		}
		if (node_cfg_set_mesh_ttl((uint8_t)t) != 0) {
			send_err("TTL not saved");
			return;
		}
		lora_link_set_mesh_ttl((uint8_t)t);
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		snprintf(line, sizeof(line), "{\"t\":\"cfg\",\"ttl\":%d,\"applied\":\"now\"}", t);
		emit(line);
		k_mutex_unlock(&fmt_mtx);
	} else if (strncmp(cmd, "NODEID ", 7) == 0) {
		const char *id = cmd + 7;
		bool ok = strlen(id) == 3 && id[0] >= 'A' && id[0] <= 'Z';

		for (int i = 1; ok && i < 3; i++) {
			ok = (id[i] >= '0' && id[i] <= '9') || (id[i] >= 'A' && id[i] <= 'F');
		}
		if (!ok) {
			send_err("NODEID <[A-Z][0-9A-F][0-9A-F]>");
			return;
		}
		if (node_cfg_set_node_id(id) != 0) {
			send_err("NODEID not saved");
			return;
		}
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		snprintf(line, sizeof(line), "{\"t\":\"cfg\",\"node_id\":\"%s\",\"applied\":\"reboot\"}", id);
		emit(line);
		k_mutex_unlock(&fmt_mtx);
		send_hello();
	} else if (strncmp(cmd, "EVAC ", 5) == 0) {
		cs_ranging_set_target(strcmp(cmd + 5, "off") == 0 || strcmp(cmd + 5, "OFF") == 0 ? "" : cmd + 5);
		send_status();
	} else if (strncmp(cmd, "TAG ", 4) == 0) {
		cs_ranging_set_tag(strcmp(cmd + 4, "on") == 0);
		send_status();
	} else {
		send_err("unknown command");
	}
}

/* ── Thread ─────────────────────────────────────────────────────────────── */

static void dash_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	static char cmd[BLE_DASH_CMD_MAX + 1];
	int64_t next_st = 0;
	int64_t last_nodes = 0;

	while (true) {
		int64_t now = k_uptime_get();

		if (ble_dash_consume_subscribed()) {
			send_everything();
			now = k_uptime_get();
			next_st = now + ST_PERIOD_MS;
			last_nodes = now;
		}
		while (ble_dash_poll_command(cmd, sizeof(cmd))) {
			handle_command(cmd);
		}
		if (ble_dash_ready()) {
			if (now >= next_st) {
				next_st = now + ST_PERIOD_MS;
				send_status();
			}
			if (now - last_nodes >= NODES_REFRESH_MS) {
				last_nodes = now;
				send_nodes();
			}
		}
		ble_dash_tick();
		k_sleep(K_MSEC(TICK_MS));
	}
}

int dash_start(void)
{
	int err = ble_dash_start();

	if (err) {
		return err;
	}
	k_thread_create(&dash_thread_data, dash_stack, K_THREAD_STACK_SIZEOF(dash_stack), dash_thread,
			NULL, NULL, NULL, 8, 0, K_NO_WAIT);
	k_thread_name_set(&dash_thread_data, "dash");
	return 0;
}
