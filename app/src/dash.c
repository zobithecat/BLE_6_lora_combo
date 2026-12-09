/* BLE dashboard protocol — see dash.h. */

#include "dash.h"
#include "app_probe.h"
#include "amsg.h"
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
#define DASH_PROTO       "1.27" /* PROTOCOL.md; SOS profile absent (§2: LLCC68) */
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

/* Two rings, replayed to a phone on GET: the chat / alert history and
 * (BLE v1.5) the last PROBE_HISTORY field probes, so a phone that joins a
 * walk a minute late still files what this node heard. Each entry is the
 * JSON fields without braces or "age".
 */
#define PROBE_HISTORY  32
#define PROBE_BODY_MAX 288 /* worst case: every escaped field at its cap */

struct hring {
	char *body; /* cap x stride */
	int64_t *ms;
	char (*tag)[AMSG_MID_MAX + 1]; /* optional: our !MSG mid, for in-place updates */
	size_t stride;
	uint8_t cap, head, count;
};

static char hist_body[CONFIG_APP_DASH_HISTORY][HIST_BODY_MAX];
static int64_t hist_ms[CONFIG_APP_DASH_HISTORY];
static char hist_tag[CONFIG_APP_DASH_HISTORY][AMSG_MID_MAX + 1];
static struct hring hist = { hist_body[0], hist_ms, hist_tag, HIST_BODY_MAX,
			     CONFIG_APP_DASH_HISTORY };

static char probe_body[PROBE_HISTORY][PROBE_BODY_MAX];
static int64_t probe_ms[PROBE_HISTORY];
static struct hring probes = { probe_body[0], probe_ms, NULL, PROBE_BODY_MAX, PROBE_HISTORY };

static K_MUTEX_DEFINE(hist_mtx);

static void event_tagged(struct hring *r, const char *body, const char *tag)
{
	k_mutex_lock(&hist_mtx, K_FOREVER);
	uint8_t slot = (r->head + r->count) % r->cap;

	if (strlen(body) < r->stride) {
		strcpy(r->body + slot * r->stride, body);
		r->ms[slot] = k_uptime_get();
		if (r->tag != NULL) {
			strncpy(r->tag[slot], tag, AMSG_MID_MAX);
			r->tag[slot][AMSG_MID_MAX] = '\0';
		}
		if (r->count < r->cap) {
			r->count++;
		} else {
			r->head = (r->head + 1) % r->cap;
		}
	}
	k_mutex_unlock(&hist_mtx);

	static char out[LINE_MAX + 32];

	snprintf(out, sizeof(out), "{%s,\"age\":0}", body);
	(void)ble_dash_send_line(out);
}

static void event_in(struct hring *r, const char *body)
{
	event_tagged(r, body, "");
}

static void event(const char *body)
{
	event_in(&hist, body);
}

/* BLE v1.6: an addressed message keeps ONE row. Its tries/state change in
 * the stored row too, so a phone that subscribes later replays the state,
 * not the first echo. The row is "...,\"tries\":N,\"state\":\"...\",\"text\":...".
 */
static void hist_amsg_update(const char *mid, uint8_t tries, const char *state)
{
	static char tmp[HIST_BODY_MAX];

	k_mutex_lock(&hist_mtx, K_FOREVER);
	for (uint8_t i = 0; i < hist.count; i++) {
		uint8_t slot = (hist.head + i) % hist.cap;
		char *b = hist.body + slot * hist.stride;

		if (strcmp(hist.tag[slot], mid) != 0) {
			continue;
		}

		char *p1 = strstr(b, ",\"tries\":");
		char *p2 = strstr(b, ",\"text\":");

		if (p1 != NULL && p2 != NULL && p2 > p1) {
			int n = snprintf(tmp, sizeof(tmp), "%.*s,\"tries\":%u,\"state\":\"%s\"%s",
					 (int)(p1 - b), b, tries, state, p2);

			if (n > 0 && n < (int)hist.stride) {
				strcpy(b, tmp);
			}
		}
		break;
	}
	k_mutex_unlock(&hist_mtx);
}

static void replay(struct hring *r)
{
	int64_t now = k_uptime_get();
	static char out[HIST_BODY_MAX + 32];

	k_mutex_lock(&hist_mtx, K_FOREVER);
	uint8_t n = r->count;
	k_mutex_unlock(&hist_mtx);

	for (uint8_t i = 0; i < n; i++) {
		k_mutex_lock(&hist_mtx, K_FOREVER);
		uint8_t slot = (r->head + i) % r->cap;

		snprintf(out, sizeof(out), "{%s,\"age\":%u}", r->body + slot * r->stride,
			 (unsigned int)((now - r->ms[slot]) / 1000));
		k_mutex_unlock(&hist_mtx);
		emit(out);
	}
}

static void send_history(void)
{
	replay(&hist);
	replay(&probes);
}

/* ── Objects ────────────────────────────────────────────────────────────── */

static const char *cs_role(void)
{
	return IS_ENABLED(CONFIG_APP_CS_ROLE_DUAL)        ? "dual"
	       : IS_ENABLED(CONFIG_APP_CS_ROLE_INITIATOR) ? "initiator"
	       : IS_ENABLED(CONFIG_APP_CS_ROLE_REFLECTOR) ? "reflector"
							  : "none";
}

static const char *slot_json(char *buf, size_t sz)
{
	int r = lora_link_grid_slot();

	if (r < 0) {
		return "null";
	}
	snprintf(buf, sz, "%d", r);
	return buf;
}

static void send_hello(void)
{
	char sbuf[8];

	json_esc(desc, sizeof(desc), node_cfg_sender_id());
	/* The vehicle keys first (§3.2), then ours. kind = "anchor": a fixed CS
	 * anchor / mask node — the app draws the CS card and skips the cabin.
	 */
	snprintf(dline, sizeof(dline),
		 "{\"t\":\"hello\",\"id\":\"%s\",\"name\":\"%s\",\"fw\":\"" DASH_FW_VERSION
		 "\",\"proto\":\"" DASH_PROTO "\",\"freq\":%u.%u,\"sf\":%d,\"dbm\":%d"
		 ",\"bcn_s\":%d,\"warn_c\":null,\"sleep_s\":0"
		 ",\"kind\":\"anchor\",\"pos\":false,\"time\":true,\"cs_cal_cm\":%d"
		 ",\"board\":\"me25ls02\",\"cs\":\"%s\",\"mesh\":%s,\"evac\":%s,\"relay\":%s,\"ttl\":%u"
		 ",\"pwr_max\":%d,\"probe\":true,\"sos\":false,\"amsg\":true,\"rng\":true"
		 ",\"slot\":%s,\"fwd_n\":%u,\"csmode\":\"%s\"}",
		 node_cfg_node_id(), desc, (unsigned int)(RF_FREQ_HZ / 1000000),
		 (unsigned int)(RF_FREQ_HZ / 100000 % 10), RF_SF, lora_link_tx_power(),
		 CONFIG_APP_LORA_HB_INTERVAL_S, cs_ranging_cal_cm(), cs_role(),
		 IS_ENABLED(CONFIG_APP_MESH_STUB) ? "true" : "false",
		 IS_ENABLED(CONFIG_APP_CS_ROLE_NONE) ? "false" : "true",
		 lora_link_relay() ? "true" : "false", (unsigned int)lora_link_mesh_ttl(),
		 LORA_PWR_MAX, slot_json(sbuf, sizeof(sbuf)), lora_link_grid_fwd_n(),
		 cs_mode_name(cs_ranging_mode()));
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
	uint32_t fwd, fwd_drop, lbt, supp;
	char sbuf[8];

	lora_link_relay_stats(&fwd, &fwd_drop, &lbt);
	lora_link_fwd_stats(&supp);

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
		 ",\"relay\":%s,\"fwd\":%u,\"ttl\":%u,\"pwr\":%d,\"slot\":%s,\"fwd_n\":%u,\"supp\":%u"
		 ",\"profile\":\"normal\",\"profile_left_s\":null,\"sos\":null,\"pend\":%d"
		 ",\"ping\":%s,\"calib_s\":%u,\"csmode\":\"%s\"}",
		 (unsigned int)(k_uptime_get() / 1000), neighbour_count(),
		 lora_link_connected() ? "true" : "false",
		 have_rssi ? (snprintf(b1, sizeof(b1), "%d", rssi), b1) : "null", desc,
		 cs_ranging_connected() ? "true" : "false", have_cs ? "\"" : "",
		 have_cs ? cs.peer : "null", have_cs ? "\"" : "",
		 num(b2, sizeof(b2), have_cs ? cs.d.ifft : NAN, 2), cs_ranging_cal_cm(),
		 have_tgt ? "\"" : "", have_tgt ? tgt : "null", have_tgt ? "\"" : "",
		 cs_ranging_tag() ? "true" : "false",
		 IS_ENABLED(CONFIG_APP_MESH_STUB) ? "true" : "false", ble_dash_mtu(), time_json,
		 lora_link_relay() ? "true" : "false", fwd, (unsigned int)lora_link_mesh_ttl(),
		 lora_link_tx_power(), slot_json(sbuf, sizeof(sbuf)), lora_link_grid_fwd_n(), supp,
		 amsg_pending(), lora_link_ping_running() ? "true" : "false",
		 cs_ranging_anchor_calib_left_s(), cs_mode_name(cs_ranging_mode()));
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

	/* The envelope origin of the frame being delivered (kept by the link
	 * since 2026-10-19); "?" before the first frame.
	 */
	const char *src = lora_link_last_src();

	if (src[0] == '\0') {
		src = "?";
	}
	if (have) {
		snprintf(out, sz, "\"from\":\"%s\",\"rssi\":%d,\"snr\":%d,\"hops\":%d,\"ttl\":%u", src,
			 rssi, snr, hops, ttl);
	} else {
		snprintf(out, sz, "\"from\":\"%s\",\"rssi\":null,\"snr\":null,\"hops\":%d,\"ttl\":%u",
			 src, hops, ttl);
	}
}

/* A !TX probe arrived: run seq ts lat lon pwr, tab-separated (§5 v1.26).
 * CRC is off (§9), so a row whose run or seq fails the grammar is damage and
 * is dropped; the other fields go through as the strings they were, "-"
 * included - the phone files them, it does not compute with them here.
 */
static void dash_on_probe(const char *args, const char *meta)
{
	char buf[LORA_MAX_LINE_BYTES + 1];
	char *f[6];
	int nf = 0;

	strncpy(buf, args, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';
	for (char *p = buf; p != NULL && nf < 6;) {
		f[nf++] = p;
		p = strchr(p, '\t');
		if (p != NULL) {
			*p++ = '\0';
		}
	}
	if (nf < 6 || !app_probe_run_valid(f[0])) {
		return;
	}

	char *end;
	unsigned long seq = strtoul(f[1], &end, 10);

	if (f[1][0] < '0' || f[1][0] > '9' || *end != '\0' || seq == 0 || seq > UINT32_MAX) {
		return;
	}

	char ts[24], lat[24], lon[24], pwr[16];

	json_esc(ts, sizeof(ts), f[2]);
	json_esc(lat, sizeof(lat), f[3]);
	json_esc(lon, sizeof(lon), f[4]);
	json_esc(pwr, sizeof(pwr), f[5]);

	/* fmt_mtx is held by the caller (dash_on_lora_msg) */
	snprintf(line, sizeof(line),
		 "\"t\":\"probe\",\"dir\":\"rx\",\"run\":\"%s\",\"seq\":%lu,\"ts\":\"%s\",\"lat\":\"%s\""
		 ",\"lon\":\"%s\",\"pwr\":\"%s\",%s",
		 f[0], seq, ts, lat, lon, pwr, meta);
	event_in(&probes, line);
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
	} else if (strncmp(text, "!TX\t", 4) == 0) {
		dash_on_probe(text + 4, meta);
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
	char a[16], b[16], c[16], d[16], e[16];

	k_mutex_lock(&fmt_mtx, K_FOREVER);
	snprintf(line, sizeof(line),
		 "{\"t\":\"cs\",\"peer\":\"%s\",\"ifft\":%s,\"ps\":%s,\"rtt\":%s,\"raw\":%s,\"ifft_min\":%s}",
		 r->peer, num(a, sizeof(a), r->d.ifft, 2), num(b, sizeof(b), r->d.phase_slope, 2),
		 num(c, sizeof(c), r->d.rtt, 2), num(d, sizeof(d), r->raw.ifft, 2),
		 num(e, sizeof(e), r->ifft_min, 2));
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

/* !SOS\t<id>\t<alarm>\t<lat>\t<lon>\t<batt>\t<text> (§5 v1.26) heard on the
 * normal profile: kept in the history like an alert, one row per copy - the
 * phone collapses on (from, alarm). This radio cannot follow a fleet to the
 * SOS profile (LLCC68, no SF12/BW125), so these are the only ones it hears.
 */
void dash_on_sos(const char *args)
{
	char buf[LORA_MAX_LINE_BYTES + 1];
	char *f[6];
	int nf = 0;

	strncpy(buf, args, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';
	for (char *p = buf; p != NULL && nf < 6;) {
		f[nf++] = p;
		p = (nf < 6) ? strchr(p, '\t') : NULL;
		if (p != NULL) {
			*p++ = '\0';
		}
	}
	if (nf < 6 || f[1][0] < 'A' || f[1][0] > 'Z' || f[1][1] != '\0') {
		return;
	}

	char meta[96], lat[24], lon[24], batt[16], text[96];

	rx_meta(meta, sizeof(meta));
	json_esc(lat, sizeof(lat), f[2]);
	json_esc(lon, sizeof(lon), f[3]);
	json_esc(batt, sizeof(batt), f[4]);
	json_esc(text, sizeof(text), f[5]);

	k_mutex_lock(&fmt_mtx, K_FOREVER);
	snprintf(line, sizeof(line),
		 "\"t\":\"sos\",\"alarm\":\"%c\",\"lat\":\"%s\",\"lon\":\"%s\",\"batt\":\"%s\""
		 ",\"text\":\"%s\",%s",
		 f[1][0], lat, lon, batt, text, meta);
	event(line);
	k_mutex_unlock(&fmt_mtx);
}

/* An addressed message for us (BLE v1.6), shown once per (from, mid). Runs on
 * the RX thread while this frame is the last one, so rx_meta() is its own.
 */
void dash_on_amsg_rx(const char *mid, const char *text, const struct lora_rx_info *info)
{
	char meta[96];

	ARG_UNUSED(info);
	rx_meta(meta, sizeof(meta));

	k_mutex_lock(&fmt_mtx, K_FOREVER);
	(void)json_esc(esc, TEXT_ESC_MAX, text);
	snprintf(line, sizeof(line),
		 "\"t\":\"msg\",\"dir\":\"rx\",%s,\"partial\":false,\"mid\":\"%s\",\"dst\":\"%s\""
		 ",\"text\":\"%s\"",
		 meta, mid, node_cfg_node_id(), esc);
	event(line);
	k_mutex_unlock(&fmt_mtx);
}

/* Our addressed message moved on: same mid, dir tx, no text (BLE v1.6). */
void dash_on_amsg_state(const char *dst, const char *mid, uint8_t tries, const char *state)
{
	char out[128];

	hist_amsg_update(mid, tries, state);
	snprintf(out, sizeof(out),
		 "{\"t\":\"msg\",\"dir\":\"tx\",\"dst\":\"%s\",\"mid\":\"%s\",\"tries\":%u"
		 ",\"state\":\"%s\"}",
		 dst, mid, tries, state);
	(void)ble_dash_send_line(out);
}

/* We answered an addressed PING (BLE v1.5): who, and how we heard it. */
void dash_on_pong(int seq, const char *from, int16_t rssi, int8_t snr)
{
	char out[112];

	snprintf(out, sizeof(out), "{\"t\":\"pong\",\"seq\":%d,\"from\":\"%s\",\"rssi\":%d,\"snr\":%d}",
		 seq, from, rssi, snr);
	(void)ble_dash_send_line(out);
}

/* One seq of our own PING test (BLE v1.5). Live only, like pong. */
void dash_on_rng(const struct lora_rng_row *r)
{
	char out[256];

	if (!r->ok) {
		snprintf(out, sizeof(out),
			 "{\"t\":\"rng\",\"seq\":%u,\"dst\":\"%s\",\"ok\":false,\"late\":false"
			 ",\"rssi\":null,\"snr\":null,\"prssi\":null,\"psnr\":null,\"hops\":null"
			 ",\"ttl\":null,\"rtt_ms\":null,\"n\":%u,\"okn\":%u}",
			 r->seq, r->dst, r->n, r->okn);
	} else {
		char pr[16] = "null", ps[16] = "null";

		if (r->p_valid) {
			snprintf(pr, sizeof(pr), "%d", r->prssi);
			snprintf(ps, sizeof(ps), "%d", r->psnr);
		}
		snprintf(out, sizeof(out),
			 "{\"t\":\"rng\",\"seq\":%u,\"dst\":\"%s\",\"ok\":true,\"late\":%s"
			 ",\"rssi\":%d,\"snr\":%d,\"prssi\":%s,\"psnr\":%s,\"hops\":%d,\"ttl\":%u"
			 ",\"rtt_ms\":%u,\"n\":%u,\"okn\":%u}",
			 r->seq, r->dst, r->late ? "true" : "false", r->rssi, r->snr, pr, ps, r->hops,
			 r->ttl, r->rtt_ms, r->n, r->okn);
	}
	(void)ble_dash_send_line(out);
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

/* A coordinate token from the phone: a finite decimal in range, kept to 5
 * decimals for the wire (§5 v1.26). "-" = the phone has none.
 */
static bool coord_token(const char *s, double lim, char *out, size_t out_sz)
{
	if (strcmp(s, "-") == 0) {
		snprintf(out, out_sz, "-");
		return true;
	}

	char *end;
	double v = strtod(s, &end);

	if (end == s || *end != '\0' || !(v >= -lim && v <= lim)) {
		return false;
	}
	snprintf(out, out_sz, "%.5f", v);
	return true;
}

/* TX <run> <seq> [<lat> <lon>] [<pwr>] - BLE_LINK v1.5. The node composes
 * the line; there is no raw-line verb (§3.3).
 */
static void cmd_tx(const char *args)
{
	char buf[BLE_DASH_CMD_MAX + 1];
	char *tok[6];
	int n = 0;
	char *save;

	strncpy(buf, args, sizeof(buf) - 1);
	buf[sizeof(buf) - 1] = '\0';
	for (char *t = strtok_r(buf, " ", &save); t != NULL; t = strtok_r(NULL, " ", &save)) {
		if (n == ARRAY_SIZE(tok)) {
			n++;
			break;
		}
		tok[n++] = t;
	}

	struct app_probe p = { 0 };
	char *end;
	unsigned long seq = (n >= 2) ? strtoul(tok[1], &end, 10) : 0;

	if (n < 2 || n > 5 || !app_probe_run_valid(tok[0]) || tok[1][0] < '0' ||
	    tok[1][0] > '9' || *end != '\0' || seq == 0 || seq > UINT32_MAX) {
		send_err("TX <run [A-Za-z0-9]{1,8}> <seq >= 1> [<lat> <lon>] [<pwr>]");
		return;
	}
	strcpy(p.run, tok[0]);
	p.seq = (uint32_t)seq;

	/* 3 tokens: pwr; 4: lat lon; 5: lat lon pwr */
	const char *pwr = (n == 3 || n == 5) ? tok[n - 1] : NULL;

	if (n >= 4 && (!coord_token(tok[2], 90.0, p.lat, sizeof(p.lat)) ||
		       !coord_token(tok[3], 180.0, p.lon, sizeof(p.lon)))) {
		send_err("TX: lat -90..90, lon -180..180");
		return;
	}
	if (pwr != NULL && strcmp(pwr, "-") != 0) {
		long v = strtol(pwr, &end, 10);

		if (*end != '\0' || v < -9 || v > 22) {
			send_err("TX: pwr is dBm, -9..22");
			return;
		}
		snprintf(p.pwr, sizeof(p.pwr), "%ld", v);
	}

	int err = app_probe_send(&p);

	if (err) {
		send_err(err == -ENOMSG ? "tx queue full" : err == -EMSGSIZE ? "too long" : "probe not sent");
		return;
	}

	k_mutex_lock(&fmt_mtx, K_FOREVER);
	snprintf(line, sizeof(line),
		 "\"t\":\"probe\",\"dir\":\"tx\",\"run\":\"%s\",\"seq\":%u,\"ts\":\"%s\",\"lat\":\"%s\""
		 ",\"lon\":\"%s\",\"pwr\":\"%s\"",
		 p.run, (unsigned int)p.seq, p.ts, p.lat, p.lon, p.pwr);
	event_in(&probes, line);
	k_mutex_unlock(&fmt_mtx);
}

/* MSG @<dst> <text> - an addressed message (BLE v1.6). Its history row is
 * kept once with its text and mid, then updated by dash_on_amsg_state. No
 * txdone: the receipt is the completion.
 */
static void cmd_amsg(const char *dst, const char *text)
{
	char mid[AMSG_MID_MAX + 1];

	while (*text == ' ') {
		text++;
	}

	int err = amsg_send(dst, text, mid);

	if (err) {
		send_err(err == -EMSGSIZE ? "amsg > 40 B"
			 : err == -ENOMSG ? "too many messages in flight"
			 : err == -ENODEV ? "no LoRa radio"
			 : err == -EAGAIN ? "tx queue full"
					  : "MSG @<[A-Z][0-9A-F]{2}, not us> <text>");
		return;
	}

	k_mutex_lock(&fmt_mtx, K_FOREVER);
	(void)json_esc(esc, TEXT_ESC_MAX, text);
	snprintf(line, sizeof(line),
		 "\"t\":\"msg\",\"dir\":\"tx\",\"dst\":\"%s\",\"mid\":\"%s\",\"tries\":1"
		 ",\"state\":\"sent\",\"text\":\"%s\"",
		 dst, mid, esc);
	event_tagged(&hist, line, mid);
	k_mutex_unlock(&fmt_mtx);
}

/* PING <dst> [n] [cadence_s] - BLE_LINK v1.5 link check, rows as t:"rng". */
static void cmd_ping(const char *args)
{
	char dst[8] = "";
	unsigned int n = 10, cadence = 10;
	char extra[2];
	int k = sscanf(args, "%7s %u %u %1s", dst, &n, &cadence, extra);

	if (k < 1 || k > 3 || n < 1 || n > 1000 || cadence > 3600) {
		send_err("PING <dst> [n 1-1000] [cadence_s]");
		return;
	}

	int err = lora_link_ping_start(dst, (uint16_t)n, (uint16_t)cadence);

	if (err == -ERANGE) {
		char s[48];

		snprintf(s, sizeof(s), "PING cadence >= %u s at this grid",
			 lora_link_ping_floor_s());
		send_err(s);
	} else if (err) {
		send_err(err == -ENODEV ? "no LoRa radio" : "PING <[A-Z][0-9A-F]{2}, not us>");
	}
}

static void handle_command(const char *cmd)
{
	LOG_INF("dash cmd: %.40s", cmd);

	if (strcmp(cmd, "GET") == 0) {
		send_everything();
	} else if (strncmp(cmd, "MSG ", 4) == 0) {
		const char *text = cmd + 4;

		/* BLE v1.6 reserved forms: "@<id> " is addressed, "@cancel " stops
		 * one; "@@..." is chat that had to be escaped, stripped once.
		 */
		if (strncmp(text, "@cancel ", 8) == 0) {
			int err = amsg_cancel(text + 8);

			if (err) {
				send_err(err == -EALREADY ? "already acked or given up" : "no such mid");
			}
			return;
		}
		if (text[0] == '@' && strlen(text) > 4 && text[4] == ' ') {
			char dst[LORA_ID_MAX + 1] = { text[1], text[2], text[3], '\0' };

			if (relay_src_valid(dst)) {
				cmd_amsg(dst, text + 5);
				return;
			}
		}
		if (text[0] == '@' && text[1] == '@') {
			text++;
		}

		/* "[<name>] text", as every pager does, cut to the link's maximum */
		static char body[LORA_MSG_MAX_BYTES + 1];
		int n = snprintf(body, sizeof(body), "[%s] %s", node_cfg_sender_id(), text);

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
		(void)json_esc(esc, TEXT_ESC_MAX, text);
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
	} else if (strncmp(cmd, "PWR ", 4) == 0) {
		/* PWR <dBm> - TX power, 0..pwr_max, persisted, next frame on. */
		char *end;
		long dbm = strtol(cmd + 4, &end, 10);

		if (end == cmd + 4 || *end != '\0' || dbm < 0 || dbm > LORA_PWR_MAX) {
			send_err("PWR <0-22 dBm>");
			return;
		}
		if (node_cfg_set_tx_power((int)dbm) != 0) {
			send_err("PWR not saved");
			return;
		}
		lora_link_set_tx_power((int8_t)dbm);
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		snprintf(line, sizeof(line), "{\"t\":\"cfg\",\"pwr\":%d,\"applied\":\"now\"}",
			 lora_link_tx_power());
		emit(line);
		k_mutex_unlock(&fmt_mtx);
	} else if (strncmp(cmd, "TX ", 3) == 0) {
		cmd_tx(cmd + 3);
	} else if (strncmp(cmd, "TIME ", 5) == 0) {
		long long e = strtoll(cmd + 5, NULL, 10);

		int terr = app_time_set(e, APP_TIME_SRC_PHONE);

		/* -EALREADY: the host's NTP clock is fresher and outranks the
		 * phone (PROTOCOL §5 v1.31) - kept, and nothing is said.
		 */
		if (terr != 0 && terr != -EALREADY) {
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
	} else if (strcmp(cmd, "PING stop") == 0) {
		lora_link_ping_stop();
	} else if (strncmp(cmd, "PING ", 5) == 0) {
		cmd_ping(cmd + 5);
	} else if (strncmp(cmd, "EM ", 3) == 0 || strcmp(cmd, "EM") == 0 ||
		   strncmp(cmd, "SOS", 3) == 0) {
		/* §2 v1.26 "absent": the LLCC68 has no SF12 at BW125. Said, not
		 * silently ignored, so the phone never thinks it moved the fleet.
		 */
		send_err("no SOS profile on LLCC68");
	} else if (strncmp(cmd, "GRID ", 5) == 0) {
		/* GRID <r> <R> | GRID - <R> - the §6 forward grid, persisted. */
		char rs[4];
		unsigned int rn;
		char extra[2];
		int slot = -1;

		if (sscanf(cmd + 5, "%3s %u %1s", rs, &rn, extra) != 2 || rn < 1 ||
		    rn > NODE_CFG_FWD_N_MAX ||
		    (strcmp(rs, "-") != 0 &&
		     (rs[0] < '0' || rs[0] > '9' || rs[1] != '\0' || (slot = rs[0] - '0') >= (int)rn))) {
			send_err("GRID <r 0..R-1 | -> <R 1-4>");
			return;
		}
		if (node_cfg_set_grid(slot, (uint8_t)rn) != 0) {
			send_err("GRID not saved");
			return;
		}
		lora_link_set_grid(slot, (uint8_t)rn);
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		if (slot < 0) {
			snprintf(line, sizeof(line),
				 "{\"t\":\"cfg\",\"slot\":null,\"fwd_n\":%u,\"applied\":\"now\"}", rn);
		} else {
			snprintf(line, sizeof(line),
				 "{\"t\":\"cfg\",\"slot\":%d,\"fwd_n\":%u,\"applied\":\"now\"}", slot, rn);
		}
		emit(line);
		k_mutex_unlock(&fmt_mtx);
	} else if (strncmp(cmd, "TAG ", 4) == 0) {
		enum cs_mode m = strcmp(cmd + 4, "on") == 0 ? CS_MODE_TAG : CS_MODE_DUAL;

		(void)node_cfg_set_cs_mode(m);
		cs_ranging_set_mode(m);
		send_status();
	} else if (strncmp(cmd, "CS ", 3) == 0) {
		/* CS off | anchor | dual | tag - what this node does with Channel
		 * Sounding, persisted (cs_ranging.h).
		 */
		int m = cs_mode_parse(cmd + 3);

		if (m < 0) {
			send_err("CS off | anchor | dual | tag");
			return;
		}
		if (node_cfg_set_cs_mode(m) != 0) {
			send_err("CS mode not saved");
			return;
		}
		cs_ranging_set_mode((enum cs_mode)m);
		k_mutex_lock(&fmt_mtx, K_FOREVER);
		snprintf(line, sizeof(line), "{\"t\":\"cfg\",\"csmode\":\"%s\",\"applied\":\"now\"}",
			 cs_mode_name(cs_ranging_mode()));
		emit(line);
		k_mutex_unlock(&fmt_mtx);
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
