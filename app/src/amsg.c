/* Addressed messages — see amsg.h. Port of BLE_6_lora_combo-seeeed amsg.c:
 * the same logic on this repo's lora_link (lora_link_send_line_ttl() sends
 * at once, or parks the line behind our own open frame), and no SOS profile
 * (the LLCC68 cannot do SF12 / BW125, §2 v1.26 "absent").
 */

#include "amsg.h"
#include "dash.h"
#include "node_cfg.h"
#include "relay.h"
#include "lora_link.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>

LOG_MODULE_REGISTER(amsg, CONFIG_APP_LOG_LEVEL);

#define TICK_MS     100
#define TRIES_MAX   3
#define OUT_N       6   /* messages tracked: in flight, or kept for a late ACK */
#define ACK_N       4   /* receipts waiting out their §8 hold */
#define SHOWN_N     32  /* (src, mid) already shown to the phone */
#define ENV_BYTES   20  /* "R|P53|4294967295|3|" */

enum out_state { OUT_FREE, OUT_SENT, OUT_ACKED, OUT_UNDELIVERED };

static const char *const state_name[] = { "", "sent", "acked", "undelivered" };

struct out_msg {
	enum out_state state;
	char dst[LORA_ID_MAX + 1];
	char mid[AMSG_MID_MAX + 1];
	char line[LORA_MAX_LINE_BYTES + 1];
	uint8_t tries;
	int64_t deadline_ms;  /* no ACK by then: back off and resend */
	int64_t resend_ms;    /* 0 = not backing off */
	int64_t touched_ms;
};

struct ack_due {
	bool used;
	uint8_t ttl;
	int64_t due_ms;
	char line[24];
};

struct shown {
	char src[LORA_ID_MAX + 1];
	char mid[AMSG_MID_MAX + 1];
};

static K_MUTEX_DEFINE(amsg_mtx);
static struct out_msg out[OUT_N];
static struct ack_due acks[ACK_N];
static struct shown shown[SHOWN_N];
static uint8_t shown_head;

static uint32_t fnv1a(const char *s)
{
	uint32_t h = 2166136261u;

	for (; *s != '\0'; s++) {
		h ^= (uint8_t)*s;
		h *= 16777619u;
	}
	return h;
}

static uint32_t msg_toa_ms(const char *line)
{
	return lora_link_toa_ms((uint16_t)(strlen(line) + ENV_BYTES));
}

/* There and back over two hops on the 2R-slot directed grid (§6 v1.27),
 * plus the destination's ACK hold. R = 2 at 0.48 s ≈ 17 s.
 */
static uint32_t rtt_max_ms(const char *line)
{
	uint32_t toa = msg_toa_ms(line);
	uint32_t r = MAX(lora_link_grid_fwd_n(), 1);

	return 2 * toa * (20 + 45 * (2 * r - 1)) / 10 + 4 * toa;
}

static void base36(uint32_t v, char *out_s)
{
	char tmp[8];
	int n = 0;

	do {
		uint32_t d = v % 36;

		tmp[n++] = (char)(d < 10 ? '0' + d : 'A' + d - 10);
		v /= 36;
	} while (v > 0 && n < AMSG_MID_MAX);

	for (int i = 0; i < n; i++) {
		out_s[i] = tmp[n - 1 - i];
	}
	out_s[n] = '\0';
}

static bool mid_valid(const char *m)
{
	size_t n = strlen(m);

	if (n < 1 || n > AMSG_MID_MAX) {
		return false;
	}
	for (size_t i = 0; i < n; i++) {
		char c = m[i];

		if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z'))) {
			return false;
		}
	}
	return true;
}

/* A slot: free, else the oldest finished one. amsg_mtx held. */
static struct out_msg *out_slot_locked(void)
{
	struct out_msg *best = NULL;

	for (int i = 0; i < OUT_N; i++) {
		if (out[i].state == OUT_FREE) {
			return &out[i];
		}
		if (out[i].state != OUT_SENT &&
		    (best == NULL || out[i].touched_ms < best->touched_ms)) {
			best = &out[i];
		}
	}
	return best;
}

int amsg_send(const char *dst, const char *text, char mid[AMSG_MID_MAX + 1])
{
	if (!lora_link_ready()) {
		return -ENODEV;
	}
	if (!relay_src_valid(dst) || strcmp(dst, node_cfg_node_id()) == 0 || text[0] == '\0') {
		return -EINVAL;
	}
	if (strlen(text) > AMSG_TEXT_MAX) {
		return -EMSGSIZE;
	}
	char body[AMSG_TEXT_MAX * 4 + 1];
	size_t o = 0;

	for (const char *p = text; *p != '\0'; p++) {
		if (*p == '\r') {
			continue;
		}
		if (*p == '\n') {
			memcpy(body + o, "[NL]", 4);
			o += 4;
		} else {
			body[o++] = *p;
		}
	}
	body[o] = '\0';

	/* the longest mid must fit too; checked before a mid (a flash write)
	 * is spent
	 */
	if (5 + LORA_ID_MAX + 1 + AMSG_MID_MAX + 1 + o > LORA_MAX_LINE_BYTES) {
		return -EMSGSIZE;
	}

	struct out_msg n = { .state = OUT_SENT, .tries = 1 };

	strcpy(n.dst, dst);
	base36(node_cfg_next_mid(), n.mid);

	int len = snprintf(n.line, sizeof(n.line), "!MSG\t%s\t%s\t%s", dst, n.mid, body);

	if (len < 0 || len >= (int)sizeof(n.line)) {
		return -EMSGSIZE; /* not reached: sized above */
	}

	k_mutex_lock(&amsg_mtx, K_FOREVER);
	struct out_msg *m = out_slot_locked();

	if (m == NULL) {
		k_mutex_unlock(&amsg_mtx);
		return -ENOMSG;
	}

	int err = lora_link_send_line_ttl(n.line, RELAY_TTL_MESH);

	if (err == 0) {
		n.touched_ms = k_uptime_get();
		n.deadline_ms = n.touched_ms + rtt_max_ms(n.line);
		*m = n;
		strcpy(mid, n.mid);
	}
	k_mutex_unlock(&amsg_mtx);

	LOG_INF("!MSG #%s to %s %s (receipt within %u ms)", n.mid, dst,
		err ? "refused" : "queued", rtt_max_ms(n.line));
	return err;
}

int amsg_cancel(const char *mid)
{
	int ret = -ENOENT;
	struct out_msg copy;

	k_mutex_lock(&amsg_mtx, K_FOREVER);
	for (int i = 0; i < OUT_N; i++) {
		if (out[i].state != OUT_FREE && strcmp(out[i].mid, mid) == 0) {
			if (out[i].state == OUT_SENT) {
				out[i].state = OUT_UNDELIVERED;
				out[i].touched_ms = k_uptime_get();
				copy = out[i];
				ret = 0;
			} else {
				ret = -EALREADY;
			}
			break;
		}
	}
	k_mutex_unlock(&amsg_mtx);

	if (ret == 0) {
		LOG_INF("!MSG #%s cancelled after %u send(s)", copy.mid, copy.tries);
		dash_on_amsg_state(copy.dst, copy.mid, copy.tries, state_name[copy.state]);
	}
	return ret;
}

int amsg_pending(void)
{
	int n = 0;

	k_mutex_lock(&amsg_mtx, K_FOREVER);
	for (int i = 0; i < OUT_N; i++) {
		n += out[i].state == OUT_SENT;
	}
	k_mutex_unlock(&amsg_mtx);
	return n;
}

void amsg_list(amsg_list_cb cb, void *ctx)
{
	struct out_msg snap[OUT_N];

	k_mutex_lock(&amsg_mtx, K_FOREVER);
	memcpy(snap, out, sizeof(snap));
	k_mutex_unlock(&amsg_mtx);

	for (int i = 0; i < OUT_N; i++) {
		if (snap[i].state != OUT_FREE) {
			cb(snap[i].dst, snap[i].mid, snap[i].tries, state_name[snap[i].state], ctx);
		}
	}
}

/* !MSG\t<dst>\t<mid>\t<text>: nothing to do unless dst is us. */
void amsg_on_msg(const char *args, const struct lora_rx_info *info)
{
	const char *me = node_cfg_node_id();

	if (strncmp(args, me, LORA_ID_MAX) != 0 || args[LORA_ID_MAX] != '\t') {
		return; /* §5 v1.27: not ours — parse nothing, show nothing */
	}

	const char *mp = args + LORA_ID_MAX + 1;
	const char *tab = strchr(mp, '\t');
	char mid[AMSG_MID_MAX + 1];

	if (tab == NULL || tab - mp > AMSG_MID_MAX) {
		return;
	}
	memcpy(mid, mp, tab - mp);
	mid[tab - mp] = '\0';
	if (!mid_valid(mid)) {
		return;
	}

	/* §8: never answer inline — 4 x ToA of what we heard. The receipt gets
	 * the relay cover the message had: hops + 1, at least 2 when it arrived
	 * weak (§8 v1.22).
	 */
	int hops = info->hops >= 0 ? info->hops : RELAY_TTL_MESH - info->ttl;
	uint8_t ttl = (uint8_t)CLAMP(hops + 1, 1, RELAY_TTL_MESH);

	if (info->rssi < -95 || info->snr < 5) {
		ttl = MAX(ttl, 2);
	}

	char line_rx[LORA_MAX_LINE_BYTES + 8];

	snprintf(line_rx, sizeof(line_rx), "!MSG\t%s", args);

	bool show = true;

	k_mutex_lock(&amsg_mtx, K_FOREVER);
	struct ack_due *a = NULL;

	for (int i = 0; i < ACK_N && a == NULL; i++) {
		a = acks[i].used ? NULL : &acks[i];
	}
	if (a != NULL) {
		a->used = true;
		a->ttl = ttl;
		a->due_ms = k_uptime_get() + 4 * msg_toa_ms(line_rx);
		snprintf(a->line, sizeof(a->line), "!ACK\t%s\t%s", info->src, mid);
	} else {
		LOG_WRN("receipt for %s #%s dropped: %d already waiting", info->src, mid, ACK_N);
	}

	for (int i = 0; i < SHOWN_N; i++) {
		if (strcmp(shown[i].src, info->src) == 0 && strcmp(shown[i].mid, mid) == 0) {
			show = false;
			break;
		}
	}
	if (show) {
		strcpy(shown[shown_head].src, info->src);
		strcpy(shown[shown_head].mid, mid);
		shown_head = (shown_head + 1) % SHOWN_N;
	}
	k_mutex_unlock(&amsg_mtx);

	LOG_INF("!MSG #%s from %s for us%s, receipt ttl %u", mid, info->src,
		show ? "" : " (again)", ttl);

	if (show) {
		char text[LORA_MAX_LINE_BYTES + 1];
		char *w = text;

		for (const char *r = tab + 1; *r != '\0' && w < text + sizeof(text) - 1;) {
			if (strncmp(r, "[NL]", 4) == 0) {
				*w++ = '\n';
				r += 4;
			} else {
				*w++ = *r++;
			}
		}
		*w = '\0';
		dash_on_amsg_rx(mid, text, info);
	}
}

/* !ACK\t<dst>\t<mid>: ours when dst is us and the sender is who we wrote to. */
void amsg_on_ack(const char *args, const struct lora_rx_info *info)
{
	const char *me = node_cfg_node_id();

	if (strncmp(args, me, LORA_ID_MAX) != 0 || args[LORA_ID_MAX] != '\t') {
		return;
	}

	const char *mid = args + LORA_ID_MAX + 1;
	bool hit = false;
	struct out_msg copy;

	k_mutex_lock(&amsg_mtx, K_FOREVER);
	for (int i = 0; i < OUT_N; i++) {
		struct out_msg *m = &out[i];

		if (m->state != OUT_FREE && strcmp(m->mid, mid) == 0 &&
		    strcmp(m->dst, info->src) == 0) {
			if (m->state != OUT_ACKED) {
				m->state = OUT_ACKED;
				m->touched_ms = k_uptime_get();
				copy = *m;
				hit = true;
			}
			break;
		}
	}
	k_mutex_unlock(&amsg_mtx);

	if (hit) {
		LOG_INF("!ACK #%s from %s after %u send(s)", copy.mid, copy.dst, copy.tries);
		dash_on_amsg_state(copy.dst, copy.mid, copy.tries, state_name[copy.state]);
	}
}

static void amsg_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sleep(K_MSEC(TICK_MS));

		int64_t now = k_uptime_get();
		struct out_msg changed[OUT_N];
		int nchanged = 0;

		k_mutex_lock(&amsg_mtx, K_FOREVER);

		for (int i = 0; i < ACK_N; i++) {
			struct ack_due *a = &acks[i];

			if (a->used && now >= a->due_ms) {
				a->used = false;
				int err = lora_link_send_line_ttl(a->line, a->ttl);

				LOG_INF("%s %s (ttl %u)", err ? "receipt refused:" : "queued", a->line,
					a->ttl);
			}
		}

		bool held = lora_link_frame_open();

		for (int i = 0; i < OUT_N; i++) {
			struct out_msg *m = &out[i];

			if (m->state != OUT_SENT) {
				continue;
			}
			if (held) {
				/* our own chat frame holds the radio: the clock for a
				 * reply cannot have started yet
				 */
				m->deadline_ms = MAX(m->deadline_ms, now + rtt_max_ms(m->line));
				continue;
			}
			if (now < m->deadline_ms) {
				continue;
			}
			if (m->tries >= TRIES_MAX) {
				m->state = OUT_UNDELIVERED;
				m->touched_ms = now;
				changed[nchanged++] = *m;
				continue;
			}
			if (m->resend_ms == 0) {
				/* §5 v1.27 backoff: FNV1a(src) mod 8 x ToA + random(0..ToA) */
				uint32_t toa = msg_toa_ms(m->line);

				m->resend_ms = now + (fnv1a(node_cfg_node_id()) % 8) * toa +
					       sys_rand32_get() % MAX(toa, 1u);
			}
			if (now < m->resend_ms) {
				continue;
			}
			/* same mid, new envelope pktid (relay_wrap) */
			if (lora_link_send_line_ttl(m->line, RELAY_TTL_MESH) == 0) {
				m->tries++;
				changed[nchanged++] = *m;
			}
			m->resend_ms = 0;
			m->touched_ms = now;
			m->deadline_ms = now + rtt_max_ms(m->line);
		}

		k_mutex_unlock(&amsg_mtx);

		for (int i = 0; i < nchanged; i++) {
			LOG_INF("!MSG #%s to %s: %s, %u send(s)", changed[i].mid, changed[i].dst,
				state_name[changed[i].state], changed[i].tries);
			dash_on_amsg_state(changed[i].dst, changed[i].mid, changed[i].tries,
					   state_name[changed[i].state]);
		}
	}
}

K_THREAD_DEFINE(amsg_tid, 2048, amsg_thread, NULL, NULL, NULL, 9, 0, 0);
