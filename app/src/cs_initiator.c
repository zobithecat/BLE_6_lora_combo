/*
 * Channel Sounding Initiator with Ranging Requestor.
 *
 * Derived from nRF Connect SDK's samples/bluetooth/channel_sounding/
 * ras_initiator (Copyright (c) 2024 Nordic Semiconductor ASA,
 * LicenseRef-Nordic-5-Clause). The measurement path — subevent capture, step
 * parsing, IQ accumulation, the distance engine and the median filter — is the
 * sample's, kept as-is because it is the part that has been validated against
 * real hardware. What changed is the orchestration around it:
 *
 *   - the linear main() became a restartable thread, so main() is free to run
 *     the LoRa link
 *   - a disconnect rescans instead of rebooting the SoC (the sample reboots;
 *     here that would take the LoRa pager down with it)
 *   - results are published through cs_ranging.h instead of only being logged
 *   - no DK LEDs — the module has none
 */

#include "cs_ranging.h"
#include "cs_dual.h"
#include "node_cfg.h"

/* On a dual-role build cs_dual.c owns the cs_ranging_* names and this file is
 * one of its two halves: same code, its public functions renamed csi_*.
 */
#if defined(CONFIG_APP_CS_ROLE_DUAL)
#define cs_ranging_start         csi_start
#define cs_ranging_connected     csi_connected
#define cs_ranging_distance      csi_distance
#define cs_ranging_best_distance csi_best_distance
#define cs_ranging_take_result   csi_take_result
#define cs_ranging_last_result   csi_last_result
#define cs_ranging_set_sweep     csi_set_sweep
#define cs_ranging_status        csi_status
#define cs_ranging_set_target    csi_set_target
#define cs_ranging_target        csi_target
#define cs_ranging_on_target     csi_on_target
#define cs_ranging_set_tag       csi_set_tag
#define cs_ranging_tag           csi_tag
#define cs_ranging_calibrate     csi_calibrate
#define cs_ranging_cal_cm        csi_cal_cm
#endif

#include "lora_link.h"

static bool raw_distance(struct cs_distance *out);
static float raw_ifft_min(void);

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/types.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/cs.h>
#include <zephyr/bluetooth/gatt.h>
#include <bluetooth/scan.h>
#include <bluetooth/gatt_dm.h>
#include <bluetooth/cs_de.h>
#include <bluetooth/services/ras.h>

#include <zephyr/logging/log.h>
#if defined(CONFIG_APP_CS_RAW)
#include "cs_raw.h"
#endif
LOG_MODULE_REGISTER(cs_initiator, CONFIG_APP_LOG_LEVEL);

#define CS_THREAD_STACK_SIZE 4096
#define CS_THREAD_PRIORITY   5

#define CS_CONFIG_ID           0
#define NUM_MODE_0_STEPS       3
#define PROCEDURE_COUNTER_NONE (-1)
#define DE_SLIDING_WINDOW_SIZE 9
#define MAX_AP                 CONFIG_BT_RAS_MAX_ANTENNA_PATHS

#if defined(CONFIG_APP_CS_STEP_MODE_2_SUB_MODE_1)
#define CS_CONFIG_MODE BT_CONN_LE_CS_MAIN_MODE_2_SUB_MODE_1
#elif defined(CONFIG_APP_CS_STEP_MODE_2)
#define CS_CONFIG_MODE BT_CONN_LE_CS_MAIN_MODE_2_NO_SUB_MODE
#elif defined(CONFIG_APP_CS_STEP_MODE_1)
#define CS_CONFIG_MODE BT_CONN_LE_CS_MAIN_MODE_1_NO_SUB_MODE
#elif defined(CONFIG_APP_CS_STEP_MODE_3)
#define CS_CONFIG_MODE BT_CONN_LE_CS_MAIN_MODE_3_NO_SUB_MODE
#else
BUILD_ASSERT(false, "Invalid ranging mode");
#endif

#define LOCAL_PROCEDURE_MEM                                                                        \
	((BT_RAS_MAX_STEPS_PER_PROCEDURE * sizeof(struct bt_le_cs_subevent_step)) +                \
	 (BT_RAS_MAX_STEPS_PER_PROCEDURE * BT_RAS_MAX_STEP_DATA_LEN))

#define CHANNEL_INDEX_OFFSET            2
#define TONE_QI_OK_TONE_COUNT_THRESHOLD 15

static K_SEM_DEFINE(sem_remote_capabilities_obtained, 0, 1);
static K_SEM_DEFINE(sem_config_created, 0, 1);
static K_SEM_DEFINE(sem_cs_security_enabled, 0, 1);
static K_SEM_DEFINE(sem_connected, 0, 1);
static K_SEM_DEFINE(sem_disconnected, 0, 1);
static K_SEM_DEFINE(sem_discovery_done, 0, 1);
static K_SEM_DEFINE(sem_mtu_exchange_done, 0, 1);
static K_SEM_DEFINE(sem_security, 0, 1);
static K_SEM_DEFINE(sem_ras_features, 0, 1);
static K_SEM_DEFINE(sem_local_steps, 1, 1);
static K_SEM_DEFINE(sem_distance_estimate_updated, 0, 1);

static K_MUTEX_DEFINE(distance_estimate_buffer_mutex);

static struct bt_conn *connection;
static atomic_t peer_connected;

/* Both halves of a dual node register connection callbacks, and the stack
 * calls all of them for every link. This half owns the links it created.
 */
static bool conn_is_mine(struct bt_conn *conn)
{
	/* Every module that registers connection callbacks hears about every
	 * link: the reflector half of a dual node AND the BLE dashboard's
	 * phone (a peripheral link). This half owns the links it created — the
	 * central ones.
	 */
	struct bt_conn_info info;

	return bt_conn_get_info(conn, &info) == 0 && info.role == BT_CONN_ROLE_CENTRAL;
}

/* Who the current link is to. Reflectors advertise "CSR-<node id>"; the scan
 * match that precedes every connect carries that name, so the id is known
 * before the first measurement. "?" = a reflector on older firmware that
 * still advertises the fixed name. With several reflectors in range the
 * anchor visits them one sweep at a time (each reflector backs off after its
 * visit), and without this a distance could not be attributed to anyone.
 */
#define CS_ADV_NAME_PREFIX "CSR-"
static char pending_peer_id[NODE_ID_MAX_BYTES + 1] = "?";
static char current_peer_id[NODE_ID_MAX_BYTES + 1] = "?";
static uint16_t visit_no;   /* links made so far: tags a raw record's procedure to its visit */
/* The reflector's visit serial from its advertisement (cs_reflector.c);
 * 0xFFFF = it advertised none (older firmware).
 */
static uint16_t pending_peer_serial = 0xFFFF;
static uint16_t current_peer_serial = 0xFFFF;
static int64_t tour_holdoff_until_ms;

/* The median at the moment a sweep visit ends — one result per visit, which
 * is what the LoRa/mesh uplinks report. A free-running 10 s timer reported
 * some visits twice and others never once visits got shorter than it.
 */
static struct cs_sweep_result last_result;
static atomic_t last_result_fresh;

/* ── Calibration (cs_ranging.h) ─────────────────────────────────────────── */

/* Raw ifft of the last few finished visits, for cs_ranging_calibrate(). */
#define CAL_RING 8
#define CAL_WINDOW_MS 120000
struct cal_sample {
	float raw_ifft;
	char peer[8];
	int64_t at_ms;
};
static struct cal_sample cal_ring[CAL_RING];
static uint8_t cal_head, cal_count;
static K_MUTEX_DEFINE(cal_mtx);

static void cal_apply(struct cs_distance *d)
{
	float off = (float)node_cfg_cs_cal_cm() / 100.0f;

	if (off == 0.0f) {
		return;
	}
	if (isfinite(d->ifft)) {
		d->ifft -= off;
	}
	if (isfinite(d->phase_slope)) {
		d->phase_slope -= off;
	}
}

static void cal_note(const char *peer, float raw_ifft)
{
	if (!isfinite(raw_ifft)) {
		return;
	}
	k_mutex_lock(&cal_mtx, K_FOREVER);
	struct cal_sample *s = &cal_ring[(cal_head + cal_count) % CAL_RING];

	s->raw_ifft = raw_ifft;
	strncpy(s->peer, peer, sizeof(s->peer) - 1);
	s->peer[sizeof(s->peer) - 1] = '\0';
	s->at_ms = k_uptime_get();
	if (cal_count < CAL_RING) {
		cal_count++;
	} else {
		cal_head = (cal_head + 1) % CAL_RING;
	}
	k_mutex_unlock(&cal_mtx);
}

static int cmp_float(const void *a, const void *b)
{
	float x = *(const float *)a, y = *(const float *)b;

	return (x > y) - (x < y);
}

int cs_ranging_calibrate(float true_m, char *peer_out, size_t peer_sz, int *samples_out,
			 int *offset_cm_out)
{
	if (true_m < 0.0f) {
		int err = node_cfg_set_cs_cal_cm(0);

		if (offset_cm_out) {
			*offset_cm_out = 0;
		}
		if (samples_out) {
			*samples_out = 0;
		}
		if (peer_out && peer_sz) {
			peer_out[0] = '\0';
		}
		return err;
	}
	if (!(true_m >= 0.1f && true_m <= 100.0f)) {
		return -EINVAL;
	}

	float v[CAL_RING];
	int n = 0;
	char peer[8] = "";
	int64_t now = k_uptime_get();

	k_mutex_lock(&cal_mtx, K_FOREVER);
	if (cal_count == 0) {
		k_mutex_unlock(&cal_mtx);
		return -ENODATA;
	}
	/* the peer of the newest sample is the one being calibrated against */
	strcpy(peer, cal_ring[(cal_head + cal_count - 1) % CAL_RING].peer);
	for (uint8_t i = 0; i < cal_count; i++) {
		const struct cal_sample *s = &cal_ring[(cal_head + i) % CAL_RING];

		if (now - s->at_ms <= CAL_WINDOW_MS && strcmp(s->peer, peer) == 0) {
			v[n++] = s->raw_ifft;
		}
	}
	k_mutex_unlock(&cal_mtx);

	if (n < 2) {
		return -EAGAIN;
	}
	qsort(v, n, sizeof(v[0]), cmp_float);
	float med = (n % 2) ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2.0f;
	int cm = (int)lroundf((med - true_m) * 100.0f);
	int err = node_cfg_set_cs_cal_cm(cm);

	if (err) {
		return err;
	}
	if (peer_out && peer_sz) {
		strncpy(peer_out, peer, peer_sz - 1);
		peer_out[peer_sz - 1] = '\0';
	}
	if (samples_out) {
		*samples_out = n;
	}
	if (offset_cm_out) {
		*offset_cm_out = cm;
	}
	LOG_INF("cs calibrated against %s: %d samples, median %.2f m, true %.2f m -> offset %d cm",
		peer, n, (double)med, (double)true_m, cm);
	return 0;
}

int cs_ranging_cal_cm(void)
{
	return node_cfg_cs_cal_cm();
}

/* Evac target ("" = touring). Written from the shell / LoRa thread, read by
 * the worker at the top of a turn and once a second inside a held link; a
 * torn read of a 3-character id is not worth a lock.
 */
static char evac_target[NODE_ID_MAX_BYTES + 1];

/* Procedures per second go from ~1 to ~5 in evac mode. It starves Bluetooth
 * Mesh for as long as the link is held (see the procedure-interval note in
 * session_run) — accepted: a mask being led to an exit has one job.
 */
#define EVAC_PROCEDURE_INTERVAL 10
#define EVAC_SLICE_S            30

/* ── Tag mode ── see cs_ranging.h */
#define TAG_VISIT_S      3
#define TAG_SEEN_FRESH_MS 30000
#define TAG_MAX_ANCHORS  8

struct tag_anchor {
	char id[NODE_ID_MAX_BYTES + 1];
	int64_t seen_ms;     /* last heard advertising */
	int64_t measured_ms; /* last visit that produced a distance */
	float ifft;
	bool in_round;       /* measured since the last !CSA line */
	float ifft_min;      /* the visit's lowest ifft */
};

static bool tag_mode = IS_ENABLED(CONFIG_APP_CS_TAG_MODE);
/* A room anchor in its calibration window tours like a tag, but stays a
 * dual node that also reflects (cs_dual.c decides the turns).
 */
static bool calib_tour;
static struct tag_anchor tag_anchors[TAG_MAX_ANCHORS];
static char tag_target[NODE_ID_MAX_BYTES + 1];

void cs_ranging_set_tag(bool on)
{
	tag_mode = on;
	LOG_INF("tag mode %s", on ? "on" : "off");
}

bool cs_ranging_tag(void)
{
	return tag_mode;
}

void csi_set_tour(bool on)
{
	calib_tour = on;
	LOG_INF("anchor tour %s", on ? "on" : "off");
}

/* Touring: short visits to the anchor set, one !CSA line per round. */
static bool touring(void)
{
	return tag_mode || calib_tour;
}

#if !defined(CONFIG_APP_CS_ROLE_DUAL)
void cs_ranging_set_mode(enum cs_mode m)
{
	ARG_UNUSED(m); /* fixed-role build */
}

enum cs_mode cs_ranging_mode(void)
{
	return CS_MODE_DUAL;
}

void cs_ranging_anchor_calibrate(uint32_t seconds)
{
	ARG_UNUSED(seconds);
}

uint32_t cs_ranging_anchor_calib_left_s(void)
{
	return 0;
}
#endif

/* CONFIG_APP_CS_ANCHOR_SET: the room's anchors, "P14,P15,P16,P17". Touring
 * visits only these. A dual node (the edge-router anchor, other masks) also
 * advertises "CSR-<id>", and a tag that took it for an anchor spent a fifth
 * of its time there (2026-11-04: P11 visited P10 every round). Empty: any.
 */
static bool in_anchor_set(const char *id)
{
	const char *set = CONFIG_APP_CS_ANCHOR_SET;
	size_t n = strlen(id);

	if (set[0] == '\0') {
		return true;
	}
	for (const char *p = set; *p != '\0';) {
		const char *end = strchr(p, ',');
		size_t len = end ? (size_t)(end - p) : strlen(p);

		if (len == n && strncmp(p, id, n) == 0) {
			return true;
		}
		p = end ? end + 1 : p + len;
	}
	return false;
}

static struct tag_anchor *tag_slot(const char *id, bool create)
{
	struct tag_anchor *free_slot = NULL;

	for (int i = 0; i < TAG_MAX_ANCHORS; i++) {
		if (strcmp(tag_anchors[i].id, id) == 0) {
			return &tag_anchors[i];
		}
		if (free_slot == NULL && tag_anchors[i].id[0] == '\0') {
			free_slot = &tag_anchors[i];
		}
	}
	if (create && free_slot != NULL) {
		strncpy(free_slot->id, id, sizeof(free_slot->id) - 1);
	}
	return create ? free_slot : NULL;
}

static void tag_note_seen(const char *id)
{
	if (id[0] == '?' || id[0] == '\0' || strcmp(id, node_cfg_node_id()) == 0 ||
	    !in_anchor_set(id)) {
		return;
	}
	struct tag_anchor *a = tag_slot(id, true);

	if (a != NULL) {
		a->seen_ms = k_uptime_get();
	}
}

/* The anchor heard recently and measured longest ago; "" if none known. */
static void tag_pick_target(void)
{
	int64_t now = k_uptime_get();
	struct tag_anchor *best = NULL;

	for (int i = 0; i < TAG_MAX_ANCHORS; i++) {
		struct tag_anchor *a = &tag_anchors[i];

		if (a->id[0] == '\0' || now - a->seen_ms > TAG_SEEN_FRESH_MS) {
			continue;
		}
		if (best == NULL || a->measured_ms < best->measured_ms) {
			best = a;
		}
	}

	/* Nobody heard yet: with a known set, go by the list - the name filter
	 * then never lets a non-anchor in, and an anchor that is down only
	 * costs its scan turn.
	 */
	if (best == NULL && CONFIG_APP_CS_ANCHOR_SET[0] != '\0') {
		const char *set = CONFIG_APP_CS_ANCHOR_SET;

		for (const char *p = set; *p != '\0';) {
			const char *end = strchr(p, ',');
			size_t len = end ? (size_t)(end - p) : strlen(p);
			char id[NODE_ID_MAX_BYTES + 1];

			if (len > 0 && len <= NODE_ID_MAX_BYTES) {
				memcpy(id, p, len);
				id[len] = '\0';
				struct tag_anchor *a = strcmp(id, node_cfg_node_id()) ? tag_slot(id, true)
										      : NULL;

				if (a != NULL && (best == NULL || a->measured_ms < best->measured_ms)) {
					best = a;
				}
			}
			p = end ? end + 1 : p + len;
		}
	}
	strcpy(tag_target, best ? best->id : "");
}

/* One LoRa line per round: every fresh anchor measured once since the last
 * line. "!CSA\t<me>\tP14:4.48\tP15:1.65..." — L1 so pagers drop it
 * instead of showing it as chat. Fits 60 B for up to four anchors.
 */
static void tag_note_result(const char *id, float ifft, float ifft_min)
{
	if (!in_anchor_set(id)) {
		return;
	}
	struct tag_anchor *a = tag_slot(id, true);
	int64_t now = k_uptime_get();

	if (a == NULL || ifft != ifft) {
		return;
	}
	a->measured_ms = now;
	a->ifft = ifft;
	a->ifft_min = ifft_min;
	a->in_round = true;

	int fresh = 0, done = 0;

	for (int i = 0; i < TAG_MAX_ANCHORS; i++) {
		if (tag_anchors[i].id[0] && now - tag_anchors[i].seen_ms <= TAG_SEEN_FRESH_MS) {
			fresh++;
			done += tag_anchors[i].in_round;
		}
	}
	if (done < fresh || done < 3) {
		return;
	}

	char line[LORA_MAX_LINE_BYTES + 1];
	int n = snprintf(line, sizeof(line), "!CSA\t%s", node_cfg_node_id());

	for (int i = 0; i < TAG_MAX_ANCHORS && n > 0 && n < (int)sizeof(line); i++) {
		struct tag_anchor *t = &tag_anchors[i];

		if (!t->in_round) {
			continue;
		}
		/* "<id>:<median>/<min>" - the visit's floor rides along since
		 * 2026-11-05; the edge router takes the item with or without it.
		 */
		int cm = (int)(t->ifft * 100.0f + (t->ifft < 0 ? -0.5f : 0.5f));
		int mn = (int)(t->ifft_min * 100.0f + (t->ifft_min < 0 ? -0.5f : 0.5f));
		unsigned int a = cm < 0 ? (unsigned int)-cm : (unsigned int)cm;
		unsigned int b = mn < 0 ? (unsigned int)-mn : (unsigned int)mn;
		int w = snprintf(line + n, sizeof(line) - n, "\t%s:%s%u.%02u/%s%u.%02u", t->id,
				 cm < 0 ? "-" : "", a / 100, a % 100, mn < 0 ? "-" : "", b / 100,
				 b % 100);

		if (w <= 0 || w >= (int)sizeof(line) - n) {
			break; /* out of room: the rest goes in the next round */
		}
		n += w;
		t->in_round = false;
	}
	if (lora_link_send_line(line) == 0) {
		LOG_INF(">>> %s", line);
	}
}

void cs_ranging_set_target(const char *id)
{
	if (id == NULL || id[0] == '\0' || strcmp(id, "off") == 0 || strcmp(id, "OFF") == 0) {
		evac_target[0] = '\0';
		LOG_INF("evac target cleared — touring");
		return;
	}
	strncpy(evac_target, id, sizeof(evac_target) - 1);
	evac_target[sizeof(evac_target) - 1] = '\0';
	LOG_INF("evac target: %s", evac_target);
}

bool cs_ranging_target(char *out, size_t out_sz)
{
	if (evac_target[0] == '\0') {
		return false;
	}
	if (out != NULL && out_sz > 0) {
		strncpy(out, evac_target, out_sz - 1);
		out[out_sz - 1] = '\0';
	}
	return true;
}

bool cs_ranging_on_target(void)
{
	return evac_target[0] != '\0' && atomic_get(&peer_connected) == 1 &&
	       strcmp(current_peer_id, evac_target) == 0;
}

/* Sweep timing, runtime-tunable over the LoRa mesh ("SYS CSRATE <c> <g>",
 * see main.c). Plain writes are fine: the sweep loop reads each value once
 * per cycle and any torn intermediate is still a sane number of seconds.
 */
static uint32_t sweep_connected_s = CONFIG_APP_CS_SWEEP_CONNECTED_S;
static uint32_t sweep_gap_s = CONFIG_APP_CS_SWEEP_GAP_S;

void cs_ranging_set_sweep(unsigned int connected_s, unsigned int gap_s)
{
	sweep_connected_s = CLAMP(connected_s, 3, 120);
	sweep_gap_s = CLAMP(gap_s, 1, 60);
	LOG_INF("sweep retuned: %u s connected / %u s mesh gap",
		sweep_connected_s, sweep_gap_s);
}

NET_BUF_SIMPLE_DEFINE_STATIC(latest_local_steps, LOCAL_PROCEDURE_MEM);
NET_BUF_SIMPLE_DEFINE_STATIC(latest_peer_steps, BT_RAS_PROCEDURE_MEM);

static int32_t most_recent_local_ranging_counter = PROCEDURE_COUNTER_NONE;
static int32_t dropped_ranging_counter = PROCEDURE_COUNTER_NONE;
static uint32_t ras_feature_bits;

struct distance_estimate_buffer {
	cs_de_dist_estimates_t estimates[DE_SLIDING_WINDOW_SIZE];
	uint8_t num_valid;
	uint8_t index;
};

static struct distance_estimate_buffer distance_estimate_buffers[MAX_AP];
static struct bt_conn_le_cs_config cs_config;

static uint16_t m_n_iqs[CONFIG_BT_RAS_MAX_ANTENNA_PATHS][CS_DE_NUM_CHANNELS];
static cs_de_report_t m_cs_de_report;

/* ── Distance bookkeeping ───────────────────────────────────────────────── */

static void store_distance_estimates_in_buffer(cs_de_dist_estimates_t *p_estimates,
					       struct distance_estimate_buffer *buffer)
{
	k_mutex_lock(&distance_estimate_buffer_mutex, K_FOREVER);

	memcpy(&buffer->estimates[buffer->index], p_estimates, sizeof(cs_de_dist_estimates_t));
	buffer->index = (buffer->index + 1) % DE_SLIDING_WINDOW_SIZE;

	if (buffer->num_valid < DE_SLIDING_WINDOW_SIZE) {
		buffer->num_valid++;
	}

	k_mutex_unlock(&distance_estimate_buffer_mutex);
}

static int float_cmp(const void *a, const void *b)
{
	float fa = *(const float *)a;
	float fb = *(const float *)b;

	return (fa > fb) - (fa < fb);
}

static float median_inplace(int count, float *values)
{
	if (count == 0) {
		return NAN;
	}

	qsort(values, count, sizeof(float), float_cmp);

	if (count % 2 == 0) {
		return (values[count / 2] + values[count / 2 - 1]) / 2;
	}
	return values[count / 2];
}

/* Median over the sliding window rather than a mean: a single multipath
 * outlier can be metres off, and a mean would carry that error for the whole
 * window.
 */
static cs_de_dist_estimates_t get_distance(uint8_t ap)
{
	cs_de_dist_estimates_t averaged_result = {};
	uint8_t num_ifft = 0;
	uint8_t num_phase_slope = 0;
	uint8_t num_rtt = 0;

	static float temp_ifft[DE_SLIDING_WINDOW_SIZE];
	static float temp_phase_slope[DE_SLIDING_WINDOW_SIZE];
	static float temp_rtt[DE_SLIDING_WINDOW_SIZE];

	struct distance_estimate_buffer *buffer = &distance_estimate_buffers[ap];

	k_mutex_lock(&distance_estimate_buffer_mutex, K_FOREVER);

	for (uint8_t i = 0; i < buffer->num_valid; i++) {
		if (isfinite(buffer->estimates[i].ifft)) {
			temp_ifft[num_ifft++] = buffer->estimates[i].ifft;
		}
		if (isfinite(buffer->estimates[i].phase_slope)) {
			temp_phase_slope[num_phase_slope++] = buffer->estimates[i].phase_slope;
		}
		if (isfinite(buffer->estimates[i].rtt)) {
			temp_rtt[num_rtt++] = buffer->estimates[i].rtt;
		}
	}

	k_mutex_unlock(&distance_estimate_buffer_mutex);

	averaged_result.ifft = median_inplace(num_ifft, temp_ifft);
	averaged_result.phase_slope = median_inplace(num_phase_slope, temp_phase_slope);
	averaged_result.rtt = median_inplace(num_rtt, temp_rtt);

	return averaged_result;
}

static void distance_buffers_reset(void)
{
	k_mutex_lock(&distance_estimate_buffer_mutex, K_FOREVER);
	memset(distance_estimate_buffers, 0, sizeof(distance_estimate_buffers));
	k_mutex_unlock(&distance_estimate_buffer_mutex);
}

/* ── Step data extraction (verbatim from the NCS sample) ─────────────────── */

static bool m_is_tone_quality_ok(uint16_t num_iqs[CS_DE_NUM_CHANNELS], uint8_t channel_map[10])
{
	uint8_t ok_tones_count = 0;

	for (uint8_t i = 0; i < CS_DE_NUM_CHANNELS; ++i) {
		if (BT_LE_CS_CHANNEL_BIT_GET(channel_map, i + CHANNEL_INDEX_OFFSET) &&
		    num_iqs[i] >= 1) {
			ok_tones_count += 1;
		}
	}
	return ok_tones_count >= TONE_QI_OK_TONE_COUNT_THRESHOLD;
}

static void cumulate_mean(float *avg, float new_value, uint16_t *N)
{
	float a = 1.0f / (*N);
	float b = 1.0f - a;

	*avg = a * new_value + b * (*avg);
}

static void extract_pcts(cs_de_report_t *p_report, uint8_t channel_index,
			 uint8_t antenna_permutation_index,
			 struct bt_hci_le_cs_step_data_tone_info *local_tone_info,
			 struct bt_hci_le_cs_step_data_tone_info *remote_tone_info)
{
	for (uint8_t tone_index = 0; tone_index < p_report->n_ap; tone_index++) {
		int antenna_path = bt_le_cs_get_antenna_path(p_report->n_ap,
							     antenna_permutation_index, tone_index);

		if (antenna_path < 0 || antenna_path > MAX_AP) {
			LOG_WRN("invalid antenna path: %d", antenna_path);
			return;
		}

		if (local_tone_info[tone_index].quality_indicator !=
			    BT_HCI_LE_CS_TONE_QUALITY_HIGH ||
		    remote_tone_info[tone_index].quality_indicator !=
			    BT_HCI_LE_CS_TONE_QUALITY_HIGH) {
			return;
		}

		struct bt_le_cs_iq_sample local_iq =
			bt_le_cs_parse_pct(local_tone_info[tone_index].phase_correction_term);
		struct bt_le_cs_iq_sample remote_iq =
			bt_le_cs_parse_pct(remote_tone_info[tone_index].phase_correction_term);

		m_n_iqs[antenna_path][channel_index]++;

		if (m_n_iqs[antenna_path][channel_index] == 1) {
			p_report->iq_tones[antenna_path].i_local[channel_index] = local_iq.i;
			p_report->iq_tones[antenna_path].q_local[channel_index] = local_iq.q;
			p_report->iq_tones[antenna_path].i_remote[channel_index] = remote_iq.i;
			p_report->iq_tones[antenna_path].q_remote[channel_index] = remote_iq.q;
		} else {
			cumulate_mean(&p_report->iq_tones[antenna_path].i_local[channel_index],
				      local_iq.i, &m_n_iqs[antenna_path][channel_index]);
			cumulate_mean(&p_report->iq_tones[antenna_path].q_local[channel_index],
				      local_iq.q, &m_n_iqs[antenna_path][channel_index]);
			cumulate_mean(&p_report->iq_tones[antenna_path].i_remote[channel_index],
				      remote_iq.i, &m_n_iqs[antenna_path][channel_index]);
			cumulate_mean(&p_report->iq_tones[antenna_path].q_remote[channel_index],
				      remote_iq.q, &m_n_iqs[antenna_path][channel_index]);
		}
	}
}

static void extract_rtt_timings(cs_de_report_t *p_report,
				struct bt_hci_le_cs_step_data_mode_1 *local_rtt_data,
				struct bt_hci_le_cs_step_data_mode_1 *peer_rtt_data)
{
	if (local_rtt_data->packet_quality_aa_check !=
		    BT_HCI_LE_CS_PACKET_QUALITY_AA_CHECK_SUCCESSFUL ||
	    local_rtt_data->packet_rssi == BT_HCI_LE_CS_PACKET_RSSI_NOT_AVAILABLE ||
	    local_rtt_data->tod_toa_reflector == BT_HCI_LE_CS_TIME_DIFFERENCE_NOT_AVAILABLE ||
	    peer_rtt_data->packet_quality_aa_check !=
		    BT_HCI_LE_CS_PACKET_QUALITY_AA_CHECK_SUCCESSFUL ||
	    peer_rtt_data->packet_rssi == BT_HCI_LE_CS_PACKET_RSSI_NOT_AVAILABLE ||
	    peer_rtt_data->tod_toa_reflector == BT_HCI_LE_CS_TIME_DIFFERENCE_NOT_AVAILABLE) {
		return;
	}

	if (p_report->role == BT_CONN_LE_CS_ROLE_INITIATOR) {
		p_report->rtt_accumulated_half_ns +=
			local_rtt_data->toa_tod_initiator - peer_rtt_data->tod_toa_reflector;
	} else {
		p_report->rtt_accumulated_half_ns +=
			peer_rtt_data->toa_tod_initiator - local_rtt_data->tod_toa_reflector;
	}

	p_report->rtt_count++;
}

#if defined(CONFIG_APP_CS_RAW)
/* Raw record: every tone of a mode-2/3 step as reported, whatever its
 * quality (extract_pcts above keeps only the HIGH/HIGH ones - the record is
 * for seeing what it threw away).
 */
static void raw_tones(const cs_de_report_t *p_report, uint8_t channel, uint8_t mode,
		      uint8_t antenna_permutation_index,
		      const struct bt_hci_le_cs_step_data_tone_info *local_tone_info,
		      const struct bt_hci_le_cs_step_data_tone_info *remote_tone_info)
{
	for (uint8_t tone_index = 0; tone_index < p_report->n_ap; tone_index++) {
		struct bt_le_cs_iq_sample l =
			bt_le_cs_parse_pct(local_tone_info[tone_index].phase_correction_term);
		struct bt_le_cs_iq_sample r =
			bt_le_cs_parse_pct(remote_tone_info[tone_index].phase_correction_term);

		cs_raw_tone(channel, mode, antenna_permutation_index, l.i, l.q, r.i, r.q,
			    local_tone_info[tone_index].quality_indicator,
			    remote_tone_info[tone_index].quality_indicator);
	}
}

static void raw_rtt(const cs_de_report_t *p_report,
		    const struct bt_hci_le_cs_step_data_mode_1 *local_rtt_data,
		    const struct bt_hci_le_cs_step_data_mode_1 *peer_rtt_data)
{
	bool usable = local_rtt_data->packet_quality_aa_check ==
			      BT_HCI_LE_CS_PACKET_QUALITY_AA_CHECK_SUCCESSFUL &&
		      peer_rtt_data->packet_quality_aa_check ==
			      BT_HCI_LE_CS_PACKET_QUALITY_AA_CHECK_SUCCESSFUL &&
		      local_rtt_data->tod_toa_reflector != BT_HCI_LE_CS_TIME_DIFFERENCE_NOT_AVAILABLE &&
		      peer_rtt_data->tod_toa_reflector != BT_HCI_LE_CS_TIME_DIFFERENCE_NOT_AVAILABLE;
	int32_t half_ns = (p_report->role == BT_CONN_LE_CS_ROLE_INITIATOR)
				  ? local_rtt_data->toa_tod_initiator - peer_rtt_data->tod_toa_reflector
				  : peer_rtt_data->toa_tod_initiator - local_rtt_data->tod_toa_reflector;

	cs_raw_rtt(half_ns, usable, (int8_t)local_rtt_data->packet_rssi,
		   (int8_t)peer_rtt_data->packet_rssi);
}
#else
#define raw_tones(...) do { } while (0)
#define raw_rtt(...)   do { } while (0)
#endif

static bool process_ranging_header(struct ras_ranging_header *ranging_header, void *user_data)
{
	cs_de_report_t *p_report = (cs_de_report_t *)user_data;

	p_report->n_ap = MAX(1, ((ranging_header->antenna_paths_mask & BIT(0)) +
				 ((ranging_header->antenna_paths_mask & BIT(1)) >> 1) +
				 ((ranging_header->antenna_paths_mask & BIT(2)) >> 2) +
				 ((ranging_header->antenna_paths_mask & BIT(3)) >> 3)));
	return true;
}

static bool process_step_data(struct bt_le_cs_subevent_step *local_step,
			      struct bt_le_cs_subevent_step *peer_step, void *user_data)
{
	cs_de_report_t *p_report = (cs_de_report_t *)user_data;

	if (local_step->mode == BT_HCI_OP_LE_CS_MAIN_MODE_2) {
		struct bt_hci_le_cs_step_data_mode_2 *local_step_data =
			(struct bt_hci_le_cs_step_data_mode_2 *)local_step->data;
		struct bt_hci_le_cs_step_data_mode_2 *peer_step_data =
			(struct bt_hci_le_cs_step_data_mode_2 *)peer_step->data;

		extract_pcts(p_report, local_step->channel - CHANNEL_INDEX_OFFSET,
			     local_step_data->antenna_permutation_index,
			     local_step_data->tone_info, peer_step_data->tone_info);
		raw_tones(p_report, local_step->channel, local_step->mode,
			  local_step_data->antenna_permutation_index,
			  local_step_data->tone_info, peer_step_data->tone_info);
	} else if (local_step->mode == BT_HCI_OP_LE_CS_MAIN_MODE_1) {
		extract_rtt_timings(p_report,
				    (struct bt_hci_le_cs_step_data_mode_1 *)local_step->data,
				    (struct bt_hci_le_cs_step_data_mode_1 *)peer_step->data);
		raw_rtt(p_report, (const struct bt_hci_le_cs_step_data_mode_1 *)local_step->data,
			(const struct bt_hci_le_cs_step_data_mode_1 *)peer_step->data);
	} else if (local_step->mode == BT_HCI_OP_LE_CS_MAIN_MODE_3) {
		struct bt_hci_le_cs_step_data_mode_3 *local_step_data =
			(struct bt_hci_le_cs_step_data_mode_3 *)local_step->data;
		struct bt_hci_le_cs_step_data_mode_3 *peer_step_data =
			(struct bt_hci_le_cs_step_data_mode_3 *)peer_step->data;

		extract_pcts(p_report, local_step->channel - CHANNEL_INDEX_OFFSET,
			     local_step_data->antenna_permutation_index,
			     local_step_data->tone_info, peer_step_data->tone_info);

		extract_rtt_timings(p_report,
				    (struct bt_hci_le_cs_step_data_mode_1 *)local_step_data,
				    (struct bt_hci_le_cs_step_data_mode_1 *)peer_step_data);
		raw_tones(p_report, local_step->channel, local_step->mode,
			  local_step_data->antenna_permutation_index,
			  local_step_data->tone_info, peer_step_data->tone_info);
		raw_rtt(p_report, (const struct bt_hci_le_cs_step_data_mode_1 *)local_step_data,
			(const struct bt_hci_le_cs_step_data_mode_1 *)peer_step_data);
	}

	return true;
}

/* ── Ranging data callbacks ─────────────────────────────────────────────── */

static void ranging_data_cb(struct bt_conn *conn, uint16_t ranging_counter, int err)
{
	ARG_UNUSED(conn);

	if (err) {
		LOG_ERR("error receiving ranging data, counter %d (err %d)", ranging_counter, err);
		return;
	}

	if (ranging_counter != most_recent_local_ranging_counter) {
		LOG_DBG("dropping ranging data: peer counter %u, local %d", ranging_counter,
			most_recent_local_ranging_counter);
		net_buf_simple_reset(&latest_local_steps);
		k_sem_give(&sem_local_steps);
		return;
	}

	if (latest_local_steps.len == 0) {
		LOG_WRN("all subevents in ranging counter %d were aborted",
			most_recent_local_ranging_counter);
		net_buf_simple_reset(&latest_local_steps);
		k_sem_give(&sem_local_steps);

		if (!(ras_feature_bits & RAS_FEAT_REALTIME_RD)) {
			net_buf_simple_reset(&latest_peer_steps);
		}
		return;
	}

	memset(&m_cs_de_report, 0, sizeof(cs_de_report_t));
	memset(m_n_iqs, 0, sizeof(m_n_iqs));
#if defined(CONFIG_APP_CS_RAW)
	cs_raw_begin(current_peer_id, ranging_counter, visit_no, (uint8_t)cs_ranging_mode(),
		     current_peer_serial);
#endif

	bt_ras_rreq_rd_subevent_data_parse(&latest_peer_steps, &latest_local_steps, cs_config.role,
					   process_ranging_header, NULL, process_step_data,
					   &m_cs_de_report);

	for (uint8_t ap = 0; ap < m_cs_de_report.n_ap; ap++) {
		m_cs_de_report.distance_estimates[ap].ifft = NAN;
		m_cs_de_report.distance_estimates[ap].phase_slope = NAN;
		m_cs_de_report.distance_estimates[ap].rtt = NAN;
		m_cs_de_report.distance_estimates[ap].best = NAN;

		m_cs_de_report.tone_quality[ap] =
			m_is_tone_quality_ok(m_n_iqs[ap], cs_config.channel_map)
				? CS_DE_TONE_QUALITY_OK
				: CS_DE_TONE_QUALITY_BAD;
	}

	net_buf_simple_reset(&latest_local_steps);

	if (!(ras_feature_bits & RAS_FEAT_REALTIME_RD)) {
		net_buf_simple_reset(&latest_peer_steps);
	}

	k_sem_give(&sem_local_steps);

	cs_de_quality_t quality = cs_de_calc(&m_cs_de_report);

#if defined(CONFIG_APP_CS_RAW)
	/* The record goes out whatever the estimator thought of it: a
	 * procedure cs_de rejected is exactly one worth looking at.
	 */
	cs_raw_end(m_cs_de_report.distance_estimates[0].ifft,
		   m_cs_de_report.distance_estimates[0].phase_slope,
		   m_cs_de_report.distance_estimates[0].rtt);
#endif
	if (quality != CS_DE_QUALITY_OK) {
		return;
	}

	for (uint8_t ap = 0; ap < m_cs_de_report.n_ap; ap++) {
		if (m_cs_de_report.tone_quality[ap] == CS_DE_TONE_QUALITY_OK ||
		    isfinite(m_cs_de_report.distance_estimates[ap].rtt)) {
			store_distance_estimates_in_buffer(&m_cs_de_report.distance_estimates[ap],
							   &distance_estimate_buffers[ap]);
		}
	}
	k_sem_give(&sem_distance_estimate_updated);
}

static void subevent_result_cb(struct bt_conn *conn, struct bt_conn_le_cs_subevent_result *result)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	ARG_UNUSED(conn);

	if (dropped_ranging_counter == result->header.procedure_counter) {
		return;
	}

	if (most_recent_local_ranging_counter !=
	    bt_ras_rreq_get_ranging_counter(result->header.procedure_counter)) {
		if (k_sem_take(&sem_local_steps, K_NO_WAIT) < 0) {
			dropped_ranging_counter = result->header.procedure_counter;
			LOG_DBG("dropped subevent results, still waiting on peer ranging data");
			return;
		}

		most_recent_local_ranging_counter =
			bt_ras_rreq_get_ranging_counter(result->header.procedure_counter);
	}

	if (result->header.subevent_done_status == BT_CONN_LE_CS_SUBEVENT_ABORTED) {
		/* The steps from this subevent will not be used. */
	} else if (result->step_data_buf) {
		if (result->step_data_buf->len <= net_buf_simple_tailroom(&latest_local_steps)) {
			uint16_t len = result->step_data_buf->len;
			uint8_t *step_data = net_buf_simple_pull_mem(result->step_data_buf, len);

			net_buf_simple_add_mem(&latest_local_steps, step_data, len);
		} else {
			LOG_ERR("not enough memory for step data (%d > %d)",
				latest_local_steps.len + result->step_data_buf->len,
				latest_local_steps.size);
			net_buf_simple_reset(&latest_local_steps);
			dropped_ranging_counter = result->header.procedure_counter;
			return;
		}
	}

	dropped_ranging_counter = PROCEDURE_COUNTER_NONE;

	if (result->header.procedure_done_status == BT_CONN_LE_CS_PROCEDURE_COMPLETE) {
		most_recent_local_ranging_counter =
			bt_ras_rreq_get_ranging_counter(result->header.procedure_counter);
	} else if (result->header.procedure_done_status == BT_CONN_LE_CS_PROCEDURE_ABORTED) {
		LOG_WRN("procedure %u aborted", result->header.procedure_counter);
		net_buf_simple_reset(&latest_local_steps);
		k_sem_give(&sem_local_steps);
	}
}

static void ranging_data_ready_cb(struct bt_conn *conn, uint16_t ranging_counter)
{
	ARG_UNUSED(conn);

	if (ranging_counter != most_recent_local_ranging_counter) {
		return;
	}

	int err = bt_ras_rreq_cp_get_ranging_data(connection, &latest_peer_steps, ranging_counter,
						  ranging_data_cb);

	if (err) {
		LOG_ERR("get ranging data failed (err %d)", err);
		net_buf_simple_reset(&latest_local_steps);
		net_buf_simple_reset(&latest_peer_steps);
		k_sem_give(&sem_local_steps);
	}
}

static void ranging_data_overwritten_cb(struct bt_conn *conn, uint16_t ranging_counter)
{
	ARG_UNUSED(conn);
	LOG_DBG("ranging data overwritten %u", ranging_counter);
}

/* ── GATT / connection plumbing ─────────────────────────────────────────── */

static void mtu_exchange_cb(struct bt_conn *conn, uint8_t err,
			    struct bt_gatt_exchange_params *params)
{
	ARG_UNUSED(params);

	if (err) {
		LOG_ERR("MTU exchange failed (err %d)", err);
		return;
	}

	LOG_INF("MTU exchange success (%u)", bt_gatt_get_mtu(conn));
	k_sem_give(&sem_mtu_exchange_done);
}

static void discovery_completed_cb(struct bt_gatt_dm *dm, void *context)
{
	ARG_UNUSED(context);

	LOG_INF("Ranging Service discovered");

	int err = bt_ras_rreq_alloc_and_assign_handles(dm, bt_gatt_dm_conn_get(dm));

	if (err) {
		LOG_ERR("RAS RREQ alloc failed (err %d)", err);
	}

	err = bt_gatt_dm_data_release(dm);
	if (err) {
		LOG_ERR("could not release discovery data (err %d)", err);
	}

	k_sem_give(&sem_discovery_done);
}

static void discovery_service_not_found_cb(struct bt_conn *conn, void *context)
{
	ARG_UNUSED(context);
	LOG_WRN("no Ranging Service on the peer, disconnecting");
	bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

static void discovery_error_found_cb(struct bt_conn *conn, int err, void *context)
{
	ARG_UNUSED(context);
	LOG_ERR("discovery failed (err %d)", err);
	bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
}

static struct bt_gatt_dm_cb discovery_cb = {
	.completed = discovery_completed_cb,
	.service_not_found = discovery_service_not_found_cb,
	.error_found = discovery_error_found_cb,
};

static void security_changed(struct bt_conn *conn, bt_security_t level, enum bt_security_err err)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

	if (err) {
		/* The link stays up after a failed pairing, and the worker is
		 * parked in AWAIT(&sem_security) with no timeout: P10 sat in
		 * exactly that for an hour on 2026-10-08 (P50 refused pairing,
		 * reason 0x8), deaf to CS and mesh alike. Drop the link; the
		 * disconnect callback releases the worker and it rescans.
		 */
		LOG_ERR("security failed: %s level %u err %d - dropping the link", addr, level,
			err);
		(void)bt_conn_disconnect(conn, BT_HCI_ERR_AUTH_FAIL);
		return;
	}

	LOG_INF("security changed: %s level %u", addr, level);
	k_sem_give(&sem_security);
}

static bool le_param_req(struct bt_conn *conn, struct bt_le_conn_param *param)
{
	if (!conn_is_mine(conn)) {
		return true; /* the other half's link: not ours to veto */
	}

	/* CS timing is built around the interval we asked for; ignore the peer's
	 * preferences rather than letting it renegotiate underneath us.
	 */
	ARG_UNUSED(conn);
	ARG_UNUSED(param);
	return false;
}

static void connected_cb(struct bt_conn *conn, uint8_t err)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	char addr[BT_ADDR_LE_STR_LEN];

	(void)bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("connected to %s (err 0x%02X)", addr, err);

	if (err) {
		/* Failed create-conn (e.g. creation timeout, err 0x02). We never
		 * took a reference — the scan module manages its own — so there
		 * is nothing to release. Unreffing here underflows the refcount
		 * and asserts in host/conn.c on the BT RX workqueue (seen on
		 * hardware 2026-08-06: panic → reboot on every failed attempt).
		 */
		k_sem_give(&sem_disconnected);
		return;
	}

	if (!cs_dual_my_turn(CS_DUAL_INITIATE)) {
		/* The create raced the end of our scan window. The node has one
		 * link and it is the reflector half's turn now — let go at once.
		 */
		LOG_WRN("connected outside the initiate turn — dropping");
		bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		return;
	}

	connection = bt_conn_ref(conn);
	strcpy(current_peer_id, pending_peer_id);
	current_peer_serial = pending_peer_serial;
	visit_no++;
	/* Parsed by the edge daemon to attribute the distance lines that
	 * follow until the next one of these.
	 */
	LOG_INF("cs peer: %s", current_peer_id);
	atomic_set(&peer_connected, 1);
	k_sem_give(&sem_connected);
}

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	ARG_UNUSED(conn);

	LOG_INF("disconnected (reason 0x%02X)", reason);

	/* Release only the reference we took in connected_cb. */
	if (connection != NULL) {
		bt_conn_unref(connection);
	}
	connection = NULL;
	atomic_set(&peer_connected, 0);

	/* Release anything the worker thread could still be parked on, so it
	 * unwinds to the top of the loop and rescans.
	 */
	k_sem_give(&sem_security);
	k_sem_give(&sem_mtu_exchange_done);
	k_sem_give(&sem_discovery_done);
	k_sem_give(&sem_ras_features);
	k_sem_give(&sem_remote_capabilities_obtained);
	k_sem_give(&sem_config_created);
	k_sem_give(&sem_cs_security_enabled);
	k_sem_give(&sem_disconnected);
}

static void remote_capabilities_cb(struct bt_conn *conn, uint8_t status,
				   struct bt_conn_le_cs_capabilities *params)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	ARG_UNUSED(conn);
	ARG_UNUSED(params);

	if (status == BT_HCI_ERR_SUCCESS) {
		LOG_INF("CS capability exchange completed");
		k_sem_give(&sem_remote_capabilities_obtained);
	} else {
		LOG_WRN("CS capability exchange failed (HCI status 0x%02x)", status);
	}
}

static void config_create_cb(struct bt_conn *conn, uint8_t status,
			     struct bt_conn_le_cs_config *config)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	ARG_UNUSED(conn);

	if (status != BT_HCI_ERR_SUCCESS) {
		LOG_WRN("CS config creation failed (HCI status 0x%02x)", status);
		return;
	}

	cs_config = *config;

	LOG_INF("CS config %u created: mode %u, %u..%u main-mode steps, "
		"channel_map 0x%08X%08X%04X",
		config->id, config->mode, config->min_main_mode_steps,
		config->max_main_mode_steps, sys_get_le32(&config->channel_map[6]),
		sys_get_le32(&config->channel_map[2]), sys_get_le16(&config->channel_map[0]));

	k_sem_give(&sem_config_created);
}

static void security_enable_cb(struct bt_conn *conn, uint8_t status)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	ARG_UNUSED(conn);

	if (status == BT_HCI_ERR_SUCCESS) {
		LOG_INF("CS security enabled");
		k_sem_give(&sem_cs_security_enabled);
	} else {
		LOG_WRN("CS security enable failed (HCI status 0x%02x)", status);
	}
}

static void procedure_enable_cb(struct bt_conn *conn, uint8_t status,
				struct bt_conn_le_cs_procedure_enable_complete *params)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	ARG_UNUSED(conn);

	if (status != BT_HCI_ERR_SUCCESS) {
		LOG_WRN("CS procedure enable failed (HCI status 0x%02x)", status);
		return;
	}

	if (params->state == 1) {
		LOG_INF("CS procedures enabled: config %u, TX power %d dBm, "
			"subevent %u us, procedure interval %u",
			params->config_id, params->selected_tx_power, params->subevent_len,
			params->procedure_interval);
	} else {
		LOG_INF("CS procedures disabled");
	}
}

static void ras_features_read_cb(struct bt_conn *conn, uint32_t feature_bits, int err)
{
	ARG_UNUSED(conn);

	if (err) {
		LOG_WRN("could not read RAS feature bits (err %d)", err);
	} else {
		LOG_INF("RAS feature bits: 0x%x", feature_bits);
		ras_feature_bits = feature_bits;
	}

	k_sem_give(&sem_ras_features);
}

BT_CONN_CB_DEFINE(conn_cb) = {
	.connected = connected_cb,
	.disconnected = disconnected_cb,
	.le_param_req = le_param_req,
	.security_changed = security_changed,
	.le_cs_read_remote_capabilities_complete = remote_capabilities_cb,
	.le_cs_config_complete = config_create_cb,
	.le_cs_security_enable_complete = security_enable_cb,
	.le_cs_procedure_enable_complete = procedure_enable_cb,
	.le_cs_subevent_data_available = subevent_result_cb,
};

/* ── Scanning ───────────────────────────────────────────────────────────── */

static bool adv_name_cb(struct bt_data *data, void *user_data)
{
	char *out = user_data;
	const size_t plen = sizeof(CS_ADV_NAME_PREFIX) - 1;

	if (data->type != BT_DATA_NAME_COMPLETE && data->type != BT_DATA_NAME_SHORTENED) {
		return true;
	}
	if (data->data_len > plen && memcmp(data->data, CS_ADV_NAME_PREFIX, plen) == 0) {
		size_t n = MIN((size_t)data->data_len - plen, (size_t)NODE_ID_MAX_BYTES);

		memcpy(out, data->data + plen, n);
		out[n] = '\0';
	}
	return false;
}

static bool adv_serial_cb(struct bt_data *data, void *user_data)
{
	uint16_t *out = user_data;

	if (data->type == BT_DATA_MANUFACTURER_DATA && data->data_len == 6 &&
	    data->data[0] == 0xFF && data->data[1] == 0xFF && data->data[2] == 'C' &&
	    data->data[3] == 'S') {
		*out = sys_get_le16(&data->data[4]);
		return false;
	}
	return true;
}

static void scan_filter_match(struct bt_scan_device_info *device_info,
			      struct bt_scan_filter_match *filter_match, bool connectable)
{
	ARG_UNUSED(filter_match);
	char addr[BT_ADDR_LE_STR_LEN];

	/* The filters ride on the shared scan callbacks, so mesh's own scanning
	 * feeds them too. Outside the initiate turn a match is not ours to act
	 * on (first dual run, 2026-09-21: dozens of these per reflect window,
	 * and at boot a connect attempt from inside the reflect turn).
	 */
	if (!cs_dual_my_turn(CS_DUAL_INITIATE)) {
		return;
	}

	/* Pull the node id out of the advertised name. The scan module hands
	 * us its own view of the payload, so parse a saved/restored copy and
	 * leave the buffer exactly as found.
	 */
	struct net_buf_simple_state st;

	strcpy(pending_peer_id, "?");
	net_buf_simple_save(device_info->adv_data, &st);
	bt_data_parse(device_info->adv_data, adv_name_cb, pending_peer_id);
	net_buf_simple_restore(device_info->adv_data, &st);
	pending_peer_serial = 0xFFFF;
	bt_data_parse(device_info->adv_data, adv_serial_cb, &pending_peer_serial);
	net_buf_simple_restore(device_info->adv_data, &st);

	tag_note_seen(pending_peer_id);

	bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));
	LOG_INF("reflector found: %s id %s (connectable %d)", addr, pending_peer_id,
		connectable);
}

static void scan_connecting_error(struct bt_scan_device_info *device_info)
{
	ARG_UNUSED(device_info);

	if (!cs_dual_my_turn(CS_DUAL_INITIATE)) {
		return; /* not our turn: do not restart a scan nobody asked for */
	}

	LOG_WRN("connect failed, restarting scan");

	int err = bt_scan_start(BT_SCAN_TYPE_SCAN_PASSIVE);

	if (err) {
		LOG_ERR("failed to restart scanning (err %d)", err);
	}
}

/* With a name filter on, every OTHER anchor fails the filter — that is how
 * the tag keeps learning who is out there while it waits for its target.
 */
static void scan_filter_no_match(struct bt_scan_device_info *device_info, bool connectable)
{
	ARG_UNUSED(connectable);
	if (!touring() || !cs_dual_my_turn(CS_DUAL_INITIATE)) {
		return;
	}
	char id[NODE_ID_MAX_BYTES + 1] = "";
	struct net_buf_simple_state st;

	net_buf_simple_save(device_info->adv_data, &st);
	bt_data_parse(device_info->adv_data, adv_name_cb, id);
	net_buf_simple_restore(device_info->adv_data, &st);
	tag_note_seen(id);
}

BT_SCAN_CB_INIT(scan_cb, scan_filter_match, scan_filter_no_match, scan_connecting_error, NULL);

static const struct bt_le_conn_param *conn_param =
	BT_LE_CONN_PARAM(0x10, 0x10, 0, BT_GAP_MS_TO_CONN_TIMEOUT(4000));

/* Rebuilt at the top of every turn, with the scanner stopped: touring matches
 * any "CSR-*" by UUID; evac mode adds an exact-name filter so the scan module
 * cannot auto-connect to anybody but the target (its match callback has no
 * veto, so the filter is the only place to say no).
 */
static int scan_filters_apply(void)
{
	char name[sizeof(CS_ADV_NAME_PREFIX) + NODE_ID_MAX_BYTES];
	const char *want = evac_target;
	int err;

	if (want[0] == '\0' && touring()) {
		tag_pick_target();
		want = tag_target; /* "" until the first anchors are heard */
	}
	bool evac = want[0] != '\0';

	(void)bt_scan_filter_disable();
	bt_scan_filter_remove_all();

	err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_UUID, BT_UUID_RANGING_SERVICE);
	if (err) {
		return err;
	}
	if (evac) {
		snprintf(name, sizeof(name), CS_ADV_NAME_PREFIX "%s", want);
		err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_NAME, name);
		if (err) {
			return err;
		}
	}
	return bt_scan_filter_enable(evac ? (BT_SCAN_UUID_FILTER | BT_SCAN_NAME_FILTER)
					  : BT_SCAN_UUID_FILTER,
				     evac);
}

static int scan_setup(void)
{
	struct bt_scan_init_param scan_params = {
		.scan_param = NULL,
		.conn_param = conn_param,
		/* A dual node starts in its reflect turn; the worker loop enables
		 * matching when its initiate turn comes.
		 */
		.connect_if_match = IS_ENABLED(CONFIG_APP_CS_ROLE_DUAL) ? 0 : 1,
	};

	bt_scan_init(&scan_params);
	bt_scan_cb_register(&scan_cb);

	int err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_UUID, BT_UUID_RANGING_SERVICE);

	if (err) {
		LOG_ERR("UUID scan filter cannot be set (err %d)", err);
		return err;
	}

	/* UUID only. The name used to be a second, exact-match filter, but the
	 * name now carries the reflector's id ("CSR-P12") and differs per node;
	 * the Ranging Service UUID alone is specific enough to keep
	 * connect_if_match off random neighbours (trap (b) in the sweep note
	 * is about running with NO filter).
	 */
	err = bt_scan_filter_enable(BT_SCAN_UUID_FILTER, false);
	if (err) {
		LOG_ERR("scan filters cannot be turned on (err %d)", err);
		return err;
	}

	return 0;
}

/* ── Session ────────────────────────────────────────────────────────────── */

static void cs_config_get(struct bt_le_cs_create_config_params *config_params)
{
	memset(config_params, 0, sizeof(*config_params));
	config_params->id = CS_CONFIG_ID;
	config_params->mode = CS_CONFIG_MODE;
	config_params->min_main_mode_steps = 2;
	config_params->max_main_mode_steps = 5;
	config_params->main_mode_repetition = 0;
	config_params->mode_0_steps = NUM_MODE_0_STEPS;
	config_params->role = BT_CONN_LE_CS_ROLE_INITIATOR;
	config_params->rtt_type = BT_CONN_LE_CS_RTT_TYPE_AA_ONLY;
	config_params->cs_sync_phy = BT_CONN_LE_CS_SYNC_1M_PHY;
	config_params->channel_map_repetition = 1;
	config_params->channel_selection_type = BT_CONN_LE_CS_CHSEL_TYPE_3B;
	config_params->ch3c_shape = BT_CONN_LE_CS_CH3C_SHAPE_HAT;
	config_params->ch3c_jump = 2;
}

static void session_state_reset(void)
{
	k_sem_reset(&sem_connected);
	k_sem_reset(&sem_disconnected);
	k_sem_reset(&sem_security);
	k_sem_reset(&sem_mtu_exchange_done);
	k_sem_reset(&sem_discovery_done);
	k_sem_reset(&sem_ras_features);
	k_sem_reset(&sem_remote_capabilities_obtained);
	k_sem_reset(&sem_config_created);
	k_sem_reset(&sem_cs_security_enabled);
	k_sem_reset(&sem_distance_estimate_updated);

	k_sem_reset(&sem_local_steps);
	k_sem_give(&sem_local_steps);

	net_buf_simple_reset(&latest_local_steps);
	net_buf_simple_reset(&latest_peer_steps);

	most_recent_local_ranging_counter = PROCEDURE_COUNTER_NONE;
	dropped_ranging_counter = PROCEDURE_COUNTER_NONE;
	ras_feature_bits = 0;

	distance_buffers_reset();
}

/* Each step waits on a semaphore that disconnected_cb also signals, so a
 * dropped link unwinds the whole sequence instead of hanging it. Returns
 * false as soon as the connection is gone.
 */
static bool still_connected(void)
{
	return connection != NULL && atomic_get(&peer_connected) == 1;
}

#define AWAIT(sem)                                                                                 \
	do {                                                                                       \
		k_sem_take((sem), K_FOREVER);                                                      \
		if (!still_connected()) {                                                          \
			return -ENOTCONN;                                                          \
		}                                                                                  \
	} while (0)

#if defined(CONFIG_BT_MESH) && !defined(CONFIG_APP_CS_ROLE_DUAL)
/* Hand the scanner to Bluetooth Mesh for gap_s. This is the single-role
 * anchor's ONLY mesh receive window (the SDC gives the mesh scanner no air
 * while we scan for reflectors or hold a CS link), so it runs both after a
 * CS visit and after a scan that found nobody — measured 2026-10-07: over
 * three days every remote heartbeat P10 heard sat 1 s into a post-visit
 * gap, and with no reflector around it heard nothing at all, chat included.
 *
 * Two traps here, both hit on hardware: (a) the scan module's filters hook
 * the shared scan callbacks, so the reflector can match inside MESH's scan
 * and auto-reconnect mid-gap — tolerated, session_run's entry re-checks
 * still_connected() so the early connect is picked up instead of
 * deadlocking; (b) disabling the filters instead is WORSE: no filters means
 * everything matches, and connect_if_match then latches onto whatever
 * random neighbour advertises first.
 */
static void mesh_window(uint32_t gap_s)
{
	int bt_mesh_scan_enable(void);

	bt_scan_update_connect_if_match(false);
	/* Whatever scan is active (the scan module auto-resumes after a
	 * disconnect) must stop FIRST, or bt_mesh_scan_enable() returns
	 * -EALREADY and the whole gap is silently deaf. Log the result —
	 * a swallowed error here cost half an evening.
	 */
	(void)bt_le_scan_stop();
	int err = bt_mesh_scan_enable();

	if (err) {
		LOG_WRN("mesh scan enable failed (err %d)", err);
	} else {
		LOG_INF("sweep: mesh listening");
	}
#if defined(CONFIG_APP_MESH_STUB)
	/* Our receipts, chat resends and heartbeat go out now, while the
	 * reflector we just released is between links and listening too.
	 */
	extern void mesh_stub_kick(void);

	mesh_stub_kick();
#endif
	k_sleep(K_SECONDS(gap_s));
	(void)bt_le_scan_stop();
	bt_scan_update_connect_if_match(true);
}
#endif

static int session_run(void)
{
	int err;

	/* The connection may already be up: in sweep mode the reflector can
	 * match and auto-connect during the mesh gap, i.e. BEFORE the caller
	 * reset the semaphores — waiting here would then deadlock on a signal
	 * that was already consumed. The connected_cb state flags survive the
	 * reset, so trust them.
	 */
	if (!still_connected()) {
#if defined(CONFIG_APP_CS_ROLE_DUAL)
		/* A dual node cannot scan forever: nobody can reach us while we
		 * do, and the neighbours are taking turns too.
		 */
		if (k_sem_take(&sem_connected,
			       K_SECONDS(evac_target[0] ? CS_DUAL_EVAC_SCAN_S : CS_DUAL_SCAN_S)) != 0) {
			return -ETIMEDOUT;
		}
		if (!still_connected()) {
			return -ENOTCONN;
		}
#elif defined(CONFIG_BT_MESH)
		/* Scan in sweep-sized slices: the thread loop opens a mesh window
		 * after each empty one, so an anchor with no reflector in range
		 * is not mesh-deaf forever.
		 */
		if (k_sem_take(&sem_connected, K_SECONDS(sweep_connected_s)) != 0) {
			return -ETIMEDOUT;
		}
		if (!still_connected()) {
			return -ENOTCONN;
		}
#else
		AWAIT(&sem_connected);
#endif
	}

	err = bt_conn_set_security(connection, BT_SECURITY_L2);
	if (err) {
		LOG_ERR("failed to encrypt connection (err %d)", err);
		return err;
	}
	AWAIT(&sem_security);

	static struct bt_gatt_exchange_params mtu_exchange_params = {.func = mtu_exchange_cb};

	err = bt_gatt_exchange_mtu(connection, &mtu_exchange_params);
	if (err) {
		LOG_ERR("MTU exchange request failed (err %d)", err);
		return err;
	}
	AWAIT(&sem_mtu_exchange_done);

	err = bt_gatt_dm_start(connection, BT_UUID_RANGING_SERVICE, &discovery_cb, NULL);
	if (err) {
		LOG_ERR("discovery failed to start (err %d)", err);
		return err;
	}
	AWAIT(&sem_discovery_done);

	const struct bt_le_cs_set_default_settings_param default_settings = {
		.enable_initiator_role = true,
		.enable_reflector_role = false,
		.cs_sync_antenna_selection = BT_LE_CS_ANTENNA_SELECTION_OPT_REPETITIVE,
		.max_tx_power = BT_HCI_OP_LE_CS_MAX_MAX_TX_POWER,
	};

	err = bt_le_cs_set_default_settings(connection, &default_settings);
	if (err) {
		LOG_ERR("failed to configure default CS settings (err %d)", err);
		return err;
	}

	err = bt_ras_rreq_read_features(connection, ras_features_read_cb);
	if (err) {
		LOG_ERR("could not request RAS features (err %d)", err);
		return err;
	}
	AWAIT(&sem_ras_features);

	const bool realtime_rd = (ras_feature_bits & RAS_FEAT_REALTIME_RD) != 0;

	if (realtime_rd) {
		err = bt_ras_rreq_realtime_rd_subscribe(connection, &latest_peer_steps,
							ranging_data_cb);
		if (err) {
			LOG_ERR("real-time ranging data subscribe failed (err %d)", err);
			return err;
		}
	} else {
		err = bt_ras_rreq_rd_overwritten_subscribe(connection,
							   ranging_data_overwritten_cb);
		if (err) {
			LOG_ERR("overwritten subscribe failed (err %d)", err);
			return err;
		}

		err = bt_ras_rreq_rd_ready_subscribe(connection, ranging_data_ready_cb);
		if (err) {
			LOG_ERR("data-ready subscribe failed (err %d)", err);
			return err;
		}

		err = bt_ras_rreq_on_demand_rd_subscribe(connection);
		if (err) {
			LOG_ERR("on-demand subscribe failed (err %d)", err);
			return err;
		}

		err = bt_ras_rreq_cp_subscribe(connection);
		if (err) {
			LOG_ERR("control point subscribe failed (err %d)", err);
			return err;
		}
	}

	err = bt_le_cs_read_remote_supported_capabilities(connection);
	if (err) {
		LOG_ERR("failed to exchange CS capabilities (err %d)", err);
		return err;
	}
	AWAIT(&sem_remote_capabilities_obtained);

	struct bt_le_cs_create_config_params config_params;

	cs_config_get(&config_params);
	bt_le_cs_set_valid_chmap_bits(config_params.channel_map);

	err = bt_le_cs_create_config(connection, &config_params,
				     BT_LE_CS_CREATE_CONFIG_CONTEXT_LOCAL_AND_REMOTE);
	if (err) {
		LOG_ERR("failed to create CS config (err %d)", err);
		return err;
	}
	AWAIT(&sem_config_created);

	err = bt_le_cs_security_enable(connection);
	if (err) {
		LOG_ERR("failed to start CS security (err %d)", err);
		return err;
	}
	AWAIT(&sem_cs_security_enabled);

	/* Procedure intervals count in 0.625 ms units and connection intervals
	 * in 1.25 ms, hence the factor of two.
	 */
	const uint16_t acl_interval_in_proc_interval_units = conn_param->interval_max * 2;
	/* How often a new CS procedure starts, in ACL connection events (20 ms
	 * each here). The sample's 5 (~10 measurements/s) monopolises the radio:
	 * with Bluetooth Mesh in the same build the scanner never got a slot and
	 * the node went mesh-deaf while measuring (observed 2026-08-07: 498
	 * distances in 50 s, zero over-the-air MHB received). Mesh builds raise
	 * this via CONFIG_APP_CS_PROCEDURE_INTERVAL; non-realtime ranging data
	 * transfers over GATT need extra headroom, hence the doubling.
	 */
	const uint16_t base_procedure_interval =
		(evac_target[0] != '\0' || touring()) ? EVAC_PROCEDURE_INTERVAL
					 : CONFIG_APP_CS_PROCEDURE_INTERVAL;
	const uint16_t desired_procedure_interval =
		realtime_rd ? base_procedure_interval : (2 * base_procedure_interval);
	/* Cap each procedure at ~4 connection intervals (~80 ms) REGARDLESS of
	 * how sparse the procedures are. The sample's formula scaled the cap
	 * with the interval, so raising the interval to free the radio for
	 * Bluetooth Mesh silently allowed each procedure to stretch across the
	 * whole gap instead (interval 50 -> ~1 s long procedures, radio still
	 * 100% CS) — the mesh scanner ran but never got a microsecond of air.
	 */
	const uint16_t desired_max_procedure_length =
		acl_interval_in_proc_interval_units * 4;

	const struct bt_le_cs_set_procedure_parameters_param procedure_params = {
		.config_id = CS_CONFIG_ID,
		.max_procedure_len = desired_max_procedure_length,
		.min_procedure_interval = desired_procedure_interval,
		.max_procedure_interval = desired_procedure_interval,
		.max_procedure_count = 0,
		.min_subevent_len = 16000,
		.max_subevent_len = 16000,
		.tone_antenna_config_selection = BT_LE_CS_TONE_ANTENNA_CONFIGURATION_A1_B1,
		.phy = BT_LE_CS_PROCEDURE_PHY_2M,
		.tx_power_delta = 0x80,
		.preferred_peer_antenna = BT_LE_CS_PROCEDURE_PREFERRED_PEER_ANTENNA_1,
		.snr_control_initiator = BT_LE_CS_SNR_CONTROL_NOT_USED,
		.snr_control_reflector = BT_LE_CS_SNR_CONTROL_NOT_USED,
	};

	err = bt_le_cs_set_procedure_parameters(connection, &procedure_params);
	if (err) {
		LOG_ERR("failed to set procedure parameters (err %d)", err);
		return err;
	}

	struct bt_le_cs_procedure_enable_param enable_params = {
		.config_id = CS_CONFIG_ID,
		.enable = 1,
	};

	err = bt_le_cs_procedure_enable(connection, &enable_params);
	if (err) {
		LOG_ERR("failed to enable CS procedures (err %d)", err);
		return err;
	}

#if defined(CONFIG_BT_MESH)
	/* Sweep mode. This SDC (NCS v3.4) grants the scanner no receive slots
	 * while the central + CS roles are active — verified on hardware
	 * 2026-08-07 after eliminating every app-level cause (procedure duty,
	 * procedure length, replay list, address collision, scanner ownership):
	 * the reflector heard every mesh heartbeat, a permanently-connected
	 * initiator heard none. So hold the link only long enough to fill the
	 * median window, then release it and give Bluetooth Mesh an uncontested
	 * listening gap. This is the shape a multi-node anchor needs anyway —
	 * one connection per node, round robin.
	 */
	int bt_mesh_scan_enable(void);
	uint32_t connected_s = touring() ? TAG_VISIT_S : sweep_connected_s;
	uint32_t gap_s = sweep_gap_s;

	/* Evac mode: this is the target, so keep it. Hold the link until it
	 * drops or somebody clears the target; no sweep, no mesh window.
	 */
	if (cs_ranging_on_target()) {
		LOG_INF("evac: holding the link to %s", current_peer_id);
		/* A slice, not forever: the target has one link, and the next
		 * mask is waiting for it. Alone, we are back within seconds.
		 */
		for (int held_s = 0; still_connected() && cs_ranging_on_target() &&
				     held_s < EVAC_SLICE_S; held_s++) {
			if (k_sem_take(&sem_disconnected, K_SECONDS(1)) == 0) {
				break;
			}
		}
		if (still_connected()) {
			bt_conn_disconnect(connection, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
			k_sem_take(&sem_disconnected, K_SECONDS(5));
		}
		return 0;
	}

	if (k_sem_take(&sem_disconnected, K_SECONDS(connected_s)) == -EAGAIN &&
	    still_connected()) {
		/* Latch this visit's result BEFORE the link goes: the next
		 * session resets the median window, and the uplinks must
		 * report a distance together with the peer it belongs to.
		 */
		if (raw_distance(&last_result.raw)) {
			last_result.d = last_result.raw;
			cal_apply(&last_result.d);
			last_result.ifft_min = raw_ifft_min() - (float)node_cfg_cs_cal_cm() / 100.0f;
			strcpy(last_result.peer, current_peer_id);
			cal_note(last_result.peer, last_result.raw.ifft);
			atomic_set(&last_result_fresh, 1);
			LOG_INF("sweep result: peer %s ifft %.2f m (raw %.2f)", last_result.peer,
				(double)last_result.d.ifft, (double)last_result.raw.ifft);
			if (touring()) {
				tag_note_result(last_result.peer, last_result.d.ifft,
						last_result.ifft_min);
			}
		}

		LOG_INF("sweep: releasing CS link for a %u s mesh window", gap_s);

		/* No connecting inside the mesh window. The scan module's
		 * filters ride on the shared scan callbacks, so a reflector
		 * matched inside MESH's scan used to be auto-connected mid-gap.
		 * With one reflector that was rare and tolerated (it is silent
		 * for ~3 s after a visit). With several, somebody else is always
		 * advertising: measured 2026-09-21, the next link came up 0-1 s
		 * after every release, the anchor sat in a connection for the
		 * whole "window", and heard no mesh heartbeat at all — three
		 * reflectors on CS and LoRa, none on mesh.
		 */
		bt_scan_update_connect_if_match(false);

		bt_conn_disconnect(connection, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		k_sem_take(&sem_disconnected, K_SECONDS(5));

#if defined(CONFIG_APP_CS_ROLE_DUAL)
		/* The reflect turn that follows is this node's mesh-friendly
		 * stretch; the thread loop hands the scanner back. (mesh_window()
		 * only exists on single-role anchors — a runtime IS_ENABLED here
		 * left the call in the dual image and broke dual+mesh builds.)
		 */
		return 0;
#else
		mesh_window(gap_s);
#endif
	}
	return 0;
#else
	/* Ranging runs until the link drops. */
	k_sem_take(&sem_disconnected, K_FOREVER);
	return 0;
#endif
}

static void cs_initiator_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (scan_setup() != 0) {
		LOG_ERR("scan setup failed, Channel Sounding disabled");
		return;
	}

	while (true) {
		cs_dual_wait_turn(CS_DUAL_INITIATE);

#if !defined(CONFIG_APP_MASK_UI)
		/* Not a mask: during an evacuation the target's one link belongs
		 * to the masks. (A dual node never gets here — its scheduler
		 * stops granting initiate turns.)
		 */
		if (evac_target[0] != '\0') {
			k_sleep(K_SECONDS(1));
			cs_dual_turn_done(CS_DUAL_INITIATE);
			continue;
		}
#endif

		/* Several initiators sharing one reflector (anchors measuring a
		 * mask): after a visit, stay away long enough for the others to
		 * have theirs, or the nearest one takes every turn.
		 */
		if (CONFIG_APP_CS_TOUR_HOLDOFF_S > 0 && touring()) {
			int64_t left = tour_holdoff_until_ms - k_uptime_get();

			if (left > 0) {
				k_sleep(K_MSEC(left));
			}
		}

		int ferr = scan_filters_apply();

		if (ferr) {
			LOG_WRN("scan filters not applied (err %d)", ferr);
		}
		bt_scan_update_connect_if_match(true);

		session_state_reset();

		int err = bt_scan_start(BT_SCAN_TYPE_SCAN_PASSIVE);

		if (err && err != -EALREADY) {
			LOG_ERR("scanning failed to start (err %d)", err);
			k_sleep(K_SECONDS(5));
			continue;
		}

		LOG_INF("scanning for \"" CS_ADV_NAME_PREFIX "*\" reflectors");

		err = session_run();
		if (err == 0 && touring()) {
			tour_holdoff_until_ms =
				k_uptime_get() + CONFIG_APP_CS_TOUR_HOLDOFF_S * MSEC_PER_SEC;
		}
		if (err && err != -ENOTCONN && err != -ETIMEDOUT) {
			LOG_WRN("ranging session ended (err %d)", err);
			if (still_connected()) {
				bt_conn_disconnect(connection,
						   BT_HCI_ERR_REMOTE_USER_TERM_CONN);
				k_sem_take(&sem_disconnected, K_SECONDS(5));
			}
		}
#if defined(CONFIG_BT_MESH) && !defined(CONFIG_APP_CS_ROLE_DUAL)
		if (err == -ETIMEDOUT) {
			/* Nobody to measure: still give the mesh its turn. */
			mesh_window(sweep_gap_s);
		}
#endif

#if defined(CONFIG_APP_CS_ROLE_DUAL)
		/* End of the initiate turn: stop matching, stop scanning, and make
		 * sure the one link is free before the advertiser comes up.
		 */
		bt_scan_update_connect_if_match(false);
		(void)bt_scan_stop();
		if (still_connected()) {
			bt_conn_disconnect(connection, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
			k_sem_take(&sem_disconnected, K_SECONDS(5));
		}
#if defined(CONFIG_BT_MESH)
		{
			int bt_mesh_scan_enable(void);

			(void)bt_mesh_scan_enable();
		}
#endif
		cs_dual_turn_done(CS_DUAL_INITIATE);
#endif

		/* Let the controller finish tearing the link down before the next
		 * scan; without this the restart usually returns -EALREADY.
		 */
		k_sleep(K_MSEC(500));
	}
}

K_THREAD_STACK_DEFINE(cs_thread_stack, CS_THREAD_STACK_SIZE);
static struct k_thread cs_thread;

/* ── Public API ─────────────────────────────────────────────────────────── */

int cs_ranging_start(void)
{
#if !defined(CONFIG_APP_CS_ROLE_DUAL) /* cs_dual.c brings Bluetooth up once */
	int err = bt_enable(NULL);

	if (err) {
		LOG_ERR("Bluetooth init failed (err %d)", err);
		return err;
	}
#endif

	k_thread_create(&cs_thread, cs_thread_stack, CS_THREAD_STACK_SIZE, cs_initiator_thread,
			NULL, NULL, NULL, CS_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&cs_thread, "cs_initiator");

	return 0;
}

bool cs_ranging_connected(void)
{
	return atomic_get(&peer_connected) == 1;
}

static bool raw_distance(struct cs_distance *out)
{
	if (distance_estimate_buffers[0].num_valid == 0) {
		return false;
	}

	cs_de_dist_estimates_t d = get_distance(0);

	out->ifft = d.ifft;
	out->phase_slope = d.phase_slope;
	out->rtt = d.rtt;
	return true;
}

/* Lowest finite ifft in the sliding window, NAN when there is none. */
static float raw_ifft_min(void)
{
	struct distance_estimate_buffer *buffer = &distance_estimate_buffers[0];
	float m = NAN;

	k_mutex_lock(&distance_estimate_buffer_mutex, K_FOREVER);
	for (uint8_t i = 0; i < buffer->num_valid; i++) {
		float v = buffer->estimates[i].ifft;

		if (isfinite(v) && (!isfinite(m) || v < m)) {
			m = v;
		}
	}
	k_mutex_unlock(&distance_estimate_buffer_mutex);
	return m;
}

bool cs_ranging_distance(struct cs_distance *out)
{
	if (!raw_distance(out)) {
		return false;
	}
	cal_apply(out);
	return true;
}

bool cs_ranging_take_result(struct cs_sweep_result *out)
{
	if (!atomic_cas(&last_result_fresh, 1, 0)) {
		return false;
	}
	*out = last_result;
	return true;
}

bool cs_ranging_last_result(struct cs_sweep_result *out)
{
	if (last_result.peer[0] == '\0') {
		return false;
	}
	*out = last_result;
	return true;
}

bool cs_ranging_best_distance(float *out_m)
{
	struct cs_distance d;

	if (!cs_ranging_distance(&d)) {
		return false;
	}

	if (isfinite(d.ifft)) {
		*out_m = d.ifft;
	} else if (isfinite(d.phase_slope)) {
		*out_m = d.phase_slope;
	} else if (isfinite(d.rtt)) {
		*out_m = d.rtt;
	} else {
		return false;
	}

	return true;
}

void cs_ranging_status(char *out, size_t out_sz)
{
	if (!cs_ranging_connected()) {
		snprintf(out, out_sz, "initiator, scanning");
		return;
	}

	struct cs_distance d;

	if (!cs_ranging_distance(&d)) {
		snprintf(out, out_sz, "initiator, connected, no estimate yet");
		return;
	}

	snprintf(out, out_sz, "initiator, connected, ifft %.2f m / slope %.2f m / rtt %.2f m",
		 (double)d.ifft, (double)d.phase_slope, (double)d.rtt);
}

/* Logs every new estimate, mirroring the NCS sample's output so a bring-up
 * session looks familiar.
 */
static void cs_report_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sem_take(&sem_distance_estimate_updated, K_FOREVER);

		struct cs_distance d;

		if (cs_ranging_distance(&d)) {
			LOG_INF("distance: ifft %.2f m, phase_slope %.2f m, rtt %.2f m",
				(double)d.ifft, (double)d.phase_slope, (double)d.rtt);
		}
	}
}

K_THREAD_DEFINE(cs_report_tid, 1024, cs_report_thread, NULL, NULL, NULL, 7, 0, 0);
