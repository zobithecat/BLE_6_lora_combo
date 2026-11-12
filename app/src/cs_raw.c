/* Channel Sounding raw records - see cs_raw.h and RAW_FORMAT.md. */
#include "cs_raw.h"
#include "node_cfg.h"

#include <math.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(cs_raw, CONFIG_APP_LOG_LEVEL);

/* ── The record being built (BT RX thread) ──────────────────────────────── */

static uint8_t rec[CS_RAW_MAX_REC];
static size_t rec_len;          /* bytes written so far, 0 = no record open */
static uint8_t n_tones;
static uint8_t chmap[10];
static int32_t rtt_acc;
static uint16_t rtt_cnt;
static int32_t rssi_l_sum, rssi_r_sum;
static uint16_t rssi_n;

static atomic_t enabled;
static uint32_t recorded;

/* ── Ring of finished records (any thread) ──────────────────────────────── */

#define RING_BYTES CONFIG_APP_CS_RAW_RING_BYTES

static uint8_t ring[RING_BYTES];
static size_t ring_head, ring_len;
static size_t ring_hwm;
static uint32_t dropped;
static uint16_t seq_in, seq_out;
static K_MUTEX_DEFINE(ring_mtx);

static void ring_write(const uint8_t *p, size_t n)
{
	size_t w = (ring_head + ring_len) % RING_BYTES;

	for (size_t i = 0; i < n; i++) {
		ring[w] = p[i];
		w = (w + 1) % RING_BYTES;
	}
	ring_len += n;
}

static void ring_read(size_t off, uint8_t *p, size_t n)
{
	size_t r = (ring_head + off) % RING_BYTES;

	for (size_t i = 0; i < n; i++) {
		p[i] = ring[r];
		r = (r + 1) % RING_BYTES;
	}
}

/* Drop the oldest record. Caller holds the mutex. */
static void ring_drop_oldest(void)
{
	uint8_t l[2];

	ring_read(0, l, 2);
	size_t n = 2 + sys_get_le16(l);

	ring_head = (ring_head + n) % RING_BYTES;
	ring_len -= n;
	seq_out++;
	dropped++;
}

/* ── Building ───────────────────────────────────────────────────────────── */

void cs_raw_begin(const char *peer_id, uint16_t proc_counter, uint16_t visit, uint8_t csmode,
		  uint16_t peer_serial)
{
	if (!atomic_get(&enabled)) {
		rec_len = 0;
		return;
	}
	memset(rec, 0, CS_RAW_HDR_LEN);
	sys_put_le16(CS_RAW_MAGIC, &rec[0]);
	rec[2] = CS_RAW_VERSION;
	rec[3] = CS_RAW_HDR_LEN;
	/* rec[4..5] rec_len: at end */
	strncpy((char *)&rec[6], node_cfg_node_id(), 4);
	strncpy((char *)&rec[10], peer_id, 4);
	sys_put_le16(proc_counter, &rec[14]);
	sys_put_le32((uint32_t)k_uptime_get(), &rec[16]);
	sys_put_le16(visit, &rec[20]);
	rec[22] = csmode;
	/* rec[23] n_tones, rec[24..33] chmap, rec[34..37] dropped, rec[38..39] hwm,
	 * rec[40..47] rtt, rec[48..59] derived: at end
	 */
	sys_put_le16(peer_serial, &rec[60]);   /* v2; rec[62..63] reserved, zero */
	rec_len = CS_RAW_HDR_LEN;
	n_tones = 0;
	memset(chmap, 0, sizeof(chmap));
	rtt_acc = 0;
	rtt_cnt = 0;
	rssi_l_sum = rssi_r_sum = 0;
	rssi_n = 0;
}

void cs_raw_tone(uint8_t channel, uint8_t mode, uint8_t ap_perm,
		 int16_t li, int16_t lq, int16_t ri, int16_t rq,
		 uint8_t local_quality, uint8_t remote_quality)
{
	if (rec_len == 0 || n_tones >= CS_RAW_MAX_TONES || channel >= CS_RAW_MAX_TONES) {
		return;
	}
	uint8_t *t = &rec[rec_len];

	t[0] = channel;
	t[1] = mode;
	t[2] = ap_perm;
	sys_put_le16((uint16_t)li, &t[3]);
	sys_put_le16((uint16_t)lq, &t[5]);
	sys_put_le16((uint16_t)ri, &t[7]);
	sys_put_le16((uint16_t)rq, &t[9]);
	t[11] = (uint8_t)((local_quality & 0x0F) | ((remote_quality & 0x0F) << 4));
	t[12] = (local_quality == 0 ? CS_RAW_TONE_LOCAL_OK : 0) |
		(remote_quality == 0 ? CS_RAW_TONE_REMOTE_OK : 0) |
		((local_quality == 0 && remote_quality == 0) ? CS_RAW_TONE_USED : 0);
	rec_len += CS_RAW_TONE_LEN;
	n_tones++;
	chmap[channel / 8] |= BIT(channel % 8);
}

void cs_raw_rtt(int32_t half_ns, bool usable, int8_t rssi_local, int8_t rssi_remote)
{
	if (rec_len == 0) {
		return;
	}
	if (usable) {
		rtt_acc += half_ns;
		rtt_cnt++;
	}
	if (rssi_local != 0x7F && rssi_remote != 0x7F) {
		rssi_l_sum += rssi_local;
		rssi_r_sum += rssi_remote;
		rssi_n++;
	}
}

static void put_f32(float v, uint8_t *p)
{
	uint32_t u;

	memcpy(&u, &v, 4);
	sys_put_le32(u, p);
}

void cs_raw_end(float ifft_m, float phase_slope_m, float rtt_m)
{
	if (rec_len == 0) {
		return;
	}
	rec[23] = n_tones;
	memcpy(&rec[24], chmap, 10);
	sys_put_le32(dropped, &rec[34]);
	sys_put_le16((uint16_t)MIN(ring_hwm / 16, 0xFFFF), &rec[38]);
	sys_put_le32((uint32_t)rtt_acc, &rec[40]);
	sys_put_le16(rtt_cnt, &rec[44]);
	rec[46] = (uint8_t)(rssi_n ? rssi_l_sum / (int32_t)rssi_n : 0x7F);
	rec[47] = (uint8_t)(rssi_n ? rssi_r_sum / (int32_t)rssi_n : 0x7F);
	put_f32(ifft_m, &rec[48]);
	put_f32(phase_slope_m, &rec[52]);
	put_f32(rtt_m, &rec[56]);
	size_t total = rec_len + 2;

	sys_put_le16((uint16_t)total, &rec[4]);
	sys_put_le16(crc16_ccitt(0xFFFF, rec, rec_len), &rec[rec_len]);
	rec_len = 0;

	if (!atomic_get(&enabled)) {
		return;
	}
	k_mutex_lock(&ring_mtx, K_FOREVER);
	while (ring_len + 2 + total > RING_BYTES && ring_len > 0) {
		ring_drop_oldest();   /* the phone fell behind: lose the oldest */
	}
	if (2 + total <= RING_BYTES) {
		uint8_t l[2];

		sys_put_le16((uint16_t)total, l);
		ring_write(l, 2);
		ring_write(rec, total);
		seq_in++;
		recorded++;
		if (ring_len > ring_hwm) {
			ring_hwm = ring_len;
		}
	}
	k_mutex_unlock(&ring_mtx);
}

/* ── Draining ───────────────────────────────────────────────────────────── */

size_t cs_raw_pop(uint8_t *out, size_t max, uint16_t *seq)
{
	size_t n = 0;

	k_mutex_lock(&ring_mtx, K_FOREVER);
	if (ring_len >= 2) {
		uint8_t l[2];

		ring_read(0, l, 2);
		n = sys_get_le16(l);
		if (n <= max) {
			ring_read(2, out, n);
			ring_head = (ring_head + 2 + n) % RING_BYTES;
			ring_len -= 2 + n;
			*seq = seq_out++;
		} else {
			n = 0;   /* caller's buffer too small: leave it queued */
		}
	}
	k_mutex_unlock(&ring_mtx);
	return n;
}

void cs_raw_set_enabled(bool on)
{
	bool was = atomic_set(&enabled, on) != 0;

	if (was && !on) {
		k_mutex_lock(&ring_mtx, K_FOREVER);
		ring_head = ring_len = 0;   /* nobody is listening: forget the backlog */
		seq_out = seq_in;
		k_mutex_unlock(&ring_mtx);
	}
	if (was != on) {
		LOG_INF("raw recording %s (recorded %u, dropped %u)", on ? "on" : "off",
			recorded, dropped);
	}
}

bool cs_raw_enabled(void)
{
	return atomic_get(&enabled) != 0;
}

uint32_t cs_raw_dropped(void)
{
	return dropped;
}

uint32_t cs_raw_recorded(void)
{
	return recorded;
}

size_t cs_raw_queued_bytes(void)
{
	return ring_len;
}
