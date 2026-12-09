/* BLE dashboard transport — see ble_dash.h. */

#include "ble_dash.h"
#include "node_cfg.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(ble_dash, CONFIG_APP_LOG_LEVEL);

/* iOS-recommended interval, 0.625 ms units: 152.5 ms (BLE_LINK §1). */
#define ADV_UNITS     244
#define FIFO_BYTES    CONFIG_APP_DASH_FIFO_BYTES
#define FRAG_MAX      180 /* iOS grants MTU 185 → 182 B of ATT payload */
#define FRAG_GAP_MS   6   /* BLE_LINK §3.1: ≥ 6 ms between fragments */

#define NUS_UUID_SVC BT_UUID_128_ENCODE(0x6e400001, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define NUS_UUID_RX  BT_UUID_128_ENCODE(0x6e400002, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define NUS_UUID_TX  BT_UUID_128_ENCODE(0x6e400003, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)

static const struct bt_uuid_128 nus_svc_uuid = BT_UUID_INIT_128(NUS_UUID_SVC);
static const struct bt_uuid_128 nus_rx_uuid = BT_UUID_INIT_128(NUS_UUID_RX);
static const struct bt_uuid_128 nus_tx_uuid = BT_UUID_INIT_128(NUS_UUID_TX);
#if defined(CONFIG_APP_CS_RAW)
/* RAW: binary fragments of Channel Sounding raw records (RAW_FORMAT.md),
 * notify only, on while the phone is subscribed. Same service, so one
 * discovery finds it.
 */
#define NUS_UUID_RAW BT_UUID_128_ENCODE(0x6e400004, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
static const struct bt_uuid_128 nus_raw_uuid = BT_UUID_INIT_128(NUS_UUID_RAW);
#include "cs_raw.h"
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#endif

static uint8_t dash_id = BT_ID_DEFAULT;
static bool started;

/* Set and cleared on the BT RX thread, read from the dash thread: always
 * take a reference under the lock (conn_get) before using it.
 */
static struct k_spinlock conn_lock;
static struct bt_conn *dash_conn;

static struct bt_conn *conn_get(void)
{
	k_spinlock_key_t key = k_spin_lock(&conn_lock);
	struct bt_conn *c = (dash_conn != NULL) ? bt_conn_ref(dash_conn) : NULL;

	k_spin_unlock(&conn_lock, key);
	return c;
}

static void fifo_reset(void);
static void cmd_reset(void);
static atomic_t subscribed;
static atomic_t just_subscribed;

/* ── Commands: phone → node ─────────────────────────────────────────────── */

struct cmd_line {
	char s[BLE_DASH_CMD_MAX + 1];
};

K_MSGQ_DEFINE(cmd_q, sizeof(struct cmd_line), 2, 4);

/* Writes arrive on the BT RX thread; a long MSG comes as several writes. */
static struct cmd_line cur_cmd;
static size_t cur_len;
static bool cur_overflow;

/* A line half-written by one phone must not prefix the next phone's first
 * command. BT RX thread only, like rx_write.
 */
static void cmd_reset(void)
{
	cur_len = 0;
	cur_overflow = false;
}

static ssize_t rx_write(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *buf,
			uint16_t len, uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(attr);
	ARG_UNUSED(offset);
	ARG_UNUSED(flags);

	if (!ble_dash_owns(conn)) {
		return BT_GATT_ERR(BT_ATT_ERR_WRITE_NOT_PERMITTED);
	}

	const char *p = buf;

	for (uint16_t i = 0; i < len; i++) {
		char c = p[i];

		if (c == '\r') {
			continue;
		}
		if (c != '\n') {
			if (cur_len < BLE_DASH_CMD_MAX) {
				cur_cmd.s[cur_len++] = c;
			} else {
				cur_overflow = true; /* a longer line is discarded whole */
			}
			continue;
		}

		cur_cmd.s[cur_len] = '\0';
		if (cur_len > 0 && !cur_overflow && k_msgq_put(&cmd_q, &cur_cmd, K_NO_WAIT) != 0) {
			LOG_WRN("command queue full, dropped");
		}
		cur_len = 0;
		cur_overflow = false;
	}
	return len;
}

static void tx_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);

	bool on = (value & BT_GATT_CCC_NOTIFY) != 0;

	atomic_set(&subscribed, on);
	if (on) {
		atomic_set(&just_subscribed, 1);
	}
	LOG_INF("phone %s", on ? "subscribed" : "unsubscribed");
}

#if defined(CONFIG_APP_CS_RAW)
static void raw_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	cs_raw_set_enabled((value & BT_GATT_CCC_NOTIFY) != 0);
}
#endif

/* With a passkey configured, writing — i.e. transmitting into the mesh under
 * this node's name — needs an authenticated link. Notifications stay open:
 * the status and the received chat are plaintext on the air anyway
 * (BLE_LINK §3.5).
 */
#if CONFIG_APP_DASH_PASSKEY
#define RX_PERM (BT_GATT_PERM_WRITE_ENCRYPT | BT_GATT_PERM_WRITE_AUTHEN)
#else
#define RX_PERM BT_GATT_PERM_WRITE
#endif

BT_GATT_SERVICE_DEFINE(nus_svc,
	BT_GATT_PRIMARY_SERVICE(&nus_svc_uuid),
	BT_GATT_CHARACTERISTIC(&nus_tx_uuid.uuid, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE, NULL,
			       NULL, NULL),
	BT_GATT_CCC(tx_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
#if defined(CONFIG_APP_CS_RAW)
	BT_GATT_CHARACTERISTIC(&nus_raw_uuid.uuid, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE, NULL,
			       NULL, NULL),
	BT_GATT_CCC(raw_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
#endif
	BT_GATT_CHARACTERISTIC(&nus_rx_uuid.uuid,
			       BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP, RX_PERM, NULL,
			       rx_write, NULL),
);

#define NUS_TX_ATTR  (&nus_svc.attrs[2])
#define NUS_RAW_ATTR (&nus_svc.attrs[5])

/* ── Advertising ────────────────────────────────────────────────────────── */

static char adv_name[sizeof("PAGER-") + NODE_ID_MAX_BYTES];

static const uint8_t ad_flags[] = { BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR };
static const uint8_t ad_uuid[] = { NUS_UUID_SVC };

/* 128-bit UUID + flags leaves no room for a name in 31 B: name goes in the
 * scan response.
 */
static const struct bt_data ad[] = {
	BT_DATA(BT_DATA_FLAGS, ad_flags, sizeof(ad_flags)),
	BT_DATA(BT_DATA_UUID128_ALL, ad_uuid, sizeof(ad_uuid)),
};

static struct bt_data sd[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, adv_name, 0),
};

static struct bt_le_ext_adv *adv_set;

/* Same discipline as cs_reflector.c: a connectable set goes quiet on air
 * after its connection, so it is dropped and recreated — never inside the
 * connection-establishment window, only from this work item a second after
 * teardown.
 */
static int adv_restart(void)
{
	if (adv_set != NULL) {
		(void)bt_le_ext_adv_stop(adv_set);
		(void)bt_le_ext_adv_delete(adv_set);
		adv_set = NULL;
	}

	const struct bt_le_adv_param param = {
		.id = dash_id,
		.options = BT_LE_ADV_OPT_CONN, /* legacy ADV_IND: phones see it */
		.interval_min = ADV_UNITS,
		.interval_max = ADV_UNITS,
	};

	int err = bt_le_ext_adv_create(&param, NULL, &adv_set);

	if (err) {
		LOG_ERR("adv set create failed (err %d)", err);
		return err;
	}

	int n = snprintf(adv_name, sizeof(adv_name), "PAGER-%s", node_cfg_node_id());

	sd[0].data_len = (uint8_t)CLAMP(n, 0, (int)sizeof(adv_name) - 1);
	(void)bt_set_name(adv_name); /* the GAP name a phone reads after connecting */

	err = bt_le_ext_adv_set_data(adv_set, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
	if (err) {
		LOG_ERR("adv data failed (err %d)", err);
		return err;
	}

	err = bt_le_ext_adv_start(adv_set, BT_LE_EXT_ADV_START_DEFAULT);
	if (err && err != -EALREADY) {
		LOG_ERR("adv start failed (err %d)", err);
		return err;
	}

	LOG_INF("advertising as \"%s\" (NUS)%s", adv_name,
		CONFIG_APP_DASH_PASSKEY ? " — passkey required for writes" : "");
	return 0;
}

static void adv_work_handler(struct k_work *work)
{
	if (dash_conn != NULL) {
		return;
	}
	if (adv_restart() != 0) {
		/* -ENOMEM while the controller is short of sets: try again. */
		k_work_schedule(k_work_delayable_from_work(work), K_SECONDS(5));
	}
}

static K_WORK_DELAYABLE_DEFINE(adv_work, adv_work_handler);

/* ── Connections ────────────────────────────────────────────────────────── */

bool ble_dash_owns(struct bt_conn *conn)
{
	struct bt_conn_info info;

	if (!started || conn == NULL || bt_conn_get_info(conn, &info) != 0) {
		return false;
	}
	return info.role == BT_CONN_ROLE_PERIPHERAL && info.id == dash_id;
}

/* A phone connects at its own 15-30 ms interval, and that steals the radio
 * from Channel Sounding: with a phone on each node every CS procedure died
 * ("all subevents aborted", 2026-10-08, three phones attached, zero
 * distances for an hour). The dashboard needs no bandwidth to speak of, so
 * ask the phone for a 200-300 ms interval a moment after it connects; the
 * CS link's 20 ms events and 16 ms subevents then fit between its slots.
 * Within iOS's rules (min >= 15 ms, max >= min + 15, timeout >= 6 s).
 */
static void param_work_fn(struct k_work *work)
{
	ARG_UNUSED(work);

	k_spinlock_key_t key = k_spin_lock(&conn_lock);
	struct bt_conn *c = (dash_conn != NULL) ? bt_conn_ref(dash_conn) : NULL;

	k_spin_unlock(&conn_lock, key);
	if (c == NULL) {
		return;
	}

	int err = bt_conn_le_param_update(
		c, BT_LE_CONN_PARAM(160, 240, 0, BT_GAP_MS_TO_CONN_TIMEOUT(6000)));

	if (err && err != -EALREADY) {
		LOG_WRN("phone link interval update failed (err %d)", err);
	} else {
		LOG_INF("phone link asked for a 200-300 ms interval");
	}
	bt_conn_unref(c);
}

static K_WORK_DELAYABLE_DEFINE(param_work, param_work_fn);

static void connected(struct bt_conn *conn, uint8_t err)
{
	if (err || !ble_dash_owns(conn)) {
		return;
	}

	if (dash_conn != NULL) {
		/* One phone at a time. */
		bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		return;
	}

	cmd_reset();
	fifo_reset(); /* no tail of the last phone's half-sent line */
	atomic_set(&subscribed, 0);

	k_spinlock_key_t key = k_spin_lock(&conn_lock);

	dash_conn = bt_conn_ref(conn);
	k_spin_unlock(&conn_lock, key);
	LOG_INF("phone connected");
	k_work_schedule(&param_work, K_SECONDS(1));
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	if (conn != dash_conn) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&conn_lock);
	struct bt_conn *old = dash_conn;

	dash_conn = NULL;
	k_spin_unlock(&conn_lock, key);

	bt_conn_unref(old);
	atomic_set(&subscribed, 0);
	cmd_reset();
	LOG_INF("phone disconnected (reason 0x%02x)", reason);
	k_work_schedule(&adv_work, K_SECONDS(1));
}

BT_CONN_CB_DEFINE(dash_conn_cb) = {
	.connected = connected,
	.disconnected = disconnected,
};

#if CONFIG_APP_DASH_PASSKEY
static uint32_t app_passkey(struct bt_conn *conn)
{
	return ble_dash_owns(conn) ? CONFIG_APP_DASH_PASSKEY : BT_PASSKEY_RAND;
}

static void passkey_display(struct bt_conn *conn, unsigned int passkey)
{
	ARG_UNUSED(conn);
	LOG_INF("pairing passkey %06u", passkey);
}

static void auth_cancel(struct bt_conn *conn)
{
	ARG_UNUSED(conn);
	LOG_WRN("pairing cancelled");
}

static struct bt_conn_auth_cb auth_cb = {
	.passkey_display = passkey_display,
	.cancel = auth_cancel,
	.app_passkey = app_passkey,
};
#endif

int ble_dash_start(void)
{
	/* The dashboard's own identity: the CS reflector holds the default one
	 * and advertises connectably at the same time. Restored from settings
	 * after the first boot, so the phone keeps seeing the same address.
	 */
	bt_addr_le_t addrs[CONFIG_BT_ID_MAX];
	size_t count = ARRAY_SIZE(addrs);

	bt_id_get(addrs, &count);
	if (count >= 2) {
		dash_id = 1;
	} else {
		int id = bt_id_create(NULL, NULL);

		if (id < 0) {
			LOG_ERR("could not create the dashboard identity (err %d)", id);
			return id;
		}
		dash_id = (uint8_t)id;
	}

#if CONFIG_APP_DASH_PASSKEY
	int aerr = bt_conn_auth_cb_register(&auth_cb);

	if (aerr) {
		LOG_WRN("auth callbacks not registered (err %d)", aerr);
	}
#endif

	started = true;
	if (adv_restart() != 0) {
		/* Short of advertising sets right after boot: keep retrying
		 * instead of leaving the node without a dashboard.
		 */
		k_work_schedule(&adv_work, K_SECONDS(5));
	}
	return 0;
}

/* ── Phone-bound FIFO ───────────────────────────────────────────────────── */

/* fifo_mtx is only ever held for memcpy-sized work: producers include the
 * LoRa RX thread and, through mesh chat, the BT RX thread, and a notify can
 * wait on ATT buffers for as long as the phone is unreachable. So the tick
 * copies a fragment out, releases the lock, then notifies.
 *
 * Notifies in flight are capped below CONFIG_BT_ATT_TX_COUNT by `credits`
 * (returned from the sent callback), so a notify does not sit waiting for a
 * buffer that a disconnect would have to free from the thread it blocks.
 */
#define NOTIFY_CREDITS 2

static K_MUTEX_DEFINE(fifo_mtx);
static uint8_t fifo[FIFO_BYTES];
static size_t fifo_head, fifo_len;
static int64_t last_frag_ms;
static K_SEM_DEFINE(credits, NOTIFY_CREDITS, NOTIFY_CREDITS);

static void fifo_reset(void)
{
	k_mutex_lock(&fifo_mtx, K_FOREVER);
	fifo_head = 0;
	fifo_len = 0;
	k_mutex_unlock(&fifo_mtx);
	/* Credits held by a dead link's notifies never come back. */
	k_sem_reset(&credits);
	for (int i = 0; i < NOTIFY_CREDITS; i++) {
		k_sem_give(&credits);
	}
}

static void notify_sent(struct bt_conn *conn, void *user_data)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(user_data);
	k_sem_give(&credits);
}

bool ble_dash_ready(void)
{
	return dash_conn != NULL && atomic_get(&subscribed);
}

bool ble_dash_consume_subscribed(void)
{
	return atomic_cas(&just_subscribed, 1, 0);
}

bool ble_dash_poll_command(char *out, size_t out_sz)
{
	static struct cmd_line c;

	if (k_msgq_get(&cmd_q, &c, K_NO_WAIT) != 0) {
		return false;
	}
	strncpy(out, c.s, out_sz - 1);
	out[out_sz - 1] = '\0';
	return true;
}

bool ble_dash_send_line(const char *json)
{
	if (!ble_dash_ready()) {
		return false;
	}

	size_t n = strlen(json) + 1; /* + '\n' */
	bool ok = false;

	k_mutex_lock(&fifo_mtx, K_FOREVER);
	if (n <= FIFO_BYTES - fifo_len) {
		size_t w = (fifo_head + fifo_len) % FIFO_BYTES;

		for (size_t i = 0; i < n; i++) {
			fifo[w] = (i + 1 == n) ? '\n' : (uint8_t)json[i];
			w = (w + 1) % FIFO_BYTES;
		}
		fifo_len += n;
		ok = true;
	}
	k_mutex_unlock(&fifo_mtx);

	if (!ok) {
		LOG_WRN("dash FIFO full, line dropped (%u B)", (unsigned int)n);
	}
	return ok;
}

uint16_t ble_dash_mtu(void)
{
	struct bt_conn *c = conn_get();
	uint16_t mtu = 0;

	if (c != NULL) {
		mtu = bt_gatt_get_mtu(c);
		bt_conn_unref(c);
	}
	return mtu;
}

#if defined(CONFIG_APP_CS_RAW)
/* Raw records go out on the RAW characteristic as fragments (RAW_FORMAT.md):
 *   u8 0xA5, u16 seq, u8 idx, u8 cnt, u16 len, payload[len], u16 crc16(payload)
 * One record at a time, split to the live MTU, same credits and 6 ms gap
 * as the JSON stream; the JSON stream goes first on every tick.
 */
#define RAW_FRAG_HDR 7
#define RAW_FRAG_CRC 2

static uint8_t raw_rec[CS_RAW_MAX_REC];
static size_t raw_rec_len, raw_rec_off;
static uint16_t raw_seq;
static uint8_t raw_idx, raw_cnt;

static void raw_tick(struct bt_conn *c, size_t frag_max)
{
	if (!cs_raw_enabled()) {
		raw_rec_len = 0;
		return;
	}
	size_t payload_max = frag_max > RAW_FRAG_HDR + RAW_FRAG_CRC + 16
				     ? frag_max - RAW_FRAG_HDR - RAW_FRAG_CRC
				     : 0;

	if (payload_max == 0) {
		return;
	}
	while ((k_uptime_get() - last_frag_ms) >= FRAG_GAP_MS) {
		if (raw_rec_len == 0) {
			raw_rec_len = cs_raw_pop(raw_rec, sizeof(raw_rec), &raw_seq);
			if (raw_rec_len == 0) {
				return;
			}
			raw_rec_off = 0;
			raw_idx = 0;
			raw_cnt = (uint8_t)DIV_ROUND_UP(raw_rec_len, payload_max);
		}
		size_t n = MIN(payload_max, raw_rec_len - raw_rec_off);
		uint8_t frag[RAW_FRAG_HDR + FRAG_MAX + RAW_FRAG_CRC];

		frag[0] = 0xA5;
		sys_put_le16(raw_seq, &frag[1]);
		frag[3] = raw_idx;
		frag[4] = raw_cnt;
		sys_put_le16((uint16_t)n, &frag[5]);
		memcpy(&frag[RAW_FRAG_HDR], &raw_rec[raw_rec_off], n);
		sys_put_le16(crc16_ccitt(0xFFFF, &frag[RAW_FRAG_HDR], n), &frag[RAW_FRAG_HDR + n]);

		if (k_sem_take(&credits, K_NO_WAIT) != 0) {
			return;
		}
		struct bt_gatt_notify_params params = {
			.attr = NUS_RAW_ATTR,
			.data = frag,
			.len = RAW_FRAG_HDR + n + RAW_FRAG_CRC,
			.func = notify_sent,
		};

		if (bt_gatt_notify_cb(c, &params) != 0) {
			k_sem_give(&credits);
			return; /* same fragment next tick */
		}
		last_frag_ms = k_uptime_get();
		raw_rec_off += n;
		raw_idx++;
		if (raw_rec_off >= raw_rec_len) {
			raw_rec_len = 0;
		}
	}
}
#endif

void ble_dash_tick(void)
{
	if (!ble_dash_ready()) {
		fifo_reset();
		return;
	}

	struct bt_conn *c = conn_get();

	if (c == NULL) {
		return;
	}

	uint16_t mtu = bt_gatt_get_mtu(c);
	size_t frag_max = MIN((size_t)MAX(mtu, 23) - 3, (size_t)FRAG_MAX);

	while ((k_uptime_get() - last_frag_ms) >= FRAG_GAP_MS) {
		uint8_t tmp[FRAG_MAX];
		size_t frag;

		k_mutex_lock(&fifo_mtx, K_FOREVER);
		frag = MIN(frag_max, fifo_len);
		for (size_t i = 0; i < frag; i++) {
			tmp[i] = fifo[(fifo_head + i) % FIFO_BYTES];
		}
		k_mutex_unlock(&fifo_mtx);

		if (frag == 0 || k_sem_take(&credits, K_NO_WAIT) != 0) {
			break; /* nothing to send, or the link is still busy */
		}

		struct bt_gatt_notify_params params = {
			.attr = NUS_TX_ATTR,
			.data = tmp,
			.len = frag,
			.func = notify_sent,
		};

		if (bt_gatt_notify_cb(c, &params) != 0) {
			k_sem_give(&credits);
			break; /* same fragment on the next tick */
		}

		/* Commit only what went out. A reset in between (disconnect)
		 * already emptied the FIFO; do not underflow it.
		 */
		k_mutex_lock(&fifo_mtx, K_FOREVER);
		if (fifo_len >= frag) {
			fifo_head = (fifo_head + frag) % FIFO_BYTES;
			fifo_len -= frag;
		}
		k_mutex_unlock(&fifo_mtx);
		last_frag_ms = k_uptime_get();
	}
#if defined(CONFIG_APP_CS_RAW)
	raw_tick(c, frag_max);
#endif

	bt_conn_unref(c);
}
