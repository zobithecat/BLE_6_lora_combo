/*
 * Channel Sounding Reflector with Ranging Responder.
 *
 * Derived from nRF Connect SDK's samples/bluetooth/channel_sounding/
 * ras_reflector (Copyright (c) 2024 Nordic Semiconductor ASA,
 * LicenseRef-Nordic-5-Clause). Changes from the sample:
 *   - runs in its own thread so main() can drive the LoRa link
 *   - no DK LEDs (the module has none)
 *   - a disconnect restarts advertising instead of rebooting the SoC, which
 *     would take the LoRa side down with it
 */

#include "cs_ranging.h"
#include "cs_dual.h"
#include "node_cfg.h"

/* On a dual-role build cs_dual.c owns the cs_ranging_* names and this file is
 * one of its two halves: same code, its public functions renamed csr_*.
 */
#if defined(CONFIG_APP_CS_ROLE_DUAL)
#define cs_ranging_start     csr_start
#define cs_ranging_connected csr_connected
#define cs_ranging_status    csr_status
#endif

#include <errno.h>
#include <stdio.h>

#include <zephyr/kernel.h>
#include <zephyr/types.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/cs.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/sys/byteorder.h>
#include <bluetooth/services/ras.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(cs_reflector, CONFIG_APP_LOG_LEVEL);

#define CS_THREAD_STACK_SIZE 2048
#define CS_THREAD_PRIORITY   5

static K_SEM_DEFINE(sem_connected, 0, 1);
static K_SEM_DEFINE(sem_disconnected, 0, 1);
static K_SEM_DEFINE(sem_config, 0, 1);

static struct bt_conn *connection;
static atomic_t peer_connected;

/* See cs_initiator.c: on a dual node both halves hear about every link. */
static bool conn_is_mine(struct bt_conn *conn)
{
	/* A phone on the BLE dashboard is a peripheral link too; it arrives on
	 * the dashboard's own identity, ranging peers on the default one.
	 */
	struct bt_conn_info info;

	return bt_conn_get_info(conn, &info) == 0 && info.role == BT_CONN_ROLE_PERIPHERAL &&
	       info.id == BT_ID_DEFAULT;
}

/* The advertised name carries this node's id — "CSR-P12" — because with more
 * than one reflector in range it is the only thing that tells the anchor WHO
 * it just measured. Every reflector used to advertise the same fixed name, so
 * a sweep's distance could not be attributed (mesh CSR went out with peer
 * 0x0000). Built at runtime: the id lives in settings, not in Kconfig.
 */
#define CS_ADV_NAME_PREFIX "CSR-"
static char adv_name[sizeof(CS_ADV_NAME_PREFIX) + NODE_ID_MAX_BYTES];

static const uint8_t ad_flags[] = { BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR };
static const uint8_t ad_uuid[] = { BT_UUID_16_ENCODE(BT_UUID_RANGING_SERVICE_VAL) };

/* Visit serial: counts the links this reflector has accepted, and rides in
 * the advertisement as manufacturer data (0xFFFF "CS" <u16 LE>). Whoever
 * connects on this advertisement reads it and writes it into its raw
 * records (RAW_FORMAT.md, peer_serial) - so when several initiators take
 * turns measuring one reflector, their separate recordings can be put in
 * one order, and three consecutive serials from three anchors are one fix,
 * without any clock in common.
 */
static uint16_t adv_serial;
static uint8_t ad_mfg[] = { 0xFF, 0xFF, 'C', 'S', 0, 0 };

static struct bt_data ad[] = {
	BT_DATA(BT_DATA_FLAGS, ad_flags, sizeof(ad_flags)),
	BT_DATA(BT_DATA_UUID16_ALL, ad_uuid, sizeof(ad_uuid)),
	BT_DATA(BT_DATA_NAME_COMPLETE, adv_name, 0), /* length set at start */
	BT_DATA(BT_DATA_MANUFACTURER_DATA, ad_mfg, sizeof(ad_mfg)),
};

/* After a full sweep visit, stay off the air for roughly one anchor cycle
 * so the other reflectors win the next scan. The anchor connects to whoever
 * it hears first; without this the node it just released is advertising again
 * before its neighbours' next advertising event and can be picked forever.
 * A lone reflector just gets visited every other cycle. Side benefit: our
 * mesh TX only gets through while neither the CS link nor the connectable
 * advertiser is active, so this window is also where heartbeats land.
 */
#define SERVED_MIN_MS      3000  /* shorter than this was not a real visit */
#define SERVED_BACKOFF_MS 12000

static void connected_cb(struct bt_conn *conn, uint8_t err)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	char addr[BT_ADDR_LE_STR_LEN];

	(void)bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	LOG_INF("connected to %s (err 0x%02X)", addr, err);

	if (err) {
		/* Failed connection establishment. No reference was ever taken
		 * on this conn — unreffing it underflows the refcount and
		 * asserts in host/conn.c (same bug class as the initiator's).
		 */
		return;
	}

	if (connection != NULL) {
		/* A second initiator while one ranging link is up (three dual
		 * nodes, 2026-10-08): overwriting `connection` leaked the first
		 * link's reference, and its disconnect then unreffed the SECOND
		 * link - whose refcount hit zero under the RAS responder and
		 * panicked the node ("BT RAS RRSP WQ", bt_conn_ref assert).
		 * One link at a time; the other initiator retries after its
		 * own backoff.
		 */
		LOG_WRN("second ranging link from %s while one is up - dropping it", addr);
		(void)bt_conn_disconnect(conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
		return;
	}

	connection = bt_conn_ref(conn);
	atomic_set(&peer_connected, 1);
	k_sem_give(&sem_connected);
}

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	if (conn != connection) {
		/* A link we never took - the dropped second initiator above, or
		 * one that failed to establish. Nothing of ours to release.
		 */
		LOG_INF("other ranging link gone (reason 0x%02X)", reason);
		return;
	}

	LOG_INF("disconnected (reason 0x%02X)", reason);

	/* Release only the reference we took in connected_cb. */
	if (connection != NULL) {
		bt_conn_unref(connection);
	}
	connection = NULL;
	atomic_set(&peer_connected, 0);

	/* Clear any config wait the worker thread may be parked on, so it can
	 * fall through to restarting advertising.
	 */
	k_sem_reset(&sem_config);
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

	LOG_INF("CS config %u created: mode %u, role %u, %u..%u main-mode steps",
		config->id, config->mode, config->role, config->min_main_mode_steps,
		config->max_main_mode_steps);

	k_sem_give(&sem_config);
}

static void security_enable_cb(struct bt_conn *conn, uint8_t status)
{
	if (!conn_is_mine(conn)) {
		return;
	}

	ARG_UNUSED(conn);

	if (status == BT_HCI_ERR_SUCCESS) {
		LOG_INF("CS security enabled");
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
		LOG_INF("CS procedures enabled: config %u, %u us subevents, "
			"procedure interval %u",
			params->config_id, params->subevent_len, params->procedure_interval);
	} else {
		LOG_INF("CS procedures disabled");
	}
}

BT_CONN_CB_DEFINE(conn_cb) = {
	.connected = connected_cb,
	.disconnected = disconnected_cb,
	.le_cs_read_remote_capabilities_complete = remote_capabilities_cb,
	.le_cs_config_complete = config_create_cb,
	.le_cs_security_enable_complete = security_enable_cb,
	.le_cs_procedure_enable_complete = procedure_enable_cb,
};

/* One extended-advertising instance, dropped and recreated only at quiet
 * points. Two failure modes fight each other here:
 *
 * (a) Deleting/recreating the set NEAR connection establishment races the
 *     controller's ADV_SET_TERMINATED event; when the event loses, the host
 *     hits "No valid adv", returns early, and leaks the cached
 *     connection-complete — after which every connectable adv start fails
 *     with -ENOMEM until reboot (host adv.c, observed repeatedly 2026-08-08).
 *     This is what killed the legacy-API compat layer, which recreates its
 *     set around every connection.
 *
 * (b) Keeping ONE permanent instance avoids (a), but after each connection
 *     the controller-side set goes silent: bt_le_ext_adv_start keeps
 *     returning success (or -EALREADY), yet nothing is on air. Proven on
 *     hardware 2026-08-07 by cross-rebooting — a fresh-booted initiator with
 *     a virgin scanner still cannot see the "advertising" reflector, while a
 *     reflector reboot makes the same initiator connect within seconds.
 *     stop→start on the existing set does NOT recover it.
 *
 * So: recreate the set (fixes b), but only ≥1 s after link teardown or after
 * a 30 s idle window — never in the connection-establishment window where
 * (a) lives.
 */
static struct bt_le_ext_adv *adv_set;

static void advertising_drop(void)
{
	if (adv_set != NULL) {
		(void)bt_le_ext_adv_stop(adv_set);
		(void)bt_le_ext_adv_delete(adv_set);
		adv_set = NULL;
	}
}

static int advertising_start(void)
{
	int err;

	if (adv_set == NULL) {
		static const struct bt_le_adv_param param = {
			.id = BT_ID_DEFAULT,
			.options = BT_LE_ADV_OPT_CONN,
			.interval_min = BT_GAP_ADV_FAST_INT_MIN_2,
			.interval_max = BT_GAP_ADV_FAST_INT_MAX_2,
		};

		err = bt_le_ext_adv_create(&param, NULL, &adv_set);
		if (err) {
			LOG_ERR("adv instance creation failed (err %d)", err);
			return err;
		}

		int n = snprintf(adv_name, sizeof(adv_name), CS_ADV_NAME_PREFIX "%s",
				 node_cfg_node_id());

		ad[2].data_len = (uint8_t)CLAMP(n, 0, (int)sizeof(adv_name) - 1);
		ad_mfg[4] = (uint8_t)(adv_serial & 0xFF);
		ad_mfg[5] = (uint8_t)(adv_serial >> 8);

		err = bt_le_ext_adv_set_data(adv_set, ad, ARRAY_SIZE(ad), NULL, 0);
		if (err) {
			LOG_ERR("adv data set failed (err %d)", err);
			return err;
		}
	}

	err = bt_le_ext_adv_start(adv_set, BT_LE_EXT_ADV_START_DEFAULT);
	if (err && err != -EALREADY) {
		LOG_ERR("advertising failed to start (err %d)", err);
		return err;
	}

	LOG_INF("advertising as \"%s\"", adv_name);
	return 0;
}

static void cs_reflector_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		cs_dual_wait_turn(CS_DUAL_REFLECT);

		if (advertising_start() != 0) {
			k_sleep(K_SECONDS(5));
			cs_dual_turn_done(CS_DUAL_REFLECT);
			continue;
		}

#if defined(CONFIG_APP_CS_ROLE_DUAL)
		/* One bounded window per turn. Nobody came: get off the air and let
		 * the initiator half go and find them instead.
		 */
		if (k_sem_take(&sem_connected, K_MSEC(cs_dual_reflect_window_ms())) != 0) {
			advertising_drop();
			cs_dual_turn_done(CS_DUAL_REFLECT);
			continue;
		}
		k_sem_give(&sem_connected); /* consumed again by the wait below */
#endif

		/* Wait for a peer — but never forever. After a messy disconnect
		 * (initiator reflashed/rebooted mid-link) the advertiser can die
		 * while the API keeps answering -EALREADY, leaving a node that
		 * claims to advertise with a silent radio; happened twice on
		 * hardware during rapid sweep reconnects. Cycling the advertiser
		 * whenever no peer shows up within 30 s makes that state
		 * self-healing instead of reboot-only.
		 */
		while (k_sem_take(&sem_connected, K_SECONDS(30)) != 0) {
			LOG_WRN("no peer in 30 s — recreating the advertiser");
			advertising_drop();
			if (advertising_start() != 0) {
				k_sleep(K_SECONDS(5));
			}
		}

		int64_t served_from_ms = k_uptime_get();

		adv_serial++;   /* this link had the serial just advertised; the next gets a new one */

		const struct bt_le_cs_set_default_settings_param default_settings = {
			.enable_initiator_role = false,
			.enable_reflector_role = true,
			.cs_sync_antenna_selection = BT_LE_CS_ANTENNA_SELECTION_OPT_REPETITIVE,
			.max_tx_power = BT_HCI_OP_LE_CS_MAX_MAX_TX_POWER,
		};

		int err = bt_le_cs_set_default_settings(connection, &default_settings);

		if (err) {
			LOG_ERR("failed to configure default CS settings (err %d)", err);
		}

		/* The initiator drives config creation; wait for it, but give up if
		 * the link drops first so we get back to advertising.
		 */
		if (k_sem_take(&sem_config, K_SECONDS(30)) != 0) {
			LOG_WRN("no CS config from the initiator within 30 s");
			goto wait_disconnect;
		}

		const struct bt_le_cs_set_procedure_parameters_param procedure_params = {
			.config_id = 0,
			.max_procedure_len = 1000,
			.min_procedure_interval = 1,
			.max_procedure_interval = 100,
			.max_procedure_count = 0,
			.min_subevent_len = 10000,
			.max_subevent_len = 75000,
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
		}

wait_disconnect:
		k_sem_take(&sem_disconnected, K_FOREVER);
		k_sem_reset(&sem_connected);

#if defined(CONFIG_APP_MESH_STUB)
		/* The link just dropped: the sweep-mode anchor is opening its
		 * mesh listening window right now, and OUR mesh advertising
		 * only works while neither the CS link nor the connectable adv
		 * is active. Publish a heartbeat into that gap before touching
		 * the advertiser again.
		 */
		{
			extern void mesh_stub_kick(void);

			k_sleep(K_SECONDS(1));
			mesh_stub_kick();
			k_sleep(K_SECONDS(2));
		}
#endif

		/* The set is silent on air after every connection (mode (b) in
		 * the note above adv_set); recreate it, well clear of the
		 * terminated event.
		 */
#if !defined(CONFIG_APP_MESH_STUB)
		k_sleep(K_SECONDS(1));
#endif
		advertising_drop();

		if (IS_ENABLED(CONFIG_APP_CS_ROLE_DUAL)) {
			/* The initiate turn that follows is the off-air stretch. */
			cs_dual_turn_done(CS_DUAL_REFLECT);
			continue;
		}

		if ((k_uptime_get() - served_from_ms) >= SERVED_MIN_MS) {
			LOG_INF("served — off the air %d ms so the next reflector is heard",
				SERVED_BACKOFF_MS);
			k_sleep(K_MSEC(SERVED_BACKOFF_MS));
		}
	}
}

K_THREAD_STACK_DEFINE(reflector_thread_stack, CS_THREAD_STACK_SIZE);
static struct k_thread cs_thread;

int cs_ranging_start(void)
{
#if !defined(CONFIG_APP_CS_ROLE_DUAL) /* cs_dual.c brings Bluetooth up once */
	int err = bt_enable(NULL);

	if (err) {
		LOG_ERR("Bluetooth init failed (err %d)", err);
		return err;
	}
#endif

	k_thread_create(&cs_thread, reflector_thread_stack, CS_THREAD_STACK_SIZE, cs_reflector_thread,
			NULL, NULL, NULL, CS_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&cs_thread, "cs_reflector");

	return 0;
}

bool cs_ranging_connected(void)
{
	return atomic_get(&peer_connected) == 1;
}

#if !defined(CONFIG_APP_CS_ROLE_DUAL)
bool cs_ranging_distance(struct cs_distance *out)
{
	ARG_UNUSED(out);
	/* Only the initiator runs the distance engine. */
	return false;
}

int cs_ranging_calibrate(float true_m, char *peer_out, size_t peer_sz, int *samples_out,
			 int *offset_cm_out)
{
	ARG_UNUSED(true_m);
	ARG_UNUSED(peer_out);
	ARG_UNUSED(peer_sz);
	ARG_UNUSED(samples_out);
	ARG_UNUSED(offset_cm_out);
	return -ENOTSUP; /* a reflector measures nothing; calibrate the initiator */
}

int cs_ranging_cal_cm(void)
{
	return 0;
}

bool cs_ranging_take_result(struct cs_sweep_result *out)
{
	ARG_UNUSED(out);
	return false;
}

bool cs_ranging_last_result(struct cs_sweep_result *out)
{
	ARG_UNUSED(out);
	return false;
}

bool cs_ranging_best_distance(float *out_m)
{
	ARG_UNUSED(out_m);
	return false;
}
#endif /* !CONFIG_APP_CS_ROLE_DUAL */

void cs_ranging_status(char *out, size_t out_sz)
{
	snprintf(out, out_sz, "reflector, %s",
		 cs_ranging_connected() ? "connected" : "advertising");
}

#if !defined(CONFIG_APP_CS_ROLE_DUAL)
void cs_ranging_set_target(const char *id)
{
	ARG_UNUSED(id);
}

bool cs_ranging_target(char *out, size_t out_sz)
{
	ARG_UNUSED(out);
	ARG_UNUSED(out_sz);
	return false;
}

bool cs_ranging_on_target(void)
{
	return false;
}

void cs_ranging_set_tag(bool on)
{
	ARG_UNUSED(on);
}

bool cs_ranging_tag(void)
{
	return false;
}

void cs_ranging_set_mode(enum cs_mode m)
{
	ARG_UNUSED(m); /* fixed-role build */
}

enum cs_mode cs_ranging_mode(void)
{
	return CS_MODE_ANCHOR;
}

void cs_ranging_anchor_calibrate(uint32_t seconds)
{
	ARG_UNUSED(seconds);
}

uint32_t cs_ranging_anchor_calib_left_s(void)
{
	return 0;
}

void cs_ranging_set_sweep(unsigned int connected_s, unsigned int gap_s)
{
	/* The initiator drives the sweep; a reflector just follows. */
	ARG_UNUSED(connected_s);
	ARG_UNUSED(gap_s);
}
#endif /* !CONFIG_APP_CS_ROLE_DUAL */
