/* Persistent node identity — see node_cfg.h. */

#include "node_cfg.h"
#include "cs_ranging.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(node_cfg, CONFIG_APP_LOG_LEVEL);

#define SETTINGS_ROOT "pager"

static char node_id[NODE_ID_MAX_BYTES + 1] = CONFIG_APP_NODE_ID;
static char sender_id[SENDER_ID_MAX_BYTES + 1] = CONFIG_APP_SENDER_ID;
static char cs_cal_str[12] = "0"; /* decimal cm, stored as text like the ids */
#if defined(CONFIG_APP_LORA_RELAY_DEFAULT)
static char relay_str[2] = "1";
#else
static char relay_str[2] = "0";
#endif
static char ttl_str[2] = { '0' + CONFIG_APP_LORA_MESH_TTL, '\0' };
static char pwr_str[4] = ""; /* "" = CONFIG_APP_LORA_TX_POWER */
static char slot_str[2] = "-"; /* §6 grid: "-" = not a forwarder, else "0".."3" */
static char fwd_n_str[2] = "0"; /* forwarders in the deployment, "0" = unset */
static char mid_str[8] = "0"; /* last !MSG mid used, decimal */
static char csmode_str[8] = ""; /* "off" | "anchor" | "dual" | "tag"; "" = build default */

static int cfg_set(const char *name, size_t len, settings_read_cb read_cb, void *cb_arg)
{
	const char *next;
	char *dst;
	size_t dst_sz;

	if (settings_name_steq(name, "node_id", &next) && next == NULL) {
		dst = node_id;
		dst_sz = sizeof(node_id);
	} else if (settings_name_steq(name, "sender_id", &next) && next == NULL) {
		dst = sender_id;
		dst_sz = sizeof(sender_id);
	} else if (settings_name_steq(name, "relay", &next) && next == NULL) {
		dst = relay_str;
		dst_sz = sizeof(relay_str);
	} else if (settings_name_steq(name, "ttl", &next) && next == NULL) {
		dst = ttl_str;
		dst_sz = sizeof(ttl_str);
	} else if (settings_name_steq(name, "cs_cal_cm", &next) && next == NULL) {
		dst = cs_cal_str;
		dst_sz = sizeof(cs_cal_str);
	} else if (settings_name_steq(name, "pwr", &next) && next == NULL) {
		dst = pwr_str;
		dst_sz = sizeof(pwr_str);
	} else if (settings_name_steq(name, "slot", &next) && next == NULL) {
		dst = slot_str;
		dst_sz = sizeof(slot_str);
	} else if (settings_name_steq(name, "fwd_n", &next) && next == NULL) {
		dst = fwd_n_str;
		dst_sz = sizeof(fwd_n_str);
	} else if (settings_name_steq(name, "mid", &next) && next == NULL) {
		dst = mid_str;
		dst_sz = sizeof(mid_str);
	} else if (settings_name_steq(name, "csmode", &next) && next == NULL) {
		dst = csmode_str;
		dst_sz = sizeof(csmode_str);
	} else {
		return -ENOENT;
	}

	if (len >= dst_sz) {
		LOG_WRN("stored %s is %zu bytes, keeping the default", name, len);
		return -EINVAL;
	}

	ssize_t n = read_cb(cb_arg, dst, len);

	if (n < 0) {
		return (int)n;
	}
	dst[n] = '\0';
	return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(node_cfg, SETTINGS_ROOT, NULL, cfg_set, NULL, NULL);

int node_cfg_init(void)
{
	int err = settings_subsys_init();

	if (err) {
		LOG_ERR("settings init failed (%d) — running on defaults", err);
		return err;
	}

	err = settings_load_subtree(SETTINGS_ROOT);
	if (err) {
		LOG_ERR("settings load failed (%d) — running on defaults", err);
		return err;
	}

	LOG_INF("node_id=%s sender_id=%s", node_id, sender_id);
	return 0;
}

const char *node_cfg_node_id(void)
{
	return node_id;
}

const char *node_cfg_sender_id(void)
{
	return sender_id;
}

static int cfg_store(const char *key, char *dst, size_t dst_sz, const char *value)
{
	size_t len = strlen(value);

	if (len == 0 || len >= dst_sz) {
		return -EINVAL;
	}

	strcpy(dst, value);

	char full[sizeof(SETTINGS_ROOT) + 16];

	snprintf(full, sizeof(full), SETTINGS_ROOT "/%s", key);
	return settings_save_one(full, dst, len);
}

int node_cfg_set_node_id(const char *id)
{
	return cfg_store("node_id", node_id, sizeof(node_id), id);
}

int node_cfg_set_sender_id(const char *id)
{
	return cfg_store("sender_id", sender_id, sizeof(sender_id), id);
}

int node_cfg_cs_cal_cm(void)
{
	return atoi(cs_cal_str);
}

int node_cfg_set_cs_cal_cm(int cm)
{
	char v[12];

	if (cm < -2000 || cm > 2000) {
		return -EINVAL;
	}
	snprintf(v, sizeof(v), "%d", cm);
	return cfg_store("cs_cal_cm", cs_cal_str, sizeof(cs_cal_str), v);
}

int8_t node_cfg_tx_power(void)
{
	if (pwr_str[0] == '\0') {
		return CONFIG_APP_LORA_TX_POWER;
	}
	return (int8_t)CLAMP(atoi(pwr_str), 0, NODE_CFG_PWR_MAX);
}

int node_cfg_set_tx_power(int dbm)
{
	char v[4];

	if (dbm < 0 || dbm > NODE_CFG_PWR_MAX) {
		return -EINVAL;
	}
	snprintf(v, sizeof(v), "%d", dbm);
	return cfg_store("pwr", pwr_str, sizeof(pwr_str), v);
}

int node_cfg_slot(void)
{
	int r = slot_str[0] - '0';

	return (r >= 0 && r < NODE_CFG_FWD_N_MAX) ? r : -1;
}

uint8_t node_cfg_fwd_n(void)
{
	int n = fwd_n_str[0] - '0';

	return (n >= 1 && n <= NODE_CFG_FWD_N_MAX) ? (uint8_t)n : 0;
}

int node_cfg_set_grid(int slot, uint8_t fwd_n)
{
	if (fwd_n < 1 || fwd_n > NODE_CFG_FWD_N_MAX || slot < -1 || slot >= (int)fwd_n) {
		return -EINVAL;
	}

	char s[2] = { slot < 0 ? '-' : (char)('0' + slot), '\0' };
	char n[2] = { (char)('0' + fwd_n), '\0' };
	int err = cfg_store("slot", slot_str, sizeof(slot_str), s);

	return err ? err : cfg_store("fwd_n", fwd_n_str, sizeof(fwd_n_str), n);
}

uint32_t node_cfg_next_mid(void)
{
	static K_MUTEX_DEFINE(mid_mtx);
	char v[8];

	k_mutex_lock(&mid_mtx, K_FOREVER);
	uint32_t m = (uint32_t)strtoul(mid_str, NULL, 10) + 1;

	if (m > NODE_CFG_MID_MAX) {
		m = 1;
	}
	snprintf(v, sizeof(v), "%u", (unsigned int)m);
	if (cfg_store("mid", mid_str, sizeof(mid_str), v) != 0) {
		LOG_WRN("mid %u not persisted", (unsigned int)m);
	}
	k_mutex_unlock(&mid_mtx);
	return m;
}

bool node_cfg_relay(void)
{
	return relay_str[0] == '1';
}

int node_cfg_set_relay(bool on)
{
	return cfg_store("relay", relay_str, sizeof(relay_str), on ? "1" : "0");
}

uint8_t node_cfg_mesh_ttl(void)
{
	int v = ttl_str[0] - '0';

	return (v >= 1 && v <= 3) ? (uint8_t)v : 3;
}

int node_cfg_set_mesh_ttl(uint8_t ttl)
{
	char v[2] = { (char)('0' + ttl), '\0' };

	if (ttl < 1 || ttl > 3) {
		return -EINVAL;
	}
	return cfg_store("ttl", ttl_str, sizeof(ttl_str), v);
}

int node_cfg_cs_mode(void)
{
	return csmode_str[0] ? cs_mode_parse(csmode_str) : -1;
}

int node_cfg_set_cs_mode(int mode)
{
	if (mode < CS_MODE_OFF || mode > CS_MODE_TAG) {
		return -EINVAL;
	}
	return cfg_store("csmode", csmode_str, sizeof(csmode_str), cs_mode_name(mode));
}
