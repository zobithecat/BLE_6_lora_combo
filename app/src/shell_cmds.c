/*
 * Shell commands — the Zephyr equivalent of the pager's serial debug menu.
 *
 * Some of the original commands do not survive the port and are answered with
 * an explanation rather than silently missing:
 *   - channel selection ("Cnn") was a DX-LR02 concept. The LLCC68 is tuned to
 *     an absolute frequency, so there is no channel to pick.
 *   - the UART transparent bridge does not exist either; the LLCC68 is an SPI
 *     peripheral with no AT command set behind it.
 */

#include "amsg.h"
#include "app_time.h"
#include "app_probe.h"
#include "cs_ranging.h"
#include "lora_link.h"
#include "lora_rf.h"
#include "node_cfg.h"
#include "relay.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/base64.h>

/* The Zephyr shell silently drops every byte >= 0x80 from its input line, so
 * `pager send 안녕` arrives as `pager send ` — Hangul (any non-ASCII) cannot
 * pass through the console at all (measured 2026-08-08: "ABC한글XYZ" queued
 * as 6 bytes). The reference implementations (t-deck-os, pager-lora-qwerty)
 * never push text through a shell — their IMEs hand UTF-8 straight to the
 * radio. For console/daemon senders the equivalent door is base64: pure
 * ASCII on the wire, decoded here, identical chunked UTF-8 on air.
 *
 * Anchor builds only (CONFIG_BASE64 comes from initiator.conf) — see the
 * prj.conf note for why the reflector must not carry this.
 */
static int cmd_sendb64(const struct shell *sh, size_t argc, char **argv)
{
#if defined(CONFIG_BASE64)
	ARG_UNUSED(argc);

	static char buf[LORA_MSG_MAX_BYTES];
	size_t out_len;
	int err = base64_decode((uint8_t *)buf, sizeof(buf) - 1, &out_len,
				(const uint8_t *)argv[1], strlen(argv[1]));

	if (err) {
		shell_error(sh, "not valid base64 (err %d)", err);
		return err;
	}
	buf[out_len] = '\0';

	err = lora_link_send(buf);
	if (err) {
		shell_error(sh, "send failed (err %d)", err);
		return err;
	}

	shell_print(sh, "queued (%zu bytes decoded)", out_len);
	return 0;
#else
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_error(sh, "not built into this role (CONFIG_BASE64=n)");
	return -ENOTSUP;
#endif
}

/* BLE mesh chat — same door as the LoRa chat, different radio. Text goes to
 * the bench group (0xC000) via the vendor model in mesh_stub.c; one message
 * carries at most 89 B of UTF-8 (the daemon splits longer text, as for LoRa).
 */
#if defined(CONFIG_APP_MESH_STUB)
int mesh_stub_send_text(const char *text);
#endif

static int mesh_send_report(const struct shell *sh, const char *text)
{
#if defined(CONFIG_APP_MESH_STUB)
	int err = mesh_stub_send_text(text);

	if (err == -EMSGSIZE) {
		shell_error(sh, "message exceeds 87 bytes");
	} else if (err == -ENOTCONN) {
		shell_error(sh, "mesh not provisioned yet");
	} else if (err) {
		shell_error(sh, "mesh send failed (err %d)", err);
	} else {
		shell_print(sh, "broadcast to mesh group (%zu bytes)", strlen(text));
	}
	return err;
#else
	ARG_UNUSED(text);
	shell_error(sh, "not built into this role (CONFIG_APP_MESH_STUB=n)");
	return -ENOTSUP;
#endif
}

static int cmd_msend(const struct shell *sh, size_t argc, char **argv)
{
	static char buf[96];

	buf[0] = '\0';

	for (size_t i = 1; i < argc; i++) {
		if (i > 1) {
			strncat(buf, " ", sizeof(buf) - strlen(buf) - 1);
		}
		strncat(buf, argv[i], sizeof(buf) - strlen(buf) - 1);
	}

	return mesh_send_report(sh, buf);
}

static int cmd_msendb64(const struct shell *sh, size_t argc, char **argv)
{
#if defined(CONFIG_BASE64)
	ARG_UNUSED(argc);

	static char buf[96];
	size_t out_len;
	int err = base64_decode((uint8_t *)buf, sizeof(buf) - 1, &out_len,
				(const uint8_t *)argv[1], strlen(argv[1]));

	if (err) {
		shell_error(sh, "not valid base64 (err %d)", err);
		return err;
	}
	buf[out_len] = '\0';

	return mesh_send_report(sh, buf);
#else
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_error(sh, "not built into this role (CONFIG_BASE64=n)");
	return -ENOTSUP;
#endif
}

/* Broadcast one L1 system line (t-deck-os PROTOCOL.md v1.3: '!'-prefixed,
 * e.g. "!GA\t...") as a single unframed LoRa packet — no [SOF]/[EOF] chat
 * framing. base64 for the same reason as sendb64: the shell eats raw bytes
 * >= 0x80 and tabs are painful to quote. Used by the edge daemon for the
 * Gopher news broadcast (GA/GH frames).
 */
static int cmd_sysb64(const struct shell *sh, size_t argc, char **argv)
{
#if defined(CONFIG_BASE64)
	static char buf[LORA_MSG_MAX_BYTES];
	size_t out_len;
	int err = base64_decode((uint8_t *)buf, sizeof(buf) - 1, &out_len,
				(const uint8_t *)argv[1], strlen(argv[1]));

	if (err) {
		shell_error(sh, "not valid base64 (err %d)", err);
		return err;
	}
	buf[out_len] = '\0';

	/* Optional 2nd arg = ttl. The edge daemon sizes replies from the
	 * requester's hop distance (v1.8 §8) instead of flooding every answer
	 * at RELAY_TTL_MESH; omitted means mesh-wide as before.
	 */
	uint8_t ttl = RELAY_TTL_MESH;

	if (argc > 2) {
		ttl = (uint8_t)strtoul(argv[2], NULL, 10);
	}

	err = lora_link_send_line_ttl(buf, ttl);
	if (err) {
		shell_error(sh, "send failed (err %d)", err);
		return err;
	}

	shell_print(sh, "sent (%zu bytes, unframed, ttl %u)", out_len, ttl);
	return 0;
#else
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_error(sh, "not built into this role (CONFIG_BASE64=n)");
	return -ENOTSUP;
#endif
}

static int cmd_send(const struct shell *sh, size_t argc, char **argv)
{
	static char buf[LORA_MSG_MAX_BYTES];

	buf[0] = '\0';

	/* Re-join the arguments so unquoted multi-word text works. */
	for (size_t i = 1; i < argc; i++) {
		if (i > 1) {
			strncat(buf, " ", sizeof(buf) - strlen(buf) - 1);
		}
		strncat(buf, argv[i], sizeof(buf) - strlen(buf) - 1);
	}

	int err = lora_link_send(buf);

	if (err == -EMSGSIZE) {
		shell_error(sh, "message exceeds %d bytes", LORA_MSG_MAX_BYTES);
		return err;
	}
	if (err == -ENOMSG) {
		shell_error(sh, "transmit queue is full");
		return err;
	}
	if (err) {
		shell_error(sh, "send failed (err %d)", err);
		return err;
	}

	shell_print(sh, "queued (%zu bytes); at SF%d this takes a few seconds to go out",
		    strlen(buf), RF_SF);
	return 0;
}

static void print_neighbor(const struct lora_neighbor *n, void *user_data)
{
	const struct shell *sh = user_data;

	if (n->rssi_valid) {
		shell_print(sh, "  %-8s  age %5u s  reported rssi %4d dBm", n->id,
			    n->age_ms / 1000, n->rssi_reported);
	} else {
		shell_print(sh, "  %-8s  age %5u s  reported rssi    -", n->id, n->age_ms / 1000);
	}
}

static int cmd_neighbors(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "neighbours (heard within %d s):", CONFIG_APP_LORA_HB_TIMEOUT_S);
	lora_link_foreach_neighbor(print_neighbor, (void *)sh);
	return 0;
}

static int cmd_rssi(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	int16_t rssi;
	int8_t snr;

	if (!lora_link_last_signal(&rssi, &snr)) {
		shell_print(sh, "nothing received yet");
		return 0;
	}

	shell_print(sh, "last packet: %d dBm, SNR %d dB", rssi, snr);

	/* The interpretation matters more than the number, and getting this
	 * wrong wastes a lot of bench time.
	 */
	if (rssi > -30) {
		shell_warn(sh, "  that is saturated — the radios are too close together. "
			       "Move them apart or lower CONFIG_APP_LORA_TX_POWER before "
			       "drawing any conclusions about range.");
	} else if (rssi > -90) {
		shell_print(sh, "  healthy");
	} else if (rssi > -110) {
		shell_print(sh, "  weak but usable");
	} else {
		shell_warn(sh, "  at the noise floor; expect losses");
	}

	return 0;
}

static int cmd_rf(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "LoRa PHY (from lora_rf.h — every node in the mesh must match):");
	shell_print(sh, "  frequency    %lu Hz", (unsigned long)RF_FREQ_HZ);
	shell_print(sh, "  spreading    SF%d", RF_SF);
	shell_print(sh, "  bandwidth    %lu Hz", (unsigned long)RF_BW_HZ);
	shell_print(sh, "  coding rate  4/%d", RF_CR_DENOM);
	shell_print(sh, "  preamble     %d symbols", RF_PREAMBLE);
	shell_print(sh, "  sync word    0x%02X (private)", RF_SYNC_WORD);
	shell_print(sh, "  TX power     %d dBm", CONFIG_APP_LORA_TX_POWER);
	shell_print(sh, "");
	shell_print(sh, "  time on air: 20 B = %u ms, 80 B = %u ms, 255 B = %u ms",
		    lora_link_toa_ms(20), lora_link_toa_ms(80), lora_link_toa_ms(255));
	shell_print(sh, "");
	shell_print(sh, "  note: Zephyr's LoRa driver hard-codes CRC on for transmit, so this");
	shell_print(sh, "  node sends with CRC despite RF_CRC_ON=false. Explicit-header mode");
	shell_print(sh, "  carries the CRC flag per packet, so the CRC-off nodes still decode");
	shell_print(sh, "  us correctly — they just also get the CRC checked for free.");
	return 0;
}

static int cmd_hold(const struct shell *sh, size_t argc, char **argv)
{
	long ms = strtol(argv[1], NULL, 10);

	if (ms < 0 || ms > 600000) {
		shell_error(sh, "hold: 0..600000 ms");
		return -EINVAL;
	}
	lora_link_hold_beacons((int32_t)ms);
	shell_print(sh, "hold: beacons yield %ld ms (capped at one own period)", ms);
	return 0;
}

static int cmd_beacon(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	lora_link_beacon_now();
	shell_print(sh, "beacon queued for the next housekeeping tick");
	return 0;
}

/* pager time [<epoch_s> [G|N|P]] - PROTOCOL §5 v1.31 host clock. The edge
 * router's Pi pushes its NTP time here (source N) on link-up, at every board
 * boot and hourly; a set queues one !TM at once (60 s cap). Without
 * arguments: "<epoch> <src> <age_s>", or "-" when no clock is set.
 */
static int cmd_time(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 2) {
		int64_t e;
		char src;
		uint32_t age;

		if (app_time_get(&e, &src, &age)) {
			shell_print(sh, "%lld %c %u", (long long)e, src, (unsigned int)age);
		} else {
			shell_print(sh, "-");
		}
		return 0;
	}

	char *end;
	long long e = strtoll(argv[1], &end, 10);
	char src = APP_TIME_SRC_NTP;

	if (end == argv[1] || *end != '\0') {
		shell_error(sh, "time: <epoch_s> must be Unix seconds");
		return -EINVAL;
	}
	if (argc > 2) {
		if (strlen(argv[2]) != 1 || strchr("GNP", argv[2][0]) == NULL) {
			shell_error(sh, "time: source must be G, N or P");
			return -EINVAL;
		}
		src = argv[2][0];
	}

	int err = app_time_set((int64_t)e, src);

	if (err == -EALREADY) {
		shell_print(sh, "time: kept - a better clock was set less than %d s ago",
			    APP_TIME_KEEP_S);
		return 0;
	}
	if (err) {
		shell_error(sh, "time: refused (%d) - outside 2024-01-01 .. 2100-01-01", err);
		return err;
	}
	shell_print(sh, "time set: %lld %c", e, src);
	return 0;
}

static int cmd_cscal(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 2 || strcmp(argv[1], "show") == 0) {
		shell_print(sh, "cs calibration offset: %d cm (subtracted from ifft / phase slope)",
			    cs_ranging_cal_cm());
		return 0;
	}

	float true_m = -1.0f;

	if (strcmp(argv[1], "clear") != 0) {
		true_m = strtof(argv[1], NULL);
	}

	char peer[8];
	int n = 0, cm = 0;
	int err = cs_ranging_calibrate(true_m, peer, sizeof(peer), &n, &cm);

	switch (err) {
	case 0:
		if (true_m < 0.0f) {
			shell_print(sh, "cs calibration cleared");
		} else {
			shell_print(sh, "cs calibrated against %s: %d visits, offset %d cm stored",
				    peer, n, cm);
		}
		return 0;
	case -ENODATA:
		shell_error(sh, "no finished CS visit yet — pair the two nodes at the known distance first");
		break;
	case -EAGAIN:
		shell_error(sh, "only one visit in the last 120 s — wait for another");
		break;
	case -EINVAL:
		shell_error(sh, "true distance must be 0.1..100 m");
		break;
	case -ENOTSUP:
		shell_error(sh, "this build does not measure (reflector / lora-only); calibrate the initiator");
		break;
	default:
		shell_error(sh, "calibration failed (%d)", err);
	}
	return err;
}

static int cmd_cs(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	char status[128];

	cs_ranging_status(status, sizeof(status));
	shell_print(sh, "channel sounding: %s", status);

	struct cs_distance d;

	if (cs_ranging_distance(&d)) {
		shell_print(sh, "  ifft         %.2f m", (double)d.ifft);
		shell_print(sh, "  phase slope  %.2f m", (double)d.phase_slope);
		shell_print(sh, "  rtt          %.2f m", (double)d.rtt);
	}

	return 0;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	char cs_status[128];

	cs_ranging_status(cs_status, sizeof(cs_status));

	shell_print(sh, "node id       %s", node_cfg_node_id());
	shell_print(sh, "sender id     %s", node_cfg_sender_id());
	shell_print(sh, "LoRa mesh     %s", lora_link_connected() ? "up" : "down");
	shell_print(sh, "channel sndg  %s", cs_status);
	shell_print(sh, "uptime        %u s", (unsigned int)(k_uptime_get() / 1000));
	return 0;
}

static int cmd_cfg_node_id(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 2) {
		shell_print(sh, "%s", node_cfg_node_id());
		return 0;
	}

	int err = node_cfg_set_node_id(argv[1]);

	if (err) {
		shell_error(sh, "rejected (err %d); 1..%d bytes", err, NODE_ID_MAX_BYTES);
		return err;
	}

	shell_print(sh, "node id set to %s", node_cfg_node_id());
	shell_warn(sh, "this is the mesh dedup address — make sure no other node uses it");
	return 0;
}

static int cmd_cfg_sender_id(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 2) {
		shell_print(sh, "%s", node_cfg_sender_id());
		return 0;
	}

	int err = node_cfg_set_sender_id(argv[1]);

	if (err) {
		shell_error(sh, "rejected (err %d); 1..%d bytes", err, SENDER_ID_MAX_BYTES);
		return err;
	}

	shell_print(sh, "sender id set to %s", node_cfg_sender_id());
	return 0;
}

/* Raw SX126x register read, for bring-up only. The loramac-node HAL inside
 * Zephyr's LoRa driver exposes these as plain global functions, so declaring
 * them here is enough. This is the only way to positively confirm the radio
 * answers on SPI — every code path in the driver's init is write-only and
 * "succeeds" against a dead chip.
 */
uint8_t SX126xReadRegister(uint16_t address);
uint8_t SX126xGetStatus(void);

static int cmd_radioreg(const struct shell *sh, size_t argc, char **argv)
{
	uint16_t addr = (argc > 1) ? (uint16_t)strtoul(argv[1], NULL, 16) : 0x0740;

	uint8_t status = SX126xGetStatus();
	uint8_t val = SX126xReadRegister(addr);

	shell_print(sh, "GetStatus       = 0x%02X  (chip mode %u, cmd status %u)",
		    status, (status >> 4) & 0x7, (status >> 1) & 0x7);
	shell_print(sh, "reg[0x%04X]     = 0x%02X", addr, val);
	shell_print(sh, "");
	shell_print(sh, "sanity: reg 0x0740 (sync word MSB) should read 0x14 after");
	shell_print(sh, "lora_config; 0x00 or 0xFF everywhere means the chip is not");
	shell_print(sh, "actually on the SPI bus (MOSI/MISO swap, see HARDWARE.md).");
	return 0;
}

static int cmd_channel(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "The LLCC68 has no channel concept — it is tuned to an absolute");
	shell_print(sh, "frequency (%lu Hz, from lora_rf.h). Change RF_FREQ_HZ and rebuild,",
		    (unsigned long)RF_FREQ_HZ);
	shell_print(sh, "and keep it inside the band your module was matched for.");
	return 0;
}

static int cmd_cfg_mesh_reset(const struct shell *sh, size_t argc, char **argv)
{
#if defined(CONFIG_APP_MESH_STUB)
	extern void mesh_stub_factory_reset(void);

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_print(sh, "wiping persisted mesh state (SEQ, RPL, keys) and rebooting...");
	mesh_stub_factory_reset();
	return 0; /* not reached */
#else
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_error(sh, "not built into this role (CONFIG_APP_MESH_STUB=n)");
	return -ENOTSUP;
#endif
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_cfg,
	SHELL_CMD_ARG(node-id, NULL, "Show or set the mesh node id", cmd_cfg_node_id, 1, 1),
	SHELL_CMD_ARG(sender-id, NULL, "Show or set the display name", cmd_cfg_sender_id, 1, 1),
	SHELL_COND_CMD_ARG(CONFIG_APP_MESH_STUB, mesh-reset, NULL,
			   "Wipe persisted mesh state (SEQ/RPL/keys) and reboot",
			   cmd_cfg_mesh_reset, 1, 0),
	SHELL_SUBCMD_SET_END);

static int cmd_relay(const struct shell *sh, size_t argc, char **argv)
{
	if (argc >= 2) {
		bool on = strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0;

		if (!on && strcmp(argv[1], "off") != 0 && strcmp(argv[1], "0") != 0) {
			shell_error(sh, "relay on | relay off");
			return -EINVAL;
		}
		int err = node_cfg_set_relay(on);

		if (err) {
			shell_error(sh, "not saved (err %d)", err);
			return err;
		}
		lora_link_set_relay(on);
	}

	uint32_t fwd, dropped, lbt;

	lora_link_relay_stats(&fwd, &dropped, &lbt);
	shell_print(sh, "relay %s (persisted) - forwarded %u, dropped %u, lbt defers %u",
		    lora_link_relay() ? "ON" : "off", fwd, dropped, lbt);
	return 0;
}

static int cmd_ttl(const struct shell *sh, size_t argc, char **argv)
{
	if (argc >= 2) {
		int t = atoi(argv[1]);

		if (t < 1 || t > 3) {
			shell_error(sh, "ttl 1..3 (receivers drop ttl > 3 as damage, PROTOCOL.md §4)");
			return -EINVAL;
		}
		int err = node_cfg_set_mesh_ttl((uint8_t)t);

		if (err) {
			shell_error(sh, "not saved (err %d)", err);
			return err;
		}
		lora_link_set_mesh_ttl((uint8_t)t);
	}
	shell_print(sh, "originated frames go out at ttl <= %u (persisted; HB stays 1)",
		    lora_link_mesh_ttl());
	return 0;
}

/* "a b c" from argv[from..argc-1], one space apart, cut to out_sz. */
static void join_args(char *out, size_t out_sz, size_t argc, char **argv)
{
	size_t o = 0;

	out[0] = '\0';
	for (size_t i = 0; i < argc && o + 1 < out_sz; i++) {
		int n = snprintf(out + o, out_sz - o, "%s%s", i ? " " : "", argv[i]);

		if (n < 0) {
			break;
		}
		o = MIN(o + (size_t)n, out_sz - 1);
	}
}

static int cmd_ping(const struct shell *sh, size_t argc, char **argv)
{
	if (strcmp(argv[1], "stop") == 0) {
		lora_link_ping_stop();
		return 0;
	}

	long n = argc >= 3 ? strtol(argv[2], NULL, 10) : 10;
	long cad = argc >= 4 ? strtol(argv[3], NULL, 10) : 10;
	int err = (n >= 1 && n <= 1000 && cad >= 0 && cad <= 3600)
			  ? lora_link_ping_start(argv[1], (uint16_t)n, (uint16_t)cad)
			  : -EINVAL;

	if (err == -ERANGE) {
		shell_error(sh, "cadence below the grid's round trip: >= %u s",
			    lora_link_ping_floor_s());
	} else if (err) {
		shell_error(sh, "ping <dst> [n 1-1000] [cadence_s] | ping stop (err %d)", err);
	} else {
		shell_print(sh, "link check to %s: %ld PINGs, %ld s apart - rows in the log", argv[1],
			    n, cad);
	}
	return err;
}

static int cmd_grid(const struct shell *sh, size_t argc, char **argv)
{
	if (argc == 3) {
		int r = -1;
		long n = strtol(argv[2], NULL, 10);

		if (strcmp(argv[1], "-") != 0) {
			r = (argv[1][0] >= '0' && argv[1][0] <= '9' && argv[1][1] == '\0')
				    ? argv[1][0] - '0'
				    : 99;
		}
		int err = (n >= 1 && n <= NODE_CFG_FWD_N_MAX) ? node_cfg_set_grid(r, (uint8_t)n)
							       : -EINVAL;

		if (err) {
			shell_error(sh, "grid <r 0..R-1 | -> <R 1-4> (err %d)", err);
			return err;
		}
		lora_link_set_grid(r, (uint8_t)n);
	} else if (argc != 1) {
		shell_error(sh, "grid | grid <r|-> <R>");
		return -EINVAL;
	}

	int r = lora_link_grid_slot();
	uint32_t supp;

	lora_link_fwd_stats(&supp);
	if (r >= 0) {
		shell_print(sh, "forward slot %d of %u (persisted)%s - %u overheard and cancelled", r,
			    lora_link_grid_fwd_n(),
			    lora_link_relay() ? "" : ", but relay is off so nothing is forwarded",
			    supp);
	} else {
		shell_print(sh, "no forward slot (relay forwards at once); R = %u",
			    lora_link_grid_fwd_n());
	}
	return 0;
}

static void amsg_row(const char *dst, const char *mid, uint8_t tries, const char *state,
		     void *ctx)
{
	shell_print((const struct shell *)ctx, "  #%-4s -> %s  %u send(s)  %s", mid, dst, tries, state);
}

static int cmd_amsg(const struct shell *sh, size_t argc, char **argv)
{
	if (argc >= 3 && strcmp(argv[1], "cancel") == 0) {
		int err = amsg_cancel(argv[2]);

		if (err) {
			shell_error(sh, "cancel %s: err %d", argv[2], err);
		}
		return err;
	}
	if (argc >= 3) {
		char text[AMSG_TEXT_MAX * 2];
		char mid[AMSG_MID_MAX + 1];

		join_args(text, sizeof(text), argc - 2, argv + 2);
		int err = amsg_send(argv[1], text, mid);

		if (err) {
			shell_error(sh, "amsg <dst> <text <= 40 B> | amsg cancel <mid> (err %d)", err);
			return err;
		}
		shell_print(sh, "!MSG #%s to %s queued", mid, argv[1]);
	}
	shell_print(sh, "addressed messages (%d waiting for a receipt):", amsg_pending());
	amsg_list(amsg_row, (void *)sh);
	return 0;
}

static int cmd_sos(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	shell_error(sh, "no SOS profile on LLCC68 (SF12/BW125 not supported, PROTOCOL.md §2 "
			"v1.26) - !SOS heard on the normal profile is still shown");
	return -ENOTSUP;
}

static int cmd_pwr(const struct shell *sh, size_t argc, char **argv)
{
	if (argc >= 2) {
		char *end;
		long dbm = strtol(argv[1], &end, 10);
		int err = (*end == '\0' && dbm >= 0 && dbm <= LORA_PWR_MAX)
				  ? node_cfg_set_tx_power((int)dbm)
				  : -EINVAL;

		if (err) {
			shell_error(sh, "pwr 0..%d dBm (err %d)", LORA_PWR_MAX, err);
			return err;
		}
		lora_link_set_tx_power((int8_t)dbm);
	}
	shell_print(sh, "LoRa TX power %d dBm (persisted; 14 = KR920 legal profile)",
		    lora_link_tx_power());
	return 0;
}

static int cmd_tx(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);

	struct app_probe p = { 0 };
	long seq = strtol(argv[2], NULL, 10);

	strncpy(p.run, argv[1], sizeof(p.run) - 1);
	p.seq = seq > 0 ? (uint32_t)seq : 0;

	int err = (strlen(argv[1]) < sizeof(p.run)) ? app_probe_send(&p) : -EINVAL;

	if (err) {
		shell_error(sh, "not sent (err %d) - run [A-Za-z0-9]{1,8}, seq >= 1", err);
		return err;
	}
	shell_print(sh, "!TX %s #%u ts %s at %s,%s pwr %s queued", p.run, (unsigned int)p.seq,
		    p.ts, p.lat, p.lon, p.pwr);
	return 0;
}

static int cmd_evac(const struct shell *sh, size_t argc, char **argv)
{
	char t[8];

	if (argc >= 2) {
		cs_ranging_set_target(argv[1]);
	}
	if (cs_ranging_target(t, sizeof(t))) {
		shell_print(sh, "evac target %s (%s)", t,
			    cs_ranging_on_target() ? "linked" : "searching");
	} else {
		shell_print(sh, "evac off — touring");
	}
	return 0;
}

static int cmd_tag(const struct shell *sh, size_t argc, char **argv)
{
	if (argc >= 2) {
		enum cs_mode m = (strcmp(argv[1], "on") == 0 || strcmp(argv[1], "1") == 0)
					 ? CS_MODE_TAG
					 : CS_MODE_DUAL;

		(void)node_cfg_set_cs_mode(m);
		cs_ranging_set_mode(m);
	}
	shell_print(sh, "tag mode %s", cs_ranging_tag() ? "on" : "off");
	return 0;
}

static int cmd_csmode(const struct shell *sh, size_t argc, char **argv)
{
	if (argc >= 2) {
		int m = cs_mode_parse(argv[1]);
		int err = m < 0 ? -EINVAL : node_cfg_set_cs_mode(m);

		if (err) {
			shell_error(sh, "csmode off | anchor | dual | tag (err %d)", err);
			return err;
		}
		cs_ranging_set_mode((enum cs_mode)m);
	}
	shell_print(sh, "CS mode %s (persisted)%s", cs_mode_name(cs_ranging_mode()),
		    cs_ranging_anchor_calib_left_s() ? " - calibrating" : "");
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_pager,
	SHELL_CMD_ARG(send, NULL, "Send a message over LoRa", cmd_send, 2, 32),
	SHELL_COND_CMD_ARG(CONFIG_BASE64, sendb64, NULL,
			   "Send base64-encoded UTF-8 over LoRa "
			   "(the shell drops raw non-ASCII)", cmd_sendb64, 2, 0),
	SHELL_COND_CMD_ARG(CONFIG_BASE64, sysb64, NULL,
			   "Broadcast one base64-encoded L1 system line over LoRa "
			   "(unframed, no [SOF]/[EOF]; optional ttl 1-3)",
			   cmd_sysb64, 2, 1),
	SHELL_COND_CMD_ARG(CONFIG_APP_MESH_STUB, msend, NULL,
			   "Broadcast a message to the BLE mesh group", cmd_msend, 2, 32),
	SHELL_COND_CMD_ARG(CONFIG_BASE64, msendb64, NULL,
			   "Broadcast base64-encoded UTF-8 to the BLE mesh group",
			   cmd_msendb64, 2, 0),
	SHELL_CMD(status, NULL, "Node and link status", cmd_status),
	SHELL_CMD(nbr, NULL, "List heard neighbours", cmd_neighbors),
	SHELL_CMD(rssi, NULL, "Signal strength of the last received packet", cmd_rssi),
	SHELL_CMD(rf, NULL, "Compiled LoRa PHY parameters and airtimes", cmd_rf),
	SHELL_CMD(beacon, NULL, "Send a beacon now", cmd_beacon),
	SHELL_CMD_ARG(time, NULL, "Wall clock: time [<epoch_s> [G|N|P]] (default N; §5 v1.31)",
		      cmd_time, 1, 2),
	SHELL_CMD_ARG(hold, NULL, "Defer HB/CS beacons <ms> (v1.15 §8a stream yield)",
		      cmd_hold, 2, 0),
	SHELL_CMD(cs, NULL, "Channel Sounding status and distance", cmd_cs),
	SHELL_CMD_ARG(cscal, NULL,
		      "CS distance calibration: cscal <true_m> (after 2+ visits at that distance) | clear | show",
		      cmd_cscal, 1, 1),
	SHELL_CMD_ARG(relay, NULL, "LoRa relay role: relay on | relay off (persisted)", cmd_relay,
		      1, 1),
	SHELL_CMD_ARG(ttl, NULL, "ttl of originated frames: ttl 1..3 (persisted)", cmd_ttl, 1, 1),
	SHELL_CMD_ARG(pwr, NULL, "LoRa TX power: pwr [0..22 dBm] (persisted)", cmd_pwr, 1, 1),
	SHELL_CMD_ARG(ping, NULL, "Link check: ping <dst> [n] [cadence_s] | ping stop", cmd_ping, 2,
		      2),
	SHELL_CMD_ARG(grid, NULL, "Forward grid: grid <r 0..R-1 | -> <R 1-4> (persisted)", cmd_grid,
		      1, 2),
	SHELL_CMD_ARG(amsg, NULL, "Addressed message: amsg <dst> <text> | amsg cancel <mid>",
		      cmd_amsg, 1, 10),
	SHELL_CMD_ARG(em, NULL, "Not on this radio: no SOS profile on LLCC68", cmd_sos, 1, 4),
	SHELL_CMD_ARG(sos, NULL, "Not on this radio: no SOS profile on LLCC68", cmd_sos, 1, 10),
	SHELL_CMD_ARG(tx, NULL, "Field probe: tx <run> <seq> (!TX, one frame, ttl 3)", cmd_tx, 3, 0),
	SHELL_CMD_ARG(evac, NULL, "Guide to one node: evac <id> | evac off", cmd_evac, 1, 1),
	SHELL_CMD_ARG(tag, NULL, "Room positioning tag: tag on | tag off", cmd_tag, 1, 1),
	SHELL_CMD_ARG(csmode, NULL, "CS mode: csmode off | anchor | dual | tag (persisted)",
		      cmd_csmode, 1, 1),
	SHELL_CMD(channel, NULL, "(Explains why there is no channel setting)", cmd_channel),
	SHELL_CMD_ARG(radioreg, NULL, "Read a raw SX126x register (bring-up diag)", cmd_radioreg,
		      1, 1),
	SHELL_CMD(cfg, &sub_cfg, "Persistent node configuration", NULL),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(pager, &sub_pager, "ME25LS02 LoRa pager", NULL);
