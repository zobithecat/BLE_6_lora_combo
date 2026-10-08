/*
 * Bluetooth Mesh bench node — self-provisioning demo mesh.
 *
 * Forms a real mesh between bench boards with NO external provisioner:
 * every node provisions itself at boot with the same fixed test net/app key
 * and a unicast address derived from its pager node id ("P10" -> 0x0010).
 * A tiny vendor model then publishes a heartbeat ("MHB <id>") to the
 * all-bench group every MHB_PERIOD, and logs every heartbeat it hears —
 * visible proof on the console that mesh traffic flows (and, with three or
 * more nodes spread out, that relaying works).
 *
 * The keys below are fixed and public: bench use only. Production mesh gets
 * a real provisioner and per-network keys.
 *
 * Enabled by CONFIG_APP_MESH_STUB (see mesh-test.conf).
 */

#include "cs_ranging.h"
#include "dash.h"
#include "node_cfg.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/bluetooth/mesh.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(mesh_stub, CONFIG_APP_LOG_LEVEL);

#define CID_BENCH 0x05F1 /* Zephyr's test company id, as in upstream samples */
#define MHB_MODEL_ID 0x0001
#define MHB_GROUP_ADDR 0xC000
#define MHB_PERIOD K_SECONDS(15)

#define OP_MHB BT_MESH_MODEL_OP_3(0x0A, CID_BENCH)
#define OP_MSG BT_MESH_MODEL_OP_3(0x0B, CID_BENCH)
#define OP_ACK BT_MESH_MODEL_OP_3(0x0C, CID_BENCH)
#define OP_CSR BT_MESH_MODEL_OP_3(0x0D, CID_BENCH)

/* CS measurement uplink. The BLE mesh is the COLLECTION plane: any node that
 * holds fresh ranging data (today: the anchor; later: peer anchors and masks
 * measuring each other) publishes it periodically so the edge router hears
 * every measurement over one uniform path — including its own, via the group
 * loopback. Exactly 8 B of payload keeps it in a single unsegmented PDU, the
 * only transport class that rides the duty-cycled radio reliably (like MHB).
 *
 * payload: peer_addr u16 LE (0x0000 = unknown — BLE link identity is not yet
 * mapped to a mesh address), then ifft/phase_slope/rtt as u16 LE centimetres,
 * 0xFFFF = that estimator had no data.
 */
#define CSR_CM_NONE 0xFFFF

static uint16_t csr_cm(float m)
{
	if (isnan(m) || m < 0.0f) {
		return CSR_CM_NONE;
	}
	float cm = m * 100.0f;

	return (cm >= (float)CSR_CM_NONE) ? (CSR_CM_NONE - 1) : (uint16_t)cm;
}

/* Broadcast chat text, group-addressed like the heartbeat. The transport
 * gives group messages no acknowledgement, so OP_MSG carries a 16-bit
 * message id and every receiver unicasts OP_ACK(id) back to the sender —
 * app-level delivery receipts ("did any mask node hear me, and which").
 * 8 segments × 12 B − 3 B opcode − 4 B TransMIC = 89 B of payload; minus
 * the id that leaves 87 B of UTF-8 per message. The edge daemon splits
 * longer text (as it already does for LoRa).
 */
#define MSG_PAYLOAD_MAX 89
#define MSG_ID_BYTES 2
#define MSG_MAX_BYTES (MSG_PAYLOAD_MAX - MSG_ID_BYTES)

static const uint8_t net_key[16] = "me25-bench-netk";
static const uint8_t app_key[16] = "me25-bench-appk";
static const uint8_t dev_key[16] = "me25-bench-devk";

/* "P10" -> 0x0010. Anything unparseable lands on 0x00FE so it still joins. */
static uint16_t own_addr(void)
{
	const char *id = node_cfg_node_id();
	long v = strtol(id + 1, NULL, 16);

	return (v > 0 && v < 0x7FFF) ? (uint16_t)v : 0x00FE;
}

static int mhb_recv(const struct bt_mesh_model *model, struct bt_mesh_msg_ctx *ctx,
		    struct net_buf_simple *buf)
{
	ARG_UNUSED(model);

	char text[24] = "";
	size_t n = MIN(buf->len, sizeof(text) - 1);

	memcpy(text, buf->data, n);
	LOG_INF("<<< mesh MHB \"%s\" from 0x%04X (ttl %u, rssi %d)", text, ctx->addr,
		ctx->recv_ttl, ctx->recv_rssi);
	return 0;
}

/* Delivery receipts. Model op handlers run on the mesh RX path and must not
 * block, but an ACK send can hit the same TX starvation as everything else
 * and needs retries — so receipts are queued here and the heartbeat thread
 * drains the queue (it may sleep freely).
 */
struct msg_ack {
	uint16_t id;
	uint16_t dst;
	uint8_t tries;
};
K_MSGQ_DEFINE(ack_q, sizeof(struct msg_ack), 8, 4);

static K_SEM_DEFINE(mhb_kick_sem, 0, 1);

/* The one chat message in flight. A group send gets no transport retry,
 * and every node on this bench listens to the mesh in short windows (the
 * anchor: 8 s in every 18, measured 2026-10-07), so a single send lands
 * less than half the time. The heartbeat thread resends it in each of its
 * windows until an OP_ACK for that id arrives or the tries run out.
 */
#define CHAT_TRIES 4

static struct {
	uint16_t id;
	char text[MSG_MAX_BYTES + 1];
	size_t len;
	uint8_t tries;
	bool acked;
} chat;
static K_MUTEX_DEFINE(chat_lock);

/* (sender, id) pairs already delivered, so a peer's resend is receipted
 * again (its first receipt is what got lost) but not shown twice.
 */
static struct {
	uint16_t addr;
	uint16_t id;
} seen[8];
static uint8_t seen_next;

static bool seen_before(uint16_t addr, uint16_t id)
{
	for (size_t i = 0; i < ARRAY_SIZE(seen); i++) {
		if (seen[i].addr == addr && seen[i].id == id) {
			return true;
		}
	}
	seen[seen_next].addr = addr;
	seen[seen_next].id = id;
	seen_next = (seen_next + 1) % ARRAY_SIZE(seen);
	return false;
}

static int msg_recv(const struct bt_mesh_model *model, struct bt_mesh_msg_ctx *ctx,
		    struct net_buf_simple *buf)
{
	ARG_UNUSED(model);

	if (buf->len < MSG_ID_BYTES) {
		return 0;
	}

	uint16_t id = net_buf_simple_pull_le16(buf);

	char text[MSG_MAX_BYTES + 1];
	size_t n = MIN(buf->len, sizeof(text) - 1);

	memcpy(text, buf->data, n);
	text[n] = '\0';
	if (ctx->addr != own_addr() && seen_before(ctx->addr, id)) {
		/* Not the "<<< mesh MSG ... (ttl" shape on purpose: the daemon
		 * must not show it as a new message.
		 */
		LOG_INF("<<< mesh MSG #%u from 0x%04X again - our receipt was lost, re-acking",
			id, ctx->addr);
	} else {
		LOG_INF("<<< mesh MSG #%u from 0x%04X (ttl %u, rssi %d): %s", id, ctx->addr,
			ctx->recv_ttl, ctx->recv_rssi, text);
		if (ctx->addr != own_addr()) {
			dash_on_mesh_msg(ctx->addr, text);
		}
	}

	if (ctx->addr != own_addr()) { /* no receipts for our own loopback */
		struct msg_ack ack = { .id = id, .dst = ctx->addr, .tries = 0 };

		/* Deliberately NO kick here: a message usually arrives while a
		 * CS link is up — our TX is starved and the anchor is deaf. The
		 * receipt waits for the natural post-disconnect kick, the same
		 * window that gets the heartbeat through at 100%.
		 */
		if (k_msgq_put(&ack_q, &ack, K_NO_WAIT) != 0) {
			LOG_WRN("ack queue full, receipt for #%u dropped", id);
		}
	}
	return 0;
}

static int ack_recv(const struct bt_mesh_model *model, struct bt_mesh_msg_ctx *ctx,
		    struct net_buf_simple *buf)
{
	ARG_UNUSED(model);

	if (buf->len < MSG_ID_BYTES) {
		return 0;
	}

	uint16_t id = net_buf_simple_pull_le16(buf);

	LOG_INF("<<< mesh ACK #%u from 0x%04X (rssi %d)", id, ctx->addr, ctx->recv_rssi);
	if (id == chat.id) {
		chat.acked = true; /* one receipt is enough: stop resending */
	}
	dash_on_mesh_ack(ctx->addr, id);
	return 0;
}

static int csr_recv(const struct bt_mesh_model *model, struct bt_mesh_msg_ctx *ctx,
		    struct net_buf_simple *buf)
{
	ARG_UNUSED(model);

	if (buf->len < 8) {
		return 0;
	}

	uint16_t peer = net_buf_simple_pull_le16(buf);
	uint16_t ifft = net_buf_simple_pull_le16(buf);
	uint16_t ps = net_buf_simple_pull_le16(buf);
	uint16_t rtt = net_buf_simple_pull_le16(buf);

	LOG_INF("<<< mesh CSR from 0x%04X (ttl %u, rssi %d): peer 0x%04X "
		"ifft %d ps %d rtt %d",
		ctx->addr, ctx->recv_ttl, ctx->recv_rssi, peer,
		ifft == CSR_CM_NONE ? -1 : (int)ifft,
		ps == CSR_CM_NONE ? -1 : (int)ps,
		rtt == CSR_CM_NONE ? -1 : (int)rtt);
	return 0;
}

static const struct bt_mesh_model_op mhb_ops[] = {
	{ OP_MHB, BT_MESH_LEN_MIN(1), mhb_recv },
	{ OP_MSG, BT_MESH_LEN_MIN(MSG_ID_BYTES + 1), msg_recv },
	{ OP_ACK, BT_MESH_LEN_MIN(MSG_ID_BYTES), ack_recv },
	{ OP_CSR, BT_MESH_LEN_EXACT(8), csr_recv },
	BT_MESH_MODEL_OP_END,
};

static struct bt_mesh_cfg_cli cfg_cli;
static struct bt_mesh_health_srv health_srv;

BT_MESH_HEALTH_PUB_DEFINE(health_pub, 0);

static struct bt_mesh_model root_models[] = {
	BT_MESH_MODEL_CFG_SRV,
	BT_MESH_MODEL_CFG_CLI(&cfg_cli),
	BT_MESH_MODEL_HEALTH_SRV(&health_srv, &health_pub),
};

static struct bt_mesh_model vnd_models[] = {
	BT_MESH_MODEL_VND(CID_BENCH, MHB_MODEL_ID, mhb_ops, NULL, NULL),
};

static const struct bt_mesh_elem elements[] = {
	BT_MESH_ELEM(0, root_models, vnd_models),
};

static const struct bt_mesh_comp comp = {
	.cid = CID_BENCH,
	.elem = elements,
	.elem_count = ARRAY_SIZE(elements),
};

static const uint8_t dev_uuid[16] = { 0xe2, 0x55 };

static const struct bt_mesh_prov prov = {
	.uuid = dev_uuid,
};

/* Bind the app key and group subscription onto ourselves with the config
 * client. Every status is checked: a half-configured mesh node "works" just
 * well enough to waste a day.
 */
static int self_configure(uint16_t addr)
{
	uint8_t status;
	int err;

	err = bt_mesh_cfg_cli_app_key_add(0, addr, 0, 0, app_key, &status);
	if (err || status) {
		LOG_ERR("app key add failed (err %d status %u)", err, status);
		return err ? err : -EIO;
	}

	err = bt_mesh_cfg_cli_mod_app_bind_vnd(0, addr, addr, 0, MHB_MODEL_ID, CID_BENCH,
					       &status);
	if (err || status) {
		LOG_ERR("model app bind failed (err %d status %u)", err, status);
		return err ? err : -EIO;
	}

	err = bt_mesh_cfg_cli_mod_sub_add_vnd(0, addr, addr, MHB_GROUP_ADDR, MHB_MODEL_ID,
					      CID_BENCH, &status);
	if (err || status) {
		LOG_ERR("group subscribe failed (err %d status %u)", err, status);
		return err ? err : -EIO;
	}

	return 0;
}

/* Wipe ONLY the persisted mesh state (keys, addr, SEQ, RPL) and reboot into
 * a fresh self-provision. node_cfg settings (node-id etc.) survive. This is
 * the escape hatch for replay-list surgery now that RPL persists: a node
 * whose stored RPL outlives a peer's sequence reset would otherwise discard
 * that peer forever.
 */
void mesh_stub_factory_reset(void)
{
	LOG_WRN("mesh factory reset — wiping persisted mesh state and rebooting");
	bt_mesh_reset();
	k_sleep(K_MSEC(500)); /* let the settings deletes hit storage */
	sys_reboot(SYS_REBOOT_COLD);
}

/* Ask for an immediate heartbeat. Called by the CS layer the moment a link
 * drops: with this SDC the reflector's mesh advertising only gets through
 * while neither the connectable adv nor the CS link is active, and that
 * window is exactly when the sweep-mode anchor is listening. Publishing on
 * the kick instead of a free-running 15 s timer makes the two windows meet
 * instead of relying on luck.
 */
void mesh_stub_kick(void)
{
	k_sem_give(&mhb_kick_sem);
}

static void mesh_adv_recover(int streak);

static int msg_send_once(uint16_t id, const char *text, size_t len)
{
	BT_MESH_MODEL_BUF_DEFINE(msg, OP_MSG, MSG_PAYLOAD_MAX);
	bt_mesh_model_msg_init(&msg, OP_MSG);
	net_buf_simple_add_le16(&msg, id);
	net_buf_simple_add_mem(&msg, text, len);

	struct bt_mesh_msg_ctx ctx = {
		.net_idx = 0,
		.app_idx = 0,
		.addr = MHB_GROUP_ADDR,
		.send_ttl = BT_MESH_TTL_DEFAULT,
	};

	return bt_mesh_model_send(&vnd_models[0], &ctx, &msg, NULL, NULL);
}

static int ack_send_once(const struct msg_ack *ack)
{
	BT_MESH_MODEL_BUF_DEFINE(msg, OP_ACK, MSG_ID_BYTES);
	bt_mesh_model_msg_init(&msg, OP_ACK);
	net_buf_simple_add_le16(&msg, ack->id);

	struct bt_mesh_msg_ctx ctx = {
		.net_idx = 0,
		.app_idx = 0,
		.addr = ack->dst,
		.send_ttl = BT_MESH_TTL_DEFAULT,
	};

	return bt_mesh_model_send(&vnd_models[0], &ctx, &msg, NULL, NULL);
}

/* Chat broadcast to the bench group. Called from the shell (`pager msend` /
 * `pager msendb64`); returns the last bt_mesh_model_send error so the caller
 * can report -EMSGSIZE / -ENOBUFS distinctly.
 *
 * The reflector's advertiser oscillates between starved and recovered (see
 * the watchdog below), and the heartbeat gets retried every period while a
 * chat message used to get exactly one roll of the dice. So: retry through
 * the starvation, and if two tries hit -ENOBUFS, run the same recovery the
 * watchdog uses before the remaining tries. Blocks the caller a few seconds
 * at worst — fine for a shell/daemon command.
 */
int mesh_stub_send_text(const char *text)
{
	size_t len = strlen(text);

	if (len == 0) {
		return -EINVAL;
	}
	if (len > MSG_MAX_BYTES) {
		return -EMSGSIZE;
	}
	if (!bt_mesh_is_provisioned()) {
		return -ENOTCONN;
	}

	static uint16_t msg_id_counter;
	uint16_t id = ++msg_id_counter;
	int err = 0;

	/* Arm the resend slot first; a new message replaces whatever was
	 * still in flight (the dashboard shows the receipts, so the sender
	 * knows what did not get through).
	 */
	k_mutex_lock(&chat_lock, K_FOREVER);
	chat.id = id;
	memcpy(chat.text, text, len);
	chat.len = len;
	chat.tries = 0;
	chat.acked = false;
	k_mutex_unlock(&chat_lock);

	/* Retry through starvation, but do NOT run adv recovery from here: the
	 * heartbeat watchdog is the single recovery agent. Two threads racing
	 * bt_mesh_suspend/resume left the advertiser half-enabled on hardware
	 * (2026-08-11, "Mesh advertiser not enabled" storm). Five tries over
	 * ~15 s spans one watchdog period, so a recovery it performs is
	 * inherited by the later tries.
	 */
	for (int attempt = 0; attempt < 5; attempt++) {
		err = msg_send_once(id, text, len);
		if (err != -ENOBUFS && err != -ENOMEM) {
			break; /* sent, or an error retrying will not fix */
		}
		LOG_WRN("mesh MSG send starved (attempt %d), retrying", attempt + 1);
		k_sleep(K_SECONDS(3));
	}

	if (err) {
		LOG_WRN("mesh MSG send failed (err %d)", err);
	} else {
		LOG_INF(">>> mesh MSG #%u -> 0x%04X (%u bytes)", id, MHB_GROUP_ADDR,
			(unsigned int)len);
		k_mutex_lock(&chat_lock, K_FOREVER);
		if (chat.id == id) {
			chat.tries = 1;
		}
		k_mutex_unlock(&chat_lock);
	}
	return err;
}

/* Queued variant for the phone dashboard: its thread must not sit through
 * the starvation retries above. Two slots - a chat, not a stream.
 */
struct mesh_tx_item {
	char text[MSG_MAX_BYTES + 1];
};

K_MSGQ_DEFINE(mesh_tx_q, sizeof(struct mesh_tx_item), 2, 4);

int mesh_stub_send_text_async(const char *text)
{
	size_t len = strlen(text);

	if (len == 0) {
		return -EINVAL;
	}
	if (len > MSG_MAX_BYTES) {
		return -EMSGSIZE;
	}
	if (!bt_mesh_is_provisioned()) {
		return -ENOTCONN;
	}

	struct mesh_tx_item item;

	memcpy(item.text, text, len + 1);
	return k_msgq_put(&mesh_tx_q, &item, K_NO_WAIT) == 0 ? 0 : -ENOMSG;
}

static void mesh_tx_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	static struct mesh_tx_item item;

	while (true) {
		k_msgq_get(&mesh_tx_q, &item, K_FOREVER);
		(void)mesh_stub_send_text(item.text);
	}
}

/* Segmented sends run AES-CCM on the caller's thread: size it like the shell. */
K_THREAD_DEFINE(mesh_tx_tid, 5120, mesh_tx_thread, NULL, NULL, NULL, 10, 0, 0);

/* Resend the chat message in flight, once per heartbeat window, until a
 * receipt arrives or CHAT_TRIES sends have gone out.
 */
static void chat_resend(void)
{
	k_mutex_lock(&chat_lock, K_FOREVER);
	if (chat.len == 0) {
		goto out;
	}
	if (chat.acked) {
		chat.len = 0;
		goto out;
	}
	if (chat.tries >= CHAT_TRIES) {
		LOG_WRN("mesh MSG #%u: no receipt after %u sends, giving up", chat.id,
			CHAT_TRIES);
		dash_on_mesh_fail(chat.id);
		chat.len = 0;
		goto out;
	}

	int err = msg_send_once(chat.id, chat.text, chat.len);

	if (err == 0) {
		chat.tries++;
		LOG_INF(">>> mesh MSG #%u resent (%u/%u)", chat.id, chat.tries, CHAT_TRIES);
	} else if (err != -ENOBUFS && err != -ENOMEM) {
		LOG_WRN("mesh MSG #%u resend failed (err %d)", chat.id, err);
		chat.len = 0;
	} /* starved: try again next window */
out:
	k_mutex_unlock(&chat_lock);
}

/* TX-starvation watchdog. The SDC can eat an advertising-completion event
 * (same disease as the connectable-adv zombie in cs_reflector.c); the mesh
 * adv_ext sender then waits forever, the buffer pool never drains, and every
 * send — heartbeat, beacon, chat — dies with -ENOBUFS until reboot. Measured
 * 2026-08-10: 0/8 heartbeats through a 30-second EMPTY air gap (SYS CSRATE
 * 5 30), so this is not an airtime problem and does not heal itself.
 * Escalation: MHB_FAIL_RECOVER consecutive failures -> suspend/resume the
 * mesh (stops and restarts its adv instances); still failing at
 * MHB_FAIL_REBOOT -> reboot, which is proven to restore everything.
 */
#define MHB_FAIL_RECOVER 3
#define MHB_FAIL_REBOOT 9

static void mesh_adv_recover(int streak)
{
	LOG_WRN("mesh TX starved (%d consecutive fails) — cycling mesh adv", streak);

	int err = bt_mesh_suspend();

	if (err && err != -EALREADY) {
		LOG_WRN("mesh suspend failed (err %d)", err);
	}
	k_sleep(K_MSEC(200));
	err = bt_mesh_resume();
	if (err && err != -EALREADY) {
		LOG_WRN("mesh resume failed (err %d)", err);
	}
}

static void mhb_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	int fail_streak = 0;

	while (true) {
		(void)k_sem_take(&mhb_kick_sem, MHB_PERIOD);

		if (!bt_mesh_is_provisioned()) {
			continue;
		}

		/* Delivery receipts first — the sender's dashboard is waiting on
		 * these, and this thread wakes inside the post-disconnect kick
		 * window where both our TX and the anchor's scanner are live.
		 * A receipt that still cannot go out is requeued for the next
		 * window instead of being dropped.
		 */
		struct msg_ack ack;

		while (k_msgq_get(&ack_q, &ack, K_NO_WAIT) == 0) {
			int aerr = ack_send_once(&ack);

			if (aerr == -ENOBUFS || aerr == -ENOMEM) {
				if (++ack.tries < 5) {
					(void)k_msgq_put(&ack_q, &ack, K_NO_WAIT);
					break; /* starved — wait for the next window */
				}
				LOG_WRN("mesh ACK #%u -> 0x%04X gave up (5 windows)",
					ack.id, ack.dst);
			} else if (aerr) {
				LOG_WRN("mesh ACK #%u -> 0x%04X failed (err %d)",
					ack.id, ack.dst, aerr);
			} else {
				LOG_INF(">>> mesh ACK #%u -> 0x%04X", ack.id, ack.dst);
			}
		}

		chat_resend();

		const char *id = node_cfg_node_id();

		BT_MESH_MODEL_BUF_DEFINE(msg, OP_MHB, 24);
		bt_mesh_model_msg_init(&msg, OP_MHB);
		net_buf_simple_add_mem(&msg, id, strlen(id));

		struct bt_mesh_msg_ctx ctx = {
			.net_idx = 0,
			.app_idx = 0,
			.addr = MHB_GROUP_ADDR,
			.send_ttl = BT_MESH_TTL_DEFAULT,
		};

		int err = bt_mesh_model_send(&vnd_models[0], &ctx, &msg, NULL, NULL);

		if (err) {
			LOG_WRN("mesh MHB send failed (err %d)", err);
			fail_streak++;
			if (fail_streak >= MHB_FAIL_REBOOT) {
				LOG_ERR("mesh TX dead despite recovery — rebooting");
				k_sleep(K_MSEC(100)); /* let the log drain */
				sys_reboot(SYS_REBOOT_COLD);
			}
			if (fail_streak % MHB_FAIL_RECOVER == 0) {
				mesh_adv_recover(fail_streak);
				/* retry into the same radio window, not 15 s later */
				k_sem_give(&mhb_kick_sem);
			}
		} else {
			fail_streak = 0;
			LOG_INF(">>> mesh MHB \"%s\" -> 0x%04X", id, MHB_GROUP_ADDR);
		}

		/* CS measurement uplink, piggybacked on the same cadence and
		 * window. cs_ranging_distance() only returns data on a node
		 * that measures (an initiator with a recent session), so
		 * reflector builds stay silent with no role check here.
		 */
		struct cs_sweep_result r;

		if (!err && cs_ranging_last_result(&r)) {
			/* The peer field is finally real: the last finished
			 * visit names its reflector ("P12" -> 0x0012, the same
			 * derivation as own_addr). 0x0000 stays the wire value
			 * for a reflector that does not advertise its id.
			 */
			long pv = (r.peer[0] != '?') ? strtol(r.peer + 1, NULL, 16) : 0;
			uint16_t peer = (pv > 0 && pv < 0x7FFF) ? (uint16_t)pv : 0x0000;
			struct cs_distance d = r.d;

			BT_MESH_MODEL_BUF_DEFINE(csr, OP_CSR, 8);
			bt_mesh_model_msg_init(&csr, OP_CSR);
			net_buf_simple_add_le16(&csr, peer);
			net_buf_simple_add_le16(&csr, csr_cm(d.ifft));
			net_buf_simple_add_le16(&csr, csr_cm(d.phase_slope));
			net_buf_simple_add_le16(&csr, csr_cm(d.rtt));

			struct bt_mesh_msg_ctx cctx = {
				.net_idx = 0,
				.app_idx = 0,
				.addr = MHB_GROUP_ADDR,
				.send_ttl = BT_MESH_TTL_DEFAULT,
			};

			int cerr = bt_mesh_model_send(&vnd_models[0], &cctx, &csr,
						      NULL, NULL);

			if (cerr) {
				LOG_WRN("mesh CSR send failed (err %d)", cerr);
			} else {
				LOG_INF(">>> mesh CSR -> 0x%04X", MHB_GROUP_ADDR);
			}
		}
	}
}

K_THREAD_DEFINE(mhb_tid, 2048, mhb_thread, NULL, NULL, NULL, 8, 0, 0);

int mesh_stub_start(void)
{
	uint16_t addr = own_addr();
	int err = bt_mesh_init(&prov, &comp);

	if (err) {
		LOG_ERR("mesh init failed (err %d)", err);
		return err;
	}

	if (IS_ENABLED(CONFIG_SETTINGS)) {
		settings_load();
	}

	err = bt_mesh_provision(net_key, 0, 0, 0, addr, dev_key);
	if (err == -EALREADY && elements[0].rt->addr != addr) {
		/* Provisioning restored from settings, but under a different
		 * unicast address than the node id demands — happens when the
		 * first boot after an NVS wipe provisions under the default id
		 * before `pager cfg node-id` runs. Two nodes sharing an address
		 * silently poison the whole network, so reset and start over.
		 */
		LOG_WRN("stored mesh addr 0x%04X != 0x%04X — re-provisioning",
			elements[0].rt->addr, addr);
		bt_mesh_reset();
		err = bt_mesh_provision(net_key, 0, 0, 0, addr, dev_key);
	}
	if (err && err != -EALREADY) {
		LOG_ERR("self-provision failed (err %d)", err);
		return err;
	}
	if (err == -EALREADY) {
		LOG_INF("mesh provisioning restored from settings");
	}

	/* Run the app-key bind and subscription EVERY boot, restored or not.
	 * The config messages are idempotent (re-adding the identical key or
	 * bind returns success), and a settings restore that came back without
	 * them leaves a node that advertises but silently cannot publish —
	 * observed on hardware 2026-08-07 after a power-drop reboot.
	 */
	err = self_configure(addr);
	if (err) {
		return err;
	}

	LOG_INF("mesh node 0x%04X up, group 0x%04X, MHB every %d s", addr, MHB_GROUP_ADDR,
		(int)(k_ticks_to_ms_floor64(MHB_PERIOD.ticks) / 1000));
	return 0;
}
