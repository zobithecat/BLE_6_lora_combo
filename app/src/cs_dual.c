/*
 * Dual Channel Sounding role: one node, both halves, taking turns.
 *
 * Every pair of nodes needs one initiator and one reflector. With the role
 * fixed at build time only the anchor could measure anything, so a fleet
 * could learn "how far is each mask from the anchor" but never "how far are
 * the masks from each other" — and the second is the one that gives a
 * relative map without surveyed anchors.
 *
 * cs_initiator.c and cs_reflector.c are compiled in unchanged in substance;
 * each keeps its own worker thread and its own connection callbacks (guarded
 * by link role, since both now see every connection). This file owns the
 * public cs_ranging_* API and hands out turns:
 *
 *   REFLECT   advertise "CSR-<id>" for a random window; serve at most one visit
 *   INITIATE  scan a few seconds; measure at most one peer
 *
 * The windows are random so two dual nodes that booted together drift apart
 * instead of both scanning into each other's silence forever. One link at a
 * time (BT_MAX_CONN=1), so a turn is also a mutual exclusion between the
 * advertiser and the scanner.
 */

#include "cs_dual.h"
#include "cs_ranging.h"
#include "node_cfg.h"

#include <string.h>

#include <stdio.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/random/random.h>

LOG_MODULE_REGISTER(cs_dual, CONFIG_APP_LOG_LEVEL);

static K_SEM_DEFINE(turn_sem_initiate, 0, 1);
static K_SEM_DEFINE(turn_sem_reflect, 0, 1);
static K_SEM_DEFINE(turn_done_sem, 0, 1);

static atomic_t turn_now = ATOMIC_INIT(-1);

/* CONFIG_APP_CS_ANCHOR: until this uptime the anchor also initiates (tours
 * the other anchors); after it, reflect only. 0 = not calibrating.
 */
static atomic_t calib_until_s;

static atomic_t cs_mode = ATOMIC_INIT(IS_ENABLED(CONFIG_APP_CS_TAG_MODE) ? CS_MODE_TAG
				      : IS_ENABLED(CONFIG_APP_CS_ANCHOR) ? CS_MODE_ANCHOR
									 : CS_MODE_DUAL);

bool cs_dual_my_turn(enum cs_dual_role role)
{
	return atomic_get(&turn_now) == (atomic_val_t)role;
}

void cs_dual_wait_turn(enum cs_dual_role role)
{
	k_sem_take(role == CS_DUAL_INITIATE ? &turn_sem_initiate : &turn_sem_reflect,
		   K_FOREVER);
}

void cs_dual_turn_done(enum cs_dual_role role)
{
	ARG_UNUSED(role);
	atomic_set(&turn_now, -1);
	k_sem_give(&turn_done_sem);
}

uint32_t cs_dual_reflect_window_ms(void)
{
	/* Longer than an initiate turn's scan, so a scanning neighbour always
	 * finds us mid-window; random so neighbours do not stay in lockstep.
	 */
	return CS_DUAL_REFLECT_MIN_MS +
	       sys_rand32_get() % (CS_DUAL_REFLECT_MAX_MS - CS_DUAL_REFLECT_MIN_MS);
}

static void scheduler_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	enum cs_dual_role role = CS_DUAL_REFLECT;

	while (true) {
		/* CS mode "off": hand out no turns - nothing advertises, nothing
		 * scans for reflectors. The mesh and the phone keep the radio.
		 */
		if (atomic_get(&cs_mode) == CS_MODE_OFF) {
			atomic_set(&turn_now, -1);
			k_sleep(K_SECONDS(1));
			continue;
		}

		atomic_set(&turn_now, role);
		LOG_INF("turn: %s", role == CS_DUAL_INITIATE ? "initiate" : "reflect");
		k_sem_give(role == CS_DUAL_INITIATE ? &turn_sem_initiate : &turn_sem_reflect);

		/* Bounded, so a worker that wedges cannot stop the rotation;
		 * the longest honest turn is a reflect window plus one visit.
		 */
		while (k_sem_take(&turn_done_sem, K_SECONDS(90)) != 0) {
			if (csi_on_target()) {
				continue; /* evac mode holds its link on purpose */
			}
			LOG_WRN("turn %d did not finish in 90 s — moving on", role);
			atomic_set(&turn_now, -1);
			break;
		}

		/* Evac mode fixes the roles. First bench run (2026-09-21): in a
		 * touring fleet a reflector is on the air for a second or two
		 * before some initiator takes it, so a mask scanning 5 s in every
		 * 20 never once caught its target, and spent its reflect turns
		 * being measured by everybody else. So:
		 *   the target        only reflects  — always findable
		 *   a mask            only initiates — always looking
		 *   everybody else    only reflects  — never competes for the target
		 */
		char target[8];

		if (csi_target(target, sizeof(target))) {
			bool i_am_target = strcmp(target, node_cfg_node_id()) == 0;

			role = (!i_am_target && IS_ENABLED(CONFIG_APP_MASK_UI)) ? CS_DUAL_INITIATE
										 : CS_DUAL_REFLECT;
		} else if (csi_tag()) {
			role = CS_DUAL_INITIATE; /* a tag only measures */
		} else if (atomic_get(&cs_mode) == CS_MODE_ANCHOR) {
			/* A room anchor serves the tag: reflect only - unless a
			 * calibration window is open, then take turns like any
			 * dual node so the anchors measure each other.
			 */
			bool calib = cs_ranging_anchor_calib_left_s() > 0;

			if (!calib && atomic_get(&calib_until_s) != 0) {
				atomic_set(&calib_until_s, 0);
				csi_set_tour(false);
				LOG_INF("anchor calibration window closed");
			}
			role = (calib && role == CS_DUAL_REFLECT) ? CS_DUAL_INITIATE : CS_DUAL_REFLECT;
		} else {
			role = (role == CS_DUAL_INITIATE) ? CS_DUAL_REFLECT : CS_DUAL_INITIATE;
		}
		k_sleep(K_MSEC(500)); /* let the controller finish tearing down */
	}
}

K_THREAD_STACK_DEFINE(dual_stack, 1536);
static struct k_thread dual_thread;

/* ── Public API: the initiator half has all the numbers ─────────────────── */

int cs_ranging_start(void)
{
	int err = bt_enable(NULL);

	if (err) {
		LOG_ERR("Bluetooth init failed (err %d)", err);
		return err;
	}

	err = csi_start();
	if (err == 0) {
		err = csr_start();
	}
	if (err) {
		return err;
	}

	k_thread_create(&dual_thread, dual_stack, K_THREAD_STACK_SIZEOF(dual_stack),
			scheduler_thread, NULL, NULL, NULL, 6, 0, K_NO_WAIT);
	k_thread_name_set(&dual_thread, "cs_dual");
	return 0;
}

bool cs_ranging_connected(void)
{
	return csi_connected() || csr_connected();
}

bool cs_ranging_distance(struct cs_distance *out)
{
	return csi_distance(out);
}

bool cs_ranging_best_distance(float *out_m)
{
	return csi_best_distance(out_m);
}

bool cs_ranging_take_result(struct cs_sweep_result *out)
{
	return csi_take_result(out);
}

bool cs_ranging_last_result(struct cs_sweep_result *out)
{
	return csi_last_result(out);
}

int cs_ranging_calibrate(float true_m, char *peer_out, size_t peer_sz, int *samples_out,
			 int *offset_cm_out)
{
	return csi_calibrate(true_m, peer_out, peer_sz, samples_out, offset_cm_out);
}

int cs_ranging_cal_cm(void)
{
	return csi_cal_cm();
}

void cs_ranging_set_sweep(unsigned int connected_s, unsigned int gap_s)
{
	csi_set_sweep(connected_s, gap_s);
}

void cs_ranging_set_target(const char *id)
{
	csi_set_target(id);
}

bool cs_ranging_target(char *out, size_t out_sz)
{
	return csi_target(out, out_sz);
}

bool cs_ranging_on_target(void)
{
	return csi_on_target();
}

void cs_ranging_set_mode(enum cs_mode m)
{
	if ((unsigned int)m > CS_MODE_TAG) {
		return;
	}
	atomic_set(&cs_mode, m);
	csi_set_tag(m == CS_MODE_TAG);
	if (m != CS_MODE_ANCHOR && atomic_get(&calib_until_s) != 0) {
		atomic_set(&calib_until_s, 0);
		csi_set_tour(false);
	}
	LOG_INF("CS mode %s", cs_mode_name(m));
}

enum cs_mode cs_ranging_mode(void)
{
	return (enum cs_mode)atomic_get(&cs_mode);
}

void cs_ranging_set_tag(bool on)
{
	cs_ranging_set_mode(on ? CS_MODE_TAG : CS_MODE_DUAL);
}

void cs_ranging_anchor_calibrate(uint32_t seconds)
{
	if (atomic_get(&cs_mode) != CS_MODE_ANCHOR) {
		return;
	}
	seconds = MIN(seconds, 1800u);
	atomic_set(&calib_until_s, seconds ? (atomic_val_t)(k_uptime_get() / 1000 + seconds) : 0);
	csi_set_tour(seconds > 0);
	if (seconds) {
		LOG_INF("anchor calibration: touring the other anchors for %u s", seconds);
	} else {
		LOG_INF("anchor calibration off");
	}
}

uint32_t cs_ranging_anchor_calib_left_s(void)
{
	int64_t until = atomic_get(&calib_until_s);
	int64_t now = k_uptime_get() / 1000;

	return until > now ? (uint32_t)(until - now) : 0;
}

bool cs_ranging_tag(void)
{
	return csi_tag();
}

void cs_ranging_status(char *out, size_t out_sz)
{
	char half[72];

	if (cs_dual_my_turn(CS_DUAL_INITIATE)) {
		csi_status(half, sizeof(half));
	} else {
		csr_status(half, sizeof(half));
	}
	snprintf(out, out_sz, "dual/%s", half);
}
