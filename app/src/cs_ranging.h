#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * Bluetooth Channel Sounding — short-range precise ranging against one peer.
 *
 * The role is fixed at build time (CONFIG_APP_CS_ROLE_*), because the
 * SoftDevice Controller's initiator-only / reflector-only options are what
 * keep the build small enough to share the SoC with the LoRa stack. Flash one
 * module as initiator, its partner as reflector.
 *
 * Only the initiator computes distances; a reflector build answers sounding
 * steps and reports nothing. Both roles present the same API so the shell and
 * the beacon path do not have to care which image they are running on.
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Distances in metres, from the three estimators the CS distance engine runs.
 * Any of them may be NAN when that method had no usable data this round:
 *   ifft         inverse-FFT over the phase measurements. Usually the best.
 *   phase_slope  linear fit of phase against frequency. Cheap, more fragile.
 *   rtt          round-trip time. Coarse, but it does not care about
 *                multipath the way the phase methods do.
 */
struct cs_distance {
	float ifft;
	float phase_slope;
	float rtt;
};

/* One finished sweep visit: the median when the anchor let the link go, and
 * the node id of the reflector it was measuring ("P12"; "?" for a reflector
 * whose firmware predates "CSR-<id>" advertising).
 */
struct cs_sweep_result {
	struct cs_distance d;   /* calibrated: ifft/phase_slope minus the stored offset */
	struct cs_distance raw; /* as the engine produced them */
	float ifft_min;         /* the visit's lowest ifft (calibrated): multipath only
				 * ever reads long, so the edge router wants the floor
				 * of the window too, not just its median (2026-11-05) */
	char peer[8];
};

/* Distance calibration. Two nodes are placed at a known distance (1 m), a
 * few visits are measured, and the node that measures stores
 *   offset_cm = median(raw ifft of the recent visits to that peer) − true
 * and subtracts it from every ifft / phase-slope estimate it reports from
 * then on (rtt is left alone — different physics, different bias). Uses the
 * visits of the last 120 s to the most recently measured peer; needs at
 * least two. Persisted via node_cfg. true_m < 0 clears the offset.
 *   0        stored; *peer_out / *samples_out / *offset_cm_out filled
 *   -ENODATA no finished visit yet      -EAGAIN   only one visit so far
 *   -EINVAL  true_m outside 0.1..100 m  -ENOTSUP  this build cannot measure
 */
int cs_ranging_calibrate(float true_m, char *peer_out, size_t peer_sz, int *samples_out,
			 int *offset_cm_out);

/* The stored offset in centimetres (0 = none). */
int cs_ranging_cal_cm(void);

/* Hands out each finished visit exactly once — the uplinks report per visit,
 * not per timer tick. False when nothing new, and always on non-initiator
 * builds.
 */
bool cs_ranging_take_result(struct cs_sweep_result *out);

/* The most recent finished visit, without consuming it. */
bool cs_ranging_last_result(struct cs_sweep_result *out);

/* Evac mode. With a target set ("P11"), an initiator-capable node stops
 * touring: it scans for that one reflector only, keeps the link once it has
 * it, and measures several times a second instead of once — the mask UI needs
 * a distance it can take a trend from, and the 30-60 s per-pair cadence of the
 * tour cannot give one. NULL or "" returns to touring. No-op on builds that
 * cannot initiate.
 */
void cs_ranging_set_target(const char *id);

/* True while a target is set; copies its id out. */
bool cs_ranging_target(char *out, size_t out_sz);

/* True while the live link is to the target (so cs_ranging_distance() is the
 * distance to it, not to whoever the tour happened to be visiting).
 */
bool cs_ranging_on_target(void);

/* Tag mode (room positioning). The node only measures: it tours the fixed
 * anchors one short visit at a time, picking the anchor it measured longest
 * ago, and after each round sends one "!CSA\t<me>\t<anchor>:<m>..." line over
 * LoRa so the edge router can solve its position. Visits are ~3 s instead of
 * 10 s; four anchors are refreshed every ~15 s. Evac mode takes precedence.
 */
void cs_ranging_set_tag(bool on);
bool cs_ranging_tag(void);

/* What a dual node does with Channel Sounding, chosen at run time and
 * persisted (node_cfg "csmode"; BLE_LINK `CS <mode>`, shell `pager csmode`):
 *   off     no CS at all - Bluetooth stays up for the mesh and the phone.
 *           The edge router's radio: it neither draws tags nor holds anchors.
 *   anchor  reflect only, so a tag always finds it; SYS CALIB tours the
 *           other anchors for a while (room self-calibration).
 *   dual    take turns measuring and being measured (the default).
 *   tag     measure only, touring the room anchors (!CSA per round).
 * One image for every board; the role is a setting. Fixed-role builds
 * report their role and ignore changes.
 */
enum cs_mode { CS_MODE_OFF = 0, CS_MODE_ANCHOR, CS_MODE_DUAL, CS_MODE_TAG };

static inline const char *cs_mode_name(enum cs_mode m)
{
	static const char *const names[] = { "off", "anchor", "dual", "tag" };

	return (unsigned int)m < 4 ? names[m] : "?";
}

/* "off" | "anchor" | "dual" | "tag" -> mode, or -1. */
static inline int cs_mode_parse(const char *s)
{
	for (int m = CS_MODE_OFF; m <= CS_MODE_TAG; m++) {
		const char *n = cs_mode_name((enum cs_mode)m);
		int i = 0;

		while (n[i] != '\0' && s[i] == n[i]) {
			i++;
		}
		if (n[i] == '\0' && s[i] == '\0') {
			return m;
		}
	}
	return -1;
}

void cs_ranging_set_mode(enum cs_mode m);
enum cs_mode cs_ranging_mode(void);

/* Room-anchor calibration (CS mode "anchor"): for `seconds` the anchor
 * also takes initiate turns and tours the other anchors, reporting rounds as
 * !CSA. 0 ends it at once. A no-op on any other build.
 */
void cs_ranging_anchor_calibrate(uint32_t seconds);
uint32_t cs_ranging_anchor_calib_left_s(void);

/* Brings up Bluetooth and starts the configured role. Returns 0, or -errno.
 * On a CONFIG_APP_CS_ROLE_NONE build this succeeds and does nothing.
 */
int cs_ranging_start(void);

/* True while an ACL connection to the ranging peer is up. */
bool cs_ranging_connected(void);

/* Latest median-filtered estimate. False if nothing valid has arrived yet,
 * which is always the case on a reflector build.
 */
bool cs_ranging_distance(struct cs_distance *out);

/* Single best number to show a human, in metres: ifft if it is finite,
 * else phase_slope, else rtt. False if none of them are.
 */
bool cs_ranging_best_distance(float *out_m);

/* Human-readable one-liner for the shell and the LoRa beacon. Always
 * NUL-terminates.
 */
void cs_ranging_status(char *out, size_t out_sz);

/* Retune the initiator's sweep at runtime (seconds connected per peer /
 * mesh-listening gap between connections). Takes effect from the next sweep
 * cycle. No-op on reflector and lora-only builds. Values are clamped to the
 * same ranges as the Kconfig options.
 */
void cs_ranging_set_sweep(unsigned int connected_s, unsigned int gap_s);
