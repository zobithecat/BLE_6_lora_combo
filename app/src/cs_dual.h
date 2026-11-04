/*
 * Turn-taking between the two Channel Sounding halves of a dual-role node.
 * See cs_dual.c. On single-role builds every helper here collapses to a
 * constant, so cs_initiator.c and cs_reflector.c carry no #ifdef at the call
 * sites that only ask "may I?".
 */

#ifndef CS_DUAL_H_
#define CS_DUAL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cs_ranging.h"

enum cs_dual_role {
	CS_DUAL_INITIATE = 0,
	CS_DUAL_REFLECT = 1,
};

/* How long an initiate turn scans before giving the radio back. */
#define CS_DUAL_SCAN_S 5
/* ...and in evac mode, where finding the target is the node's only job. */
#define CS_DUAL_EVAC_SCAN_S 30
/* Reflect window bounds; must comfortably exceed CS_DUAL_SCAN_S. */
#define CS_DUAL_REFLECT_MIN_MS 12000
#define CS_DUAL_REFLECT_MAX_MS 22000

#if defined(CONFIG_APP_CS_ROLE_DUAL)

bool cs_dual_my_turn(enum cs_dual_role role);
void cs_dual_wait_turn(enum cs_dual_role role);
void cs_dual_turn_done(enum cs_dual_role role);
uint32_t cs_dual_reflect_window_ms(void);

/* The halves' own entry points — the cs_ranging_* names belong to cs_dual.c
 * on this build, so each half is compiled with its public functions renamed
 * (see the #defines at the top of cs_initiator.c / cs_reflector.c).
 */
int csi_start(void);
bool csi_connected(void);
bool csi_distance(struct cs_distance *out);
bool csi_best_distance(float *out_m);
bool csi_take_result(struct cs_sweep_result *out);
bool csi_last_result(struct cs_sweep_result *out);
void csi_set_sweep(unsigned int connected_s, unsigned int gap_s);
void csi_status(char *out, size_t out_sz);
void csi_set_target(const char *id);
bool csi_target(char *out, size_t out_sz);
bool csi_on_target(void);
void csi_set_tag(bool on);
bool csi_tag(void);
/* Tour the anchor set in initiate turns without being a tag (calibration). */
void csi_set_tour(bool on);
int csi_calibrate(float true_m, char *peer_out, size_t peer_sz, int *samples_out,
		  int *offset_cm_out);
int csi_cal_cm(void);

int csr_start(void);
bool csr_connected(void);
void csr_status(char *out, size_t out_sz);

#else

static inline bool cs_dual_my_turn(enum cs_dual_role role)
{
	(void)role;
	return true;
}
static inline void cs_dual_wait_turn(enum cs_dual_role role)
{
	(void)role;
}
static inline void cs_dual_turn_done(enum cs_dual_role role)
{
	(void)role;
}

#endif /* CONFIG_APP_CS_ROLE_DUAL */

#endif /* CS_DUAL_H_ */
