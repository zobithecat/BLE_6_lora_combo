/*
 * Channel Sounding disabled (CONFIG_APP_CS_ROLE_NONE) — LoRa-only build.
 *
 * Stubs so main.c and the shell do not need to be compiled differently. This
 * is the configuration to reach for when bringing up the LoRa side on its own,
 * since it leaves Bluetooth out of the picture entirely.
 */

#include "cs_ranging.h"

#include <errno.h>
#include <stdio.h>

#include <zephyr/kernel.h>

int cs_ranging_start(void)
{
	return 0;
}

bool cs_ranging_connected(void)
{
	return false;
}

bool cs_ranging_distance(struct cs_distance *out)
{
	ARG_UNUSED(out);
	return false;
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

int cs_ranging_calibrate(float true_m, char *peer_out, size_t peer_sz, int *samples_out,
			 int *offset_cm_out)
{
	ARG_UNUSED(true_m);
	ARG_UNUSED(peer_out);
	ARG_UNUSED(peer_sz);
	ARG_UNUSED(samples_out);
	ARG_UNUSED(offset_cm_out);
	return -ENOTSUP;
}

int cs_ranging_cal_cm(void)
{
	return 0;
}

void cs_ranging_status(char *out, size_t out_sz)
{
	snprintf(out, out_sz, "disabled at build time");
}

void cs_ranging_set_sweep(unsigned int connected_s, unsigned int gap_s)
{
	ARG_UNUSED(connected_s);
	ARG_UNUSED(gap_s);
}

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
	return CS_MODE_OFF;
}

void cs_ranging_anchor_calibrate(uint32_t seconds)
{
	ARG_UNUSED(seconds);
}

uint32_t cs_ranging_anchor_calib_left_s(void)
{
	return 0;
}
