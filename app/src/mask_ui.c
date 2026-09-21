/*
 * Mask guidance: a buzzer and two LEDs that lead the wearer to one node.
 *
 * One distance says how far, never which way — and "left/right" is relative
 * to where the wearer is facing, which no number of anchors can tell us. So
 * this is hot/cold: move, and the mask says whether that was the right move.
 *
 *   buzzer   beeps faster the closer the target is (a Geiger counter)
 *   HOT led  the distance is shrinking  — keep going
 *   COLD led the distance is growing    — turn around
 *   both blinking slowly                — no link to the target yet
 *   HOT solid + long tone               — arrived
 *
 * Everything here runs on the mask itself from its own Channel Sounding link
 * to the target (evac mode, cs_ranging_set_target). The edge router, the mesh
 * and LoRa can all be down and the mask still guides — which is the situation
 * it exists for.
 */

#include "cs_ranging.h"

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(mask_ui, CONFIG_APP_LOG_LEVEL);

static const struct gpio_dt_spec led_hot = GPIO_DT_SPEC_GET(DT_ALIAS(mask_led_hot), gpios);
static const struct gpio_dt_spec led_cold = GPIO_DT_SPEC_GET(DT_ALIAS(mask_led_cold), gpios);
static const struct pwm_dt_spec buzzer = PWM_DT_SPEC_GET(DT_ALIAS(mask_buzzer));

#define TICK_MS          100
#define TREND_WINDOW_MS  2000 /* compare now against this long ago */
#define TREND_DEADBAND_M 0.15f /* CS jitters by about this standing still */
#define ARRIVED_M        0.8f
#define ARRIVED_HOLD_MS  3000
#define BEEP_ON_MS       60
#define FIX_GRACE_MS     6000 /* a slice handover is not "lost the target" */

static void buzz(bool on)
{
	/* 50 % duty at the spec's period: a passive piezo needs the tone, and
	 * an active buzzer (behind a transistor) just hears a chopped supply.
	 */
	(void)pwm_set_pulse_dt(&buzzer, on ? buzzer.period / 2 : 0);
}

static uint32_t beep_period_ms(float d)
{
	if (d < 1.0f) {
		return 150;
	} else if (d < 2.0f) {
		return 300;
	} else if (d < 4.0f) {
		return 600;
	} else if (d < 8.0f) {
		return 1000;
	}
	return 1600;
}

static void mask_thread(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (!gpio_is_ready_dt(&led_hot) || !gpio_is_ready_dt(&led_cold) ||
	    !pwm_is_ready_dt(&buzzer)) {
		LOG_ERR("mask UI hardware not ready — guidance disabled");
		return;
	}
	gpio_pin_configure_dt(&led_hot, GPIO_OUTPUT_INACTIVE);
	gpio_pin_configure_dt(&led_cold, GPIO_OUTPUT_INACTIVE);
	buzz(false);

	/* Ring of smoothed distances, one per tick, to look TREND_WINDOW back. */
	static float hist[TREND_WINDOW_MS / TICK_MS];
	size_t hi = 0, hn = 0;
	float smooth = 0.0f;
	int64_t next_beep = 0, beep_off = 0, arrived_since = 0, last_log = 0, last_fix = 0;
	bool was_active = false;

	while (true) {
		k_sleep(K_MSEC(TICK_MS));

		int64_t now = k_uptime_get();
		char target[8];
		float d;
		bool active = cs_ranging_target(target, sizeof(target));
		bool fix = active && cs_ranging_on_target() && cs_ranging_best_distance(&d);

		if (!active) {
			if (was_active) {
				gpio_pin_set_dt(&led_hot, 0);
				gpio_pin_set_dt(&led_cold, 0);
				buzz(false);
				LOG_INF("guidance off");
			}
			was_active = false;
			hn = 0;
			continue;
		}
		if (!was_active) {
			LOG_INF("guidance on: target %s", target);
			was_active = true;
		}

		if (fix) {
			last_fix = now;
		} else if (last_fix && (now - last_fix) < FIX_GRACE_MS) {
			buzz(false);
			continue; /* keep the LEDs as they were through a short gap */
		}

		if (!fix) {
			/* Searching: both LEDs, slow blink, no sound. */
			bool on = (now / 500) % 2;

			gpio_pin_set_dt(&led_hot, on);
			gpio_pin_set_dt(&led_cold, on);
			buzz(false);
			hn = 0;
			arrived_since = 0;
			continue;
		}

		smooth = (hn == 0) ? d : (0.6f * smooth + 0.4f * d);
		float then = (hn == ARRAY_SIZE(hist)) ? hist[hi] : (hn ? hist[0] : smooth);

		hist[hi] = smooth;
		hi = (hi + 1) % ARRAY_SIZE(hist);
		if (hn < ARRAY_SIZE(hist)) {
			hn++;
		}

		float delta = smooth - then; /* + = moving away */
		const char *state;

		if (smooth < ARRIVED_M) {
			if (arrived_since == 0) {
				arrived_since = now;
			}
		} else {
			arrived_since = 0;
		}

		if (arrived_since && (now - arrived_since) >= ARRIVED_HOLD_MS) {
			gpio_pin_set_dt(&led_hot, 1);
			gpio_pin_set_dt(&led_cold, 0);
			buzz((now / 1000) % 2); /* long tone, 1 s on / 1 s off */
			state = "ARRIVED";
		} else {
			bool hot = delta < -TREND_DEADBAND_M;
			bool cold = delta > TREND_DEADBAND_M;

			gpio_pin_set_dt(&led_hot, hot);
			gpio_pin_set_dt(&led_cold, cold);
			state = hot ? "HOT" : (cold ? "COLD" : "-");

			if (now >= next_beep) {
				buzz(true);
				beep_off = now + BEEP_ON_MS;
				next_beep = now + beep_period_ms(smooth);
			} else if (now >= beep_off) {
				buzz(false);
			}
		}

		if (now - last_log >= 1000) {
			last_log = now;
			LOG_INF("guide %s: %d.%02d m  trend %+d cm  %s", target,
				(int)smooth, (int)(smooth * 100) % 100, (int)(delta * 100),
				state);
		}
	}
}

K_THREAD_DEFINE(mask_ui_tid, 1536, mask_thread, NULL, NULL, NULL, 8, 0, 0);
