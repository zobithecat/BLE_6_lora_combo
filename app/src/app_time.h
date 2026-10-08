#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * Wall-clock time for a node that has no clock of its own (PROTOCOL.md §5
 * v1.25 time plane). The phone hands us Unix time over the dashboard (BLE_LINK
 * v1.3 `TIME <epoch_s>`); we keep epoch − uptime, stamp with it, and beacon it
 * as `!TM` so the nodes behind us can too.
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Source letters as !TM carries them. */
#define APP_TIME_SRC_NONE  '-'
#define APP_TIME_SRC_PHONE 'P'
#define APP_TIME_SRC_GNSS  'G'
#define APP_TIME_SRC_NTP   'N'
#define APP_TIME_SRC_RELAY 'R'

/* Set the clock. Returns -EINVAL for an implausible epoch (< 2024-01-01). */
int app_time_set(int64_t epoch_s, char src);

/* Current Unix time if set. age_s = seconds since the clock was last set. */
bool app_time_get(int64_t *epoch_s, char *src, uint32_t *age_s);

/* "!TM\t<id>\t<epoch>\t<src>\t<age>\t-" into buf; false when no clock is set. */
bool app_time_tm_line(char *buf, size_t sz, const char *node_id);

/* Queue one !TM now (the phone just set the clock). Consumed by the beacon code. */
void app_time_beacon_now(void);
bool app_time_consume_beacon_now(void);
