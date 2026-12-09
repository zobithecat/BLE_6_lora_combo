/* Wall-clock time from the phone — see app_time.h. */

#include "app_time.h"

#include <errno.h>
#include <stdio.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

static K_MUTEX_DEFINE(time_mtx);
static bool time_valid;
static int64_t time_epoch_at_set;  /* epoch_s when set */
static int64_t time_uptime_at_set; /* k_uptime_get() then, ms */
static char time_src = APP_TIME_SRC_NONE;
static atomic_t beacon_now;

static int src_rank(char src)
{
	switch (src) {
	case APP_TIME_SRC_GNSS:
		return 3;
	case APP_TIME_SRC_NTP:
		return 2;
	case APP_TIME_SRC_PHONE:
		return 1;
	case APP_TIME_SRC_RELAY:
		return 0;
	default:
		return -1;
	}
}

bool app_time_src_direct(char src)
{
	return src == APP_TIME_SRC_GNSS || src == APP_TIME_SRC_NTP;
}

int app_time_set(int64_t epoch_s, char src)
{
	if (epoch_s < 1704067200LL || epoch_s > 4102444800LL) { /* 2024-01-01 .. 2100-01-01 */
		return -EINVAL;
	}
	if (src_rank(src) < 0) {
		return -EINVAL;
	}
	k_mutex_lock(&time_mtx, K_FOREVER);
	if (time_valid && src_rank(src) < src_rank(time_src) &&
	    k_uptime_get() - time_uptime_at_set < (int64_t)APP_TIME_KEEP_S * 1000) {
		k_mutex_unlock(&time_mtx);
		return -EALREADY;
	}
	time_valid = true;
	time_epoch_at_set = epoch_s;
	time_uptime_at_set = k_uptime_get();
	time_src = src;
	k_mutex_unlock(&time_mtx);
	atomic_set(&beacon_now, 1);
	return 0;
}

bool app_time_get(int64_t *epoch_s, char *src, uint32_t *age_s)
{
	k_mutex_lock(&time_mtx, K_FOREVER);
	bool v = time_valid;

	if (v) {
		int64_t dms = k_uptime_get() - time_uptime_at_set;

		if (epoch_s) {
			*epoch_s = time_epoch_at_set + dms / 1000;
		}
		if (src) {
			*src = time_src;
		}
		if (age_s) {
			*age_s = (uint32_t)(dms / 1000);
		}
	}
	k_mutex_unlock(&time_mtx);
	return v;
}

bool app_time_tm_line(char *buf, size_t sz, const char *node_id)
{
	int64_t e;
	char s;
	uint32_t age;

	if (!app_time_get(&e, &s, &age)) {
		return false;
	}
	/* tz is "-": the phone gives us UTC seconds and we do not know its zone */
	snprintf(buf, sz, "!TM\t%s\t%lld\t%c\t%u\t-", node_id, (long long)e, s, (unsigned int)age);
	return true;
}

void app_time_beacon_now(void)
{
	atomic_set(&beacon_now, 1);
}

bool app_time_consume_beacon_now(void)
{
	return atomic_cas(&beacon_now, 1, 0);
}
