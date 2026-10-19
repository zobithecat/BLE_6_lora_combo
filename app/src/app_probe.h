#pragma once
/* Field-test probe (PROTOCOL.md §5 v1.26 `!TX`, BLE_LINK v1.5 `TX`):
 * !TX\t<run>\t<seq>\t<ts>\t<lat>\t<lon>\t<pwr>, one L1 frame at ttl 3.
 *
 * The caller fills run and seq, and lat/lon/pwr when the phone gave them
 * ("" = not given); app_probe_send() fills the rest from the node's own
 * clock and TX power, "-" for whatever it does not know (this board holds
 * no position of its own), and returns the fields as sent. Returns 0,
 * -EINVAL (run not [A-Za-z0-9]{1,8}, seq 0), or the link's send error.
 * Port of BLE_6_lora_combo-seeeed app.h / main.c.
 */

#include <stdbool.h>
#include <stdint.h>

struct app_probe {
	char run[9];
	uint32_t seq;
	char ts[12];
	char lat[12];
	char lon[12];
	char pwr[5];
};

int app_probe_send(struct app_probe *p);

/* [A-Za-z0-9]{1,8} - the run id grammar, shared with the receive side. */
bool app_probe_run_valid(const char *run);
