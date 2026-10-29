#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * Addressed messages — PROTOCOL.md §5 v1.27 `!MSG` / `!ACK`, BLE_LINK v1.6.
 *
 *   !MSG\t<dst>\t<mid>\t<text>     one frame, ttl 3, ≤ 40 B of text
 *   !ACK\t<dst>\t<mid>             from the destination, dst = the sender
 *
 * Sender: up to three sends of one `mid` (each a new envelope pktid), one
 * round trip apart plus a per-node backoff; then `undelivered`. A late ACK
 * still turns it `acked` — the receipt is never wrong, only the deadline.
 * Destination: every !MSG for us is acknowledged, duplicates included,
 * after the §8 4 x ToA hold, and shown to the phone once per (src, mid).
 * Directed forwarding lives in lora_link.c with the rest of the grid.
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdbool.h>
#include <stdint.h>

#include "lora_link.h"

#define AMSG_TEXT_MAX 40
#define AMSG_MID_MAX  4

/* Send `text` to routing id `dst`; the mid chosen is copied to `mid`.
 * Returns 0, -EINVAL (dst not [A-Z][0-9A-F]{2} or our own id, empty text),
 * -EMSGSIZE (text > 40 B, or the line > 60 B after [NL] escaping), -ENOMSG
 * (too many in flight), -EAGAIN (our frame is open and its line queue is
 * full), -ENODEV.
 */
int amsg_send(const char *dst, const char *text, char mid[AMSG_MID_MAX + 1]);

/* Stop retransmitting; undelivered at once unless a receipt came. Returns
 * 0, -ENOENT (no such mid), -EALREADY (already acked or given up).
 */
int amsg_cancel(const char *mid);

/* Messages still waiting for a receipt (st.pend). */
int amsg_pending(void);

/* For the shell: one line per tracked message. */
typedef void (*amsg_list_cb)(const char *dst, const char *mid, uint8_t tries, const char *state,
			     void *ctx);
void amsg_list(amsg_list_cb cb, void *ctx);

/* Received lines (args after the type), from the LoRa RX thread. */
void amsg_on_msg(const char *args, const struct lora_rx_info *info);
void amsg_on_ack(const char *args, const struct lora_rx_info *info);
