#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * Shared LoRa relay layer — wire-compatible with pager-lora-seeeed/relay.h.
 *
 * Wire format, one per transmitted line:
 *     R|<src>|<pktid>|<ttl>|<original-line>
 *   src    role + hex node id ("TFF" / "P00" / "RAA"), parsed positionally
 *   pktid  uint32, +1 per transmitted line at the origin → (src,pktid) dedup key
 *   ttl    remaining transmissions; a relay forwards ttl-1 only while ttl > 1
 *   orig   the existing protocol line VERBATIM (may itself contain '|' and '\t')
 *
 * I/O-agnostic: builds and parses strings, tracks dedup, nothing else. The C++
 * original used Arduino String; this is the same format over caller-owned
 * buffers so it can live in an ISR-adjacent path without allocating.
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* HB and other purely local chatter — announced once, never relayed. */
#define RELAY_TTL_LOCAL 1
/* Text / PING / PONG — the origin plus up to two relay hops. */
#define RELAY_TTL_MESH  3

/* Recent (src,pktid) keys kept for dedup. */
/* §7 v1.8: >= 256 for anything that forwards (the relay role, below), >= 128
 * for a leaf. 48 wrapped after one article plus a menu refresh.
 */
#define RELAY_SEEN_N    256

/* Longest src field we will accept, excluding the terminator. */
#define RELAY_SRC_MAX   7

struct relay_seen {
	uint32_t key[RELAY_SEEN_N];
	uint16_t head;
	bool full;
};

struct relay_hdr {
	char src[RELAY_SRC_MAX + 1];
	uint32_t pktid;
	uint8_t ttl;
	/* Points into the caller's line buffer — valid only as long as it is. */
	const char *orig;
};

/* Seeds the outgoing pktid counter randomly so a reboot does not replay ids
 * that peers still have in their dedup rings.
 */
void relay_init(void);

/* true  = already seen, caller should drop the line
 * false = new, and now recorded
 */
bool relay_seen_check(struct relay_seen *rs, const char *src, uint32_t pktid);

/* Wraps `line` for transmission and consumes one pktid.
 * Returns the written length, or -ENOBUFS if `out` is too small (in which case
 * no pktid is consumed).
 */
int relay_wrap(char *out, size_t out_sz, const char *line, uint8_t ttl);

/* true  = R|-tagged, `hdr` filled in
 * false = untagged legacy line, process it as-is
 */
bool relay_parse(const char *line, struct relay_hdr *hdr);

/* §4 v1.8 grammar: ttl 1..RELAY_TTL_MESH and src [A-Z][0-9A-F]{2}. This node
 * forwards only frames that pass it - a one-character hit that turns ttl
 * "3" into "83" must not be flooded on (audit H1).
 */
bool relay_hdr_valid(const struct relay_hdr *hdr);

/* A routing id as §3 writes it: [A-Z][0-9A-F]{2}. */
bool relay_src_valid(const char *src);

/* Re-wraps a parsed line for forwarding: same src and pktid, ttl - 1.
 * Returns the written length, or -ENOBUFS. Caller must have checked ttl > 1.
 */
int relay_forward(char *out, size_t out_sz, const struct relay_hdr *hdr);
