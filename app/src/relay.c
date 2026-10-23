/* Relay envelope — see relay.h for the wire format. */

#include "relay.h"
#include "node_cfg.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/random/random.h>

static uint32_t relay_pktid;

static uint32_t relay_hash(const char *s)
{
	uint32_t h = 2166136261u; /* FNV-1a */

	for (; *s != '\0'; s++) {
		h ^= (uint8_t)*s;
		h *= 16777619u;
	}
	return h;
}

static uint32_t relay_key(const char *src, uint32_t pktid)
{
	return relay_hash(src) * 2654435761u + pktid;
}

void relay_init(void)
{
	relay_pktid = sys_rand32_get();
}

bool relay_seen_check(struct relay_seen *rs, const char *src, uint32_t pktid)
{
	uint32_t k = relay_key(src, pktid);
	int n = rs->full ? RELAY_SEEN_N : rs->head;

	for (int i = 0; i < n; i++) {
		if (rs->key[i] == k) {
			return true;
		}
	}

	rs->key[rs->head] = k;
	rs->head = (rs->head + 1) % RELAY_SEEN_N;
	if (rs->head == 0) {
		rs->full = true;
	}
	return false;
}

int relay_wrap(char *out, size_t out_sz, const char *line, uint8_t ttl)
{
	int n = snprintf(out, out_sz, "R|%s|%u|%u|%s", node_cfg_node_id(),
			 (unsigned int)relay_pktid, (unsigned int)ttl, line);

	if (n < 0 || (size_t)n >= out_sz) {
		return -ENOBUFS;
	}

	relay_pktid++;
	return n;
}

bool relay_parse(const char *line, struct relay_hdr *hdr)
{
	if (strncmp(line, "R|", 2) != 0) {
		return false;
	}

	const char *p1 = strchr(line + 2, '|');
	const char *p2 = (p1 != NULL) ? strchr(p1 + 1, '|') : NULL;
	const char *p3 = (p2 != NULL) ? strchr(p2 + 1, '|') : NULL;

	if (p3 == NULL) {
		return false;
	}

	size_t src_len = (size_t)(p1 - (line + 2));

	if (src_len == 0 || src_len > RELAY_SRC_MAX) {
		return false;
	}
	memcpy(hdr->src, line + 2, src_len);
	hdr->src[src_len] = '\0';

	hdr->pktid = (uint32_t)strtoul(p1 + 1, NULL, 10);
	hdr->ttl = (uint8_t)strtoul(p2 + 1, NULL, 10);
	hdr->orig = p3 + 1; /* verbatim, '|' and '\t' included */

	return true;
}

int relay_forward(char *out, size_t out_sz, const struct relay_hdr *hdr)
{
	int n = snprintf(out, out_sz, "R|%s|%u|%u|%s", hdr->src,
			 (unsigned int)hdr->pktid, (unsigned int)(hdr->ttl - 1), hdr->orig);

	if (n < 0 || (size_t)n >= out_sz) {
		return -ENOBUFS;
	}
	return n;
}

static bool hex_upper(char c)
{
	return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'F');
}

bool relay_src_valid(const char *src)
{
	return strlen(src) == 3 && src[0] >= 'A' && src[0] <= 'Z' && hex_upper(src[1]) &&
	       hex_upper(src[2]);
}

bool relay_hdr_valid(const struct relay_hdr *hdr)
{
	return hdr->ttl >= 1 && hdr->ttl <= RELAY_TTL_MESH && strlen(hdr->src) == 3 &&
	       hdr->src[0] >= 'A' && hdr->src[0] <= 'Z' && hex_upper(hdr->src[1]) &&
	       hex_upper(hdr->src[2]);
}
