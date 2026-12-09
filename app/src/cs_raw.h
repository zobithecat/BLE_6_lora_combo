/*
 * Channel Sounding raw records: every procedure's per-channel tones, before
 * the distance estimator collapses them into one number.
 *
 * One record per CS procedure (RAW_FORMAT.md): header, the tones as the
 * controller reported them (channel, mode, antenna permutation, local and
 * remote I/Q, both tone-quality indicators), the RTT sum, the board's own
 * ifft/phase_slope/rtt for cross-checking, a CRC. Records queue in a RAM
 * ring and the phone link (ble_dash.c) drains them as GATT fragments
 * while the phone is subscribed to the RAW characteristic; otherwise
 * nothing is recorded.
 *
 * cs_initiator.c calls begin/tone/rtt/end on the BT RX thread while it
 * parses a procedure's step data; ble_dash.c pops on its own thread.
 */
#ifndef CS_RAW_H_
#define CS_RAW_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CS_RAW_VERSION     2
#define CS_RAW_MAGIC       0x5243u          /* "CR" little-endian */
#define CS_RAW_HDR_LEN     64
#define CS_RAW_TONE_LEN    13
#define CS_RAW_MAX_TONES   80               /* channel indices 0..79 */
#define CS_RAW_MAX_REC     (CS_RAW_HDR_LEN + CS_RAW_MAX_TONES * CS_RAW_TONE_LEN + 2)

/* Tone flags */
#define CS_RAW_TONE_LOCAL_OK   BIT(0)       /* local quality HIGH */
#define CS_RAW_TONE_REMOTE_OK  BIT(1)       /* remote quality HIGH */
#define CS_RAW_TONE_USED       BIT(2)       /* cs_de took it (both HIGH) */

/* Start a record for one procedure. Discards an unfinished one. */
void cs_raw_begin(const char *peer_id, uint16_t proc_counter, uint16_t visit, uint8_t csmode,
		  uint16_t peer_serial);

/* One tone (one antenna path) of a mode-2/3 step. */
void cs_raw_tone(uint8_t channel, uint8_t mode, uint8_t ap_perm,
		 int16_t li, int16_t lq, int16_t ri, int16_t rq,
		 uint8_t local_quality, uint8_t remote_quality);

/* One mode-1/3 RTT step: half-ns contribution (0 if unusable) and RSSIs. */
void cs_raw_rtt(int32_t half_ns, bool usable, int8_t rssi_local, int8_t rssi_remote);

/* Finish: the board's own estimates (NAN if none), CRC, push to the ring. */
void cs_raw_end(float ifft_m, float phase_slope_m, float rtt_m);

/* Recording is on while the phone is subscribed to the RAW characteristic. */
void cs_raw_set_enabled(bool on);
bool cs_raw_enabled(void);

/* Next whole record into out (0 = none); its sequence number in *seq. */
size_t cs_raw_pop(uint8_t *out, size_t max, uint16_t *seq);

/* Diagnostics */
uint32_t cs_raw_dropped(void);
uint32_t cs_raw_recorded(void);
size_t cs_raw_queued_bytes(void);

#endif /* CS_RAW_H_ */
