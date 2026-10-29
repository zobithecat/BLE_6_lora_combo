#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * Shared LoRa PHY parameters — the single source of truth for every node that
 * has to hear every other node:
 *   • pager-lora-seeeed   (XIAO ESP32S3 + SX1262, RadioLib)
 *   • T-Deck              (SX1262, RadioLib)
 *   • Heltec relay        (SX1262, RadioLib)
 *   • this repo           (ME25LS02: nRF54L15 + LLCC68, Zephyr)
 *
 * All of them MUST agree on these numbers or they are simply deaf to each
 * other. Edit here, then reflash every node.
 *
 * Kept byte-compatible in meaning with pager-lora-seeeed/lora_rf.h. The macro
 * names match so a diff against that file stays readable; the RadioLib-shaped
 * float variants are dropped because Zephyr's LoRa API takes enums instead.
 *
 * ── Mesh re-tune history ────────────────────────────────────────────────────
 * SF12/BW125 is maximum range but worst airtime (~3.8 s for 80 B), which makes
 * a busy mesh unusable. 2026-06-30: dropped to SF9 (~7x less airtime); the
 * relay shortens each hop, so the lost sensitivity comes back.
 *
 * ── LLCC68 limits ───────────────────────────────────────────────────────────
 * Unlike the SX1262, the LLCC68 only does SF5..SF11, and SF10/SF11 additionally
 * require BW >= 250 kHz. SF9 @ BW125 is inside that envelope. If you ever raise
 * RF_SF past 9 here, check LLCC68_SF_IS_LEGAL below before flashing.
 * ─────────────────────────────────────────────────────────────────────────── */

/* ── Frequency ───────────────────────────────────────────────────────────── */
#define RF_FREQ_HZ      922000000UL     /* KR920. Must match the module band. */

/* ── Spreading factor / bandwidth ────────────────────────────────────────── */
#define RF_SF           9               /* LLCC68: 5..11 */
#define RF_BW_HZ        125000UL

/* ── Coding rate 4/6 ─────────────────────────────────────────────────────── */
#define RF_CR_DENOM     6               /* 5..8, i.e. 4/5 .. 4/8 */

/* ── Misc PHY (must match across nodes) ──────────────────────────────────── */
#define RF_SYNC_WORD    0x12            /* LoRa "private" network */
#define RF_PREAMBLE     8               /* symbols */
/* PHY CRC on what we transmit (PROTOCOL.md §2/§9, v1.28): per frame, not a
 * flag day - the explicit header says whether a frame has one, so receivers
 * check it whatever their own setting. Zephyr has turned it on for us since
 * the first build (packet_crc_disable unset); this says so, and puts the 2 CRC
 * bytes into every airtime sum that used to leave them out.
 */
#define RF_CRC_ON       true

/* ── Per-node defaults ───────────────────────────────────────────────────── */
#define RF_TX_DBM       22              /* +22 dBm max; a node may lower it */

/* ── Compile-time sanity ─────────────────────────────────────────────────── */
#define LLCC68_SF_IS_LEGAL \
	((RF_SF >= 5 && RF_SF <= 9) || \
	 ((RF_SF == 10 || RF_SF == 11) && RF_BW_HZ >= 250000UL))
