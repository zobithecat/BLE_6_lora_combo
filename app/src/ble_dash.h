#pragma once
/* ───────────────────────────────────────────────────────────────────────────
 * BLE dashboard link — the transport half of gopher-over-lora/lora/
 * BLE_LINK.md Profile B, on Zephyr. Port of pager-vehicle/ble_dash.cpp.
 *
 * We are the peripheral, the phone (Bluefy / Chrome Web Bluetooth, or the
 * native app) is the central. Nordic UART Service, newline-framed both ways:
 *   node → phone (TX notify)  one JSON object per line, fragmented to
 *                             MTU − 3 (≤ 180 B), ≥ 6 ms between fragments
 *   phone → node (RX write)   one text command per line, may arrive split
 *
 * The dashboard advertises under its OWN Bluetooth identity ("PAGER-<id>",
 * NUS UUID in the PDU, name in the scan response). The Channel Sounding
 * reflector advertises "CSR-<id>" connectably on the default identity at the
 * same time, so the identity is how every connection callback tells a phone
 * from a ranging peer (ble_dash_owns()).
 * ─────────────────────────────────────────────────────────────────────────── */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/bluetooth/conn.h>

/* Longest command line accepted (BLE_LINK §3.1: "MSG " + ≤ 512 B body). */
#define BLE_DASH_CMD_MAX 600

/* Call after bt_enable() and, with BT_SETTINGS, after settings_load(). */
int ble_dash_start(void);

/* True for the phone's connection, false for CS links. */
bool ble_dash_owns(struct bt_conn *conn);

/* Connected and the phone has subscribed to TX notifications. */
bool ble_dash_ready(void);

/* True once per new subscription — the BLE_LINK §3.4 replay trigger. */
bool ble_dash_consume_subscribed(void);

/* One complete command line (no newline). False when none is waiting. */
bool ble_dash_poll_command(char *out, size_t out_sz);

/* Queues one JSON line (the '\n' is added). Line-atomic: a line that does
 * not fit the FIFO whole is dropped whole. False when dropped or nobody is
 * subscribed.
 */
bool ble_dash_send_line(const char *json);

/* Moves queued bytes onto the air. Call every few ms from one thread. */
void ble_dash_tick(void);

/* Negotiated ATT MTU of the phone link, 0 when none. */
uint16_t ble_dash_mtu(void);
