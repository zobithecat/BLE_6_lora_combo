# Channel Sounding raw records (RAW characteristic)

One record per CS procedure, as the controller reported it, before the
distance estimator (`cs_de`) collapses the tones into one number. Firmware:
`app/src/cs_raw.c` builds the record, `app/src/ble_dash.c` streams it;
PC: `edge-router/csraw.py` parses, recomputes `cs_de` and checks.

All integers little-endian. Floats IEEE-754 binary32.

## Transport

Service: the phone link's NUS service (`6e400001-…`). New characteristic
**RAW** `6e400004-b5a3-f393-e0a9-e50e24dcca9e`, notify only. Recording is
on while the phone has notifications enabled on it (CCC); the queue is
emptied when it unsubscribes. Record rate: slow tour ~2/s, fast mode
~20/s, ~1 KB each.

A record is split into fragments sized to the live MTU (ATT_MTU − 3 − 9):

| off | size | field |
|---|---|---|
| 0 | u8 | magic `0xA5` |
| 1 | u16 | `seq` — record sequence number (increments per record, wraps) |
| 3 | u8 | `idx` — fragment index, 0-based |
| 4 | u8 | `cnt` — fragments in this record |
| 5 | u16 | `len` — payload bytes |
| 7 | len | payload — bytes `idx`… of the record |
| 7+len | u16 | CRC-16/CCITT-FALSE (init 0xFFFF) of the payload |

Reassembly: collect fragments with the same `seq`, `idx` 0..cnt−1, in order;
a CRC failure, a gap, or a new `seq` before `cnt` arrived drops the
record — **log the `seq`** (the board's `dropped` counter only covers its
own ring). Concatenate payloads; verify the record CRC; append to the
session file.

## Record (version 1)

| off | size | field |
|---|---|---|
| 0 | u16 | magic `0x5243` ("CR") |
| 2 | u8 | version = 1 |
| 3 | u8 | header length = 60 |
| 4 | u16 | record length, header + tones + CRC |
| 6 | char[4] | tag node id, NUL-padded ("P11") |
| 10 | char[4] | anchor node id ("P14") |
| 14 | u16 | CS procedure counter (controller's) |
| 16 | u32 | tag uptime ms at record start |
| 20 | u16 | visit number (links made since boot) |
| 22 | u8 | csmode (0 off, 1 anchor, 2 dual, 3 tag) |
| 23 | u8 | n_tones |
| 24 | u8[10] | channel bitmap: bit *c* set if a tone for channel index *c* follows |
| 34 | u32 | records dropped from the board's ring so far (cumulative) |
| 38 | u16 | ring high-water mark / 16 bytes |
| 40 | i32 | RTT sum, half-nanoseconds (initiator ToA−ToD minus reflector ToD−ToA, usable steps only) |
| 44 | u16 | RTT steps summed |
| 46 | i8 | mean packet RSSI, local (0x7F = none) |
| 47 | i8 | mean packet RSSI, remote |
| 48 | f32 | board `cs_de` ifft distance, m (NaN if none) |
| 52 | f32 | board phase_slope distance, m |
| 56 | f32 | board rtt distance, m |
| 60 | 13 × n_tones | tones |
| 60 + 13·n | u16 | CRC-16/CCITT-FALSE (init 0xFFFF) of bytes 0 … end−2 |

Tone (13 B):

| off | size | field |
|---|---|---|
| 0 | u8 | channel index (CS channel number; `cs_de` slot = index − 2) |
| 1 | u8 | step mode (2 or 3) |
| 2 | u8 | antenna permutation index |
| 3 | i16 | local PCT I |
| 5 | i16 | local PCT Q |
| 7 | i16 | remote PCT I |
| 9 | i16 | remote PCT Q |
| 11 | u8 | quality: low nibble local, high nibble remote (0 HIGH, 1 MED, 2 LOW, 3 unavailable) |
| 12 | u8 | flags: bit0 local HIGH, bit1 remote HIGH, bit2 used by `cs_de` (both HIGH) |

A channel may appear more than once in a record (the controller repeats
steps); `cs_de` averages the HIGH/HIGH ones per channel. Channels never
present: 2425–2427 and anything outside 2404–2478 (CS allowed set, 72).

## Recomputing what the board computed

For each channel slot: combined = local × remote (complex product of the
per-channel means of HIGH/HIGH tones), zero-padded to 512, IFFT magnitude,
peak = strongest unless an earlier peak ≥ 40 % of it exists after the first
rise, left-null compensation, 3-point interpolation, distance =
(idx + δ) · c / (2 · 512 · 1 MHz). `csraw.py --check` does this and compares
with the record's `ifft` field; they must agree to float rounding. If they
do not, the serialisation is wrong, not the physics.

## Session file

The phone appends verified records to one file per session, raw bytes,
no extra framing (records are self-delimiting by their length field).
Name: `raw-<YYYYMMDD-HHMMSS>-<tag>.bin`. Alongside it a JSON sidecar with
the labels: `{"tag","spot","x","y","heading_deg","hold":"hand","t0","t1",
"dropped_seq":[…]}`. Several spots in one session: a list of such entries
with their `t0`/`t1` (phone clock) and the tag uptime seen at `t0`.
