# BMN Protocol — BLE Mesh Network, current-state spec

**Canonical, living spec for the BLE mesh side of the combo node.** Update this
file whenever the vendor-model message set, timing, or persistence rules
change. Source of truth in code: **`app/src/mesh_stub.c`** (model, opcodes,
timing) and **`app/mesh-test.conf`** (stack config). The LoRa side has its own
spec (`t-deck-os/PROTOCOL.md`, v1.3+); the two meet at the edge router.

**Protocol version: v1.2** — _2026-09-10 (floor anchors, CSR2/CSB/POS/BLK,
floor-synchronised CS schedule; spec merged, implementation pending — v1.1 is the
reserved voice plane, §9)._ Previous: v1.0 — _2026-08-11 (MHB, chat+receipts, CS
uplink, persistence)._ Versioning: **major** = incompatible opcode/payload change
(all nodes reflashed together), **minor** = backward-compatible addition
(unknown opcodes are ignored by the access layer for free).

---

## 1. Purpose & topology

The BLE mesh is the **collection plane** of the disaster-mask system, the
mirror image of the LoRa channel (broadcast-out): mask nodes and anchors
uplink measurements/status toward the **edge router**, whose anchor board
feeds the daemon over USB serial. Managed flooding (relay) is what carries a
report from a mask the edge router cannot hear directly.

| node | role | mesh part |
|------|------|-----------|
| `P10` (0x0010) | CS initiator anchor, on the edge router (RPi) — bench | collects: everything it hears goes to the daemon via console |
| `P11` (0x0011) | CS reflector (mask stand-in) — bench | relay + endpoint |
| masks (field) | reflector + **relay** (BLE only; masks never relay LoRa) | extend the flood between anchors when the wired plane is gone |
| floor anchors (field, v1.2 §11) | **three per floor**, each an RPi + ME25LS02, CS initiator | one is the **floor master** (§11.4) and runs the position filter |

## 2. Stack & identity

- NCS v3.4 / Zephyr Bluetooth Mesh, **self-provisioning** at boot with fixed
  bench keys (`mesh_stub.c` — bench only; production gets a real provisioner).
- **Unicast address = node-id**: `"P10"` → `0x0010` (`strtol(id+1, 16)`,
  fallback `0x00FE`). Node-id lives in the settings storage
  (`pager cfg node-id`). On boot, a stored provisioning whose address does not
  match the node-id triggers an automatic `bt_mesh_reset()` + re-provision.
- Everyone subscribes to group **`0xC000`** ("all-bench"). A node's own group
  broadcasts loop back locally (rssi 0) — consumers must expect self-echo.
- Composition: Config Server/Client + Health Server + one **vendor model**
  (CID `0x05F1`, model id `0x0001`) carrying every application opcode.

## 3. Opcode registry  (vendor model, `BT_MESH_MODEL_OP_3(op, 0x05F1)`)

| op | name | dst | payload | class |
|----|------|-----|---------|-------|
| `0x0A` | **MHB** heartbeat | group | node-id string (≤23 B) | periodic, unsegmented |
| `0x0B` | **MSG** chat | group | `id:u16le` + UTF-8 text ≤87 B | on-demand, segmented allowed |
| `0x0C` | **ACK** delivery receipt | **unicast** to MSG origin | `id:u16le` | reactive, unsegmented |
| `0x0D` | **CSR** CS measurement uplink | group | 8 B: `peer:u16le` `ifft:u16le` `ps:u16le` `rtt:u16le` (cm; `0xFFFF`=no data, peer `0x0000`=unknown) | periodic, unsegmented |

| `0x11` | **CSR2** CS measurement uplink v2 (v1.2) | group | 6 B: `peer:u16le` `dist:u16le` (cm, `0xFFFF`=no data) `q:u8` (bit0 RTT-derived, bit1 NLOS-suspect, bit2 floor-mismatch) `age:u8` (×100 ms) | periodic, unsegmented |
| `0x12` | **CSB** CS bundle, anchor → floor master (v1.2) | **unicast** to master | `n:u8` + n × 6 B CSR2 bodies, n ≤ 13 (≤ 79 B) | per mesh window, segmented |
| `0x13` | **POS** position summary (v1.2) | group | 8 B: `peer:u16le` `x:i16le` `y:i16le` (dm) `floor:i8` `sigma:u8` (dm, `0xFF`=unknown) | event-driven, unsegmented |
| `0x14` | **BLK** blocked-path verdict (v1.2) | group | 6 B: `cell:u16le` `kind:u8` (1 path-block, 2 anchor-lost, 3 floor-lost) `conf:u8` (0–255) `by:u16le` (anchor addr) | on verdict, unsegmented |

Unknown opcodes are dropped by the mesh access layer — adding a new opcode is
a **minor** version bump. `0x0E`–`0x10` are the reserved voice plane (§9);
`0x11`–`0x14` are the v1.2 positioning plane (§11). `CSR` (0x0D) stays for the
bench; field anchors emit `CSR2`, whose `peer` is the mask's mesh address (§11.2
closes the §8 item 1 gap).

**Transport classes matter more than opcodes here:**
- **Unsegmented (≤ 11 B access payload, ≤ 8 B after a 3 B opcode)** = one
  network PDU = the only class that reliably rides the duty-cycled radio.
  MHB/ACK/CSR are all sized to fit it deliberately.
- **Segmented (≤ 89 B via 8 segments)** = best-effort. All segments must land
  inside one listening window; chat accepts this (LoRa-chat contract).

## 4. Timing — the duty cycle owns everything

The SDC gives the mesh no airtime while a CS link or the connectable adv is
active (see `journaling.md` days 2–5). Everything converges on the
**post-disconnect kick window**: when a CS link drops, the anchor opens its
mesh-listening gap and the reflector gets ~3 s of free radio — `mesh_stub_kick()`
fires the MHB thread exactly then.

| traffic | when it transmits |
|---------|-------------------|
| MHB | every **15 s** period *and* on kick |
| CSR | piggybacked right after a successful MHB (same window); only nodes where `cs_ranging_distance()` has data — reflectors stay silent automatically |
| ACK | queued on MSG receipt, **drained at the next kick/period wake** (never sent immediately — the moment a MSG arrives is usually mid-CS, when our TX starves and the anchor is deaf); starved receipts are requeued (≤ 5 windows) |
| MSG (chat) | sent inline by the shell caller with starvation retries (5 × 3 s — spans one watchdog period) |

**TX-starvation watchdog** (MHB thread, the *only* recovery agent — two
threads racing suspend/resume half-kills the advertiser): 3 consecutive MHB
failures → `bt_mesh_suspend()/resume()`; 9 → reboot.

Measured delivery on the bench (anchor sweep 10 s CS / 8 s gap): MHB ≈ 100 %,
group-segmented chat anchor→mask ≈ 100 % / mask→anchor probabilistic,
unicast ACK ≈ ⅓ (single shot vs the anchor's ~44 % listening duty).

## 5. Persistence  (ZMS settings — v1.0 baseline)

`CONFIG_BT_SETTINGS` + **ZMS** backend on `storage_partition` (16 KB RRAM @
0x179000; ZMS because nRF54L trusted storage refuses NVS-backed settings and
RRAM prefers ZMS anyway). Persisted: keys, unicast addr, IV index, **SEQ**
(stored every 128 msgs, resumes at the next multiple — never runs backwards),
**RPL**. Consequences:

- Reboots/reflashes **do not** rewind SEQ → the peer's replay list keeps
  accepting → no more synchronized-reboot ritual (killed replay bugs of
  journal days 4–5).
- RPL survives reboot too, so a *genuinely* rewound peer (storage wiped) is
  rejected **persistently**. Escape hatch: **`pager cfg mesh-reset`** — wipes
  only mesh state (node-id survives), reboots into a fresh self-provision.
  If one node factory-resets its mesh state, the *other* side must mesh-reset
  too (its stored RPL still remembers the old sequence).

## 6. Edge daemon parse contract  (console log lines = the collection wire)

The anchor's console is the daemon's input. These lines are **parse-stable**;
changing them means updating `edge-router/edged.py` PATTERNS in the same
commit:

```
I: <<< mesh MHB "P11" from 0x0011 (ttl 7, rssi -36)
I: <<< mesh MSG #12 from 0x0011 (ttl 7, rssi -35): <text>
I: >>> mesh MSG #12 -> 0xC000 (21 bytes)
I: <<< mesh ACK #12 from 0x0011 (rssi -40)
I: <<< mesh CSR from 0x0010 (ttl 7, rssi 0): peer 0x0000 ifft 91 ps 88 rtt 1043
W: Replay: src 0x0010 dst 0xc000 seq 0x00001c      ← NOT parsed by the daemon —
                                                      check the raw console when
                                                      "mesh silently dead"
```

Daemon routing: chat bubbles exclude the anchor's own loopback (`from ==
self_addr`); **CSR keeps self-reports** (the anchor collects itself through
the same path as remote measurers).

## 7. Shell commands

```
pager msend <text…>          ASCII chat broadcast
pager msendb64 <b64>         UTF-8 chat via base64 (the shell drops raw ≥0x80)
pager cfg node-id [id]       mesh identity (address derives from it)
pager cfg mesh-reset         wipe persisted mesh state (SEQ/RPL/keys) + reboot
```

## 8. Known limitations / roadmap

- **CSR `peer` is always 0x0000** — the BLE link identity (who the anchor is
  measuring) is not yet mapped to a mesh address. Plan: reflector advertises
  its mesh addr (adv data or a GATT char on the CS connection).
- **ACK delivery ≈ ⅓** — single-shot receipt vs anchor listening duty. Next
  knob: repeat each receipt in 2–3 consecutive windows, or app-level ARQ.
- **Segment-overtake replay**: a newer unsegmented PDU from the same src can
  advance the peer's RPL past in-flight chat segments → the late segments die
  as replay. Rare now that SEQ persists, but structurally present.
- Bench keys / no real provisioner; group 0xC000 flat — production needs real
  key management and per-zone groups.

## 9. RESERVED — voice note opcodes (v1.1, spec merged, not implemented)

> The plane spec is **merged upstream**: `gopher-over-lora/lora/VOICE.md`
> **v1.12** (2026-08-19) — payload format, policy, the LoRa twin, repair
> discipline and the cost table all live there; this section is the mesh-side
> **opcode registry entry**, and 0x0E–0x10 are now reserved. Implementation
> lands as a **minor** bump (unknown opcodes drop free, §3). Purpose:
> **async** voice notes and pre-rendered guidance clips (Codec2, 200–300 B
> for 2 s — raw frames, no container header; an earlier draft quoted `.c2`
> file sizes). Real-time voice remains impossible on this bearer and is not
> what this is.

| op | name | dst | payload | class |
|----|------|-----|---------|-------|
| `0x0E` | **VNA** note announce | group | `vid:u16le` `n:u8` `codec:u8` `crc32:u32le` (8 B) | unsegmented — the reliable class |
| `0x0F` | **VCH** note chunk | group | `vid:u16le` `seq:u8` + codec bytes ≤ 84 B | segmented, best-effort |
| `0x10` | **VNR** repair request | **unicast** to note src | `vid:u16le` `bitmap:u32le` (have-bits, LSB = chunk 0) | unsegmented |

- Downlink (anchor → nodes) leans on the bench-measured 100 % segmented
  delivery; uplink drains chunks across kick windows and VNR repeats in 2–3
  consecutive windows, same knob as the ACK roadmap (§8).
- `codec`: 0 = C2-1200 (6 B / 40 ms), 1 = C2-700C (4 B / 40 ms, 28 bits
  padded). VCH deliberately carries no codec byte, unlike the LoRa chunk
  frame (VOICE.md §4.2): mesh transport is MIC-protected and VNA rides the
  reliable class, so announce loss is the unsegmented class's problem to
  solve, not every chunk's 84 B budget.
- **VNR bitmaps obey the v1.10 range rule** (VOICE.md §4.1, the 2026-08-16
  reversed-digit incident): any bit ≥ `n` set → the sender re-sends
  **everything**, never a subset built from digits that may be reordered.
- Note-level dedup is conceptually `(node id, vid)` shared with the LoRa
  bearer (VOICE.md §3): BMN payloads carry no voice addresses — the mesh
  provides source identity, and receivers resolve mesh addr → node id via
  the node table. Chunk sizes differ per bearer on purpose, so there is no
  chunk-level cross-merge.
- Whole-note crc32 mismatch after reassembly indicts the *announce*, not the
  audio (chunks arrive MIC-verified on this bearer): keep the note, mark it
  unverified — the VOICE.md §4.2 rule, transport-adjusted.
- Voice traffic is policy-capped (≤ 8 s, 1 note / src / 30 s) and never rides
  during an active CS-critical window — this plane's job is still the CS
  uplink.

## 11. Positioning plane — floor anchors  (v1.2, spec merged, not implemented)

> Design record: 2026-09-10 discussion, TRL점프업 1단계 (per-floor three
> anchors are in stage-1 scope; masks are BLE relays only; every anchor is an
> RPi + ME25LS02 with wired/Wi-Fi in normal operation and **only the BLE mesh
> and LoRa** once the wired plane is gone). Companion LoRa side:
> `gopher-over-lora/lora/PROTOCOL.md` v1.20 (`!PS`, `!BK`).

### 11.1 Roles

| role | count | radio duties |
|------|-------|--------------|
| **anchor** | 3 per floor (4 on long slab floors — §11.3) | CS initiator to every mask it is scheduled for; mesh node; LoRa relay (LoRa side) |
| **floor master** | 1 of the 3, elected (§11.4) | receives `CSB`, runs the particle filter, emits `POS`/`BLK`, uplinks `!PS`/`!BK` over LoRa when wired is down |
| **mask** | any | CS reflector, mesh relay, LoRa beacon (LoRa side). No filter, no table |

Normal operation: anchors exchange everything over IP (wired/Wi-Fi) and the
mesh carries only MHB. Disaster: the same messages ride the mesh (§11.5); the
switch is automatic (IP peer unreachable for 2 MHB periods).

### 11.2 Node table and floor identity

Every anchor and the edge daemon hold a table `mesh addr → (building, floor,
anchor#, x, y, z)`. Masks hold nothing. Two rules fix the §8 item-1 gap:

- The **anchor's adv data** carries `building:u8 floor:i8 anchor#:u8 table_ver:u16`,
  human name `E-<floor>-<n>` (e.g. `E-05-2`). Masks use the fields, not the name.
- The **mask's adv data (or a GATT char on the CS connection)** carries its mesh
  unicast address, so the initiator can fill `CSR2.peer` with a real value.

Address plan (proposal — allocation belongs to the maintainer): anchors
`A<f><n>` where `f` = floor index hex (`floor + 2`, so B2 = `0`) and `n` = 1–4;
masks `M<xx>`. Both fit the 3-char routing-id grammar of the LoRa envelope.

### 11.3 Candidate selection and placement

1. A mask is ranged **only by the anchors of one candidate floor**. The master
   picks the floor: the mask's last confirmed floor first; otherwise the floor
   whose anchors report the strongest summed adv RSSI.
2. Floor changes are admitted only while particles sit in a stairwell/opening
   cell of the BIM map. This kills floor flapping without a barometer.
3. If the trilateration residual exceeds **2 m**, the neighbouring floors'
   anchors range the mask once more (six anchors) and the filter compares.
4. **Placement (GDOP).** Three anchors form a triangle. A corridor-long slab
   floor either gets a fourth anchor or three staggered across the corridor. A
   utility tunnel is one-dimensional: state collapses to path coordinate `s`
   and a line of anchors is correct there.

### 11.4 Floor master election and hand-over

- Master = the anchor with the **lowest unicast address whose MHB was heard
  within 3 periods**. No election message exists; MHB is the ballot.
- Anchor MHB period is **5 s** (masks keep 15 s). Hand-over gap ≤ 15 s.
- Every 5 s the master replicates per-mask filter summaries (mean, covariance,
  floor, effective-particle ratio) to the other two anchors — `POS` with the
  master as `by` on the LoRa side, plain `POS` on the mesh — so the successor
  resumes from state, not from scratch.

### 11.5 Floor-synchronised CS schedule and the mesh window

§4 stands: the SDC gives the mesh no airtime while a CS link is up, and the
bench anchor listened ~44 % of the time. Three anchors that each run CS on
their own clock would never all be listening at once, and `CSB` would never
land. So the floor runs one **4-slot round**, 3 s per round at the initial
setting:

```
slot 0  anchor 1 ranges its masks      (CS, mesh dark on anchor 1)
slot 1  anchor 2 ranges its masks
slot 2  anchor 3 ranges its masks
slot 3  MESH WINDOW — every anchor listening: CSB → master, MHB, POS, BLK, chat
```

- Round timing is announced by the master in its MHB (`round_ms`, `slot`) and
  followed by the others; drift tolerance one slot.
- A mask is ranged by all three anchors once per round → 0.33 Hz per mask at
  3 s rounds. Masks per anchor per slot ≈ 750 ms / 25 ms ≈ 25, so a floor of
  25 masks fits one round; more masks lengthen the round or split the floor.
- `CSB` is sent **once per window per anchor** (≤ 13 entries; a second CSB in
  the same window for larger floors). Segmented delivery is best-effort (§3),
  so the master treats a missing bundle as "no measurements this round" and
  the filter coasts on its motion model — never on stale distances.
- Nothing in slots 0–2 may originate mesh traffic except the anchor that is
  currently *not* ranging; ACK/receipt drains stay on the §4 kick rule.
- **Stage-1 measurement item:** CS + mesh coexistence with three anchors on
  one floor has not been bench-verified; the round length and window share are
  the two knobs to tune. If the window proves too short, fall back to CSB over
  IP whenever IP is up and accept mesh-only operation at longer rounds.

### 11.6 Particle filter (runs on the floor master RPi)

| item | setting |
|------|---------|
| state | `(x, y, floor, vx, vy)`; tunnels: `(s, v, floor)` |
| particles | 1,000 per mask (RPi has headroom; 100–300 would be the ME25LS02-only fallback) |
| motion | constant-velocity random walk, process noise capped at walking speed 1.5 m/s; no IMU in stage 1 |
| CS likelihood | LOS Gaussian σ 0.5 m mixed with an NLOS term (positive bias 1–3 m, heavy tail); `q` bits move the mixture weight |
| LoRa RSSI likelihood (anchor lost) | log-normal σ 8 dB — the same shadowing σ the BIM×ns-3 twin uses |
| map | BIM walls: crossing weight 0; floor transitions only in stair/opening cells; §11.7 blocked cells weight 0 |
| output | mean, covariance, floor, effective-particle ratio, last-CS time; ratio low ⇒ `sigma` flag and slower `POS` cadence |

The twin's per-ray concrete thickness yields an expected NLOS bias per
(anchor, cell); that table is the object the field campaign calibrates.

### 11.7 Blocked-path verdict (collapse detection)

The filter's posterior says the mask is within *d* of anchor A; the map says
A should reach it; A's CS with that mask fails **N = 5** consecutive rounds
while B and C succeed → likelihood-ratio test (threshold 10:1) → `BLK`.

| observation | kind | map update |
|-------------|------|------------|
| A answers other masks/anchors, fails only this mask | 1 path-block | cells between mask and A → blocked |
| A answers nobody; MHB missing 3 periods | 2 anchor-lost | cells around A → suspect; master re-election |
| every anchor on the floor silent; only the mask's LoRa beacon is heard | 3 floor-lost | whole floor suspect; filter continues on neighbouring floors' LoRa RSSI |

A verdict is emitted once, propagates on the mesh, feeds §11.6 immediately,
and goes up as one `!BK` line on LoRa. False-alarm budget: ≤ 1 per hour per
floor; tune N and the threshold on the living-site data.

### 11.8 What leaves the floor

Only `POS` summaries and `BLK` verdicts. Raw distances (`CSR2`/`CSB`) never
cross to LoRa in the field; `!CS` on the LoRa side is demoted to ttl-1 bench
diagnostics (v1.20). Cadence is event-driven: a mask moved ≥ 2 m, 30 s
elapsed, or a flag changed — at SF9 that keeps a 20-mask floor near 10 % of
the LoRa channel instead of 3× over it.

### 11.9 Stage-1 verification items

| item | method | pass |
|------|--------|------|
| CS accuracy | NLOS, known coordinates, 100 samples | CEP50 ≤ 5 m (plan) |
| floor selection | 20 stairwell round-trips | 0 wrong floors, switch ≤ 15 s |
| coexistence | 20 masks, 3 s rounds, 30 min | MHB loss ≤ 1 %, CSB loss ≤ 5 % |
| master hand-over | power off the master | ≤ 15 s, position track continuous |
| collapse verdict | shield one anchor in a metal box | verdict ≤ 30 s, ≤ 1 false alarm/h |
| LoRa budget | 20 masks × 30 s reports on the twin | PDR ≥ 95 % holds |

## 10. Changelog

- **v1.2 · 2026-09-10** — **Positioning plane** (§11, opcodes `0x11`–`0x14`).
  Three anchors per floor, node table with floor identity (closes §8 item 1:
  `CSR2.peer` is the mask's mesh address), floor-synchronised 4-slot CS round
  with a shared mesh window for `CSB`, floor-master election by MHB, particle
  filter on the master RPi, blocked-path verdict `BLK`. Spec merged,
  implementation pending; LoRa twin is `gopher-over-lora` v1.20 (`!PS`/`!BK`).

- **v1.0 · 2026-08-11** — Baseline spec: MHB + chat(MSG/ACK, `!`-free — this
  plane has opcodes, not line prefixes) + **CSR CS-uplink** (8 B unsegmented,
  piggybacked on MHB cadence), TX-starvation watchdog, ZMS persistence
  (SEQ/RPL), `mesh-reset` escape hatch. Collects on the edge dashboard
  ("CS 수집" card).
