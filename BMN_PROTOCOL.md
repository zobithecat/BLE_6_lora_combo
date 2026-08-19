# BMN Protocol — BLE Mesh Network, current-state spec

**Canonical, living spec for the BLE mesh side of the combo node.** Update this
file whenever the vendor-model message set, timing, or persistence rules
change. Source of truth in code: **`app/src/mesh_stub.c`** (model, opcodes,
timing) and **`app/mesh-test.conf`** (stack config). The LoRa side has its own
spec (`t-deck-os/PROTOCOL.md`, v1.3+); the two meet at the edge router.

**Protocol version: v1.0** — _2026-08-11 (MHB, chat+receipts, CS uplink,
persistence)._ Versioning: **major** = incompatible opcode/payload change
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
| `P10` (0x0010) | CS initiator anchor, on the edge router (RPi) | collects: everything it hears goes to the daemon via console |
| `P11` (0x0011) | CS reflector (mask stand-in) | relay + endpoint |
| future masks | reflector + **relay** | extend the flood |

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

Unknown opcodes are dropped by the mesh access layer — adding a new opcode is
a **minor** version bump.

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

## 10. Changelog

- **v1.0 · 2026-08-11** — Baseline spec: MHB + chat(MSG/ACK, `!`-free — this
  plane has opcodes, not line prefixes) + **CSR CS-uplink** (8 B unsegmented,
  piggybacked on MHB cadence), TX-starvation watchdog, ZMS persistence
  (SEQ/RPL), `mesh-reset` escape hatch. Collects on the edge dashboard
  ("CS 수집" card).
