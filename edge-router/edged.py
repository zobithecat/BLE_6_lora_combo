#!/usr/bin/env python3
"""Edge router daemon — RPi + ME25LS02 anchor (see AGENT_PROMPT.md).

Reads the anchor board's console stream over USB serial, parses it into
structured events, aggregates state, and serves it over HTTP. Optionally
publishes to MQTT. Stdlib + pyserial only; paho-mqtt is imported only when
a broker is configured.

Serial rules (learned the hard way on real hardware, do not "simplify"):
  * open the port ONCE and keep it — DTR toggling on open resets the board
  * writes are slow-fed one byte per 20 ms — the board's UART drops bursts
  * the stream carries ANSI colour, shell prompts and boot noise — strip it
  * USB drops happen; reconnect with backoff and count the board reboot
"""

import argparse
import base64
import configparser
import datetime
import io
import json
import math
import os
import queue
import random
from collections import deque
import re
import socket
import subprocess
import sys
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pf
import postest

# ── Parsing ──────────────────────────────────────────────────────────────────

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
PROMPT_RE = re.compile(r"pager:~\$\s*")

PATTERNS = [
    ("cs_distance",
     re.compile(r"I: distance: ifft ([\d.]+) m, phase_slope ([\d.]+) m, rtt ([\d.]+) m"),
     lambda m: {"ifft": float(m[1]), "phase_slope": float(m[2]), "rtt": float(m[3])}),
    ("lora_message",
     # ttl is optional: firmware before 2026-08-14 omits it, and the reply
     # sizing falls back to mesh-wide when it is absent.
     # 'from <src>' (2026-10-19) is the envelope origin: the only sender a
     # !TX / !MSG / !ACK line has. Optional too.
     re.compile(r"I: message \[(-?\d+) dBm / (-?\d+) dB(?: / ttl (\d+))?"
                r"(?: / from (\S+))?\]: (.*)"),
     lambda m: {"rssi": int(m[1]), "snr": int(m[2]),
                "ttl": int(m[3]) if m[3] else None,
                "src": m[4] if m[4] else None, "text": m[5].strip()}),
    ("lora_neighbour",
     re.compile(r'I: new neighbour "(.+?)"(?: \(reported rssi (-?\d+) dBm\))?'),
     lambda m: {"id": m[1], "rssi": int(m[2]) if m[2] else None}),
    ("lora_beacon",
     re.compile(r'I: <<< beacon from "(.+?)"(?: \(reported rssi (-?\d+) dBm\))?'),
     lambda m: {"id": m[1], "rssi": int(m[2]) if m[2] else None}),
    ("hb_tx",
     re.compile(r"I: >>> HB\t(\S+)(?:\trssi=(-?\d+))?(?:\tcs=([\d.]+))?"),
     lambda m: {"id": m[1], "rssi": int(m[2]) if m[2] else None,
                "cs": float(m[3]) if m[3] else None}),
    ("mesh_rx",
     re.compile(r'I: <<< mesh MHB "(.+?)" from 0x([0-9A-Fa-f]{1,4}) \(ttl (\d+), rssi (-?\d+)\)'),
     lambda m: {"id": m[1], "addr": int(m[2], 16), "ttl": int(m[3]), "rssi": int(m[4])}),
    ("mesh_msg_rx",
     re.compile(r"I: <<< mesh MSG #(\d+) from 0x([0-9A-Fa-f]{1,4}) "
                r"\(ttl (\d+), rssi (-?\d+)\): (.*)"),
     lambda m: {"id": int(m[1]), "addr": int(m[2], 16), "ttl": int(m[3]),
                "rssi": int(m[4]), "text": m[5].strip()}),
    ("mesh_msg_tx",
     re.compile(r"I: >>> mesh MSG #(\d+) -> 0x([0-9A-Fa-f]{1,4})"),
     lambda m: {"id": int(m[1]), "group": int(m[2], 16)}),
    ("mesh_ack",
     re.compile(r"I: <<< mesh ACK #(\d+) from 0x([0-9A-Fa-f]{1,4})"),
     lambda m: {"id": int(m[1]), "addr": int(m[2], 16)}),
    ("mesh_csr",
     re.compile(r"I: <<< mesh CSR from 0x([0-9A-Fa-f]{1,4}) \(ttl (\d+), rssi (-?\d+)\): "
                r"peer 0x([0-9A-Fa-f]{1,4}) ifft (-?\d+) ps (-?\d+) rtt (-?\d+)"),
     lambda m: {"addr": int(m[1], 16), "ttl": int(m[2]), "rssi": int(m[3]),
                "peer": int(m[4], 16),
                "ifft_cm": int(m[5]), "ps_cm": int(m[6]), "rtt_cm": int(m[7])}),
    ("mesh_tx",
     re.compile(r'I: >>> mesh MHB "(.+?)" -> 0x([0-9A-Fa-f]{1,4})'),
     lambda m: {"id": m[1], "group": int(m[2], 16)}),
    # The anchor's only mesh receive window opening (8 s). Logged so the
    # cadence can be checked from the event log - it must keep coming with
    # no reflector in range (fixed 2026-10-07).
    ("mesh_window",
     re.compile(r"I: sweep: mesh listening"),
     lambda m: {}),
    # The steps of a CS visit between 'cs peer' and the first distance, so a
    # visit that yields no distance shows where it stalled (2026-10-08).
    ("cs_setup",
     re.compile(r"I: ((?:security changed|MTU exchange success|Ranging Service discovered|"
                r"RAS feature bits|CS capability exchange completed|CS config \d+ created|"
                r"CS security enabled|CS procedures (?:enabled|disabled)|reflector found|"
                r"sweep result|sweep: releasing|tag mode|cs calibrated).*)"),
     lambda m: {"text": m[1].strip()}),
    ("ble_connected",
     re.compile(r"I: connected to (\S+ \(\w+\)) \(err 0x([0-9A-Fa-f]{2})\)"),
     lambda m: {"peer": m[1], "err": int(m[2], 16)}),
    ("cs_peer",
     # Sweep firmware names the reflector before the first measurement of a
     # visit ("CSR-P12" advertising); every distance line until the next one
     # of these belongs to that peer.
     re.compile(r"I: cs peer: (\S+)"),
     lambda m: {"peer": m[1]}),
    ("ble_disconnected",
     re.compile(r"I: disconnected \(reason 0x([0-9A-Fa-f]{2})\)"),
     lambda m: {"reason": int(m[1], 16)}),
    ("tx_fail",
     re.compile(r"E: transmit failed \(err (-?\d+)\): (.*)"),
     lambda m: {"err": int(m[1]), "line": m[2].strip()}),
    ("radio_unwedge",
     re.compile(r"radio IRQ latch cleared|radio wedged.*rebooting"),
     lambda m: {}),
    ("boot",
     re.compile(r"\*\*\* Booting nRF Connect SDK ([^*]+?) \*\*\*"),
     lambda m: {"ncs": m[1].strip()}),
    # The board's own !TM beacon (main.c tm_thread logs every one it sends):
    # our clock on air, for the frame log and our own row in /status clocks.
    ("tm_tx",
     re.compile(r"I: sent (!TM\t.+)$"),
     lambda m: {"text": m[1]}),
    # The board's answer to our `pager time` (shell_cmds.c cmd_time): taken
    # or kept (it holds a better clock) both mean the push arrived.
    ("time_ack",
     re.compile(r"^time(?: set: (\d+) ([GNP])|: kept\b)"),
     lambda m: {"epoch": int(m[1]) if m[1] else None, "src": m[2]}),
    ("sys_applied",
     re.compile(r"I: sweep retuned: (\d+) s connected / (\d+) s mesh gap"),
     lambda m: {"connected_s": int(m[1]), "gap_s": int(m[2])}),
    # Last: any warning or error the rules above did not claim. The board's
    # "mesh MSG send starved" / "send failed" lines live here - without them
    # a chat message that never left the board looks exactly like one the
    # far side missed.
    # Once a second during a visit whose CS procedures all die: too loud for
    # console_warn, but the ONLY sign of a radio-scheduling conflict (every
    # setup step succeeds and no distance ever comes, 2026-10-08 with a
    # phone attached to each node), so it keeps its own type.
    ("cs_abort",
     re.compile(r"W: all subevents in ranging counter (\d+) were aborted"),
     lambda m: {"counter": int(m[1])}),
    ("console_warn",
     re.compile(r"^([WE]): (?!all subevents in ranging counter)(.+)$"),
     lambda m: {"level": m[1], "text": m[2].strip()}),
]

# Text payloads of lora_message that are themselves structured.
CS_REPORT_RE = re.compile(
    r"CS ifft=(-?[\d.]+|-)m? ps=(-?[\d.]+|-)m? rtt=(-?[\d.]+|-)m?(?: min=(-?[\d.]+|-)m?)?(?: peer=(\S+))?")


def _num(s):
    return None if s == "-" else float(s)


def parse_line(raw_line):
    """One cleaned console line -> event dict, or None if it is noise."""
    line = PROMPT_RE.sub("", ANSI_RE.sub("", raw_line)).strip()
    if not line:
        return None
    for etype, rx, extract in PATTERNS:
        m = rx.search(line)
        if not m:
            continue
        ev = {"type": etype, "raw": line}
        ev.update(extract(m))
        if etype == "lora_message":
            r = CS_REPORT_RE.search(ev["text"])
            if r:
                ev["type"] = "cs_report"
                ev.update(ifft=_num(r[1]), phase_slope=_num(r[2]), rtt=_num(r[3]),
                          ifft_min=_num(r[4]) if r[4] else None, peer=r[5])
        return ev
    return None


class LineAssembler:
    """Byte stream -> cleaned lines. Tolerates binary boot noise."""

    def __init__(self):
        self._buf = b""

    def feed(self, data):
        self._buf += data
        while b"\n" in self._buf:
            chunk, self._buf = self._buf.split(b"\n", 1)
            yield chunk.decode("utf-8", "replace").replace("\r", "")


# ── State aggregation ────────────────────────────────────────────────────────

class State:
    def __init__(self, anchor_id):
        self._lock = threading.Lock()
        self.anchor_id = anchor_id
        # The anchor subscribes to its own mesh group, so every broadcast it
        # sends loops straight back as a local rx (rssi 0). Mirror the
        # firmware's id->address rule ("P10" -> 0x0010) so those self-echoes
        # can be told apart from real peers.
        try:
            self.self_addr = int(anchor_id[1:], 16)
        except ValueError:
            self.self_addr = None
        self.started = time.time()
        self.port_connected = False
        self.board_boots = 0
        self.cs_connected = False
        self.cs_peer = None            # reflector of the current sweep visit
        self.cs_peers = {}             # "P12" -> {"ifft","phase_slope","rtt","ts","n"}
        # Pairwise distances, the point of dual-role nodes: "P12|P13" ->
        # {"a","b","ifft","ps","rtt","ts","by","n"}. Keyed on the sorted pair
        # because distance is symmetric and both ends may report it.
        self.cs_matrix = {}
        self.space = json.loads(json.dumps(SPACE_DEFAULT))
        self.pos = {}                  # node -> {x, y, rms, n, ts, d:{anchor: m}}
        # (node, anchor) -> deque of (ts, metres): the fix uses their median
        self.range_hist = {}
        self.pf = {}                   # node -> pf.ParticleFilter
        self.postest = None            # postest.PosTest: the CEP50 test's recorder (set in main)
        self.pf_off = {}               # node -> since when the solver disagrees with it
        self.parked = {}
        self.parked_since = {}         # node -> (ts, x, y): the current parked episode
        self.move_alarm = {}           # node -> fixes running away from that episode
        self.kf = {}                   # node -> pf.Kalman2D smoothing the shown fixes for the screen
        # Calibration sessions (see calib_*): standing stations for one tag,
        # and the anchors' own SYS CALIB window.
        self.calib = {"tag": None, "stations": {}, "spots": {}, "active": None, "result": None,
                      "auto": {"until": 0, "pairs": [], "result": None}}
        self.trail = deque(maxlen=4000)   # (ts, node, x, y, rms, n)
        self.zone_in = {}              # node -> bool
        self.zone_events = deque(maxlen=60)
        self.zone_entries = 0
        self.sim_on = False
        self.sim_truth = None
        self.last_distance = None      # {"ifft":..,"ts":..}
        self.lora_neighbours = {}      # id -> {"rssi":..,"last_seen":..}
        self.mesh_peers = {}           # "0x0011" -> {"id":..,"rssi":..,"last_seen":..}
        self.mesh_cs = {}              # "0x0010" -> {"peer","ifft_cm","ps_cm","rtt_cm","ts"}
        self.gopher = {"rev": None, "count": 0, "ts": None, "busy": False,
                       "items": []}
        self.gopher_lock = threading.Lock()
        self.gq_serving = set()   # art_ids with an active/queued !GD stream
        self.gl_ts = 0.0          # last !GL answered — 30 s coalesce window
        self.gd_last = {}         # art_id -> [!GD lines] for !GN repair (v1.8)
        self.books = {"rev": None, "seq": None, "count": 0, "ts": None,
                      "items": []}
        self.bd_last = {}         # (book_id, page) -> [!BD lines] for !BN
        self.bq_serving = set()   # (book_id, page) streams in flight
        self.bl_ts = 0.0          # last !BL answered — 30 s coalesce
        self.alerts = []          # recent !AL broadcasts (newest first)
        self.alert_idle = threading.Event()
        # One L1 stream on the air at a time: a !BN repair overlapping a
        # !BQ full stream interleaves two senders into the firmware queue
        # and neither keeps its pacing (observed 2026-08-18).
        self.stream_lock = threading.Lock()
        # Router plane (v1.11): !RB beacons heard, and reply headers from
        # other routers (so a queued `*` reply can yield to them).
        self.routers = {}
        self.overheard = {}
        self.nav_until = 0.0      # §8a: channel reserved until (epoch s)
        self.nav_hold_sent = 0.0  # last `pager hold` push to firmware
        # Raw frame log (the rpi3 router's frame log, ported): every LoRa
        # line in or out, newest last, for the dashboard.
        self.frames = deque(maxlen=300)
        self.relay_transit = deque(maxlen=100)   # ts of relay-won arrivals
        self.relays = {}          # id -> !RS status (v1.17, opt-in)
        self.alert_idle.set()     # clear = an alert is preempting the channel
        self.baro = None          # {"hpa","temp_c","alt_m","ts"} from BMP390
        self.fans = {}            # "F00" -> {"duty","rpm","ts"} from !FS
        # Vehicles (!CAR, v1.23). Rows keep an arrival/departure log.
        self.cars = {}
        self.cars_dirty = False   # log changed -> persist (outside the lock)
        # Events derived here (car_in/out/hot) that the pump writes to the
        # JSONL/MQTT sinks after apply(); State itself holds no sinks.
        self.pending_events = []
        # PROTOCOL v1.24-v1.27 planes (2026-10-19)
        self.positions = {}        # id -> !POS row + arrival
        self.clocks = {}           # id -> !TM row + arrival
        # PROTOCOL §5 v1.31 host clock: when to push our NTP time to the
        # board next (set by port_open / boot), and what the last push did.
        self.clock_push_due = None
        self.clock_push_ack_by = None    # monotonic deadline for the board's answer
        self.clock_push_resend = False   # the pending push repeats one that went unanswered
        self.cal_table = None            # CalTable (v1.32 !CAL), set by main()
        self.cal_tx = {"lines": 0, "last_ts": None, "next_s": {}}
        self.clock_push = {"last_ts": None, "last_epoch": None, "synced": None,
                           "pushes": 0, "skipped": 0, "error": None,
                           "acked": None, "unacked": 0}
        self.probes = deque(maxlen=400)   # !TX rows heard (CSV export)
        self.sos = {}              # "id/alarm" -> !SOS row, copies counted
        self.amsgs = []            # ring: addressed messages heard / sent
        self.amsg_out = {}         # mid -> our !MSG in flight (resends)
        self.amsg_ack_q = []       # receipts we owe, each after a 4 x ToA hold
        self.amsg_shown = deque(maxlen=32)   # (src, mid) displayed once
        self.amsg_mid = 0          # per-sender counter, persisted (base36 on air)
        self.pongs = deque(maxlen=40)        # PING results, 4-field PONGs
        self.ping_seq = 0
        # A car beacons as "P01" (!CAR) but its HB and PONG carry a display
        # name ("CAR01"). hb name -> car id, learned from the PONG that
        # answers our addressed PING (or set by car_alias in the config).
        self.car_alias = {}
        self.ping_pending = {}    # seq -> (dst, ts) for addressed PINGs we sent
        self.repeat = {"text": None, "interval_s": 0, "enabled": False,
                       "sent": 0, "last_ts": None}
        self.radar = None         # {"targets":[{x_mm,y_mm,v_cms,res_mm}],"ts"}
        self.radar_subs = []      # SSE subscriber queues (radar_thread pushes)
        self.lora_messages = []        # ring of {"dir","text","rssi","snr","ts"}
        self.mesh_messages = []        # ring of {"dir","text","from","addr","rssi","ts"}
        self.counters = {}

    def add_message(self, direction, text, rssi=None, snr=None):
        with self._lock:
            self.lora_messages.append({"dir": direction, "text": text,
                                       "rssi": rssi, "snr": snr,
                                       "ts": time.time()})
            del self.lora_messages[:-50]

    def add_mesh_message(self, direction, text, addr=None, sender=None, rssi=None):
        with self._lock:
            msg = {"dir": direction, "text": text, "addr": addr, "from": sender,
                   "rssi": rssi, "ts": time.time()}
            if direction == "tx":
                # id arrives via the board's ">>> mesh MSG #n" line moments
                # later; acks fill in as receipts come back.
                msg["id"] = None
                msg["acks"] = []
            self.mesh_messages.append(msg)
            del self.mesh_messages[:-50]

    def note_frame(self, direction, line, rssi=None, snr=None, ttl=None):
        row = {"dir": direction, "line": line, "rssi": rssi,
               "snr": snr, "ttl": ttl, "ts": time.time()}
        if direction == "rx":
            row["hops"] = hop_label(line, ttl)
            if row["hops"] in ("1hop", "2hop"):
                # Firmware dedup (relay_seen_check) delivers only the FIRST
                # surviving copy, so a relayed arrival here means the relay
                # BEAT the direct path — this counts relay contribution,
                # not relay liveness (heltec-relay 전언, 2026-09-01).
                self.relay_transit.append(row["ts"])
        self.frames.append(row)

    CAR_LOG_KEEP = 20

    PONG_WINDOW_S = 12

    def note_pong(self, text, now, rssi=None, snr=None):
        """PONG<tab>seq<tab>name answering an addressed PING we sent: collect
        every name that answers within PONG_WINDOW_S; resolve_pongs() learns
        the alias only if exactly ONE name answered.

        Taking the first answer was wrong. Nodes that ignore the <dst> field
        (v1.21 defect — P10's own firmware and the fan both have it) answer
        a PING meant for someone else with the same seq. 2026-09-29: the fan
        answered a wake-up for P01 and was learned as the car, so the car
        card showed the fan's HB as "car alive" while the car itself was out
        of direct range."""
        p = text.split("\t")
        if len(p) < 3:
            return
        try:
            seq = int(p[1])
        except ValueError:
            return
        hit = self.ping_pending.get(seq)
        if not hit or now - hit[1] > self.PONG_WINDOW_S:
            return
        hit[2].add(p[2].strip())
        # §10 v1.26: a four-field PONG carries how our PING reached them.
        self.pongs.append({"seq": seq, "dst": hit[0], "from": p[2].strip(),
                           "rtt_s": round(now - hit[1], 1),
                           "rssi": rssi, "snr": snr,
                           "prssi": _i(p[3]) if len(p) >= 5 else None,
                           "psnr": _i(p[4]) if len(p) >= 5 else None, "ts": now})

    # ── v1.24-v1.27 planes ────────────────────────────────────────────────
    def _sys_line(self, text, ev, now):
        self.lora_messages.append({"dir": "sys", "text": text, "rssi": ev.get("rssi"),
                                   "snr": ev.get("snr"), "ts": now})
        del self.lora_messages[:-50]

    def note_plane(self, ev, now):
        """Position, time, field probe, SOS, addressed messages. Read-only
        telemetry except !MSG / !ACK, where this router is an endpoint
        (anchor_id) and owes receipts. 'src' is the envelope origin the
        board logs; older boards give None."""
        text, src = ev["text"], ev.get("src")
        hops = None if ev.get("ttl") is None else max(0, 3 - ev["ttl"])
        link = {"rssi": ev.get("rssi"), "snr": ev.get("snr"), "hops": hops, "ts": now}
        if text.startswith("!POS\t"):
            r = parse_pos(text)
            if r:
                self.positions[r["id"]] = dict(r, **link)
                self.pending_events.append(dict({"type": "pos"}, **r, **link))
        elif text.startswith("!TM\t"):
            r = parse_tm(text)
            if r and r["epoch"]:
                # offset = sender's clock minus ours at arrival; cosmetic
                self.clocks[r["id"]] = dict(r, **link, offset_s=round(r["epoch"] - now))
                self.pending_events.append(dict({"type": "tm"}, **r, **link))
        elif text.startswith("!TX\t"):
            r = parse_tx(text)
            if r:
                row = dict(r, **link, src=src or "?", ttl=ev.get("ttl"))
                self.probes.append(row)
                self.pending_events.append(dict({"type": "probe"}, **row))
        elif text.startswith("!SOS\t"):
            r = parse_sos(text)
            if r:
                key = f"{r['id']}/{r['alarm']}"
                s = self.sos.get(key)
                if s is None:
                    s = dict(r, first=now, copies=0)
                    self.sos[key] = s
                    self.pending_events.append(dict({"type": "sos"}, **r, **link))
                    self._sys_line(f"[SOS] {r['id']} alarm {r['alarm']}: {r['text']}", ev, now)
                s.update(r, copies=s["copies"] + 1, **link)
        elif text.startswith("!EM\t"):
            # §2 v1.26 SOS-profile announce. This router's radio (LLCC68)
            # cannot follow to SF12: logged, shown, not acted on.
            self._sys_line("[EM] " + text[4:64] + " - SOS 프로파일 전환 공지, 이 라우터(LLCC68)는 못 따라감", ev, now)
            self.pending_events.append(dict({"type": "em", "text": text}, **link))
        elif text.startswith("!MSG\t"):
            r = parse_msg(text)
            if not r:
                return
            for_us = r["dst"] == self.anchor_id
            if for_us and src:
                # §5 v1.27: every copy gets a receipt after 4 x ToA_rx, ttl
                # per §8 v1.22 - hops + 1, >= 2 when the message came in weak.
                weak = ((ev.get("rssi") is not None and ev["rssi"] < -95)
                        or (ev.get("snr") is not None and ev["snr"] < 5))
                ttl = min(3, max((hops or 0) + 1, 2 if weak else 1))
                hold = 4 * toa_ms(len(text.encode()) + 16) / 1000.0
                self.amsg_ack_q.append({"dst": src, "mid": r["mid"], "due": now + hold, "ttl": ttl})
            key = (src, r["mid"])
            if key in self.amsg_shown:
                return  # a resend: receipted again above, shown once
            self.amsg_shown.append(key)
            row = dict({"dir": "rx" if for_us else "heard", "src": src or "?",
                        "dst": r["dst"], "mid": r["mid"], "text": r["text"]}, **link)
            self.amsgs.append(row)
            del self.amsgs[:-50]
            self.pending_events.append(dict({"type": "amsg"}, **row))
        elif text.startswith("!ACK\t"):
            r = parse_ack(text)
            if r and r["dst"] == self.anchor_id:
                o = self.amsg_out.get(r["mid"])
                if o is not None:
                    o["state"] = "acked"
                    self._amsg_row(r["mid"], state="acked", ack_from=src or "?", acked_ts=now)
                    self.pending_events.append({"type": "amsg_acked", "mid": r["mid"],
                                                "dst": o["dst"], "from": src, "tries": o["tries"],
                                                "ts": now})

    def _amsg_row(self, mid, **kw):
        for m in reversed(self.amsgs):
            if m["dir"] == "tx" and m["mid"] == mid:
                m.update(kw)
                return

    def amsg_send(self, dst, text, now):
        """Queue one addressed message (v1.27): the sender thread transmits
        it up to AMSG_SENDS times, one rtt_max apart, until an !ACK."""
        if len(text.encode("utf-8")) > AMSG_TEXT_MAX:
            raise ValueError("amsg > 40 B")
        self.amsg_mid = (self.amsg_mid % (36 ** 4 - 1)) + 1
        mid = b36(self.amsg_mid)
        line = f"!MSG\t{dst}\t{mid}\t{text}"
        toa = toa_ms(len(line.encode("utf-8")) + 16) / 1000.0
        # there and back over two hops on the 2R-slot directed grid + the ACK hold
        rtt = 2 * (2 + 4.5 * (2 * AMSG_GRID_R - 1)) * toa + 4 * toa
        self.amsg_out[mid] = {"mid": mid, "dst": dst, "line": line, "tries": 0,
                              "next": now, "rtt": rtt, "toa": toa, "state": "sending"}
        self.amsgs.append({"dir": "tx", "src": self.anchor_id, "dst": dst, "mid": mid,
                           "text": text, "ts": now, "state": "sending", "tries": 0})
        del self.amsgs[:-50]
        return mid

    def amsg_tick(self, now):
        """What the sender thread must put on air now: receipts whose hold
        elapsed, and messages due for a (re)send. Also times messages out."""
        out = []
        due, self.amsg_ack_q = [a for a in self.amsg_ack_q if a["due"] <= now], \
            [a for a in self.amsg_ack_q if a["due"] > now]
        for a in due:
            out.append((f"!ACK\t{a['dst']}\t{a['mid']}", a["ttl"]))
        for mid, o in list(self.amsg_out.items()):
            if o["state"] != "sending":
                if now - o.get("done", now) > 600:
                    del self.amsg_out[mid]   # late ACKs still land within this
                continue
            if now < o["next"]:
                continue
            if o["tries"] >= AMSG_SENDS:
                o["state"], o["done"] = "undelivered", now
                self._amsg_row(mid, state="undelivered")
                self.pending_events.append({"type": "amsg_undelivered", "mid": mid,
                                            "dst": o["dst"], "tries": o["tries"], "ts": now})
                continue
            o["tries"] += 1
            # backoff: FNV1a(src) mod 8 x ToA + random(0 .. ToA)
            import random
            o["next"] = now + o["rtt"] + (fnv1a(self.anchor_id) % 8) * o["toa"] + random.random() * o["toa"]
            self._amsg_row(mid, tries=o["tries"], last_tx=now)
            out.append((o["line"], 3))
        return out

    def resolve_pongs(self, now):
        for seq, (dst, sent, names) in list(self.ping_pending.items()):
            if now - sent <= self.PONG_WINDOW_S:
                continue
            del self.ping_pending[seq]
            names.discard("")
            if len(names) != 1:
                continue            # nobody, or ambiguous: learn nothing
            name = names.pop()
            # A single answer is still not proof: with the car out of range,
            # the fan alone answered. So a car keeps the first name it was
            # learned under; only the config (car_alias) can change it.
            if any(v == dst for v in self.car_alias.values()):
                continue
            self.car_alias[name] = dst
            self.cars_dirty = True
            # Before we knew the name, a sleeping car's !CAR kept a row under
            # its car id. One node, one row: fold it into the HB name's.
            old = self.lora_neighbours.pop(dst, None)
            if old:
                n = self.lora_neighbours.setdefault(name, {})
                if old.get("last_seen", 0) > n.get("last_seen", 0):
                    n.update(old)

    # A parked car beacons every 180 s asleep, 300 s awake. Three missed
    # beacons of the slower kind = it stopped: flat battery, or out of radio
    # reach (the relay is the only path from the garage). The record keeps
    # the last voltage and link so the two can be told apart afterwards.
    CAR_SILENT_S = 3 * 300 + 60

    def check_cars(self, now):
        for cid, c in self.cars.items():
            if not c.get("parked") or c.get("silent_since") or now - c["ts"] < self.CAR_SILENT_S:
                continue
            c["silent_since"] = c["ts"]
            d = {"ts": c["ts"], "last_mv": c.get("vbat_mv"), "last_pct": c.get("pct"),
                 "temp": c.get("temp"), "hops": c.get("hops"), "rssi": c.get("rssi"),
                 "up_s": c.get("up_s")}
            c["deaths"] = (c.get("deaths", []) + [d])[-20:]
            self.pending_events.append(dict({"type": "car_silent", "car": cid}, **d))
            self.cars_dirty = True

    def note_car(self, ev, now):
        """Observe only: an unauthenticated telemetry beacon triggers nothing.
        Firmware dedup (relay_seen_check, src+pktid) hands us one copy per
        beacon even though it flies at ttl 3, so every call is one beacon."""
        c = parse_car(ev["text"])
        if c is None or not c["id"]:
            return
        cid = c["id"]
        prev = self.cars.get(cid, {})
        ttl = ev.get("ttl")
        row = dict(c, hops=(3 - int(ttl)) if ttl is not None else None,
                   rssi=ev.get("rssi"), snr=ev.get("snr"), ts=now,
                   beacons=prev.get("beacons", 0) + 1,
                   log=list(prev.get("log", [])),
                   parked_since=prev.get("parked_since"),
                   left_at=prev.get("left_at"),
                   hb_ts=prev.get("hb_ts"), hb_rssi=prev.get("hb_rssi"),
                   vmin=prev.get("vmin"), vmin_ts=prev.get("vmin_ts"),
                   silent_since=None, deaths=list(prev.get("deaths", [])))
        # Lowest battery reading while PARKED (driving is charging voltage,
        # useless for the discharge curve). This is the calibration anchor:
        # the last number a car sends before it stops is the closest we get
        # to its brown-out voltage.
        if row["parked"] and row["vbat_mv"] is not None and (
                row["vmin"] is None or row["vbat_mv"] < row["vmin"]):
            row["vmin"], row["vmin_ts"] = row["vbat_mv"], now
            self.cars_dirty = True
        if prev.get("silent_since"):
            gap = now - prev["silent_since"]
            self.pending_events.append({"type": "car_back", "car": c["id"],
                                        "silent_s": round(gap), "vbat_mv": row["vbat_mv"]})
            if row["deaths"]:
                row["deaths"][-1]["back_ts"] = now
                row["deaths"][-1]["back_mv"] = row["vbat_mv"]
            self.cars_dirty = True
        self.pending_events.append({"type": "car_vbat", "car": c["id"], "state": row["state"],
                                    "flags": row["flags"], "vbat_mv": row["vbat_mv"],
                                    "temp_c": row["temp"], "hops": row["hops"],
                                    "rssi": row["rssi"], "up_s": row["up_s"], "t": now})
        del row["id"]
        # A transition is the event; the first sighting is not one — we
        # know the state, not when it began.
        if prev and row["parked"] != prev.get("parked"):
            kind = "in" if row["parked"] else "out"
            row["log"] = (row["log"] + [{"ts": now, "event": kind}])[-self.CAR_LOG_KEEP:]
            if row["parked"]:
                row["parked_since"] = now
            else:
                row["left_at"] = now
            self.pending_events.append({"type": "car_" + kind, "car": cid,
                                        "temp_c": row["temp"], "vbat_mv": row["vbat_mv"]})
            self.cars_dirty = True
        elif not prev:
            self.cars_dirty = True
        if row["hot"] and not prev.get("hot"):
            # The one warning a parked LiPo gives before it is a fire.
            self.pending_events.append({"type": "car_hot", "car": cid,
                                        "temp_c": row["temp"], "hum": row["hum"],
                                        "vbat_mv": row["vbat_mv"], "rssi": row["rssi"]})
        self.pending_events.append(dict({"type": "car", "car": cid},
                                        **{k: row[k] for k in ("state", "flags", "temp",
                                                               "hum", "vbat_mv", "pct",
                                                               "hops", "rssi")}))
        self.cars[cid] = row
        # A sleeping car sends no HB, only !CAR every 180 s — count that as
        # being heard, or it ages out of the neighbour table while asleep.
        hb_name = next((k for k, v in self.car_alias.items() if v == cid), cid)
        n = self.lora_neighbours.setdefault(hb_name, {})
        n["last_seen"] = now
        n["via"] = "!CAR"
        if ev.get("rssi") is not None:
            n["rssi"] = ev["rssi"]

    def note_pair(self, by, peer, ifft, ps, rtt, now, ifft_min=None):
        """One measured pair. `by` measured `peer`; metres or None. `ifft_min`
        is the visit's lowest procedure (firmware from 2026-11-05), kept for
        the record; the fix uses the visit median."""
        if not by or not peer or by == peer or peer in ("?", "P00"):
            return
        a, b = sorted((by, peer))
        m = self.cs_matrix.setdefault(a + "|" + b, {"a": a, "b": b, "n": 0})
        m.update(ifft=ifft, ps=ps, rtt=rtt, ifft_min=ifft_min, ts=now, by=by, n=m["n"] + 1)
        if self.postest is not None:
            # The positioning test records every range of its tag while a
            # spot is being collected - before any gate below, so a failed
            # estimate is on the record too.
            self.postest.feed(by, peer, ifft, ps, rtt, ifft_min, now)
        anchors = self.space["anchors"]
        # A negative range is the estimator failing, not a place: kept in the
        # matrix above for the record, never used for a fix or calibration.
        if ifft is None or ifft <= 0:
            return
        if (by in anchors) and (peer in anchors):
            if now <= self.calib["auto"]["until"]:
                self.calib["auto"]["pairs"].append((a, b, ifft, now))
            return
        if (by in anchors) != (peer in anchors):
            node, aid = (peer, by) if by in anchors else (by, peer)
            h = self.range_hist.setdefault((node, aid), deque(maxlen=RANGE_HIST_N))
            # The mesh uplink repeats one visit's result every heartbeat:
            # an identical value within a minute is that, not a new reading.
            if not (h and h[-1][1] == ifft and now - h[-1][0] < 60):
                h.append((now, ifft, ifft_min))
                if ifft >= RANGE_MIN_M and aid in anchors:
                    sp = self.space
                    f = self.pf.get(node)
                    if f is not None and f.t is not None and now - f.t > sp["fresh_s"]:
                        f = None   # unheard this long: start over, it was carried
                    if f is None:
                        f = self.pf[node] = pf.ParticleFilter(
                            sp["w"], sp["h"], sp["anchor_z"] - sp["tag_z"], n=PF_PARTICLES,
                            seed=zlib.crc32(node.encode()))   # reproducible replays
                    f.predict(now)
                    f.update(*anchors[aid], self.range_correct(node, aid, ifft))
                act = self.calib["active"]
                if act and node == act["tag"] and now <= act["until"]:
                    self.calib["stations"].setdefault(act["station"], []).append((aid, ifft))
            self.locate(node, now)

    def range_correct(self, node, aid, m):
        """Measured -> corrected metres: the tag's range model (scale and
        offset from calibration at known spots), then the per-anchor offset."""
        mdl = self.space.get("range_model", {}).get(node)
        if mdl:
            m = (m - mdl["c"]) / mdl["k"]
        return m - self.range_offset_m(node, aid)

    def locate(self, node, now):
        """Re-solve one node. The particle filter (pf.py; fed one range at
        a time in note_pair) carries velocity across the gaps and decides
        whether the tag is parked. Shown: while moving, the filter; while
        parked on the slow tour (one range every few seconds), the batch
        solver over the ranges since the tag stopped - per anchor the low
        quartile (multipath only ever reads long), which beats 500 particles
        fed one arc at a time; with dense readings (the fast mode, anything
        over PF_DENSE_N a minute) the filter also when parked. The short-
        window solver fix rides along as `raw`."""
        sp = self.space
        prev = self.pos.get(node)
        guess = (prev["x"], prev["y"]) if prev else None
        prefer = (prev.get("dropped") or [None])[-1] if prev else None
        f = self.pf.get(node)
        est = f.estimate() if f else None
        # A parked episode: since when the filter's position has stayed
        # within PARKED_SPAN_M of where the episode began. (The filter's own
        # parked/moving weights are no motion detector: particles that walk
        # to the new spot and stop there are parked too.)
        ep = self.parked_since.get(node)
        if est is not None and est["n"] >= 3:
            away = ep is not None and math.hypot(est["x"] - ep[1], est["y"] - ep[2]) > PARKED_SPAN_M
            self.move_alarm[node] = self.move_alarm.get(node, 0) + 1 if away else 0
            if ep is None or self.move_alarm[node] >= 2:   # twice: one garbage read is not a move
                ep = self.parked_since[node] = (now, est["x"], est["y"])
                self.move_alarm[node] = 0
        parked = ep is not None and now - ep[0] >= PARKED_MIN_S

        def solve(win, min_n=1):
            ranges, used = [], {}
            for aid, (ax, ay) in sp["anchors"].items():
                h = self.range_hist.get((node, aid))
                vals = [e[1] for e in (h or ()) if now - e[0] <= win and e[1] >= RANGE_MIN_M]
                if len(vals) < min_n:
                    continue
                d = self.range_correct(node, aid, _q(vals, RANGE_Q))
                ranges.append((aid, ax, ay, d))
                used[aid] = round(d, 2)
            fx = solve_xy_robust(ranges, sp["w"], sp["h"], sp["anchor_z"] - sp["tag_z"],
                                 guess, max_slant(sp), prefer_drop=prefer)
            return fx, ranges, used

        fix, ranges, used = solve(sp["fresh_s"])
        rx, ry, rms, dropped = fix if fix else (None, None, None, [])
        if fix is not None and f is not None:
            # The solver's fix re-seeds the cloud while it is young (a few
            # ranges from a room-wide prior leave it coarse), and once the
            # two have disagreed for PF_RESEED_S without a break: a cloud
            # that collapsed somewhere wrong. (Not sooner: right after a
            # real move the solver's window still blends old and new, and
            # the filter is the one that is right.)
            far = math.hypot(est["x"] - rx, est["y"] - ry) > PF_RESEED_M
            since = self.pf_off.get(node)
            if not far:
                self.pf_off.pop(node, None)
            elif since is None:
                self.pf_off[node] = since = now
            if (est["n"] < PF_YOUNG_N and not f.seeded) or (far and now - since >= PF_RESEED_S):
                f.seed_around(rx, ry, max(rms, 0.3))
                for _, ax, ay, d in ranges:      # condition the new cloud on what we know
                    f.update(ax, ay, d)
                self.pf_off.pop(node, None)
                est = f.estimate()
        dense = sum(1 for aid in sp["anchors"]
                    for e in (self.range_hist.get((node, aid)) or ()) if now - e[0] <= 60) >= PF_DENSE_N
        long_fix = None
        if parked and not dense:
            # Two readings per anchor at least: a quartile of one is the one.
            long_fix, lranges, lused = solve(min(now - ep[0], PARKED_FRESH_S), min_n=2)
        # Under three ranges the filter's cloud is still an arc: its mean
        # says nothing. The solver needs three as well, so nothing is shown.
        if long_fix is not None:
            x, y, sd, _ = long_fix
            ranges, used, dropped = lranges, lused, long_fix[3]
            # A parked tag's dot must not hop: the batch fix drifts as its
            # window fills, and takes over from the filter in one step.
            if prev is not None:
                dx, dy = x - prev["x"], y - prev["y"]
                dd = math.hypot(dx, dy)
                if dd > PARKED_STEP_M:
                    x = prev["x"] + dx * PARKED_STEP_M / dd
                    y = prev["y"] + dy * PARKED_STEP_M / dd
        elif est is not None and est["n"] >= 3:
            x, y, sd = est["x"], est["y"], est["sd"]
        elif fix is not None:
            x, y, sd = rx, ry, rms
        else:
            if prev is not None:
                prev["d"] = used
            return
        self.parked[node] = parked
        self.pos[node] = {"x": round(x, 2), "y": round(y, 2), "rms": round(sd, 2),
                          "n": len(ranges) - len(dropped), "ts": now, "d": used,
                          "dropped": dropped,
                          "raw": [round(rx, 2), round(ry, 2)] if fix else None,
                          "parked": parked,
                          "v": [round(est["vx"], 2), round(est["vy"], 2)] if est else [0.0, 0.0],
                          "pf_n": est["n"] if est else 0}
        self.kf.setdefault(node, pf.Kalman2D(sp["w"], sp["h"])).update(now, x, y, sd)
        self.trail.append((now, node, round(x, 2), round(y, 2), round(sd, 2), len(ranges)))
        # Danger zone with hysteresis: in when inside, out only when clearly
        # outside, so a fix jittering on the line does not flicker.
        x1, y1, x2, y2 = sp["zone"]
        x1, x2 = min(x1, x2), max(x1, x2)
        y1, y2 = min(y1, y2), max(y1, y2)
        was = self.zone_in.get(node, False)
        m = ZONE_HYST_M if was else 0.0
        inside = (x1 - m) <= x <= (x2 + m) and (y1 - m) <= y <= (y2 + m)
        if inside != was:
            self.zone_in[node] = inside
            if inside:
                self.zone_entries += 1
            e = {"ts": now, "node": node, "event": "enter" if inside else "exit",
                 "x": round(x, 2), "y": round(y, 2), "n": self.zone_entries}
            self.zone_events.append(e)
            self.pending_events.append(dict(e, type="zone_" + e["event"]))

    def pos_live(self, now):
        """Each shown tag's smooth position at `now`: the Kalman filter over
        its fixes, predicted a couple of seconds at most past the last one.
        What to draw between readings, at any frame rate."""
        out = {}
        for node, k in self.kf.items():
            p = self.pos.get(node)
            if p and now - p["ts"] < 60:
                x, y, vx, vy = k.at(now)
                out[node] = {"x": round(x, 2), "y": round(y, 2),
                             "vx": round(vx, 2), "vy": round(vy, 2)}
        return out

    # ── Calibration (room positioning) ───────────────────────────────────
    def range_offset_m(self, node, aid):
        """What to subtract from `node`'s raw range to anchor `aid`: the
        standing calibration for that tag if there is one, else the anchor's
        own bias from SYS CALIB."""
        sp = self.space
        per_tag = sp.get("offset_cm", {}).get(node)
        if per_tag is not None or node in sp.get("range_model", {}):
            return (per_tag or {}).get(aid, 0) / 100.0
        return sp.get("bias_cm", {}).get(aid, 0) / 100.0

    def calib_mark(self, tag, anchor, dur_s, now, x=None, y=None):
        """Start collecting for `tag` standing under `anchor`, or at (x, y) -
        any spot whose position is known. A station is keyed by the anchor
        id or by its coordinates."""
        sp = self.space
        if anchor:
            if anchor not in sp["anchors"]:
                raise ValueError(f"anchor: one of {sorted(sp['anchors'])}")
            key, (x, y) = anchor, sp["anchors"][anchor]
        else:
            if x is None or y is None or not (0 <= x <= sp["w"] and 0 <= y <= sp["h"]):
                raise ValueError(f"x, y: inside the room, 0..{sp['w']} x 0..{sp['h']}")
            key = f"{x:.2f},{y:.2f}"
        if self.calib["tag"] not in (None, tag):
            self.calib["stations"] = {}      # a different tag starts over
            self.calib["spots"] = {}
        self.calib["tag"] = tag
        self.calib["stations"].pop(key, None)
        self.calib["spots"][key] = (x, y)
        self.calib["active"] = {"tag": tag, "anchor": anchor, "station": key,
                                "x": x, "y": y, "until": now + dur_s}
        return self.calib["active"]["until"]

    def calib_status(self, now):
        act = self.calib["active"]
        if act and now > act["until"]:
            self.calib["active"] = act = None
        st = {}
        keys = list(self.space["anchors"]) + [k for k in self.calib["stations"]
                                              if k not in self.space["anchors"]]
        for key in keys:
            smp = self.calib["stations"].get(key, [])
            x, y = self.calib["spots"].get(key, self.space["anchors"].get(key, (None, None)))
            st[key] = {"n": len(smp), "anchors": len({a for a, _ in smp}),
                       "done": len({a for a, _ in smp}) >= 3, "x": x, "y": y}
        tag = self.calib["tag"]
        au = self.calib["auto"]
        return {"tag": tag,
                "active": dict(act, left_s=int(act["until"] - now)) if act else None,
                "stations": st,
                "offset_cm": self.space.get("offset_cm", {}).get(tag, {}) if tag else {},
                "range_model": self.space.get("range_model", {}).get(tag) if tag else None,
                "bias_cm": self.space.get("bias_cm", {}),
                "result": self.calib["result"],
                "auto": {"left_s": max(0, int(au["until"] - now)),
                         "pairs": len(au["pairs"]), "result": au["result"]}}

    def calib_solve(self, now):
        """Stations -> offsets for the tag; saved into space. Needs two
        stations: one only pins its own corner."""
        tag = self.calib["tag"]
        done = {a: v for a, v in self.calib["stations"].items()
                if len({x for x, _ in v}) >= 3}
        if not tag or len(done) < 2:
            raise ValueError(f"{len(done)} station(s) with 3+ anchors heard; need 2 or more")
        r = calib_station_solve(self.space, done, self.calib["spots"])
        r["tag"] = tag
        r["ts"] = now
        self.space.setdefault("offset_cm", {})[tag] = r["offset_cm"]
        self.space.setdefault("range_model", {})[tag] = r["model"]
        for k in [k for k in self.range_hist if k[0] == tag]:
            del self.range_hist[k]          # taken under the old correction
        self.pf.pop(tag, None)
        self.calib["result"] = r
        return r

    def calib_clear(self, tag=None, bias=False):
        """Start over for `tag`: its stations, its offsets and the ranges it
        has already reported (they were taken under whatever was wrong).
        bias=True also drops the anchors' SYS CALIB biases."""
        tag = tag or self.calib["tag"]
        self.calib.update(stations={}, active=None, result=None)
        self.calib["spots"] = {}
        if tag:
            self.space.get("offset_cm", {}).pop(tag, None)
            self.space.get("range_model", {}).pop(tag, None)
            for k in [k for k in self.range_hist if k[0] == tag]:
                del self.range_hist[k]
            self.pf.pop(tag, None)
            self.kf.pop(tag, None)
            self.parked.pop(tag, None)
            self.parked_since.pop(tag, None)
        if bias:
            self.space["bias_cm"] = {}
            self.calib["auto"]["result"] = None

    def calib_auto_start(self, dur_s, now):
        self.calib["auto"] = {"until": now + dur_s, "pairs": [], "result": None}

    def calib_auto_solve(self, now):
        r = calib_anchor_solve(self.space, [(a, b, m) for a, b, m, _ in self.calib["auto"]["pairs"]])
        r["ts"] = now
        if r.get("bias_cm"):
            self.space["bias_cm"] = r["bias_cm"]
        self.calib["auto"]["result"] = r
        return r

    def apply(self, ev):
        now = time.time()
        with self._lock:
            if self.ping_pending:
                self.resolve_pongs(now)
            self.counters[ev["type"]] = self.counters.get(ev["type"], 0) + 1
            t = ev["type"]
            if t == "boot":
                self.board_boots += 1
                self.cs_connected = False
                # The board's clock lives in RAM: hand it ours again.
                self.clock_push_due = time.monotonic()
                self.clock_push_ack_by, self.clock_push_resend = None, False
            elif t == "port_open":
                self.clock_push_due = time.monotonic()
                self.clock_push_ack_by, self.clock_push_resend = None, False
            elif t == "time_ack":
                self.clock_push_ack_by = None
                self.clock_push.update(acked=True, unacked=0)
            elif t == "tm_tx":
                self.note_frame("tx", ev["text"], ttl=3)
                r = parse_tm(ev["text"])
                if r and r["epoch"]:
                    self.clocks[r["id"]] = dict(r, rssi=None, snr=None, hops=0, ts=now,
                                                offset_s=round(r["epoch"] - now), own=True)
            elif t == "cs_distance":
                self.cs_connected = True
                self.last_distance = {"ifft": ev["ifft"], "phase_slope": ev["phase_slope"],
                                      "rtt": ev["rtt"], "ts": now,
                                      "peer": self.cs_peer}
                if self.cs_peer:
                    p = self.cs_peers.setdefault(self.cs_peer, {"n": 0})
                    p.update(ifft=ev["ifft"], phase_slope=ev["phase_slope"],
                             rtt=ev["rtt"], ts=now, n=p["n"] + 1)
                    self.note_pair(self.anchor_id, self.cs_peer, ev["ifft"],
                                   ev["phase_slope"], ev["rtt"], now)
            elif t == "cs_peer":
                self.cs_peer = ev["peer"]
            elif t == "ble_connected" and ev.get("err") == 0:
                self.cs_connected = True
            elif t == "ble_disconnected":
                self.cs_connected = False
            elif t in ("lora_neighbour", "lora_beacon"):
                cid = self.car_alias.get(ev["id"])
                if cid and cid in self.cars:
                    self.cars[cid]["hb_ts"] = now
                    if ev.get("rssi") is not None:
                        self.cars[cid]["hb_rssi"] = ev["rssi"]
                n = self.lora_neighbours.setdefault(ev["id"], {})
                n["last_seen"] = now
                if ev.get("rssi") is not None:
                    n["rssi"] = ev["rssi"]
            elif t == "lora_message":
                self.note_frame("rx", ev["text"], ev.get("rssi"),
                                ev.get("snr"), ev.get("ttl"))
                # [SOF]/[EOF] are chunking frame markers, not content — they
                # still land in the JSONL event log, just not in the chat.
                # L1 system lines ('!'-prefixed, protocol v1.3) never enter
                # the chat either; the dashboard is an endpoint too.
                if ev["text"].startswith("PONG\t"):
                    self.note_pong(ev["text"], now, ev.get("rssi"), ev.get("snr"))
                if ev["text"].startswith("!"):
                    if ev["text"].startswith("!CAR\t"):
                        self.note_car(ev, now)
                    if ev["text"].startswith(("!POS\t", "!TM\t", "!TX\t", "!SOS\t",
                                              "!MSG\t", "!ACK\t", "!EM\t")):
                        self.note_plane(ev, now)
                    # !CSA\t<tag>\t<anchor>:<m>... — one round of a tag's
                    # anchor tour (room positioning). Every item is a pair.
                    if ev["text"].startswith("!CSA\t"):
                        p = ev["text"].split("\t")
                        for item in p[2:]:
                            aid, _, m = item.strip().partition(":")
                            m, _, mn = m.partition("/")    # <median>[/<min of the visit>]
                            try:
                                self.note_pair(p[1].strip(), aid, float(m), None, None, now,
                                               ifft_min=float(mn) if mn else None)
                            except ValueError:
                                pass
                    # !FS\t<id>\t<duty>\t<rpm> — fan status broadcast
                    if ev["text"].startswith("!FS\t"):
                        p = ev["text"].split("\t")
                        if len(p) >= 4:
                            try:
                                self.fans.setdefault(p[1].strip(), {}).update(
                                    {"duty": int(p[2]), "rpm": int(p[3]),
                                     "ts": now})
                            except ValueError:
                                pass
                    # !FO\t<id>\tUP\t<ip> | !FO\t<id>\tDOWN — OTA window
                    # (v1.18). While UP the fan clamps itself to 0 %, so a
                    # stopped fan next to an UP row is the design, not a
                    # fault. The window self-expires (15 min in the current
                    # firmware); no disarm verb exists on air.
                    if ev["text"].startswith("!FO\t"):
                        p = ev["text"].split("\t")
                        if len(p) >= 3:
                            self.fans.setdefault(p[1].strip(), {})["ota"] = {
                                "state": p[2].strip().upper(),
                                "ip": p[3].strip() if len(p) > 3 else None,
                                "ts": now}
                    # !FH\t<id>\tSTART|ABORT|DONE\t<detail> — PWM-pin hunt
                    # progress (v1.18), a commissioning aid.
                    if ev["text"].startswith("!FH\t"):
                        p = ev["text"].split("\t")
                        if len(p) >= 3:
                            self.fans.setdefault(p[1].strip(), {})["hunt"] = {
                                "phase": p[2].strip().upper(),
                                "detail": p[3].strip() if len(p) > 3 else "",
                                "ts": now}
                    # !RS\t<id>\t<up_s>\t<heard>\t<fwd>\t<drop> — relay
                    # status (v1.17, opt-in). The one frame a relay may
                    # originate; ttl=1, so any arrival is direct.
                    if ev["text"].startswith("!RS\t"):
                        p = ev["text"].split("\t")
                        if len(p) >= 6:
                            try:
                                self.relays[p[1].strip()] = {
                                    "up_s": int(p[2]), "heard": int(p[3]),
                                    "fwd": int(p[4]), "drop": int(p[5]),
                                    "rssi": ev.get("rssi"), "ts": now}
                            except ValueError:
                                pass
                elif ev["text"] not in ("[SOF]", "[EOF]"):
                    self.lora_messages.append({"dir": "rx", "text": ev["text"],
                                               "rssi": ev.get("rssi"),
                                               "snr": ev.get("snr"), "ts": now})
                    del self.lora_messages[:-50]
            elif t == "sys_applied":
                # the anchor's own confirmation that a SYS command took effect
                self.lora_messages.append({
                    "dir": "sys",
                    "text": f"[SYS] 앵커 적용됨 - 연결 {ev['connected_s']}s / "
                            f"메시 갭 {ev['gap_s']}s",
                    "rssi": None, "snr": None, "ts": now})
                del self.lora_messages[:-50]
            elif t == "mesh_rx":
                if ev["addr"] == self.self_addr:
                    pass  # own-group loopback, not a peer
                else:
                    key = "0x%04X" % ev["addr"]
                    self.mesh_peers[key] = {"id": ev["id"], "rssi": ev["rssi"],
                                            "ttl": ev["ttl"], "last_seen": now}
            elif t == "mesh_msg_rx":
                # Own broadcasts loop back through the group subscription;
                # the tx bubble already shows them, so skip the echo.
                if ev["addr"] != self.self_addr:
                    key = "0x%04X" % ev["addr"]
                    sender = self.mesh_peers.get(key, {}).get("id")
                    self.mesh_messages.append({"dir": "rx", "text": ev["text"],
                                               "addr": key, "from": sender,
                                               "rssi": ev.get("rssi"), "ts": now})
                    del self.mesh_messages[:-50]
            elif t == "mesh_msg_tx":
                # The board assigned this id to the tx we queued moments ago.
                for m in reversed(self.mesh_messages):
                    if m["dir"] == "tx" and m.get("id") is None:
                        m["id"] = ev["id"]
                        break
            elif t == "mesh_ack":
                key = "0x%04X" % ev["addr"]
                who = self.mesh_peers.get(key, {}).get("id") or key
                for m in reversed(self.mesh_messages):
                    if m["dir"] == "tx" and m.get("id") == ev["id"]:
                        if who not in m["acks"]:
                            m["acks"].append(who)
                        break
            elif t == "cs_report":
                # "CS ifft=.. ps=.. rtt=.. peer=Pxx" after every visit, from
                # the measurer in the envelope ('from', 2026-10-19 boards).
                if ev.get("src") and ev.get("peer"):
                    self.note_pair(ev["src"], ev["peer"], ev.get("ifft"),
                                   ev.get("phase_slope"), ev.get("rtt"), now,
                                   ifft_min=ev.get("ifft_min"))
            elif t == "mesh_csr":
                # CS uplink over the mesh — the anchor's own report arrives as
                # group loopback, remote measurers arrive over the air. Keep
                # them all: this is the collection plane.
                key = "0x%04X" % ev["addr"]
                self.mesh_cs[key] = {"peer": "0x%04X" % ev["peer"],
                                     "ifft_cm": ev["ifft_cm"],
                                     "ps_cm": ev["ps_cm"],
                                     "rtt_cm": ev["rtt_cm"], "ts": now}
                # The node id is the address in hex behind a role letter
                # ("P12" <-> 0x0012, mesh_stub.c own_addr). 0xFFFF = no value.
                cm = lambda v: None if v in (None, -1, 0xFFFF) else v / 100.0
                if ev["peer"]:
                    self.note_pair("P%02X" % ev["addr"], "P%02X" % ev["peer"],
                                   cm(ev["ifft_cm"]), cm(ev["ps_cm"]),
                                   cm(ev["rtt_cm"]), now)

    def snapshot(self):
        with self._lock:
            return {
                "anchor_id": self.anchor_id,
                "uptime_s": int(time.time() - self.started),
                "port_connected": self.port_connected,
                "board_boots": self.board_boots,
                "cs": {"connected": self.cs_connected, "last": self.last_distance,
                       "peer": self.cs_peer, "peers": self.cs_peers},
                "lora_neighbours": self.lora_neighbours,
                "frames": list(self.frames)[-120:],
                "routers": self.routers,
                "relays": self.relays,
                "relay_transit": {
                    "count_10m": sum(1 for t in self.relay_transit
                                     if time.time() - t < 600),
                    "last_ts": self.relay_transit[-1]
                               if self.relay_transit else None},
                "mesh_peers": self.mesh_peers,
                "mesh_cs": self.mesh_cs,
                "cs_matrix": self.cs_matrix,
                "space": self.space,
                "pos": self.pos,
                "pos_live": self.pos_live(time.time()),
                "trail": list(self.trail)[-600:],
                "zone_in": self.zone_in,
                "zone_events": list(self.zone_events),
                "calib": self.calib_status(time.time()),
                "sim": {"on": self.sim_on, "truth": self.sim_truth, "node": SIM_NODE},
                "gopher": self.gopher,
                "books": self.books,
                "alerts": self.alerts,
                "baro": self.baro,
                "fans": self.fans,
                "cars": self.cars,
                "car_alias": self.car_alias,
                "repeat": self.repeat,
                "radar": self.radar,
                "lora_messages": self.lora_messages,
                "positions": self.positions,
                "clocks": self.clocks,
                "clock_push": dict(self.clock_push),
                "cal": dict(self.cal_tx, table=self.cal_table.summary()
                            if self.cal_table else {}),
                "probes": list(self.probes)[-60:],
                "probe_count": len(self.probes),
                "sos": self.sos,
                "amsgs": self.amsgs,
                "pongs": list(self.pongs),
                "node_classes": {i: node_class(i) for i in self.lora_neighbours},
                "mesh_messages": self.mesh_messages,
                "event_counts": self.counters,
            }


# ── Sinks ────────────────────────────────────────────────────────────────────

class JsonlSink:
    def __init__(self, path, max_bytes=10 * 1024 * 1024):
        self.path = path
        self.max_bytes = max_bytes
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self._fh = open(path, "a", buffering=1)
        self._lock = threading.Lock()

    def write(self, ev):
        with self._lock:
            self._fh.write(json.dumps(ev, ensure_ascii=False) + "\n")
            if self._fh.tell() > self.max_bytes:
                self._fh.close()
                os.replace(self.path, self.path + ".1")
                self._fh = open(self.path, "a", buffering=1)


# 1-cell LiPo open-circuit voltage -> %, PROTOCOL.md §5 v1.23 (the car sends
# millivolts; percent is the receiver's derivation, same table as E01).
_LIPO = [(4200, 100), (4150, 95), (4110, 90), (4080, 85), (4020, 80), (3980, 75),
         (3950, 70), (3910, 65), (3870, 60), (3850, 55), (3840, 50), (3820, 45),
         (3800, 40), (3790, 35), (3770, 30), (3750, 25), (3730, 20),
         # Below 3.7 V re-fitted from CAR01's death on 2026-10-06: it sat near
         # 3.37 V for hours, then fell from 3200 to 2806 mV in 25 minutes and
         # went quiet before the next beacon. 0 % sits just above that
         # cut-off; the 3.3-3.4 V plateau means 'under an hour left'.
         (3610, 15), (3450, 10), (3300, 5), (2850, 0)]


def lipo_pct(mv):
    if mv >= _LIPO[0][0]:
        return 100
    for i in range(1, len(_LIPO)):
        m1, p1 = _LIPO[i]
        if mv >= m1:
            m0, p0 = _LIPO[i - 1]
            return round(p1 + (mv - m1) * (p0 - p1) / (m0 - m1))
    return 0


def parse_car(text):
    """!CAR\t<id>\t<st>\t<t_c>\t<rh>\t<hpa>\t<vbat_mv>\t<up_s>\t<nbr> (v1.23 §5)
    -> dict, or None if it is not one. '-' is 'not measured' and becomes
    None, never 0. `st` is P(arked)/D(riving) plus flags; H = cabin >= 60 °C,
    L = battery <= 15 %; unknown flags are ignored. Fields past the ninth are
    ignored, so a later protocol can append without breaking this."""
    p = text.split("\t")
    if p[0] != "!CAR" or len(p) < 9:
        return None

    def num(v, cast=float):
        v = v.strip()
        if v in ("", "-"):
            return None
        try:
            return cast(v)
        except ValueError:
            return None

    st = p[2].strip() or "?"
    mv = num(p[6], int)
    return {"id": p[1].strip(), "state": st[:1], "flags": st[1:],
            "parked": st[:1] == "P", "hot": "H" in st[1:], "low": "L" in st[1:],
            "temp": num(p[3]), "hum": num(p[4]), "hpa": num(p[5]),
            "vbat_mv": mv, "pct": lipo_pct(mv) if mv is not None else None,
            "up_s": num(p[7], int), "nbr": num(p[8], int)}


# ── Indoor positioning from CS ranges (room demo) ─────────────────────────
# Four fixed reflectors in the room corners; any other node that measures
# them gets a 2-D position. Defaults are the office: 10.8 m deep x 6.58 m
# wide, anchors at 2.4 m, masks worn at ~1.5 m. Everything is editable from
# the dashboard and persisted in state_dir/space.json.
SPACE_DEFAULT = {
    "w": 10.8, "h": 6.58,
    "anchor_z": 2.4, "tag_z": 1.5,
    "anchors": {"P14": [0.0, 0.0], "P15": [10.8, 0.0],
                "P16": [10.8, 6.58], "P17": [0.0, 6.58]},
    "zone": [4.4, 2.3, 6.4, 4.3],        # x1 y1 x2 y2, the "danger" area
    "fresh_s": 90,                        # ranges older than this are ignored
    # Calibration, subtracted from raw ranges before solving (cm):
    "offset_cm": {},
    "range_model": {},                    # per tag: {"k", "c"}, measured = k * true + c   # {tag: {anchor: cm}} - standing under each anchor
    "bias_cm": {},     # {anchor: cm} - anchors measuring each other (SYS CALIB)
}
ZONE_HYST_M = 0.3   # leave only when this far outside — CS jitters ±0.3 m


def range_sigma(d):
    """Expected error of one corrected range, metres: grows with distance
    (P11 parked, 2026-11-05: 3 m anchor sd 0.2, 9-10 m anchors sd 1.0-1.8)."""
    return RANGE_SIGMA_A + RANGE_SIGMA_B * max(0.0, d)


def solve_xy(ranges, w, h, dz=0.0, guess=None):
    """Weighted least-squares 2-D position from [(ax, ay, d_slant), ...].

    Slant ranges are flattened first (anchor and tag heights differ; at
    close range that bias is the biggest single error). Gauss-Newton from
    the anchors' centroid or the last fix, clamped to the room, each range
    weighted by 1/range_sigma(d) so a near anchor outvotes a far one.
    Returns (x, y, rms_residual_m) - the rms is weighted, in units of sigma
    times RANGE_SIGMA_A, so the old metre thresholds still read right - or
    None with fewer than three usable ranges. Pure Python: four anchors, a
    handful of iterations, cheap on a Pi Zero.
    """
    pts = []
    for ax, ay, d in ranges:
        if d is None or d != d:
            continue
        dp = (d * d - dz * dz) ** 0.5 if d > abs(dz) else 0.05
        pts.append((ax, ay, dp, RANGE_SIGMA_A / range_sigma(d)))
    if len(pts) < 3:
        return None
    x, y = guess if guess else (sum(p[0] for p in pts) / len(pts),
                                sum(p[1] for p in pts) / len(pts))
    for _ in range(25):
        jtj = [[0.0, 0.0], [0.0, 0.0]]
        jtr = [0.0, 0.0]
        for ax, ay, dp, wt in pts:
            dx, dy = x - ax, y - ay
            r = max(1e-6, (dx * dx + dy * dy) ** 0.5)
            gx, gy, res = dx / r * wt, dy / r * wt, (r - dp) * wt
            jtj[0][0] += gx * gx; jtj[0][1] += gx * gy; jtj[1][1] += gy * gy
            jtr[0] += gx * res; jtr[1] += gy * res
        jtj[1][0] = jtj[0][1]
        det = jtj[0][0] * jtj[1][1] - jtj[0][1] * jtj[1][0]
        if abs(det) < 1e-9:
            break
        sx = (jtj[1][1] * jtr[0] - jtj[0][1] * jtr[1]) / det
        sy = (jtj[0][0] * jtr[1] - jtj[1][0] * jtr[0]) / det
        x = min(max(x - sx, 0.0), w)
        y = min(max(y - sy, 0.0), h)
        if abs(sx) + abs(sy) < 1e-4:
            break
    rms = (sum((((((x - ax) ** 2 + (y - ay) ** 2) ** 0.5) - dp) * wt) ** 2
               for ax, ay, dp, wt in pts) / len(pts)) ** 0.5
    return x, y, rms


# ── Robust fixes and calibration (2026-11-04, first real walk) ─────────────
# Raw CS ranges in the office room were biased per anchor (P16 read 12-16 m
# from places 6-9 m away, four rounds running) and sometimes plain
# impossible (longer than the room's diagonal). Three defences, in order:
# a per-(node, anchor) offset from calibration, the median of the last few
# readings per anchor, and leave-one-out when four anchors disagree.
RANGE_SIGMA_A = 0.3       # range error model, metres: sigma = A + B * d
RANGE_SIGMA_B = 0.15
RANGE_HIST_N = 400        # readings kept per (node, anchor): the parked window at the
                          # fast mode's one per second (the window itself is in seconds)
RANGE_MIN_M = 1.0         # an ifft below this is the engine failing, not a place
RANGE_Q = 0.25            # per-anchor statistic: multipath only ever reads long, so
                          # a low quartile beats the median (P11 parked, 2026-11-05:
                          # 8-10 m anchors read +2.3 m at the median, +0.2 at p25)
PARKED_FRESH_S = 300      # ...and at most this far back once the tag sits still
PARKED_SPAN_M = 1.5       # a parked episode: the filter's position stays within this...
PARKED_MIN_S = 60         # ...for this long (slow tour: ~10 ranges), then the batch solver shows it
PARKED_STEP_M = 0.3       # ...moving the dot at most this far per reading
PF_PARTICLES = 500        # particle filter size (pf.py): ~80 ms per range on a Pi Zero
PF_YOUNG_N = 8            # under this many ranges the solver's fix re-seeds the cloud
PF_RESEED_M = 3.0         # filter and solver this far apart...
PF_RESEED_S = 90          # ...without a break for this long: re-seed on the solver
PF_DENSE_N = 20           # ranges a minute from which the filter also shows a parked tag
NEAR_M = 1.5              # calibration samples under this true range are near-field noise
RANGE_SLACK_M = 1.0       # longer than the room's longest slant + this = damage
LOO_RMS_M = 0.6           # above this with >= 4 anchors, try dropping one
LOO_GAIN = 0.5            # ...and take the subset if it at least halves the rms
LOO_STICKY = 1.5          # keep dropping last fix's anchor while within 1.5x the best


def max_slant(sp):
    """Longest possible anchor-to-tag range in the room."""
    dz = sp["anchor_z"] - sp["tag_z"]
    return (sp["w"] ** 2 + sp["h"] ** 2 + dz ** 2) ** 0.5


def solve_xy_robust(ranges, w, h, dz=0.0, guess=None, max_d=None, prefer_drop=None):
    """solve_xy over [(aid, ax, ay, d), ...] with the damage gate and
    leave-one-out. Returns (x, y, rms, dropped_aids) or None.

    `prefer_drop`: the anchor the previous fix left out. Two subsets often
    fit almost equally well, and flipping between them moved a parked tag
    1-2 m every few seconds (P11, 2026-11-05) - so the previous choice is
    kept while it is within LOO_STICKY of the best."""
    good = [r for r in ranges if r[3] is not None and r[3] == r[3]
            and (max_d is None or r[3] <= max_d + RANGE_SLACK_M)]
    dropped = [r[0] for r in ranges if r not in good]
    fix = solve_xy([(ax, ay, d) for _, ax, ay, d in good], w, h, dz, guess)
    if fix is None:
        return None
    x, y, rms = fix
    if len(good) >= 4 and rms > LOO_RMS_M:
        best = None
        for skip in good:
            sub = [(ax, ay, d) for a, ax, ay, d in good if a != skip[0]]
            f = solve_xy(sub, w, h, dz, guess)
            if f and (best is None or f[2] < best[0][2]):
                best = (f, skip[0])
        if best and prefer_drop and prefer_drop != best[1] and \
                any(a == prefer_drop for a, *_ in good):
            sub = [(ax, ay, d) for a, ax, ay, d in good if a != prefer_drop]
            f = solve_xy(sub, w, h, dz, guess)
            if f and f[2] <= best[0][2] * LOO_STICKY:
                best = (f, prefer_drop)
        if best and best[0][2] <= rms * LOO_GAIN:
            (x, y, rms), out = best
            dropped.append(out)
    return x, y, rms, dropped


def anchor_true_range(sp, aid, x, y):
    """Slant range from anchor `aid` to a tag held at (x, y)."""
    ax, ay = sp["anchors"][aid]
    dz = sp["anchor_z"] - sp["tag_z"]
    return ((x - ax) ** 2 + (y - ay) ** 2 + dz ** 2) ** 0.5


def _median(v):
    v = sorted(v)
    n = len(v)
    return None if n == 0 else (v[n // 2] if n % 2 else (v[n // 2 - 1] + v[n // 2]) / 2)


def _q(v, p):
    """Linear-interpolated percentile, p in 0..1."""
    v = sorted(v)
    if not v:
        return None
    k = (len(v) - 1) * p
    f = int(k)
    c = min(f + 1, len(v) - 1)
    return v[f] + (v[c] - v[f]) * (k - f)


def calib_station_solve(sp, stations, spots=None):
    """Calibration of one tag from stations whose position is known: under an
    anchor, or any spot given as (x, y).

    `stations`: {station_key: [(anchor_measured, metres), ...]}, `spots`:
    {station_key: (x, y)} (an anchor id keys its own position). Every sample
    has a known true slant range, so the tag's error can be modelled:

      measured = k * true + c          (one model per tag, fitted over all
                                        stations and anchors - P11 read the
                                        far anchors ~25 % long, the near one
                                        right, 2026-11-05)
      + per-anchor offset               (median residual, only when it makes
                                        the leave-one-station-out error smaller)

    Samples under NEAR_M true range are left out: standing under an anchor
    puts that anchor in its near field, and that reading poisoned the
    anchor's offset the first time round. Needs two stations; the scale is
    fitted only when the true ranges span 3 m or more, else k = 1."""
    anchors = sp["anchors"]
    spots = dict(spots or {})
    for aid, xy in anchors.items():
        spots.setdefault(aid, xy)
    dz = sp["anchor_z"] - sp["tag_z"]

    pts = []                              # (station, anchor, true, measured)
    for st, samples in stations.items():
        if st not in spots:
            continue
        sx, sy = spots[st]
        per = {}
        for aid, m in samples:
            if aid in anchors and m is not None and m >= RANGE_MIN_M:
                per.setdefault(aid, []).append(m)
        for aid, v in per.items():
            tr = anchor_true_range(sp, aid, sx, sy)
            if tr >= NEAR_M:
                pts.append((st, aid, tr, _q(v, RANGE_Q)))

    def fit(pts, scale):
        xs = [p[2] for p in pts]
        ys = [p[3] for p in pts]
        k, c = 1.0, 0.0
        if scale and len({p[0] for p in pts}) >= 2 and len(pts) >= 4 and max(xs) - min(xs) >= 3.0:
            mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
            var = sum((x - mx) ** 2 for x in xs)
            k = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / var
            c = my - k * mx
            if not 0.7 <= k <= 1.6:
                k, c = 1.0, 0.0
        if k == 1.0:
            c = _median([y - x for x, y in zip(xs, ys)]) or 0.0
        resid = {}
        for st, aid, tr, m in pts:
            resid.setdefault(aid, []).append((st, (m - c) / k - tr))
        off = {aid: _median([r for _, r in v]) for aid, v in resid.items()
               if len({st for st, _ in v}) >= 2}
        return k, c, off

    def station_err(pts_eval, k, c, off):
        errs = []
        for st in {p[0] for p in pts_eval}:
            rng = [(aid, *anchors[aid], (m - c) / k - off.get(aid, 0.0))
                   for s2, aid, tr, m in pts_eval if s2 == st]
            fix = solve_xy_robust(rng, sp["w"], sp["h"], dz, max_d=max_slant(sp))
            if fix:
                sx, sy = spots[st]
                errs.append(((fix[0] - sx) ** 2 + (fix[1] - sy) ** 2) ** 0.5)
        return round(sum(errs) / len(errs), 2) if errs else None

    def loso(scale, use_off):
        errs = []
        for st in {p[0] for p in pts}:
            train = [p for p in pts if p[0] != st]
            if not train:
                continue
            k, c, off = fit(train, scale)
            e = station_err([p for p in pts if p[0] == st], k, c, off if use_off else {})
            if e is not None:
                errs.append(e)
        return round(sum(errs) / len(errs), 2) if errs else None

    # Four candidate models, simplest first; the one that predicts a
    # station it was not fitted on best wins (ties go to the simpler one).
    best = None
    for scale, use_off in ((False, False), (False, True), (True, False), (True, True)):
        e = loso(scale, use_off)
        if e is not None and (best is None or e < best[0]):
            best = (e, scale, use_off)
    loso_err, scale, use_off = best if best else (None, False, False)
    k, c, off = fit(pts, scale)
    if not use_off:
        off = {}
    offset_cm = {aid: int(round(v * 100)) for aid, v in off.items()}
    return {"model": {"k": round(k, 3), "c": round(c, 3)},
            "offset_cm": offset_cm,
            "offsets_used": use_off,
            "scale_used": scale,
            "samples": {aid: sum(1 for v in stations.values() for a2, _ in v if a2 == aid)
                        for aid in {p[1] for p in pts}},
            "stations_used": sorted(st for st in stations if st in spots),
            "err_before_m": station_err(pts, 1.0, 0.0, {}),
            "err_after_m": station_err(pts, k, c, off),
            "loso_err_m": loso_err}


def calib_anchor_solve(sp, pairs):
    """Anchors measuring each other (SYS CALIB): measured(a, b) = true(a, b)
    + bias_a + bias_b, least squares over the pair medians. The anchors are
    all at anchor_z, so true is the plan distance. Needs 4 anchors and >= 4
    measured pairs to say anything per anchor."""
    ids = sorted(sp["anchors"])
    med = {}
    for a, b, m in pairs:
        if a in sp["anchors"] and b in sp["anchors"] and a != b and m is not None:
            med.setdefault(tuple(sorted((a, b))), []).append(m)
    rows = []
    for (a, b), v in med.items():
        (ax, ay), (bx, by) = sp["anchors"][a], sp["anchors"][b]
        rows.append((a, b, _median(v) - ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5))
    if len(rows) < len(ids):
        return {"bias_cm": {}, "pairs": {f"{a}|{b}": len(v) for (a, b), v in med.items()},
                "error": f"{len(rows)} of {len(ids) * (len(ids) - 1) // 2} pairs measured"}
    n = len(ids)
    idx = {a: i for i, a in enumerate(ids)}
    ata = [[0.0] * n for _ in range(n)]
    atb = [0.0] * n
    for a, b, r in rows:
        for i in (idx[a], idx[b]):
            atb[i] += r
            for j in (idx[a], idx[b]):
                ata[i][j] += 1.0
    for i in range(n):          # Gauss-Jordan, tiny and well-posed for n=4
        p = max(range(i, n), key=lambda k: abs(ata[k][i]))
        if abs(ata[p][i]) < 1e-9:
            return {"bias_cm": {}, "error": "anchor pairs do not pin every anchor"}
        ata[i], ata[p] = ata[p], ata[i]
        atb[i], atb[p] = atb[p], atb[i]
        for k in range(n):
            if k != i:
                f = ata[k][i] / ata[i][i]
                ata[k] = [x - f * y for x, y in zip(ata[k], ata[i])]
                atb[k] -= f * atb[i]
    bias = {a: int(round(atb[idx[a]] / ata[idx[a]][idx[a]] * 100)) for a in ids}
    # err_m: measured - true per pair; resid_m: what the per-anchor biases
    # leave unexplained. A large rms_after means the error is not per anchor
    # (wrong room geometry, or multipath on one path) and biases won't fix it.
    resid = [(a, b, r - (bias[a] + bias[b]) / 100.0) for a, b, r in rows]
    rms = lambda xs: round((sum(x * x for x in xs) / len(xs)) ** 0.5, 2)
    return {"bias_cm": bias, "pairs": {f"{a}|{b}": len(v) for (a, b), v in med.items()},
            "err_m": {f"{a}|{b}": round(r, 2) for a, b, r in rows},
            "resid_m": {f"{a}|{b}": round(r, 2) for a, b, r in resid},
            "rms_before_m": rms([r for _, _, r in rows]),
            "rms_after_m": rms([r for _, _, r in resid])}


SIM_NODE = "SIM"


def sim_thread(state):
    """Demo without hardware: a pretend tag walks a loop through the room
    (passing the danger zone), and every second each anchor 'measures' it
    with the error model fitted to the real capture (pf.sample_residual:
    a Gaussian core and a long tail that grows with distance). The ranges
    go through note_pair() like real ones,
    so the solver, trail, zone events and CSV are all the real code path.
    Toggled from the dashboard (POST /sim); nothing is transmitted."""
    import math
    import random
    rng = random.Random()
    t0 = time.time()
    while True:
        time.sleep(1.0)
        if not state.sim_on:
            t0 = time.time()
            continue
        sp = state.space
        w, h = sp["w"], sp["h"]
        # Lissajous loop inset 0.8 m from the walls; one lap ~ 90 s.
        ph = (time.time() - t0) / 90.0 * 2 * math.pi
        x = w / 2 + (w / 2 - 0.8) * math.sin(ph)
        y = h / 2 + (h / 2 - 0.8) * math.sin(2 * ph)
        dz = sp["anchor_z"] - sp["tag_z"]
        now = time.time()
        with state._lock:
            state.sim_truth = {"x": round(x, 2), "y": round(y, 2), "ts": now}
            for aid, (ax, ay) in sp["anchors"].items():
                d = math.sqrt((x - ax) ** 2 + (y - ay) ** 2 + dz * dz)
                d += pf.sample_residual(d, rng)   # the measured error model
                state.note_pair(SIM_NODE, aid, max(0.1, d), None, None, now)


# ── PROTOCOL v1.24-v1.27 planes (2026-10-19) ───────────────────────────────
# Position (!POS), time (!TM), field probe (!TX), SOS (!SOS), addressed
# messages (!MSG / !ACK). Parsers only; the State methods below keep them.

AMSG_TEXT_MAX = 40     # §5 v1.27: one frame, always
AMSG_SENDS = 3         # three sends in all, then undelivered
AMSG_GRID_R = 2        # relays on the §6 grid, for the rtt bound


def node_class(nid):
    """§3 v1.25 node class from the id — a FALLBACK: hello.kind / the status
    plane name the class when the node has one. P01-P09 vehicle pagers,
    P0A-P4F and P50-P5F mask nodes (every nRF54L15 board)."""
    if not nid or len(nid) < 2:
        return ""
    head, tail = nid[0].upper(), nid[1:].upper()
    if head == "P":
        try:
            v = int(tail, 16)
        except ValueError:
            return ""
        if 0x01 <= v <= 0x09:
            return "vehicle"
        if 0x0A <= v <= 0x4F or 0x50 <= v <= 0x5F:
            return "mask"
        return ""
    return {"R": "relay", "F": "fan", "E": "router"}.get(head, "")


def _f(s):
    """'-' -> None, else float; a bad field is None too, never a crash on air."""
    s = (s or "").strip()
    if s in ("", "-"):
        return None
    try:
        return float(s)
    except ValueError:
        return None


def _i(s):
    v = _f(s)
    return int(v) if v is not None else None


def parse_pos(text):
    """!POS\t<id>\t<lat>\t<lon>\t<acc_m>\t<src>\t<age_s>\t<floor> (v1.24).
    Reads the first eight fields, ignores the rest."""
    p = text.split("\t")
    if p[0] != "!POS" or len(p) < 8:
        return None
    return {"id": p[1].strip(), "lat": _f(p[2]), "lon": _f(p[3]), "acc_m": _i(p[4]),
            "src": p[5].strip() or "-", "age_s": _i(p[6]), "floor": p[7].strip() or "-"}


def parse_tm(text):
    """!TM\t<id>\t<epoch_s>\t<src>\t<age_s>\t<tz> (v1.25)."""
    p = text.split("\t")
    if p[0] != "!TM" or len(p) < 6:
        return None
    return {"id": p[1].strip(), "epoch": _i(p[2]), "src": p[3].strip() or "-",
            "age_s": _i(p[4]), "tz": p[5].strip() or "-"}


def parse_tx(text):
    """!TX\t<run>\t<seq>\t<ts>\t<lat>\t<lon>\t<pwr> (v1.26), the field probe.
    No id inside: the sender is the envelope src the board logs as 'from'."""
    p = text.split("\t")
    if p[0] != "!TX" or len(p) < 7:
        return None
    run = p[1].strip()
    if not re.fullmatch(r"[A-Za-z0-9]{1,8}", run):
        return None
    return {"run": run, "seq": _i(p[2]), "sender_ts": _i(p[3]), "lat": _f(p[4]),
            "lon": _f(p[5]), "pwr": _i(p[6])}


def parse_sos(text):
    """!SOS\t<id>\t<alarm>\t<lat>\t<lon>\t<batt>\t<text> (v1.26); text is the
    last field and may contain tabs."""
    p = text.split("\t", 6)
    if p[0] != "!SOS" or len(p) < 6:
        return None
    return {"id": p[1].strip(), "alarm": (p[2].strip() or "?")[:1], "lat": _f(p[3]),
            "lon": _f(p[4]), "batt": _i(p[5]), "text": p[6] if len(p) > 6 else ""}


def parse_msg(text):
    """!MSG\t<dst>\t<mid>\t<text> (v1.27); text last, may contain tabs."""
    p = text.split("\t", 3)
    if p[0] != "!MSG" or len(p) < 4:
        return None
    mid = p[2].strip()
    if not re.fullmatch(r"[0-9A-Za-z]{1,4}", mid):
        return None
    return {"dst": p[1].strip().upper(), "mid": mid, "text": p[3]}


def parse_ack(text):
    """!ACK\t<dst>\t<mid> (v1.27): dst = the ORIGINAL sender."""
    p = text.split("\t")
    if p[0] != "!ACK" or len(p) < 3:
        return None
    return {"dst": p[1].strip().upper(), "mid": p[2].strip()}


def hop_label(text, ttl):
    """Hop count of a received frame, or None when unknowable.

    hops = origin_ttl - arrived_ttl works ONLY when the origin ttl is pinned
    by the type (PROTOCOL.md 10, audit M2). HB and !RB originate at ttl=1 and
    are never forwarded (6) - any arrival is direct. Hop-adaptive replies and
    streams (v1.11 8) originate anywhere in 1..3, so their hops are unknown
    and get no label. 0xC2 voice never reaches this daemon (firmware drops
    binary pre-v2.1), so the voice off-by-one trap does not apply here.

    !CS and !SYS are listed beside their bare forms on purpose. §5's migration
    step 2 moves the CS anchors from `CS ifft=` to `!CS`, and CS is the most
    frequent frame on this mesh (22 of 33 lines in a 4-minute RBB capture) —
    listing only the bare form would have made the hop label vanish from almost
    every row on the day that migration completed, silently and for a reason
    nobody would connect to it. !VA is fixed ttl 3 as well: VOICE.md §6 floods
    the announce at text-plane ttl even when the note it announces is ttl 1.
    """
    if ttl is None:
        return None
    head = text.split("\t")[0].split(" ")[0]
    if head in ("HB", "!RB", "!RS"):
        return "direct"
    fixed3 = (head in ("PING", "PONG", "CS", "!CS", "!SYS", "!AL", "!GL",
                       "!GQ", "!GN", "!BL", "!BQ", "!BN", "!FAN", "!FS",
                       "!FO", "!FH", "!VA", "!VN", "!CAR", "!CSA",
                       "!POS", "!TM", "!TX", "!SOS", "!MSG", "!EM")
              or (not text.startswith("!")
                  and head not in ("HB", "PING", "PONG")))
    if fixed3:
        hops = 3 - int(ttl)
        if hops == 0:
            return "direct"
        if hops in (1, 2):
            return f"{hops}hop"
    return None


class MqttSink:
    def __init__(self, broker, port, anchor_id):
        import paho.mqtt.client as mqtt  # optional dependency
        self.anchor = anchor_id
        self.cli = mqtt.Client(client_id=f"edge-{anchor_id}")
        self.cli.connect_async(broker, port)
        self.cli.loop_start()

    def write(self, ev):
        t = ev["type"]
        if t in ("cs_distance", "cs_report"):
            topic = f"edge/{self.anchor}/cs/connected"
        elif t in ("mesh_rx", "mesh_msg_rx"):
            topic = f"edge/{self.anchor}/mesh/0x{ev['addr']:04X}"
        elif t in ("lora_neighbour", "lora_beacon", "lora_message"):
            topic = f"edge/{self.anchor}/lora/{ev.get('id', 'msg')}"
        else:
            return
        self.cli.publish(topic, json.dumps(ev, ensure_ascii=False))

    def publish_status(self, snapshot):
        self.cli.publish(f"edge/{self.anchor}/status",
                         json.dumps(snapshot, ensure_ascii=False), retain=True)


# ── Serial I/O ───────────────────────────────────────────────────────────────

class SerialLink(threading.Thread):
    """Owns the port. Reads forever, reconnects on failure, slow-feeds writes."""

    def __init__(self, port, on_event, state):
        super().__init__(daemon=True, name="serial")
        self.port_path = port
        self.on_event = on_event
        self.state = state
        self._ser = None
        self._wlock = threading.Lock()

    # Feed rate, measured on the wire 2026-08-18: the shell's interrupt-driven
    # RX ring (64 B) took 95 B full-speed bursts 8/8 with zero drops, so 16 B
    # chunks every 5 ms (~35 ms per command) keep the ring at a quarter even
    # when the shell thread stalls. Replaces the pre-measurement 20 ms/char
    # (~1.9 s per command) — but note that second of accidental delay was the
    # only thing honouring §8's no-immediate-reply rule; reply_hold_s() now
    # does it on purpose.
    FEED_CHUNK = 16
    FEED_GAP_S = 0.005

    def slow_send(self, text):
        with self._wlock:
            ser = self._ser
            if ser is None:
                raise IOError("serial not connected")
            data = (text + "\n").encode()
            for i in range(0, len(data), self.FEED_CHUNK):
                ser.write(data[i:i + self.FEED_CHUNK])
                ser.flush()
                time.sleep(self.FEED_GAP_S)

    def run(self):
        import serial  # pyserial
        backoff = 2
        asm = LineAssembler()
        while True:
            try:
                self._ser = serial.Serial(self.port_path, 115200, timeout=1,
                                          exclusive=True)
                self.state.port_connected = True
                self.on_event({"type": "port_open", "raw": self.port_path})
                backoff = 2
                while True:
                    data = self._ser.read(4096)
                    if not data:
                        continue
                    for line in asm.feed(data):
                        ev = parse_line(line)
                        if ev:
                            self.on_event(ev)
            except (OSError, Exception) as e:  # SerialException is OSError-ish
                self.state.port_connected = False
                try:
                    if self._ser:
                        self._ser.close()
                except Exception:
                    pass
                self._ser = None
                self.on_event({"type": "port_lost", "raw": str(e)})
                time.sleep(backoff)
                backoff = min(backoff * 2, 30)


# ── Long-message handling ────────────────────────────────────────────────────
#
# The board's shell imposes limits the dashboard must respect: the `pager
# send` command takes at most 32 whitespace-separated arguments (prose dies
# here first), the shell line buffer is 256 bytes, and the firmware caps one
# message at 512 bytes. Quoting the text makes it a single shell argument,
# and splitting keeps each piece inside the line buffer. Pieces go out
# sequentially with a pause sized to the on-air time of a chunked message.

SEND_PIECE_BYTES = 200
SEND_PIECE_GAP_S = 8
SEND_MAX_BYTES = 2000

# BLE mesh chat (`pager msendb64`): one vendor-model message carries 89 B of
# UTF-8 (8 transport segments), so pieces stay at 80 B to leave room for the
# "(i/N) " tag. Mesh clears the air far faster than LoRa; a short gap between
# pieces is enough for the segmented group broadcast to go out.
MESH_PIECE_BYTES = 80
MESH_PIECE_GAP_S = 3
MESH_MAX_BYTES = 800


def split_utf8(text, max_bytes=SEND_PIECE_BYTES):
    """Split into <=max_bytes UTF-8 pieces, preferring space boundaries."""
    pieces = []
    rest = text.strip()
    while rest:
        raw = rest.encode("utf-8")
        if len(raw) <= max_bytes:
            pieces.append(rest)
            break
        # decode with "ignore" drops any trailing partial character; since we
        # advance `rest` by decoded characters, the dropped bytes are simply
        # re-attempted as the head of the next piece.
        piece = raw[:max_bytes].decode("utf-8", errors="ignore")
        sp = piece.rfind(" ", max(0, len(piece) - 30))
        if sp > 0:
            piece = piece[:sp]
        pieces.append(piece)
        rest = rest[len(piece):].lstrip()
    return pieces


def shell_quote(text):
    return '"' + text.replace("\\", "\\\\").replace('"', '\\"') + '"'


# ── BMP390 barometer (CJMCU-390 on the Pi's I2C) ────────────────────────────
#
# The edge router doubles as the pressure reference station: masks carrying
# the same sensor can later derive relative altitude ("which floor") against
# this. Pure-smbus2 driver, float compensation per Bosch datasheet §8.

class BMP390:
    def __init__(self, bus=1, addr=0x77):
        from smbus2 import SMBus
        self.bus = SMBus(bus)
        self.addr = addr
        # Everything after the open is guarded: a probe that fails at the
        # chip-id read used to leave /dev/i2c-1 open. With the sensor
        # unplugged the thread reprobes two addresses every 30 s, so that
        # leaked 4 fds a minute and hit the 1024 limit in ~4 h — at which
        # point accept() fails and the dashboard goes dark while ssh, the
        # radio and the LoRa planes all keep working (2026-09-11 17:03,
        # 1008 of 1024 fds were /dev/i2c-1).
        try:
            chip = self.bus.read_byte_data(addr, 0x00)
            if chip not in (0x60, 0x50):  # BMP390 / BMP388
                raise IOError(f"unexpected chip id 0x{chip:02X}")
            self.chip = chip
            self._load_calib()
            # osr: pressure x8, temp x1; ODR 25 Hz (the reset default of
            # 200 Hz cannot fit the x8 conversion time -> conf_err and the
            # chip never leaves sleep, data regs stuck at 0x800000 —
            # measured 2026-08-11); IIR coef 3; then normal mode with both
            # measurements enabled.
            self.bus.write_byte_data(addr, 0x1C, 0b000_011)
            self.bus.write_byte_data(addr, 0x1D, 0x03)
            self.bus.write_byte_data(addr, 0x1F, 0b010 << 1)
            self.bus.write_byte_data(addr, 0x1B, 0x33)
        except Exception:
            self.close()
            raise

    def close(self):
        try:
            self.bus.close()
        except Exception:
            pass

    def _load_calib(self):
        import struct
        raw = bytes(self.bus.read_i2c_block_data(self.addr, 0x31, 21))
        t1, t2, t3, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11 = \
            struct.unpack("<HHbhhbbHHbbhbb", raw)
        self.t1 = t1 * 2.0**8
        self.t2 = t2 / 2.0**30
        self.t3 = t3 / 2.0**48
        self.p1 = (p1 - 2.0**14) / 2.0**20
        self.p2 = (p2 - 2.0**14) / 2.0**29
        self.p3 = p3 / 2.0**32
        self.p4 = p4 / 2.0**37
        self.p5 = p5 * 2.0**3
        self.p6 = p6 / 2.0**6
        self.p7 = p7 / 2.0**8
        self.p8 = p8 / 2.0**15
        self.p9 = p9 / 2.0**48
        self.p10 = p10 / 2.0**48
        self.p11 = p11 / 2.0**65

    def read(self):
        """-> (pressure_Pa, temp_C)"""
        d = self.bus.read_i2c_block_data(self.addr, 0x04, 6)
        up = d[0] | d[1] << 8 | d[2] << 16
        ut = d[3] | d[4] << 8 | d[5] << 16
        pd1 = ut - self.t1
        pd2 = pd1 * self.t2
        t_lin = pd2 + pd1 * pd1 * self.t3
        po1 = self.p5 + self.p6 * t_lin + self.p7 * t_lin**2 + self.p8 * t_lin**3
        po2 = up * (self.p1 + self.p2 * t_lin + self.p3 * t_lin**2
                    + self.p4 * t_lin**3)
        pd4 = up * up * (self.p9 + self.p10 * t_lin) + up**3 * self.p11
        return po1 + po2 + pd4, t_lin


def baro_thread(state, cfg):
    period = int(cfg.get("baro_period_s", "10"))
    sea_hpa = float(cfg.get("baro_sea_level_hpa", "1013.25"))
    sensor = None
    probe_fails = 0
    while True:
        try:
            if sensor is None:
                last_err = None
                for addr in (0x77, 0x76):
                    try:
                        sensor = BMP390(int(cfg.get("baro_i2c_bus", "1")), addr)
                        print(f"baro: BMP390 up at 0x{addr:02X} "
                              f"(chip 0x{sensor.chip:02X})", flush=True)
                        probe_fails = 0
                        break
                    except Exception as e:
                        # repr, not the exception: holding `e` keeps its
                        # traceback, and the traceback keeps the frame that
                        # owns the half-built sensor and its bus fd.
                        last_err = repr(e)
                        sensor = None
                if sensor is None:
                    # Say why, but not every 30 s forever. The silent loop
                    # hid a corrupted _ctypes.so for hours (2026-08-20) —
                    # the sensor was fine, the import was dead.
                    if probe_fails % 10 == 0:
                        print(f"baro: probe failed ({last_err}) — "
                              f"retrying every 30 s", flush=True)
                    probe_fails += 1
                    time.sleep(30)
                    continue
            p_pa, t_c = sensor.read()
            hpa = p_pa / 100.0
            alt = 44330.0 * (1.0 - (hpa / sea_hpa) ** (1.0 / 5.255))
            state.baro = {"hpa": round(hpa, 2), "temp_c": round(t_c, 2),
                          "alt_m": round(alt, 2), "ts": time.time()}
        except Exception as e:
            print(f"baro: read failed ({e}), reprobing", flush=True)
            if sensor is not None:
                sensor.close()
            sensor = None
        time.sleep(period)


# ── HLK-LD2450 mmWave radar (UART on the Pi's PL011, pins 8/10) ─────────────
#
# Streams up to 3 human targets at ~10 Hz: 30-byte frames
# AA FF 03 00 | 3 x (x:i16 y:i16 speed:i16 res:u16, LD2450 sign-magnitude
# encoding) | 55 CC. Wiring per the module's 4-pin connector: 5V, Rx, Tx,
# GND — note GND is the OUTER pin, not adjacent to 5V (cost us an evening).
# The serial console was evicted from ttyAMA0 for this; BT lives on the
# mini-UART (miniuart-bt).

def _ld2450_val(lo, hi):
    v = lo | hi << 8
    return v - 0x8000 if v >= 0x8000 else -v


class _KF1D:
    """Constant-velocity Kalman filter for one axis (state: [pos mm, vel
    mm/s], measuring pos). Two of these per target slot give smoothed 2-D
    tracks plus a full velocity VECTOR — the LD2450 itself only reports the
    radial component."""

    def __init__(self, pos, r=2500.0, q=5e4):
        self.x = [float(pos), 0.0]
        self.P = [[1e4, 0.0], [0.0, 1e6]]
        self.r = r      # measurement variance, mm^2 (~50 mm std jitter)
        self.q = q      # process (accel) noise spectral density

    def step(self, z, dt):
        x, v = self.x
        x += v * dt
        P = self.P
        p00 = P[0][0] + dt * (P[1][0] + P[0][1]) + dt * dt * P[1][1] \
            + self.q * dt ** 3 / 3
        p01 = P[0][1] + dt * P[1][1] + self.q * dt * dt / 2
        p10 = P[1][0] + dt * P[1][1] + self.q * dt * dt / 2
        p11 = P[1][1] + self.q * dt
        s = p00 + self.r
        k0, k1 = p00 / s, p10 / s
        innov = z - x
        x += k0 * innov
        v += k1 * innov
        self.x = [x, v]
        self.P = [[(1 - k0) * p00, (1 - k0) * p01],
                  [p10 - k1 * p00, p11 - k1 * p01]]
        return x, v


def radar_thread(state, cfg):
    import serial as pyserial
    port = cfg.get("radar_port", "/dev/ttyAMA0")
    baud = int(cfg.get("radar_baud", "256000"))
    # Occupancy derivation: entry/exit events with a 2 s debounce (the
    # tracker briefly drops targets; raw count flaps). This is the seed of
    # the disaster-mode "occupants: N" situation report (!SR).
    occ = {"count": 0, "since": None, "entries": 0, "exits": 0}
    pend_n, pend_ts = 0, 0.0
    kf = {}   # slot -> {"x": _KF1D, "y": _KF1D, "ts": last update}
    sse_period = float(cfg.get("radar_sse_period_s", "1.0"))
    last_pub = 0.0
    while True:
        try:
            s = pyserial.Serial(port, baud, timeout=0.5)
            print(f"radar: LD2450 open on {port} @ {baud}", flush=True)
            buf = b""
            while True:
                data = s.read(512)
                if not data:
                    continue
                buf += data
                while True:
                    i = buf.find(b"\xaa\xff\x03\x00")
                    if i < 0:
                        buf = buf[-3:]
                        break
                    if len(buf) < i + 30:
                        buf = buf[i:]
                        break
                    frame = buf[i:i + 30]
                    buf = buf[i + 30:]
                    if frame[28:30] != b"\x55\xcc":
                        continue
                    now = time.time()
                    targets = []
                    for t in range(3):
                        b8 = frame[4 + t * 8:12 + t * 8]
                        x = _ld2450_val(b8[0], b8[1])
                        y = _ld2450_val(b8[2], b8[3])
                        sp = _ld2450_val(b8[4], b8[5])
                        res = b8[6] | b8[7] << 8
                        if x == 0 and y == 0 and sp == 0:
                            continue
                        # 2-D Kalman per slot (the LD2450's internal tracker
                        # keeps slot indices stable). Reset a track after a
                        # 0.5 s gap.
                        k = kf.get(t)
                        if k is None or now - k["ts"] > 0.5:
                            k = {"x": _KF1D(x), "y": _KF1D(y), "ts": now}
                            kf[t] = k
                        dt = max(1e-3, min(0.5, now - k["ts"]))
                        fx, fvx = k["x"].step(x, dt)
                        fy, fvy = k["y"].step(y, dt)
                        k["ts"] = now
                        targets.append({"slot": t, "x_mm": x, "y_mm": y,
                                        "v_cms": sp, "res_mm": res,
                                        "fx_mm": round(fx), "fy_mm": round(fy),
                                        "fvx_mms": round(fvx),
                                        "fvy_mms": round(fvy)})
                    for slot in [s_ for s_, k_ in kf.items()
                                 if now - k_["ts"] > 2.0]:
                        del kf[slot]
                    n = len(targets)
                    if n != occ["count"]:
                        if n != pend_n:
                            pend_n, pend_ts = n, now
                        elif now - pend_ts >= 2.0:
                            if n > occ["count"]:
                                occ["entries"] += n - occ["count"]
                            else:
                                occ["exits"] += occ["count"] - n
                            occ["count"] = n
                            occ["since"] = now
                            print(f"radar: occupancy {n} "
                                  f"(in {occ['entries']}/out {occ['exits']})",
                                  flush=True)
                    else:
                        pend_n = n
                    state.radar = {"targets": targets, "ts": now,
                                   "occ": dict(occ)}
                    # SSE at 1 Hz, not per-frame: each event carries the
                    # Kalman state (pos + velocity vector), and the browser
                    # dead-reckons a ~30 fps animation from it between
                    # events (entity extrapolation).
                    if now - last_pub >= sse_period:
                        last_pub = now
                        for q_ in list(state.radar_subs):
                            try:
                                q_.put_nowait(state.radar)
                            except queue.Full:
                                pass  # slow client: drop, never block
        except Exception as e:
            print(f"radar: {e} — reopening in 10 s", flush=True)
            time.sleep(10)


# ── Gopher news broadcast ────────────────────────────────────────────────────
#
# The gopher server (on the tailnet) POSTs /gopher_update whenever the news
# menu changes; we fetch the menu and broadcast headline frames over LoRa as
# L1 system lines (t-deck-os PROTOCOL.md v1.3):
#
#   !GA\t<rev>\t<count>\t<digest>          announce: revision + item count
#   !GH\t<rev>\t<art_id>\t<title>          one headline per item
#
# Frames go out through `pager sysb64` — a single unframed LoRa packet each,
# no [SOF]/[EOF] chat framing. Every line is kept <= 60 UTF-8 bytes
# (LORA_MAX_LINE_BYTES); titles are truncated UTF-8-safe. art_id is derived
# from the gopher selector, so it stays stable across revisions.

LINE_BUDGET = 60
GOPHER_TIMEOUT_S = 10

# ── Airtime-honest pacing (PROTOCOL.md v1.8 §8) ─────────────────────────────
#
# The old flat 1.5 s gap was computed from the 60 B payload and ignored the
# ~19 B envelope: a real 79 B frame is 525 ms at SF9, so ttl=3 costs 1576 ms —
# the stream was asking for 105 % of the channel. Pace from the frame that
# actually goes on air, with 30 % headroom reserved for !AL and L0 traffic.
ENVELOPE_BYTES = 19          # "R|P10|4294967295|3|" worst case
RF_SF, RF_BW, RF_CR_DENOM, RF_PREAMBLE = 9, 125_000, 6, 8
# Every frame this router sends goes out of the ME25LS02 with PHY CRC on
# (PROTOCOL.md v1.28 §2/§9; it always did - Zephyr's default), so the 2 CRC
# bytes belong in every pacing sum. Received frames may carry it or not.
RF_CRC_ON = True


def toa_ms(payload_bytes, sf=RF_SF, bw=RF_BW, cr_denom=RF_CR_DENOM,
           crc=RF_CRC_ON, preamble=RF_PREAMBLE):
    """Semtech AN1200.13 time on air, milliseconds."""
    import math
    de = 1 if (sf >= 11 and bw == 125_000) else 0
    cr = cr_denom - 4
    t_sym = (2 ** sf) / bw * 1000.0
    t_preamble = (preamble + 4.25) * t_sym
    num = 8 * payload_bytes - 4 * sf + 28 + (16 if crc else 0)
    den = 4 * (sf - 2 * de)
    n_payload = 8 + max(math.ceil(num / den) * (cr + 4), 0)
    return t_preamble + n_payload * t_sym


def frame_gap_s(line, ttl=None):
    """Inter-packet gap for a multi-packet stream: relay cost (v1.8 §8).
    A frame at ttl=n costs the mesh n transmissions (origin + n-1 forwards),
    so gap = n x ToA(real frame) x 1.3 — the flat "3 x" of the original rule
    was ttl=3's cost spelled out; a ttl=1 reply paces three times faster."""
    hops = 3 if ttl is None else max(1, min(3, int(ttl)))
    return hops * toa_ms(len(line.encode("utf-8")) + ENVELOPE_BYTES) * 1.3 / 1000.0


def reply_hold_s(rx_text):
    """v1.8 §8: a request is never answered immediately — the requester is
    still turning its radio around (the inline Range PONG measured 100 % loss).
    Hold 4 x ToA of the packet just RECEIVED before the first reply frame.
    This used to come free from the 20 ms/char serial feed; now it is paid
    deliberately."""
    return 4.0 * toa_ms(len(rx_text.encode("utf-8")) + ENVELOPE_BYTES) / 1000.0


def fnv1a(text):
    """32-bit FNV-1a — the hash the fleet uses for dedup, slots and (v1.11)
    the alert namespace."""
    h = 0x811C9DC5
    for b in text.encode("utf-8"):
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    return h


def alert_ns(identity, salt=0):
    """2-char base36 alert namespace (v1.11 §5): two routers on one floor
    must not issue the same alert_id for different alerts, or a later cancel
    is ambiguous. Hashed from a stable host identity; salt bumps when a !RB
    beacon shows our ns under a foreign src."""
    seed = identity if salt == 0 else f"{identity}#{salt}"
    return b36(fnv1a(seed) % (36 * 36)).rjust(2, "0")


# The pulls that carry the optional trailing <router> field (v1.11), with
# the 0-based index that field occupies after a tab split.
ADDRESSED_PULLS = {"!GL": 2, "!GQ": 2, "!GN": 3, "!BL": 2, "!BQ": 3, "!BN": 4}

# Reply headers/chunks that, heard from another router, mean that object is
# already being served — key by object so a queued `*` reply can yield.
def overheard_key(text):
    head = text.split("\t")
    kind = head[0]
    if kind == "!GA":
        return ("menu",)
    if kind in ("!GR", "!GD") and len(head) > 1:
        return ("art", head[1])
    if kind in ("!BC", "!BT"):
        return ("cat",)
    if kind in ("!BR", "!BD") and len(head) > 2:
        return ("page", head[1], head[2])
    return None


def request_meta(rx_text, own_id):
    """(serve, star, key) of an inbound pull (v1.11 addressing)."""
    parts = rx_text.split("\t")
    idx = ADDRESSED_PULLS.get(parts[0])
    if idx is None:
        return True, False, None
    target = parts[idx].strip() if len(parts) > idx and parts[idx].strip() else "*"
    kind = parts[0]
    if kind == "!GL":
        key = ("menu",)
    elif kind in ("!GQ", "!GN"):
        key = ("art", parts[1]) if len(parts) > 1 else None
    elif kind == "!BL":
        key = ("cat",)
    else:
        key = ("page", parts[1], parts[2]) if len(parts) > 2 else None
    return target in ("*", own_id), target == "*", key


# §8a beacon yield (protocol v1.15): a stream announce (or any stream
# frame, for the announce-missed case) reserves the channel; while the
# reservation stands, this router's beacons (!RB here, HB/CS in the
# firmware via `pager hold`) stay quiet. Measured 2026-08-21: P10's CS at
# -40 dBm captured over T-Deck voice chunks at -52..-56 on every long
# note — median CS interval 10.4 s vs ~10 s of channel per 8 s note.
def nav_seconds(text, ttl):
    """Airtime reservation a received line implies, in seconds (0 = none)."""
    p = text.split("\t")
    kind = p[0]
    hops = 1 + 1.3 * max(1, int(ttl) if ttl else 1)
    try:
        if kind == "!VA" and len(p) > 3:          # voice: 215 B frames
            return min(180.0, int(p[3], 36) * (toa_ms(215) / 1000.0) * hops)
        if kind == "!GR" and len(p) > 2:          # article stream header
            return min(120.0, int(p[2], 36)
                       * (toa_ms(60 + ENVELOPE_BYTES) / 1000.0) * hops)
        if kind == "!BR" and len(p) > 3:          # book page header
            return min(120.0, int(p[3], 36)
                       * (toa_ms(60 + ENVELOPE_BYTES) / 1000.0) * hops)
        if kind in ("!GD", "!BD", "!VT"):         # stream frame: rolling 3xToA
            return 3.0 * (toa_ms(60 + ENVELOPE_BYTES) / 1000.0)
    except (ValueError, IndexError):
        return 0.0
    return 0.0


def nav_note(state, link, seconds):
    """Extend the channel reservation and mirror it into the firmware
    (HB + CS report) — throttled so a chunk stream does not spam the
    serial link with one hold command per frame."""
    until = time.time() + seconds
    if until <= state.nav_until:
        return
    state.nav_until = until
    if time.time() - state.nav_hold_sent >= 2.0:
        state.nav_hold_sent = time.time()
        try:
            link.slow_send(f"pager hold {int(seconds * 1000)}")
        except Exception:
            pass


def reply_after_hold(rx_text, target, *args, state=None, own_id=None):
    """Spawn a request-triggered reply after the §8 hold — plus, for a `*`
    pull in a multi-router cell (v1.11), our deterministic slot and a yield
    when another router's reply header is overheard first."""
    hold = reply_hold_s(rx_text)
    star, key = False, None
    if state is not None and own_id:
        _, star, key = request_meta(rx_text, own_id)
        if star and key is not None:
            hold += (fnv1a(own_id) % 4) * \
                (toa_ms(len(rx_text.encode("utf-8")) + ENVELOPE_BYTES) / 1000.0)
    asked = time.time()

    def run():
        time.sleep(hold)
        if star and key is not None and \
                state.overheard.get(key, 0.0) >= asked:
            print(f"yield: another router already answered {key}", flush=True)
            return
        target(*args)

    threading.Thread(target=run, daemon=True).start()


class Counter:
    """Monotonic base36 counter persisted across daemon restarts — !GA seq and
    !AL alert_id both need issue order to survive a reboot (v1.8: a receiver
    replaces its revision only on a GREATER seq, so a counter that restarts at
    zero would freeze every inbox until it caught up)."""

    def __init__(self, path):
        self.path = path
        self._lock = threading.Lock()
        try:
            with open(path) as fh:
                self.n = int(fh.read().strip() or 0)
        except Exception:
            self.n = 0

    def next(self):
        with self._lock:
            self.n += 1
            try:
                os.makedirs(os.path.dirname(self.path), exist_ok=True)
                tmp = self.path + ".tmp"
                with open(tmp, "w") as fh:
                    fh.write(str(self.n))
                os.replace(tmp, self.path)
            except Exception as e:
                print(f"counter: persist failed ({e})", flush=True)
            return self.n

BASE36 = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"


def b36(n, width=0):
    s = ""
    n = int(n)
    while n:
        s = BASE36[n % 36] + s
        n //= 36
    return (s or "0").rjust(width, "0")


def utf8_trunc(text, max_bytes):
    return text.encode("utf-8")[:max_bytes].decode("utf-8", errors="ignore")


# Typographic punctuation the device fonts don't carry (U+2026 rendered as
# tofu on the T-Deck, 2026-08-11). Korean wire copy is full of these; fold
# them to ASCII at the edge instead of growing every endpoint's font.
ASCII_FOLD = {
    "…": "...",   # … horizontal ellipsis
    "—": "-",     # — em dash
    "―": "-",     # ― horizontal bar
    "–": "-",     # – en dash
    "·": ",", "ㆍ": ",",    # list middots ("삼전·하닉")
    "↑": "+", "↓": "-",     # stock arrows ("0.35%↑")
    "▲": "+", "△": "+",     # finance up-triangles
    "▼": "-", "▽": "-",     # finance down-triangles
    "→": "->", "←": "<-",
    "℃": "C", "℉": "F",
    "㎡": "m2", "㎢": "km2", "㎞": "km",
    "㎏": "kg", "㎜": "mm", "㎝": "cm",
    "※": "*",
    "「": "'", "」": "'", "『": "'", "』": "'",
    "〈": "<", "〉": ">", "《": "<", "》": ">",
    "‘": "'", "’": "'",     # ' ' curly single quotes
    "“": '"', "”": '"',     # " " curly double quotes
    " ": " ",     # no-break space
    "​": "",      # zero-width space
}


def ascii_fold(text):
    for k, v in ASCII_FOLD.items():
        text = text.replace(k, v)
    return _EMOJI_RE.sub("", text).strip()


# Emoji and pictographs: no endpoint font carries them, so they land as tofu
# on the T-Deck and pager exactly like U+2026 did — and they cost 4 bytes of
# a 60 B line each. Anything heading for the air gets them removed; the
# dashboard's own chrome is unaffected (it renders in a browser).
_EMOJI_RE = re.compile(
    "[\U0001F000-\U0001FAFF\U00002600-\U000027BF\U0001F1E6-\U0001F1FF"
    "\U00002190-\U000021FF\U00002B00-\U00002BFF️‍]")


def gopher_fetch(host, port, selector):
    """Fetch one gopher selector; returns the raw response bytes."""
    with socket.create_connection((host, int(port)), timeout=GOPHER_TIMEOUT_S) as s:
        s.sendall(selector.encode("utf-8") + b"\r\n")
        chunks = []
        while True:
            data = s.recv(65536)
            if not data:
                break
            chunks.append(data)
    return b"".join(chunks)


def gopher_menu_items(raw):
    """Parse a gopher menu into [(title, selector)] — item types 0/1 only
    (documents and submenus); 'i' info lines and the '.' terminator are
    skipped."""
    items = []
    for line in raw.decode("utf-8", errors="replace").splitlines():
        if not line or line == ".":
            continue
        typ, rest = line[0], line[1:]
        if typ not in "01":
            continue
        parts = rest.split("\t")
        if len(parts) < 2:
            continue
        title, selector = parts[0].strip(), parts[1].strip()
        if title:
            items.append((title, selector))
    return items


def gopher_frames(raw, seq=None):
    """Menu bytes -> (rev, [wire lines]) ready for sysb64.

    v1.8: !GA carries a 4th field, a monotonic base36 `seq`. `rev` is a crc32
    and carries no order, so without this a late !GH from a superseded
    revision could wipe a receiver's inbox. Receivers replace a revision only
    on a greater seq. Deliberately not added to !GH, whose trailing `title`
    may itself contain tabs.
    """
    items = gopher_menu_items(raw)
    rev = b36(zlib.crc32(raw), 6)
    digest = b36(zlib.crc32("\n".join(s for _, s in items).encode()), 6)
    ga = f"!GA\t{rev}\t{b36(len(items))}\t{digest}"
    if seq is not None:
        ga += f"\t{b36(seq)}"
    lines = [ga]
    for title, selector in items:
        art = b36(zlib.crc32(selector.encode()), 6)
        head = f"!GH\t{rev}\t{art}\t"
        lines.append(head + utf8_trunc(ascii_fold(title),
                                       LINE_BUDGET - len(head.encode())))
    return rev, lines


def gopher_body_text(raw):
    """Gopher type-0 document bytes -> body text (terminator dot dropped,
    newlines encoded [NL] — the L2 chat convention — because the unframed
    line sender rejects literal newlines)."""
    text = ascii_fold(raw.decode("utf-8", errors="replace").replace("\r", ""))
    lines = text.split("\n")
    if lines and lines[-1] == "":
        lines.pop()
    if lines and lines[-1] == ".":
        lines.pop()
    return "\n".join(lines).replace("\n", "[NL]")


def gd_frames(art_id, body):
    """Article body -> ['!GD\\t<art>\\t<i>\\t<n>\\t<chunk>' ...], every line
    <= 60 B, chunks split on UTF-8 boundaries so plain index-ordered join
    restores the body byte-exactly."""
    head_max = len(f"!GD\t{art_id}\t".encode()) + 2 + 1 + 2 + 1  # i..2, tab, n..2, tab
    budget = LINE_BUDGET - head_max
    data = body.encode("utf-8")
    chunks = []
    pos = 0
    while pos < len(data):
        piece = data[pos:pos + budget].decode("utf-8", errors="ignore")
        if not piece:
            break
        chunks.append(piece)
        pos += len(piece.encode("utf-8"))
    n = len(chunks)
    return [f"!GD\t{art_id}\t{b36(i)}\t{b36(n)}\t{c}" for i, c in enumerate(chunks)]


# ── HTTP ─────────────────────────────────────────────────────────────────────

DASHBOARD_HTML = """<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Edge Router — P10</title><style>
:root{--bg:#0d1117;--card:#161b22;--line:#30363d;--fg:#e6edf3;--dim:#8b949e;
--ok:#3fb950;--bad:#f85149;--accent:#58a6ff}
*{box-sizing:border-box;margin:0}body{background:var(--bg);color:var(--fg);
font:14px/1.5 -apple-system,'Apple SD Gothic Neo',sans-serif;padding:16px;max-width:960px;margin:auto}
h1{font-size:18px;display:flex;gap:10px;align-items:center;flex-wrap:wrap}
.pill{font-size:11px;padding:2px 10px;border-radius:99px;border:1px solid var(--line)}
.pill.ok{color:var(--ok);border-color:var(--ok)}.pill.bad{color:var(--bad);border-color:var(--bad)}
.grid{display:grid;gap:12px;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));margin-top:14px}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.card h2{font-size:12px;color:var(--dim);text-transform:uppercase;letter-spacing:.08em;margin-bottom:8px}
.big{font-size:44px;font-weight:700;color:var(--accent)}.big small{font-size:16px;color:var(--dim)}
.sub{color:var(--dim);font-size:12px}
table{width:100%;border-collapse:collapse;font-size:13px}
td,th{padding:4px 6px;text-align:left;border-bottom:1px solid var(--line)}
th{color:var(--dim);font-weight:500}
canvas{width:100%;height:64px;margin-top:8px}
footer{margin-top:14px;color:var(--dim);font-size:11px}
</style></head><body>
<h1>🛰️ Edge Router <span id=anchor></span>
 <span class=pill id=port>port</span><span class=pill id=cs>CS</span>
 <span class=pill bad id=snd style="cursor:pointer">🔕 클릭해서 소리 켜기</span>
 <span class=sub id=up></span></h1>
<nav id=tabs style="display:flex;gap:6px;margin:0 0 12px">
 <button type=button data-tab=main class=tabbtn>대시보드</button>
 <button type=button data-tab=pos class=tabbtn>실내 측위 데모 (P14~P17)</button>
</nav>
<style>.tabbtn{background:var(--card);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 14px;cursor:pointer}
.tabbtn.on{background:var(--accent);color:#0d1117;border-color:var(--accent);font-weight:600}</style>
<div class=grid>
 <div class=card id=poscard style="grid-column:1/-1"><h2>📍 실내 측위 (Channel Sounding) <small style="font-weight:400;color:var(--dim)">고정 앵커 4 · 이동 노드 거리로 위치 계산</small></h2>
  <div id=spform style="display:flex;gap:6px;flex-wrap:wrap;align-items:center;font-size:12px;margin-bottom:8px">
   방 W <input id=sp_w size=4> H <input id=sp_h size=4>
   · 위험구역 X1 <input id=sp_x1 size=3> Y1 <input id=sp_y1 size=3> X2 <input id=sp_x2 size=3> Y2 <input id=sp_y2 size=3>
   · 앵커 높이 <input id=sp_az size=3> 태그 높이 <input id=sp_tz size=3>
   <button type=button id=sp_apply>적용</button><button type=button id=sp_clear>궤적 지우기</button>
   <a href="/track.csv" style="color:var(--accent)">CSV 내보내기</a>
   · <label><input type=checkbox id=sp_sim> 시뮬레이션 (하드웨어 없이 데모)</label>
   <span id=sp_note style="color:var(--dim)"></span></div>
  <div style="display:flex;gap:12px;flex-wrap:wrap">
   <canvas id=spcv width=900 height=560 style="flex:3 1 520px;max-width:100%;height:auto;aspect-ratio:900/560;margin-top:0;background:#0a0e14;border-radius:8px"></canvas>
   <div style="flex:1 1 260px;min-width:240px">
    <div id=spstate style="font-weight:600;margin-bottom:6px"></div>
    <table id=sppos></table>
    <div class=sub style="margin:10px 0 4px">보정 <span style="color:var(--dim)">(태그 보정은 v-mesh 앱에서 앵커 아래 서서)</span></div>
    <div id=spcal style="font-size:12px"></div>
    <div style="margin-top:6px;display:flex;gap:6px;flex-wrap:wrap">
     <button type=button id=sp_auto>앵커 자동 보정 시작 (5분)</button>
     <button type=button id=sp_autosolve>자동 보정 계산</button></div>
    <div class=sub style="margin:10px 0 4px">위험구역 이벤트 <span id=spcount></span></div>
    <pre id=spev style="max-height:260px;overflow:auto;font-size:11px;margin:0"></pre>
   </div></div></div>
 <div class=card><h2>Channel Sounding 거리</h2>
  <div class=big id=ifft>—<small> m</small></div>
  <div class=sub id=csdetail></div><canvas id=spark width=600 height=96></canvas>
  <table id=cspeers style="margin-top:8px"></table>
  <div class=sub style="margin-top:10px">노드 간 거리 (ifft, m) — 듀얼롤 노드가 서로 잰 값 포함</div>
  <table id=csmatrix style="margin-top:4px"></table></div>
 <div class=card><h2>LoRa 이웃</h2><table id=lora><tr><th>ID</th><th>RSSI</th><th>마지막 수신</th></tr></table>
  <div class=sub style="margin-top:6px">순수 릴레이(RAA/RBB)는 자기 id로 송신하지 않아 이 표에 나타나지 않습니다 (PROTOCOL.md §1). 릴레이도 하는 엔드포인트(F00, RELAY를 켠 마스크 노드)는 자기 id로 송신하므로 여기에 보이고, 슬롯을 받으면 아래 릴레이 표에 <code>!RS</code>로도 나옵니다 (v1.28 §6).</div>
  <div class=sub id=relaytransit style="margin-top:2px"></div>
  <table id=relays style="margin-top:6px"><tr><th>릴레이</th><th>가동</th><th>heard</th><th>fwd</th><th>drop</th><th>RSSI</th><th>마지막 !RS</th></tr></table></div>
 <div class=card><h2>이웃 라우터 (!RB, v1.11)</h2><table id=rtrs><tr><th>ns</th><th>caps</th><th>news</th><th>book</th><th>RSSI</th><th>마지막 비컨</th></tr></table></div>
 <div class=card><h2>Mesh 피어</h2><table id=mesh><tr><th>주소</th><th>ID</th><th>RSSI</th><th>마지막 MHB</th></tr></table></div>
 <div class=card><h2>CS 수집 (mesh 업링크)</h2><table id=meshcs><tr><th>측정 노드</th><th>ifft</th><th>ps</th><th>rtt</th><th>수신</th></tr></table></div>
 <div class=card><h2>🌡️ 기압 기준국 (BMP390)</h2>
  <div class=big id=baro_hpa>—<small> hPa</small></div>
  <div class=sub id=baro_detail>센서 대기 중</div></div>
 <div class=card><h2>🚗 차량 <small style="font-weight:400;color:var(--dim)">!CAR · v1.23</small></h2>
  <table id=cartab></table>
  <div class=sub style="margin-top:6px">주차 중엔 딥슬립 → 3분마다 비콘. 주행 중엔 비콘 없음(전환 때 1발) — 대신 HB로 살아 있음을 본다. <b>깨우기</b>는 주소지정 PING — 차가 PONG하고 30분간 깨어 있는다.</div></div>
 <div class=card id=soscard style="display:none;border-color:#e5534b"><h2 style="color:#ff7b72">🆘 SOS <small style="font-weight:400;color:var(--dim)">!SOS · v1.26</small></h2>
  <table id=sostab></table>
  <div class=sub>발신자는 60초마다 반복합니다. 같은 alarm 글자는 같은 사건입니다. 이 라우터(LLCC68)는 SOS 프로파일(SF12)로 못 따라가므로 normal 프로파일에서 들리는 것만 보입니다.</div></div>
 <div class=card><h2>✉️ 주소 지정 메시지 <small style="font-weight:400;color:var(--dim)">!MSG / !ACK · v1.27</small></h2>
  <div id=amsgs style="max-height:220px;overflow-y:auto;display:flex;flex-direction:column;gap:4px;margin-bottom:10px"></div>
  <form id=amsgform style="display:flex;gap:8px">
   <input id=amsgdst placeholder="대상 (P51)" maxlength=3 style="width:80px;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:8px;padding:6px 10px">
   <input id=amsgtext placeholder="40 B까지, 영수증 올 때까지 3번 송신" maxlength=40 style="flex:1;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:8px;padding:6px 10px">
   <button type=submit style="background:var(--accent);border:0;border-radius:8px;color:#fff;padding:6px 14px;cursor:pointer">보내기</button>
  </form><div class=sub id=amsgstat></div></div>
 <div class=card><h2>📍 위치 <small style="font-weight:400;color:var(--dim)">!POS · v1.24</small></h2>
  <table id=postab></table></div>
 <div class=card><h2>🕒 시계 <small style="font-weight:400;color:var(--dim)">!TM · v1.25</small></h2>
  <table id=tmtab></table>
  <div class=sub>G(GNSS) &gt; N(NTP) &gt; P(폰) &gt; R(중계). 기준은 이 Pi의 시계.</div></div>
 <div class=card><h2>🧪 필드 프로브 <small style="font-weight:400;color:var(--dim)">!TX · v1.26</small></h2>
  <div class=sub id=probesum>아직 없음</div>
  <table id=probetab style="margin-top:6px"></table>
  <div class=sub style="margin-top:6px"><a href="/probes.csv" style="color:var(--accent)">CSV 내보내기</a> — (run, seq)로 폰 CSV와 합칩니다</div></div>
 <div class=card><h2>📶 링크 점검 <small style="font-weight:400;color:var(--dim)">PING / PONG · v1.21+v1.26</small></h2>
  <form id=pingform style="display:flex;gap:8px;margin-bottom:8px">
   <input id=pingdst placeholder="대상 (P11)" maxlength=3 style="width:80px;background:var(--bg);color:var(--fg);border:1px solid var(--line);border-radius:8px;padding:6px 10px">
   <button type=submit style="background:var(--card);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 14px;cursor:pointer">PING</button>
   <span class=sub id=pingstat></span>
  </form>
  <table id=pongtab></table>
  <div class=sub>왕복 = 응답 그리드 포함(P10은 슬롯 6이라 6~7초). ← 상대가 들은 우리 신호, → 우리가 들은 응답.</div></div>
 <div class=card><h2>🌀 팬 제어 (LoRa)</h2>
  <table id=fantab><tr><th>팬</th><th>duty</th><th>RPM</th><th>수신</th><th>OTA</th></tr></table>
  <div class=sub id=fanota style="margin-top:6px"></div>
  <form id=fanform style="display:flex;gap:6px;margin-top:10px;flex-wrap:wrap">
   <input id=fantarget value="*" size=4 title="대상 (*=전체)"
    style="width:52px;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 8px;font:inherit;text-align:center">
   <input id=fanduty type=number min=0 max=100 value=50 title="duty %"
    style="width:64px;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 8px;font:inherit">
   <button style="background:var(--accent);border:0;border-radius:8px;color:#0d1117;font-weight:600;padding:6px 14px;cursor:pointer">설정</button>
   <button type=button id=fanget style="background:var(--card);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 14px;cursor:pointer">상태 요청</button>
   <button type=button id=fanota_btn title="LoRa로 팬 노드의 WiFi OTA 창을 엽니다(15분 자동 만료). 무장 중 팬은 0%로 멈추는 게 정상. 실제 업로드(espota)는 노드 SoftAP 전파 범위 안(수 m, 같은 방)에서만 됩니다 — 여기서 무장하고 노트북을 들고 노드 옆으로 가세요." style="background:var(--card);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 14px;cursor:pointer">OTA 무장</button>
  </form></div>
 <div class=card><h2>📡 레이더 (LD2450)</h2>
  <canvas id=radarcv width=280 height=210 style="width:100%;height:auto;background:#0a0e14;border-radius:8px"></canvas>
  <table id=radartab style="margin-top:8px"><tr><th>#</th><th>x</th><th>y</th><th>속도</th></tr></table>
  <div class=sub id=radarmeta>대기 중</div></div>
 <div class=card><h2>🔁 반복 송신 (LoRa)</h2>
  <div class=sub id=repstat>꺼짐</div>
  <form id=repform style="display:flex;gap:6px;margin-top:10px;flex-wrap:wrap">
   <input id=reptext placeholder="반복할 메시지" autocomplete=off
    style="flex:1;min-width:120px;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 10px;font:inherit">
   <input id=repint type=number min=15 value=60 title="간격(초, 최소 15)"
    style="width:70px;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 8px;font:inherit">
   <button style="background:var(--accent);border:0;border-radius:8px;color:#0d1117;font-weight:600;padding:6px 14px;cursor:pointer">시작</button>
   <button type=button id=repstop style="background:var(--card);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 14px;cursor:pointer">중지</button>
  </form></div>
 <div class=card style="grid-column:1/-1"><h2>🚨 재난 경보 (!AL 방송)</h2>
  <div id=alpresets style="display:flex;gap:6px;flex-wrap:wrap;margin-bottom:10px"></div>
  <label class=sub style="display:block;margin-bottom:8px">
   <input type=checkbox id=aldrill checked> <b>훈련 모드</b> — <code>mtype=T</code>로 발령 (전환기에는 지시문 [훈련] 표기도 함께)
  </label>
  <form id=alform style="display:flex;gap:6px;flex-wrap:wrap;align-items:center">
   <input id=altext placeholder="지시문 (예: 3층화재 서쪽계단 대피)" autocomplete=off
    style="flex:1;min-width:150px;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 10px;font:inherit">
   <label class=sub>심각도<input id=alsev type=number min=0 max=9 value=5
    style="width:52px;margin-left:4px;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px;font:inherit"></label>
   <label class=sub>구역<input id=alarea value="0" size=3
    style="width:52px;margin-left:4px;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px;font:inherit;text-align:center"></label>
   <label class=sub>만료(분)<input id=alexp type=number min=1 value=60
    style="width:60px;margin-left:4px;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px;font:inherit"></label>
   <button style="background:var(--bad);border:0;border-radius:8px;color:#fff;font-weight:700;padding:6px 16px;cursor:pointer">경보 발령 (3회 방송)</button>
  </form>
  <table id=altab style="margin-top:10px"><tr><th>#</th><th>구분</th><th>sev</th><th>지시</th><th>발령</th><th></th></tr></table></div>
 <div class=card style="grid-column:1/-1"><h2>📚 서가 (책 방송, v1.10)</h2>
  <div class=sub id=booksmeta>카탈로그 미방송 — 단말의 !BL 요청 또는 아래 버튼으로</div>
  <table id=bookstab style="margin-top:8px"><tr><th>id</th><th>제목</th><th>cid</th></tr></table>
  <button type=button id=bookscast style="margin-top:8px;background:var(--card);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:6px 14px;cursor:pointer;font:inherit">카탈로그 방송</button></div>
 <div class=card style="grid-column:1/-1"><h2>📰 뉴스 (Gopher → LoRa 방송)</h2>
  <div class=sub id=newsmeta>아직 방송 없음</div>
  <ol id=newslist style="margin:8px 0 0 20px;font-size:13px;line-height:1.9"></ol></div>
 <div class=card style="grid-column:1/-1"><h2>LoRa 메시지</h2>
  <div id=msgs style="max-height:220px;overflow-y:auto;display:flex;flex-direction:column;gap:4px;margin-bottom:10px"></div>
  <form id=sendform style="display:flex;gap:8px">
   <input id=msgin placeholder="LoRa로 보낼 메시지 (페이저 메시 전체에 방송)" autocomplete=off
    style="flex:1;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:8px 12px;font:inherit">
   <button style="background:var(--accent);border:0;border-radius:8px;color:#0d1117;font-weight:600;padding:8px 18px;cursor:pointer">전송</button>
  </form></div>
 <div class=card style="grid-column:1/-1"><h2>BLE Mesh 메시지</h2>
  <div id=mmsgs style="max-height:220px;overflow-y:auto;display:flex;flex-direction:column;gap:4px;margin-bottom:10px"></div>
  <form id=msendform style="display:flex;gap:8px">
   <input id=mmsgin placeholder="BLE 메시 그룹(0xC000)에 방송할 메시지" autocomplete=off
    style="flex:1;background:var(--bg);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:8px 12px;font:inherit">
   <button style="background:var(--accent);border:0;border-radius:8px;color:#0d1117;font-weight:600;padding:8px 18px;cursor:pointer">전송</button>
  </form></div>
 <div class=card style="grid-column:1/-1"><h2>프레임 로그 (LoRa 원문)</h2>
  <div id=flog style="max-height:260px;overflow-y:auto;font:11px ui-monospace,SFMono-Regular,Menlo,monospace;line-height:1.7;white-space:pre"></div></div>
</div>
<footer id=counts></footer>
<script>
const hist=[];
let spFilled=false;
const SP_COL=['#3fb950','#d29922','#f778ba','#a371f7','#58a6ff','#ff7b72'];
let lastSpace=null;
function showTab(t){try{localStorage.setItem('tab',t)}catch(e){}
document.querySelectorAll('.tabbtn').forEach(b=>b.classList.toggle('on',b.dataset.tab===t));
document.querySelectorAll('.grid > .card').forEach(c=>{c.hidden=(t==='pos')!==(c.id==='poscard')});
if(t==='pos')setTimeout(()=>{spFilled=false;tick()},0)}
document.querySelectorAll('.tabbtn').forEach(b=>b.onclick=()=>showTab(b.dataset.tab));
let _t0='main';try{_t0=localStorage.getItem('tab')||(location.hash==='#pos'?'pos':'main')}catch(e){}
showTab(location.hash==='#pos'?'pos':_t0);
// Between polls the dot glides: edged's Kalman filter gives each tag a smooth
// position and velocity (pos_live); the drawn dot eases toward that target,
// dead-reckoned by the velocity for up to 2 s, at 20 fps.
const spDrawn={};let spLast=null,spPoll=0;
function spSmooth(n,l,now){const dt=Math.min(Math.max(now-spPoll,0),2),tg={x:l.x+(l.vx||0)*dt,y:l.y+(l.vy||0)*dt};
const d=spDrawn[n];if(!d){spDrawn[n]={x:tg.x,y:tg.y,t:now};return tg}
const k=1-Math.exp(-(now-d.t)/0.5);d.x+=(tg.x-d.x)*k;d.y+=(tg.y-d.y)*k;d.t=now;return d}
function spRender(d,anim){
if(!anim){spLast=d;spPoll=Date.now()/1e3}
const sp=d.space;if(!sp)return;lastSpace=sp;
const ids=['w','h','x1','y1','x2','y2','az','tz'],vals=[sp.w,sp.h,...sp.zone,sp.anchor_z,sp.tag_z];
if(!spFilled){ids.forEach((k,i)=>{const e=document.getElementById('sp_'+k);e.value=vals[i]});spFilled=true}
const cv=document.getElementById('spcv'),g=cv.getContext('2d'),W=cv.width,H=cv.height,pad=36;
const sc=Math.min((W-2*pad)/sp.w,(H-2*pad)/sp.h),ox=pad,oy=H-pad;
const X=x=>ox+x*sc,Y=y=>oy-y*sc;
g.clearRect(0,0,W,H);
g.strokeStyle='#1f2a36';g.lineWidth=1;g.fillStyle='#6e7681';g.font='11px sans-serif';
for(let i=0;i<=Math.floor(sp.w);i++){g.beginPath();g.moveTo(X(i),Y(0));g.lineTo(X(i),Y(sp.h));g.stroke();g.fillText(i+'m',X(i)-6,oy+14)}
for(let j=0;j<=Math.floor(sp.h);j++){g.beginPath();g.moveTo(X(0),Y(j));g.lineTo(X(sp.w),Y(j));g.stroke();if(j)g.fillText(j+'m',4,Y(j)+4)}
const anyIn=Object.values(d.zone_in||{}).some(v=>v);
g.strokeStyle=anyIn?'#ff7b72':'#58a6ff';g.lineWidth=3;g.strokeRect(X(0),Y(sp.h),sp.w*sc,sp.h*sc);
const [zx1,zy1,zx2,zy2]=sp.zone;
g.fillStyle=anyIn?'rgba(255,123,114,.18)':'rgba(255,123,114,.07)';g.strokeStyle='#ff7b72';g.lineWidth=1.5;
g.fillRect(X(Math.min(zx1,zx2)),Y(Math.max(zy1,zy2)),Math.abs(zx2-zx1)*sc,Math.abs(zy2-zy1)*sc);
g.strokeRect(X(Math.min(zx1,zx2)),Y(Math.max(zy1,zy2)),Math.abs(zx2-zx1)*sc,Math.abs(zy2-zy1)*sc);
g.fillStyle='#ff7b72';g.font='13px sans-serif';g.fillText('위험구역',X((zx1+zx2)/2)-24,Y((zy1+zy2)/2)+4);
const now=Date.now()/1e3,nodes=Object.keys(d.pos||{}).sort(),col={};nodes.forEach((n,i)=>col[n]=SP_COL[i%SP_COL.length]);
for(const n of nodes){const pts=(d.trail||[]).filter(t=>t[1]===n);g.strokeStyle=col[n];g.globalAlpha=.55;g.lineWidth=2;g.beginPath();
pts.forEach((t,i)=>i?g.lineTo(X(t[2]),Y(t[3])):g.moveTo(X(t[2]),Y(t[3])));g.stroke();g.globalAlpha=1}
const aCol=['#3fb950','#d29922','#a371f7','#f778ba'];let ai=0;
for(const [aid,[ax,ay]] of Object.entries(sp.anchors)){g.fillStyle=aCol[ai++%4];g.fillRect(X(ax)-8,Y(ay)-8,16,16);
g.fillStyle='#c9d1d9';g.font='12px sans-serif';g.fillText(aid,X(ax)+(ax>sp.w/2?-34:10),Y(ay)+(ay>sp.h/2?22:-12))}
for(const n of nodes){const p=d.pos[n],l=spSmooth(n,(d.pos_live||{})[n]||p,now),old=now-p.ts>60;
for(const [aid,dist] of Object.entries(p.d||{})){const a=sp.anchors[aid];if(!a)continue;
g.strokeStyle=col[n];g.globalAlpha=.35;g.setLineDash([4,4]);g.beginPath();g.moveTo(X(a[0]),Y(a[1]));g.lineTo(X(p.x),Y(p.y));g.stroke();g.setLineDash([]);g.globalAlpha=1;
g.fillStyle='#8b949e';g.font='10px sans-serif';g.fillText(dist.toFixed(2)+'m',(X(a[0])+X(p.x))/2,(Y(a[1])+Y(p.y))/2)}
g.globalAlpha=old?.4:1;g.beginPath();g.arc(X(l.x),Y(l.y),Math.max(6,p.rms*sc),0,6.3);g.strokeStyle=col[n];g.lineWidth=2;g.stroke();
g.beginPath();g.arc(X(p.x),Y(p.y),5,0,6.3);g.fillStyle=col[n];g.fill();
g.fillStyle='#e6edf3';g.font='12px sans-serif';g.fillText(`${n} (${p.x.toFixed(2)}, ${p.y.toFixed(2)})m`,X(p.x)+10,Y(p.y)-10);g.globalAlpha=1}
if(d.sim){document.getElementById('sp_sim').checked=d.sim.on;
if(d.sim.on&&d.sim.truth){const tr=d.sim.truth;g.strokeStyle='#e6edf3';g.lineWidth=1.5;g.beginPath();
g.moveTo(X(tr.x)-6,Y(tr.y)-6);g.lineTo(X(tr.x)+6,Y(tr.y)+6);g.moveTo(X(tr.x)+6,Y(tr.y)-6);g.lineTo(X(tr.x)-6,Y(tr.y)+6);g.stroke();
g.fillStyle='#8b949e';g.font='10px sans-serif';g.fillText('실제 위치',X(tr.x)+8,Y(tr.y)+14)}}
if(anim)return;   // the frames below redraw the canvas only; tables and text per poll
const st=document.getElementById('spstate');
st.textContent=anyIn?'위험 · 위험구역 진입':(nodes.length?'정상':'측위 대기 — 이동 노드가 앵커 3개 이상을 재야 위치가 나옵니다');
st.style.color=anyIn?'#ff7b72':'var(--fg)';
{const c=d.calib||{};const cal=document.getElementById('spcal');
const fmt=o=>Object.entries(o||{}).map(([k,v])=>`${esc(k)} ${v>0?'+':''}${v} cm`).join(' · ')||'없음';
let h=`앵커 바이어스: ${fmt(c.bias_cm)}`;
if(c.tag)h+=`<br>태그 ${esc(c.tag)} 오프셋: ${fmt(c.offset_cm)}`;
if(c.active)h+=`<br><b>수집 중</b>: ${esc(c.tag)} @ ${esc(c.active.station)}, ${c.active.left_s}초 남음`;
if(c.range_model)h+=`<br>거리 모델: 측정 = ${c.range_model.k} × 참값 ${c.range_model.c>=0?'+':''}${c.range_model.c} m`;
const stn=Object.entries(c.stations||{}).filter(([k,v])=>v.n);if(stn.length)h+='<br>지점: '+stn.map(([k,v])=>`${esc(k)} ${v.n}개${v.done?' ✓':''}`).join(' · ');
if(c.result)h+=`<br>위치 오차 ${c.result.err_before_m??'?'} m → ${c.result.err_after_m??'?'} m (지점 하나 빼고 검증 ${c.result.loso_err_m??'?'} m)`;
const au=c.auto||{};if(au.left_s)h+=`<br><b>앵커 자동 보정 중</b>: ${au.left_s}초 남음, 앵커끼리 ${au.pairs}건`;
else if(au.result)h+=`<br>자동 보정: ${au.result.error?esc(au.result.error):'앵커쌍 '+Object.keys(au.result.pairs||{}).length+'개'}`;
cal.innerHTML=h;}
const pt=document.getElementById('sppos');
pt.innerHTML=nodes.length?'<tr><th>노드</th><th>X</th><th>Y</th><th>잔차</th><th>앵커</th><th>갱신</th></tr>':'';
for(const n of nodes){const p=d.pos[n];pt.innerHTML+=`<tr><td style="color:${col[n]}">${esc(n)}${d.zone_in&&d.zone_in[n]?' <b style="color:#ff7b72">위험</b>':''}</td><td>${p.x.toFixed(2)}</td><td>${p.y.toFixed(2)}</td><td>${(p.rms*100).toFixed(0)} cm</td><td>${p.n}/4</td><td>${age(p.ts)}</td></tr>`}
const ev=d.zone_events||[];document.getElementById('spcount').textContent=`· 진입 ${ev.filter(e=>e.event==='enter').length}회`;
document.getElementById('spev').innerHTML=ev.slice().reverse().map(e=>{const t=new Date(e.ts*1e3).toTimeString().slice(0,8);
return e.event==='enter'?`<span style="color:#ff7b72">[${t}] 위험 진입 #${e.n} · ${esc(e.node)} (${e.x}, ${e.y})m</span>`:`<span style="color:#3fb950">[${t}] 구역 이탈 · ${esc(e.node)} (${e.x}, ${e.y})m</span>`}).join(String.fromCharCode(10));
const na=Object.keys(sp.anchors).length;document.getElementById('sp_note').textContent=`앵커 ${na}개: ${Object.keys(sp.anchors).join(', ')}`}
(function spLoop(){if(spLast&&document.getElementById('spcv').offsetParent)spRender(spLast,true);setTimeout(()=>requestAnimationFrame(spLoop),50)})();
async function spPost(path,body){try{await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body||{})});spFilled=false;tick()}catch(e){alert('실패: '+e)}}
document.getElementById('sp_apply').onclick=()=>{const v=k=>parseFloat(document.getElementById('sp_'+k).value);
const w=v('w'),h=v('h');spPost('/space',{w,h,anchor_z:v('az'),tag_z:v('tz'),zone:[v('x1'),v('y1'),v('x2'),v('y2')],
anchors:Object.fromEntries(Object.keys(lastSpace.anchors).map((a,i)=>[a,[[0,w,w,0][i%4],[0,0,h,h][i%4]]]))})};
document.getElementById('sp_clear').onclick=()=>spPost('/track_clear');
document.getElementById('sp_auto').onclick=()=>{if(confirm('앵커 P14~P17이 5분 동안 서로를 잽니다. 그동안 태그 측위가 조금 느려집니다. 시작할까요?'))spPost('/calib/auto',{dur_s:300})};
document.getElementById('sp_autosolve').onclick=async()=>{try{const r=await (await fetch('/calib/solve',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mode:'auto'})})).json();alert(r.error?('실패: '+r.error):('앵커 바이어스(cm): '+JSON.stringify(r.bias_cm)))}catch(e){alert('실패: '+e)}};
document.getElementById('sp_sim').onchange=e=>spPost('/sim',{on:e.target.checked});
function age(t){const s=Date.now()/1e3-t;return s<60?`${s|0}초 전`:s<3600?`${s/60|0}분 전`:`${s/3600|0}시간 전`}
function esc(s){return s.replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;')}
// ---- 수신 차임: chime_webaudio.html의 "FM 합성 (원본 재현)" 프리셋 이식 ----
const LN1000=Math.log(1000);
const FM_PATCH={pairs:[
{fc:3363.1,adb:0.0,t60:0.280,fm:1691.7,i0:0.0,iEnv:0.09,iTau:0.012},
{fc:2513.2,adb:-13.0,t60:0.317,fm:841.8,i0:0.40,iEnv:0.38,iTau:0.015},
{fc:2612.0,adb:-15.0,t60:0.045,fm:250.0,i0:0.0,iEnv:2.50,iTau:0.005}],
sines:[{fc:1539.0,adb:-28.0,t60:0.440},{fc:7542.7,adb:-25.5,t60:0.262}],
attack:0.0015,haas:0.00116};
const mulberry32=s=>()=>{s|=0;s=s+0x6D2B79F5|0;let t=Math.imul(s^s>>>15,1|s);
t=t+Math.imul(t^t>>>7,61|t)^t;return((t^t>>>14)>>>0)/4294967296};
let actx=null;
function fmStrike(ctx,dest,t0,tail,rand){
const stop=t0+tail,jit=f=>t0+rand()/f;
for(const p of FM_PATCH.pairs){
const car=new OscillatorNode(ctx,{frequency:p.fc});
const amp=new GainNode(ctx,{gain:0});
const a=Math.pow(10,p.adb/20);
amp.gain.setValueAtTime(0,t0);
amp.gain.linearRampToValueAtTime(a,t0+FM_PATCH.attack);
amp.gain.setTargetAtTime(0,t0+FM_PATCH.attack,p.t60/LN1000);
if(p.iEnv>0||p.i0>0){
const mod=new OscillatorNode(ctx,{frequency:p.fm});
const dev=new GainNode(ctx);
dev.gain.setValueAtTime((p.i0+p.iEnv)*p.fm,t0);
dev.gain.setTargetAtTime(p.i0*p.fm,t0,p.iTau);
mod.connect(dev).connect(car.frequency);
mod.start(jit(p.fm));mod.stop(stop);}
car.connect(amp).connect(dest);
car.start(jit(p.fc));car.stop(stop);}
for(const s of FM_PATCH.sines){
const osc=new OscillatorNode(ctx,{frequency:s.fc});
const amp=new GainNode(ctx,{gain:0});
const a=Math.pow(10,s.adb/20);
amp.gain.setValueAtTime(0,t0);
amp.gain.linearRampToValueAtTime(a,t0+FM_PATCH.attack);
amp.gain.setTargetAtTime(0,t0+FM_PATCH.attack,s.t60/LN1000);
osc.connect(amp).connect(dest);
osc.start(jit(s.fc));osc.stop(stop);}}
function playChime(){
if(!audioReady)return; // 잠금 상태에선 조용히 스킵 (배지가 안내)
try{
const ctx=actx,now=ctx.currentTime;
const bus=new GainNode(ctx,{gain:0.55*0.8});
const merger=new ChannelMergerNode(ctx,{numberOfInputs:2});
const delay=new DelayNode(ctx,{delayTime:FM_PATCH.haas,maxDelayTime:0.01});
bus.connect(merger,0,0);bus.connect(delay).connect(merger,0,1);
merger.connect(ctx.destination);
const rand=mulberry32(8),STRIKES=4,INTERVAL=0.128;
const dur=(STRIKES-1)*INTERVAL+0.6;
for(let k=0;k<STRIKES;k++)
fmStrike(ctx,bus,now+0.02+k*INTERVAL,dur-k*INTERVAL,rand);
}catch(e){}}
let lastRxTs=null,audioReady=false;
// 브라우저 오토플레이 정책: AudioContext는 반드시 사용자 제스처 안에서
// 생성·재개해야 한다. 성공(state==='running')할 때까지 모든 클릭/키에서
// 재시도하고, 잠금 상태는 헤더 배지로 보여준다.
function tryUnlock(){
if(audioReady)return;
try{
if(!actx)actx=new (window.AudioContext||window.webkitAudioContext)();
actx.resume().then(()=>{
if(actx.state==='running'){
audioReady=true;
const b=document.getElementById('snd');
b.textContent='🔔 소리 켜짐';b.className='pill ok';b.style.cursor='default';
// 확인음 없음 — 차임은 오직 수신 메시지에만 울린다
}});
}catch(e){}}
addEventListener('pointerdown',tryUnlock);
addEventListener('keydown',tryUnlock);
function renderChat(el,msgs,metaFn){
const stick=el.scrollTop+el.clientHeight>=el.scrollHeight-10;
el.innerHTML=msgs.map(m=>{
if(m.dir==='sys')
return `<div style="align-self:center;color:var(--dim);font-size:11px;`+
`padding:2px 0">${esc(m.text)} · ${age(m.ts)}</div>`;
const tx=m.dir==='tx';
const meta=tx?((m.acks&&m.acks.length)?'✓ '+m.acks.join(', '):'송신'):metaFn(m);
return `<div style="align-self:${tx?'flex-end':'flex-start'};max-width:80%;`+
`background:${tx?'#1f3a5f':'#21262d'};border:1px solid var(--line);`+
`border-radius:10px;padding:5px 10px;font-size:13px">${esc(m.text)}`+
`<span style="color:var(--dim);font-size:10px;margin-left:8px">${meta} · ${age(m.ts)}</span></div>`;
}).join('');
if(stick)el.scrollTop=el.scrollHeight;}
function drawRadarCard(rd){
const rc=document.getElementById('radarcv'),g=rc.getContext('2d');
g.clearRect(0,0,rc.width,rc.height);
g.strokeStyle='#30363d';g.fillStyle='#8b949e';g.font='9px sans-serif';g.lineWidth=1;
const CX=rc.width/2,H=rc.height,SX=rc.width/8000,SY=H/6000;
for(let r=1;r<=6;r++){g.beginPath();g.arc(CX,0,r*1000*SY,0,Math.PI);g.stroke();
g.fillText(r+'m',CX+3,r*1000*SY-3);}
g.beginPath();g.moveTo(CX,0);g.lineTo(CX,H);g.stroke();
const rt=document.getElementById('radartab');rt.innerHTML='<tr><th>#</th><th>x</th><th>y</th><th>속도</th></tr>';
if(!rd)return;
rd.targets.forEach((t,i)=>{
const hasF=t.fx_mm!==undefined;
const px=CX+(hasF?t.fx_mm:t.x_mm)*SX,py=(hasF?t.fy_mm:t.y_mm)*SY;
const col=t.v_cms<0?'#f85149':t.v_cms>0?'#58a6ff':'#8b949e';
if(hasF){ // raw 측정치는 흐린 점, 칼만 궤적이 본체
g.fillStyle='rgba(139,148,158,.35)';g.beginPath();
g.arc(CX+t.x_mm*SX,t.y_mm*SY,2.5,0,7);g.fill();
const vx=t.fvx_mms*SX*.6,vy=t.fvy_mms*SY*.6; // 0.6s 리드 벡터
if(Math.abs(t.fvx_mms)+Math.abs(t.fvy_mms)>60){
g.strokeStyle=col;g.lineWidth=2;g.beginPath();g.moveTo(px,py);
g.lineTo(px+vx,py+vy);g.stroke();g.lineWidth=1;
g.fillStyle=col;g.beginPath();g.arc(px+vx,py+vy,2,0,7);g.fill();}}
g.fillStyle=col;g.beginPath();g.arc(px,py,5,0,7);g.fill();
g.fillStyle='#e6edf3';g.fillText(String(i+1),px+7,py+3);
const dir=t.v_cms<0?'↑ 접근':t.v_cms>0?'↓ 이탈':'· 정지';
const vv=hasF?Math.round(Math.hypot(t.fvx_mms,t.fvy_mms)/10):Math.abs(t.v_cms);
rt.innerHTML+=`<tr><td>${i+1}</td><td>${((hasF?t.fx_mm:t.x_mm)/1000).toFixed(2)} m</td><td>${((hasF?t.fy_mm:t.y_mm)/1000).toFixed(2)} m</td><td>${dir} ${vv} cm/s</td></tr>`;});
if(!rd.targets.length)rt.innerHTML+='<tr><td colspan=4 style="color:var(--dim)">감지된 타깃 없음</td></tr>';
const oc=rd.occ||{};
const dwell=oc.count&&oc.since?age(oc.since).replace(" 전",""):null;
document.getElementById('radarmeta').textContent=
`재실 ${oc.count??rd.targets.length}명${dwell?` (${dwell}째)`:''} · 입장 ${oc.entries??0} · 퇴장 ${oc.exits??0}${window.radarLive?' · ⚡ live':' · '+age(rd.ts)}`;
}
window.radarLive=false;
let radarEv=null,radarRxAt=0;      // 마지막 SSE 이벤트(1Hz) + 수신 시각
const radarRender={};              // slot -> 이징된 렌더 좌표
try{
const es=new EventSource('/radar_stream');
es.onopen=()=>{window.radarLive=true};
es.onerror=()=>{window.radarLive=false};
es.onmessage=e=>{try{radarEv=JSON.parse(e.data);radarRxAt=performance.now()}catch(_){}}
}catch(_){}
// 30fps 애니메이션: 칼만 상태(pos+vel)를 dead-reckoning으로 사영,
// 새 이벤트 도착 시 점프 대신 프레임당 20% 이징 수렴.
function radarAnim(){
if(window.radarLive&&radarEv){
const ext=Math.min((performance.now()-radarRxAt)/1000,2); // 외삽 상한 2s
const live=new Set();
const targets=radarEv.targets.map(t=>{
if(t.fx_mm===undefined)return t;
live.add(t.slot);
const px=t.fx_mm+t.fvx_mms*ext,py=t.fy_mm+t.fvy_mms*ext;
const r=radarRender[t.slot]||(radarRender[t.slot]={x:px,y:py});
r.x+=(px-r.x)*0.2;r.y+=(py-r.y)*0.2;
return Object.assign({},t,{fx_mm:r.x,fy_mm:r.y});});
for(const s in radarRender)if(!live.has(+s))delete radarRender[s];
drawRadarCard(Object.assign({},radarEv,{targets}));
}
setTimeout(()=>requestAnimationFrame(radarAnim),33);
}
radarAnim();
function draw(){const c=document.getElementById('spark'),x=c.getContext('2d');
x.clearRect(0,0,c.width,c.height);if(hist.length<2)return;
const min=Math.min(...hist),max=Math.max(...hist),pad=(max-min)||1;
x.beginPath();x.strokeStyle='#58a6ff';x.lineWidth=2;
hist.forEach((v,i)=>{const px=i/(hist.length-1)*c.width,
py=c.height-8-((v-min)/pad)*(c.height-16);i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke()}
async function tick(){try{
const d=await (await fetch('/status')).json();
document.getElementById('anchor').textContent=d.anchor_id;
document.getElementById('up').textContent=`daemon ${(d.uptime_s/60)|0}분 · 보드 재부팅 ${d.board_boots}회`;
const p=document.getElementById('port');p.textContent=d.port_connected?'시리얼 연결':'시리얼 끊김';
p.className='pill '+(d.port_connected?'ok':'bad');
const cs=document.getElementById('cs');cs.textContent=d.cs.connected?'CS 측정 중':'CS 끊김';
cs.className='pill '+(d.cs.connected?'ok':'bad');
if(d.cs.last){document.getElementById('ifft').innerHTML=d.cs.last.ifft.toFixed(2)+'<small> m</small>';
document.getElementById('csdetail').textContent=
`phase_slope ${d.cs.last.phase_slope?.toFixed(2)} m · rtt ${d.cs.last.rtt?.toFixed(2)} m · ${age(d.cs.last.ts)}`;
hist.push(d.cs.last.ifft);if(hist.length>150)hist.shift();draw()}
const cpt=document.getElementById('cspeers');const cps=Object.entries(d.cs.peers||{});
cpt.innerHTML=cps.length?'<tr><th>리플렉터</th><th>ifft</th><th>ps</th><th>rtt</th><th>측정</th></tr>':'';
for(const[id,p]of cps.sort())
cpt.innerHTML+=`<tr><td>${esc(id)}${id===d.cs.peer&&d.cs.connected?' <small>(측정 중)</small>':''}</td><td><b>${p.ifft?.toFixed(2)} m</b></td><td>${p.phase_slope?.toFixed(2)}</td><td>${p.rtt?.toFixed(2)}</td><td>${age(p.ts)}</td></tr>`;
const csMx=Object.values(d.cs_matrix||{});const csMt=document.getElementById('csmatrix');
const csIds=[...new Set(csMx.flatMap(m=>[m.a,m.b]))].sort();
csMt.innerHTML=csIds.length?'<tr><th></th>'+csIds.map(i=>`<th>${esc(i)}</th>`).join('')+'</tr>':'';
for(const r of csIds){let row=`<tr><th>${esc(r)}</th>`;
for(const c of csIds){if(r===c){row+='<td style="color:var(--dim)">·</td>';continue}
const m=csMx.find(m=>(m.a===r&&m.b===c)||(m.a===c&&m.b===r));
if(!m||m.ifft==null){row+='<td style="color:var(--dim)">—</td>';continue}
const old=(Date.now()/1e3-m.ts)>180;
row+=`<td title="${esc(m.by)} 측정 · ${age(m.ts)} · n=${m.n}" style="${old?'color:var(--dim)':''}">${m.ifft.toFixed(2)}</td>`}
csMt.innerHTML+=row+'</tr>'}
spRender(d);
const lt=document.getElementById('lora');lt.innerHTML='<tr><th>ID</th><th>RSSI</th><th>마지막 수신</th></tr>';
for(const[id,n]of Object.entries(d.lora_neighbours))
lt.innerHTML+=`<tr><td>${id}</td><td>${n.rssi??'—'} dBm</td><td>${age(n.last_seen)}</td></tr>`;
const mt=document.getElementById('mesh');mt.innerHTML='<tr><th>주소</th><th>ID</th><th>RSSI</th><th>마지막 MHB</th></tr>';
for(const[a,m]of Object.entries(d.mesh_peers))
mt.innerHTML+=`<tr><td>${a}</td><td>${m.id}</td><td>${m.rssi} dBm</td><td>${age(m.last_seen)}</td></tr>`;
const ct=document.getElementById('meshcs');ct.innerHTML='<tr><th>측정 노드</th><th>ifft</th><th>ps</th><th>rtt</th><th>수신</th></tr>';
const cm2m=v=>v<0?'—':(v/100).toFixed(2)+' m';
for(const[a,c]of Object.entries(d.mesh_cs||{}))
ct.innerHTML+=`<tr><td>${a}</td><td>${cm2m(c.ifft_cm)}</td><td>${cm2m(c.ps_cm)}</td><td>${cm2m(c.rtt_cm)}</td><td>${age(c.ts)}</td></tr>`;
if(d.baro){
document.getElementById('baro_hpa').innerHTML=d.baro.hpa.toFixed(1)+'<small> hPa</small>';
document.getElementById('baro_detail').textContent=
`고도(해면기준) ${d.baro.alt_m.toFixed(1)} m · ${d.baro.temp_c.toFixed(1)} °C · ${age(d.baro.ts)}`;
}
if(!window.radarLive)drawRadarCard(d.radar);
const rp=d.repeat||{};
document.getElementById('repstat').textContent=rp.enabled?
`켜짐 — "${rp.text.length>24?rp.text.slice(0,24)+'…':rp.text}" · ${rp.interval_s}s 간격 · ${rp.sent}회 송신${rp.last_ts?' · 마지막 '+age(rp.last_ts):''}`:'꺼짐';
const ft=document.getElementById('fantab');ft.innerHTML='<tr><th>팬</th><th>duty</th><th>RPM</th><th>수신</th><th>OTA</th></tr>';
const fans=Object.entries(d.fans||{});
if(!fans.length)ft.innerHTML+='<tr><td colspan=5 style="color:var(--dim)">응답한 팬 없음</td></tr>';
const OTA_WIN=15*60;const otaNotes=[];
for(const[id,f]of fans){
let ota='<span style="color:var(--dim)">—</span>';
if(f.ota){const left=OTA_WIN-(Date.now()/1e3-f.ota.ts);
if(f.ota.state==='UP'&&left>0){ota=`<b style="color:var(--accent)">UP</b> ${esc(f.ota.ip||'')} <small>(${Math.ceil(left/60)}분 남음)</small>`;
otaNotes.push(`${esc(id)}: OTA 창 열림 — espota 대상 ${esc(f.ota.ip||'')}, 무장 중이라 팬 0% 클램프(멈춤 정상). 노드 SoftAP 가까이서 업로드.`);}
else if(f.ota.state==='UP')ota='<span style="color:var(--dim)">만료(추정)</span>';
else ota=`DOWN <small>${age(f.ota.ts)}</small>`;}
if(f.hunt)otaNotes.push(`${esc(id)}: HUNT ${esc(f.hunt.phase)} ${esc(f.hunt.detail||'')} (${age(f.hunt.ts)})`);
ft.innerHTML+=`<tr><td>${esc(id)}</td><td>${f.duty??'—'}${f.duty!=null?'%':''}</td><td>${f.rpm??'—'}</td><td>${f.ts?age(f.ts):'—'}</td><td>${ota}</td></tr>`;}
document.getElementById('fanota').textContent=otaNotes.join(' · ');
const carT=document.getElementById('cartab');const carE=Object.entries(d.cars||{});
carT.innerHTML='<tr><th>차량</th><th>상태</th><th>실내</th><th>배터리</th><th>링크</th><th>수신</th><th></th></tr>';
if(!carE.length)carT.innerHTML+='<tr><td colspan=7 style="color:var(--dim)">들린 차량 없음</td></tr>';
for(const[cid,c]of carE){
let st=(c.parked?'주차':'주행')+(c.hot?' <b style="color:var(--bad,#e5534b)">과열</b>':'')+(c.low?' <b style="color:var(--warn,#d29922)">저전압</b>':'');
if(c.parked&&c.parked_since)st+=` <small>(${age(c.parked_since)}부터)</small>`;
const env=(c.temp!=null?c.temp.toFixed(1)+'°C':'—')+' / '+(c.hum!=null?Math.round(c.hum)+'%':'—')+(c.hpa!=null?' / '+c.hpa+' hPa':'');
let bat=c.vbat_mv!=null?`${c.pct}% <small>(${c.vbat_mv} mV${c.state==='D'?', 충전 중 과대':''})</small>`:'—';
if(c.vmin!=null)bat+=`<br><small>최저 ${c.vmin} mV (${age(c.vmin_ts)}) · <a href="/car_vbat.csv?id=${esc(cid)}" style="color:var(--accent)">전압 기록 CSV</a></small>`;
if(c.silent_since)st+=` <b style="color:#ff7b72">무응답 ${age(c.silent_since)}부터</b> <small>(마지막 ${c.vbat_mv??'?'} mV — 방전 또는 전파 두절)</small>`;
const dd=(c.deaths||[]).filter(x=>x.last_mv!=null);if(dd.length)bat+=`<br><small>끊기기 직전 전압: ${dd.slice(-3).map(x=>x.last_mv+' mV').join(', ')}</small>`;
const lnk=`${c.hops==null?'?':c.hops===0?'직접':c.hops+'홉'} · ${c.rssi??'?'} dBm`;
const nowS=Date.now()/1e3;const hbFresh=c.hb_ts&&(nowS-c.hb_ts)<180;
const stale=(nowS-c.ts)>400&&!hbFresh;
const alias=Object.entries(d.car_alias||{}).find(([k,v])=>v===cid);
const seen=`!CAR ${age(c.ts)} <small>· ${c.beacons}회</small>`+(c.hb_ts?`<br><small>HB${alias?' '+esc(alias[0]):''} ${age(c.hb_ts)}${c.hb_rssi!=null?' · '+c.hb_rssi+' dBm':''}</small>`:'');
if(!c.parked&&hbFresh)st+=' <small>(비콘 없음 · HB로 확인)</small>';
carT.innerHTML+=`<tr${stale?' style="opacity:.55"':''}><td>${esc(cid)}</td><td>${st}</td><td>${env}</td><td>${bat}</td><td>${lnk}</td><td>${seen}</td><td><button type=button class=carwake data-id="${esc(cid)}" style="background:var(--card);border:1px solid var(--line);border-radius:8px;color:var(--fg);padding:4px 10px;cursor:pointer">깨우기</button></td></tr>`;}
carT.querySelectorAll('button.carwake').forEach(b=>b.onclick=async()=>{
try{const r=await fetch('/ping',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({dst:b.dataset.id})});
b.textContent=r.ok?'보냄':'실패';}catch(e){b.textContent='실패'}});
// ── v1.24-v1.27 planes ──
const sosE=Object.values(d.sos||{});const sosC=document.getElementById('soscard');
sosC.style.display=sosE.length?'':'none';
if(sosE.length){const st=document.getElementById('sostab');st.innerHTML='<tr><th>노드</th><th>alarm</th><th>내용</th><th>위치</th><th>배터리</th><th>처음</th><th>마지막</th><th>복사본</th><th>링크</th></tr>';
for(const s of sosE.sort((a,b)=>b.ts-a.ts)){const live=(Date.now()/1e3-s.ts)<180;
const pos=(s.lat!=null&&s.lon!=null)?`<a href="https://www.openstreetmap.org/?mlat=${s.lat}&mlon=${s.lon}#map=18/${s.lat}/${s.lon}" target=_blank style="color:var(--accent)">${s.lat.toFixed(5)}, ${s.lon.toFixed(5)}</a>`:'—';
st.innerHTML+=`<tr${live?'':' style="opacity:.55"'}><td><b>${esc(s.id)}</b></td><td>${esc(s.alarm)}</td><td><b style="color:#ff7b72">${esc(s.text||'')}</b></td><td>${pos}</td><td>${s.batt??'—'}%</td><td>${age(s.first)}</td><td>${age(s.ts)}</td><td>${s.copies}</td><td>${s.hops==null?'?':s.hops===0?'직접':s.hops+'홉'} · ${s.rssi??'?'} dBm</td></tr>`;}}
const am=document.getElementById('amsgs');const amStick=am.scrollTop+am.clientHeight>=am.scrollHeight-10;
am.innerHTML=(d.amsgs||[]).map(m=>{const tx=m.dir==='tx';
let meta;if(tx){meta=m.state==='acked'?`✓ ${esc(m.ack_from||'')} 영수증 (${m.tries}회)`:m.state==='undelivered'?`✗ 미전달 (${m.tries}회)`:`영수증 대기 ${m.tries}/3`;}
else meta=(m.dir==='heard'?'엿들음 → '+esc(m.dst)+' · ':'')+`${m.hops==null?'?':m.hops===0?'직접':m.hops+'홉'} · ${m.rssi??'?'} dBm`;
const who=tx?`→ ${esc(m.dst)}`:`${esc(m.src)} →${m.dir==='heard'?' '+esc(m.dst):''}`;
return `<div style="align-self:${tx?'flex-end':'flex-start'};max-width:80%;background:${tx?'#1f3a5f':m.dir==='heard'?'#1b1f24':'#21262d'};border:1px solid var(--line);border-radius:10px;padding:5px 10px;font-size:13px;${m.dir==='heard'?'opacity:.7':''}"><span style="color:var(--dim);font-size:11px">${who} · #${esc(m.mid)}</span><br>${esc(m.text)}<span style="color:var(--dim);font-size:10px;margin-left:8px">${meta} · ${age(m.ts)}</span></div>`;}).join('')||'<div class=sub>아직 없음</div>';
if(amStick)am.scrollTop=am.scrollHeight;
const pt2=document.getElementById('postab');const posE=Object.values(d.positions||{});
pt2.innerHTML='<tr><th>노드</th><th>위치</th><th>정확도</th><th>출처</th><th>층</th><th>fix 나이</th><th>수신</th><th>링크</th></tr>';
if(!posE.length)pt2.innerHTML+='<tr><td colspan=8 style="color:var(--dim)">들린 위치 없음</td></tr>';
for(const p of posE.sort((a,b)=>b.ts-a.ts)){const srcN={P:'폰',G:'GNSS',M:'수동'}[p.src]||p.src;
const pos=(p.lat!=null&&p.lon!=null)?`<a href="https://www.openstreetmap.org/?mlat=${p.lat}&mlon=${p.lon}#map=18/${p.lat}/${p.lon}" target=_blank style="color:var(--accent)">${p.lat.toFixed(5)}, ${p.lon.toFixed(5)}</a>`:'—';
pt2.innerHTML+=`<tr><td><b>${esc(p.id)}</b></td><td>${pos}</td><td>${p.acc_m!=null?'±'+p.acc_m+' m':'—'}</td><td>${esc(srcN)}</td><td>${esc(p.floor)}</td><td>${p.age_s!=null?p.age_s+' s':'—'}</td><td>${age(p.ts)}</td><td>${p.hops==null?'?':p.hops===0?'직접':p.hops+'홉'} · ${p.rssi??'?'} dBm</td></tr>`;}
const tt=document.getElementById('tmtab');const tmE=Object.values(d.clocks||{});
tt.innerHTML='<tr><th>노드</th><th>노드 시계 (수신 시점)</th><th>출처</th><th>동기 나이</th><th>tz</th><th>이 Pi와 차이</th><th>수신</th></tr>';
if(!tmE.length)tt.innerHTML+='<tr><td colspan=7 style="color:var(--dim)">들린 시계 없음</td></tr>';
for(const c of tmE.sort((a,b)=>b.ts-a.ts)){const srcN={G:'GNSS',N:'NTP',P:'폰',R:'중계'}[c.src]||c.src;
tt.innerHTML+=`<tr><td><b>${esc(c.id)}</b>${c.own?' <span style="color:var(--dim)">(이 노드)</span>':''}</td><td>${new Date(c.epoch*1e3).toLocaleString('ko-KR')}</td><td>${esc(srcN)}</td><td>${c.age_s!=null?c.age_s+' s':'—'}</td><td>${esc(c.tz)}</td><td>${c.offset_s>0?'+':''}${c.offset_s} s</td><td>${age(c.ts)}</td></tr>`;}
const prb=d.probes||[];const ps=document.getElementById('probesum');const ptab=document.getElementById('probetab');
if(!prb.length){ps.textContent='아직 없음';ptab.innerHTML='';}else{
const runs={};for(const p of prb){const k=p.src+'/'+p.run;const r=runs[k]=runs[k]||{src:p.src,run:p.run,n:0,maxseq:0,rssi:[],last:0};r.n++;r.maxseq=Math.max(r.maxseq,p.seq||0);if(p.rssi!=null)r.rssi.push(p.rssi);r.last=Math.max(r.last,p.ts);}
ps.textContent=`${d.probe_count}건 수신 (최근 ${prb.length}건 표시)`;
ptab.innerHTML='<tr><th>보낸 노드</th><th>run</th><th>들음 / 최대 seq</th><th>RSSI 중앙값</th><th>마지막</th></tr>';
for(const r of Object.values(runs).sort((a,b)=>b.last-a.last)){const rs=r.rssi.sort((a,b)=>a-b);const med=rs.length?rs[rs.length>>1]:null;
ptab.innerHTML+=`<tr><td>${esc(r.src)}</td><td>${esc(r.run)}</td><td>${r.n} / ${r.maxseq}${r.maxseq?` <small>(${Math.round(100*r.n/r.maxseq)}%)</small>`:''}</td><td>${med??'—'} dBm</td><td>${age(r.last)}</td></tr>`;}}
const pg=document.getElementById('pongtab');const pongs=(d.pongs||[]).slice().reverse().slice(0,12);
pg.innerHTML='<tr><th>seq</th><th>대상</th><th>응답</th><th>왕복</th><th>← 상대가 들은 우리</th><th>→ 우리가 들은 응답</th><th>시각</th></tr>';
if(!pongs.length)pg.innerHTML+='<tr><td colspan=7 style="color:var(--dim)">아직 없음</td></tr>';
for(const p of pongs)pg.innerHTML+=`<tr><td>${p.seq}</td><td>${esc(p.dst)}</td><td>${esc(p.from)}${p.from!==p.dst?' <small style="color:var(--warn,#d29922)">(다른 노드)</small>':''}</td><td>${p.rtt_s} s</td><td>${p.prssi!=null?p.prssi+' dBm / '+p.psnr+' dB':'<small>(2필드 PONG)</small>'}</td><td>${p.rssi??'?'} dBm / ${p.snr??'?'} dB</td><td>${age(p.ts)}</td></tr>`;
const ltc=document.getElementById('lora');for(const tr of ltc.querySelectorAll('tr')){const id=tr.cells[0]&&tr.cells[0].textContent;const cls=(d.node_classes||{})[id];if(cls&&tr.cells[0]&&!tr.cells[0].querySelector('small'))tr.cells[0].innerHTML+=` <small style="color:var(--dim)">${({vehicle:'차량',mask:'마스크',relay:'릴레이',fan:'팬',router:'라우터'})[cls]||cls}</small>`;}
const at=document.getElementById('altab');
at.innerHTML='<tr><th>#</th><th>구분</th><th>sev</th><th>지시</th><th>발령</th><th></th></tr>';
const als=d.alerts||[];
if(!als.length)at.innerHTML+='<tr><td colspan=6 style="color:var(--dim)">발령된 경보 없음</td></tr>';
const cancelled=new Set(als.filter(a=>a.mtype==='C').map(a=>a.ref));
for(const a of als){
const kind=a.mtype==='C'?'취소':a.mtype==='U'?'갱신':a.mtype==='T'?'훈련':'경보';
const dead=a.ts+a.exp_min*60<Date.now()/1e3;
const note=cancelled.has(a.id)?' <span style="color:var(--dim)">(해제됨)</span>'
:dead?' <span style="color:var(--dim)">(만료)</span>':'';
const act=(a.mtype!=='C'&&!cancelled.has(a.id)&&!dead)
?`<button data-cancel="${a.id}" style="background:var(--card);border:1px solid var(--line);border-radius:6px;color:var(--fg);padding:2px 8px;font-size:11px;cursor:pointer">해제</button>`:'';
at.innerHTML+=`<tr><td>${a.id}</td><td>${kind}</td><td>${a.sev}</td><td>${esc(a.text)}${note}</td><td>${age(a.ts)}</td><td>${act}</td></tr>`;}
at.querySelectorAll('[data-cancel]').forEach(b=>b.onclick=()=>{
const id=b.getAttribute('data-cancel');
if(confirm(`경보 #${id}를 해제(취소) 방송합니다. 진행할까요?`))
alPost({mtype:'C',ref:id,sev:0,text:'상황 해제'});});
const bt2=document.getElementById('bookstab');
bt2.innerHTML='<tr><th>id</th><th>제목</th><th>cid</th></tr>';
const bks=d.books||{};
if(bks.rev){
document.getElementById('booksmeta').textContent=
`rev ${bks.rev} seq ${bks.seq} · ${bks.count}권 · 마지막 방송 ${age(bks.ts)}`;
for(const b of bks.items||[])
bt2.innerHTML+=`<tr><td>${b.id}</td><td>${esc(b.title)}</td><td>${b.cid}</td></tr>`;
}else if((bks.items||[]).length){
document.getElementById('booksmeta').textContent=
`서가 ${bks.items.length}권 로드됨 · 카탈로그 미방송 (단말 !BL 또는 아래 버튼)`;
for(const b of bks.items)
bt2.innerHTML+=`<tr><td>${b.id}</td><td>${esc(b.title)}</td><td>${b.cid}</td></tr>`;
}else bt2.innerHTML+='<tr><td colspan=3 style="color:var(--dim)">아직 없음</td></tr>';
const g=d.gopher||{};
if(g.rev){
document.getElementById('newsmeta').textContent=
`rev ${g.rev}${g.seq?' seq '+g.seq:''} · ${g.count}건 · 마지막 방송 ${age(g.ts)}${g.busy?' · 방송 중…':''}`;
document.getElementById('newslist').innerHTML=(g.items||[]).map(it=>
`<li>${esc(it.title)} <span style="color:var(--dim);font-size:10px">#${it.id}</span></li>`).join('');
}
renderChat(document.getElementById('msgs'),d.lora_messages||[],m=>`${m.rssi??'?'} dBm`);
renderChat(document.getElementById('mmsgs'),d.mesh_messages||[],
m=>`${m.from??m.addr??'?'} · ${m.rssi??'?'} dBm`);
const rx=[...(d.lora_messages||[]),...(d.mesh_messages||[])].filter(m=>m.dir==='rx');
const newest=rx.length?Math.max(...rx.map(m=>m.ts)):0;
if(lastRxTs===null){lastRxTs=newest}          // 초기 로드: 과거분엔 침묵
else if(newest>lastRxTs){lastRxTs=newest;playChime()}
const rt=document.getElementById('rtrs');
rt.innerHTML='<tr><th>ns</th><th>caps</th><th>news</th><th>book</th><th>RSSI</th><th>마지막 비컨</th></tr>';
const rtrs=Object.entries(d.routers||{});
if(rtrs.length)for(const[ns,r]of rtrs)
rt.innerHTML+=`<tr><td style="font-family:monospace">${esc(ns)}</td><td>${esc(r.caps||'-')}</td><td style="font-family:monospace">${esc(r.news_rev||'-')}</td><td style="font-family:monospace">${esc(r.book_rev||'-')}</td><td>${r.rssi??'?'} dBm</td><td>${age(r.ts)}</td></tr>`;
else rt.innerHTML+='<tr><td colspan=6 style="color:var(--dim)">아직 없음</td></tr>';
const rlt=document.getElementById('relays');
rlt.innerHTML='<tr><th>릴레이</th><th>가동</th><th>heard</th><th>fwd</th><th>drop</th><th>RSSI</th><th>마지막 !RS</th></tr>';
const rls=Object.entries(d.relays||{});
if(rls.length)for(const[id,r]of rls)
rlt.innerHTML+=`<tr><td style="font-family:monospace">${esc(id)}</td><td>${r.up_s>=3600?(r.up_s/3600|0)+'h':(r.up_s/60|0)+'m'}</td><td>${r.heard}</td><td>${r.fwd}</td><td>${r.drop}</td><td>${r.rssi??'?'} dBm</td><td>${age(r.ts)}</td></tr>`;
else rlt.innerHTML+='<tr><td colspan=7 style="color:var(--dim)">!RS 수신 없음 — 릴레이 쪽 옵트인 필요 (v1.17, 기본 off)</td></tr>';
const rtr=d.relay_transit||{};
document.getElementById('relaytransit').textContent=
rtr.last_ts?`릴레이 경유 수신: 최근 10분 ${rtr.count_10m}건 · 마지막 ${age(rtr.last_ts)} (펌웨어 dedup 탓에 릴레이가 직접 경로를 이긴 프레임만 잡힙니다)`:
'릴레이 경유 수신: 아직 없음 (직접 경로가 살아 있는 동안은 정상)';
const fl=document.getElementById('flog');
const flStick=fl.scrollTop+fl.clientHeight>=fl.scrollHeight-20||!fl.dataset.n;
fl.innerHTML=(d.frames||[]).map(f=>{
const t=new Date(f.ts*1000).toTimeString().slice(0,8);
const ar=f.dir==='tx'?'<span style="color:#3fb950">&raquo;</span>':'<span style="color:#58a6ff">&laquo;</span>';
const meta=[f.ttl!=null?'ttl'+f.ttl:null,f.hops?f.hops:null,f.rssi!=null?f.rssi+'dBm':null,f.snr!=null?f.snr+'dB':null].filter(Boolean).join(' ');
return `<div><span style="color:var(--dim)">${t}</span> ${ar} <span style="display:inline-block;min-width:140px;color:var(--dim)">${esc(meta)}</span>${esc(f.line.split('\t').join('\\t'))}</div>`;
}).join('');
fl.dataset.n=(d.frames||[]).length;
if(flStick)fl.scrollTop=fl.scrollHeight;
document.getElementById('counts').textContent='events: '+
Object.entries(d.event_counts).map(([k,v])=>`${k} ${v}`).join(' · ');
}catch(e){document.getElementById('port').className='pill bad'}}
document.getElementById('amsgform').onsubmit=async e=>{e.preventDefault();
const dst=document.getElementById('amsgdst').value.trim().toUpperCase(),text=document.getElementById('amsgtext').value.trim();
const st=document.getElementById('amsgstat');if(!dst||!text)return;
try{const r=await fetch('/amsg',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({dst,text})});const j=await r.json();
st.textContent=r.ok?`#${j.mid} 보냄 - 영수증 대기`:(j.error||'실패');if(r.ok)document.getElementById('amsgtext').value='';}catch(err){st.textContent='실패'}};
document.getElementById('pingform').onsubmit=async e=>{e.preventDefault();
const dst=document.getElementById('pingdst').value.trim().toUpperCase();const st=document.getElementById('pingstat');if(!dst)return;
try{const r=await fetch('/ping',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({dst})});const j=await r.json();
st.textContent=r.ok?`보냄: ${j.sent.split(String.fromCharCode(9)).join(' ')} - 응답은 7초쯤 뒤`:(j.error||'실패');}catch(err){st.textContent='실패'}};
function wireSend(formId,inputId,url){
document.getElementById(formId).addEventListener('submit',async ev=>{
ev.preventDefault();
const inp=document.getElementById(inputId),text=inp.value.trim();
if(!text)return;
inp.disabled=true;
try{await fetch(url,{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify({text})});inp.value='';tick()}
catch(e){alert('전송 실패: '+e)}
inp.disabled=false;inp.focus();
});}
wireSend('sendform','msgin','/send');
wireSend('msendform','mmsgin','/mesh_send');
async function fanPost(body){
try{await fetch('/fan',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify(body)});setTimeout(tick,3000)}
catch(e){alert('팬 명령 실패: '+e)}}
document.getElementById('fanform').addEventListener('submit',ev=>{
ev.preventDefault();
fanPost({target:document.getElementById('fantarget').value.trim()||'*',
duty:parseInt(document.getElementById('fanduty').value,10)});});
document.getElementById('fanget').addEventListener('click',()=>{
fanPost({target:document.getElementById('fantarget').value.trim()||'*'});});
document.getElementById('fanota_btn').addEventListener('click',()=>{
const t=document.getElementById('fantarget').value.trim()||'*';
if(t==='*'){alert('OTA 무장은 팬 하나를 지정하세요 (예: F00). 전체(*) 무장은 막아 둡니다.');return;}
if(!confirm(`${t} 의 OTA 창을 엽니다 (15분). 무장 중 팬은 멈춥니다. 계속?`))return;
fanPost({target:t,cmd:'OTA'});});
async function repPost(body){
try{await fetch('/repeat',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify(body)});tick()}catch(e){alert('반복 송신 실패: '+e)}}
document.getElementById('repform').addEventListener('submit',ev=>{
ev.preventDefault();
const t=document.getElementById('reptext').value.trim();
if(!t)return;
repPost({text:t,interval_s:parseInt(document.getElementById('repint').value,10)||60});});
document.getElementById('repstop').addEventListener('click',()=>repPost({enabled:false}));
document.getElementById('bookscast').addEventListener('click',async()=>{
try{await fetch('/books_announce',{method:'POST'});setTimeout(tick,3000)}
catch(e){alert('서가 방송 실패: '+e)}});
// 훈련 시나리오 프리셋: 한 번 누르면 폼이 채워지고, 발령은 여전히 명시적으로.
const AL_PRESETS=[
{k:'🔥 화재',t:'3층화재 서쪽계단 대피',sev:8,area:'3',exp:30},
{k:'🏚️ 지진',t:'지진 발생 책상밑 대피',sev:9,area:'0',exp:15},
{k:'🌊 침수',t:'지하 침수 상층으로 이동',sev:7,area:'B1',exp:60},
{k:'🧪 가스',t:'가스누출 창문열고 대피',sev:8,area:'0',exp:30},
{k:'📢 대피완료',t:'대피 완료 현장 대기',sev:3,area:'0',exp:60}];
const alp=document.getElementById('alpresets');
AL_PRESETS.forEach(p=>{
const b=document.createElement('button');
b.type='button';b.textContent=p.k;
b.style.cssText='background:var(--card);border:1px solid var(--line);border-radius:99px;color:var(--fg);padding:5px 12px;font:inherit;font-size:12px;cursor:pointer';
b.onclick=()=>{document.getElementById('altext').value=p.t;
document.getElementById('alsev').value=p.sev;
document.getElementById('alarea').value=p.area;
document.getElementById('alexp').value=p.exp;
document.getElementById('altext').focus()};
alp.appendChild(b)});
async function alPost(body){
try{const r=await fetch('/alert',{method:'POST',headers:{'Content-Type':'application/json'},
body:JSON.stringify(body)});
const j=await r.json();
if(!j.ok)alert('경보 실패: '+(j.error||'?'));
tick();return j}catch(e){alert('경보 실패: '+e)}}
document.getElementById('alform').addEventListener('submit',async ev=>{
ev.preventDefault();
const t=document.getElementById('altext').value.trim();
if(!t)return;
const drill=document.getElementById('aldrill').checked;
const sev=parseInt(document.getElementById('alsev').value,10);
if(!confirm((drill?'훈련 경보(mtype=T)':'⚠️ 실제 경보(mtype=A)')+'를 3회 방송합니다.\\n\\n"'+t+'"\\n심각도 '+sev+' · 진행할까요?'))return;
const j=await alPost({text:t,sev:sev,mtype:drill?'T':'A',
area:document.getElementById('alarea').value.trim()||'0',
exp_min:parseInt(document.getElementById('alexp').value,10)||60});
if(j&&j.ok)document.getElementById('altext').value='';});
tick();setInterval(tick,2000);
</script></body></html>"""


RELAY_TTL_MESH = 3


def reply_ttl(arrived_ttl):
    """Hop-adaptive reply ttl (v1.8 §8): hops = MESH - ttl_arrived, reply =
    hops + 1. A directly reachable requester is served at ttl=1, a third of
    the airtime; a 2-hop requester still gets 3. Unknown arrival ttl (older
    firmware that does not log it) falls back to mesh-wide."""
    if not arrived_ttl:
        return RELAY_TTL_MESH
    hops = RELAY_TTL_MESH - int(arrived_ttl)
    return max(1, min(RELAY_TTL_MESH, hops + 1))


def send_l1_line(link, line, ttl=None):
    """One L1 system line as a single unframed LoRa packet."""
    cmd = "pager sysb64 " + base64.b64encode(line.encode("utf-8")).decode()
    if ttl is not None:
        cmd += f" {int(ttl)}"
    link.state.note_frame("tx", line, ttl=int(ttl) if ttl is not None else 3)
    link.slow_send(cmd)


def amsg_thread(state, link):
    """Sender side of §5 v1.27 on this router: receipts after their hold,
    our own messages up to three sends. Decides under the lock, transmits
    outside it (slow_send paces on the serial link)."""
    while True:
        time.sleep(0.3)
        try:
            with state._lock:
                todo = state.amsg_tick(time.time())
            for line, ttl in todo:
                send_l1_line(link, line, ttl)
        except Exception as e:  # never let a bad line stop receipts
            print(f"amsg: {e}", file=sys.stderr)


def send_l1_stream(state, link, lines, label="", ttl=None):
    """Send a multi-packet L1 stream with airtime-honest pacing (v1.8 §8),
    yielding the channel to !AL whenever an alert preempts (the stream pauses
    and resumes; receivers close the resulting gap with !GN, no restart)."""
    hops = RELAY_TTL_MESH if ttl is None else max(1, min(RELAY_TTL_MESH, int(ttl)))
    air = sum(hops * toa_ms(len(l.encode()) + ENVELOPE_BYTES) for l in lines)
    print(f"tx: {label or 'stream'} — {len(lines)} frames at ttl {hops} "
          f"(~{air / 1000:.1f} s of channel at ttl {hops})", flush=True)
    # The sysb64 command returns as soon as it is fed; the radio transmits
    # the ToA *after* that, asynchronously. The §8 gap is defined from the
    # END of a transmission (rpi3's transmit() blocks), so sleep ToA + gap
    # or consecutive frames pile into the firmware queue and go out
    # back-to-back — the receiver then drops 2-5 chunks per page while it
    # is still processing the previous packet (observed 2026-08-18).
    with state.stream_lock:
        # our own stream: keep the firmware's HB/CS out of our inter-frame
        # gaps too (same §8a discipline we ask of others)
        try:
            est = sum(toa_ms(len(l.encode("utf-8")) + ENVELOPE_BYTES) / 1000.0
                      + frame_gap_s(l, ttl) for l in lines)
            link.slow_send(f"pager hold {int(min(est, 180.0) * 1000)}")
        except Exception:
            pass
        for i, line in enumerate(lines):
            state.alert_idle.wait()      # !AL takes the head of every queue
            send_l1_line(link, line, ttl)
            toa = toa_ms(len(line.encode("utf-8")) + ENVELOPE_BYTES) / 1000.0
            # last frame: hold the lock for its ToA so the next stream
            # cannot collide with our tail still on the air
            time.sleep(toa + (frame_gap_s(line, ttl) if i < len(lines) - 1
                              else 0.1))


def alert_broadcast(state, link, mtype, sev, area, exp, ref, text):
    """!AL — unsolicited, repeated 3x, preempts document streams (v1.8)."""
    alert_id = state.alert_ns + b36(state.alert_ctr.next())
    line = (f"!AL\t{alert_id}\t{mtype}\t{sev}\t{area}\t{exp}\t{ref}\t-\t{text}")
    over = len(line.encode("utf-8")) - LINE_BUDGET
    if over > 0:  # trim the trailing instruction, never the header fields
        text = utf8_trunc(text, max(0, len(text.encode("utf-8")) - over))
        line = f"!AL\t{alert_id}\t{mtype}\t{sev}\t{area}\t{exp}\t{ref}\t-\t{text}"
    state.alert_idle.clear()             # pause any running !GD/menu stream
    try:
        for r in range(3):               # 3x repeat, fresh pktid each
            # Always mesh-wide: an alert is unsolicited, so there is no
            # requester to derive hops from — everyone must hear it.
            send_l1_line(link, line, RELAY_TTL_MESH)
            if r < 2:
                # + ToA: the send is async, the gap runs from TX end
                time.sleep(toa_ms(len(line.encode("utf-8"))
                                  + ENVELOPE_BYTES) / 1000.0
                           + frame_gap_s(line))
    finally:
        state.alert_idle.set()
    state.alerts.insert(0, {"id": alert_id, "mtype": mtype, "sev": sev,
                            "area": area, "exp_min": exp, "ref": ref,
                            "text": text, "ts": time.time()})
    del state.alerts[8:]
    state.add_message("sys", f"[경보] #{alert_id} sev {sev} - {text}")
    print(f"alert: {line!r} x3", flush=True)
    return {"ok": True, "alert_id": alert_id, "line": line}


# ── Book plane — !B* (protocol v1.10) ───────────────────────────────────────
#
# Long documents move a page at a time, pulled by the reader; the router
# never pushes a book. Identity is upstream-derived (book_id from the
# selector, cid from the body) so any router on the same shelf advertises
# byte-identical frames. Wire contract: gopher-over-lora lora/PROTOCOL.md §5,
# upstream contract: rpi3-lora-edge-router docs/BOOK_UPSTREAM.md.

BOOK_ID_CHARS = 4
# Reserved header widths so every !BD line fits 60 B without knowing the
# page count in advance: "!BD" tab id:4 tab page:<=4 tab i:<=2 tab
_BOOK_HEAD_RESERVE = 3 + 1 + BOOK_ID_CHARS + 1 + 4 + 1 + 2 + 1
BOOK_CHUNK_BUDGET = LINE_BUDGET - _BOOK_HEAD_RESERVE   # 43 B of UTF-8


def crc_id(data):
    """6-char zero-padded base36 crc32 — rev/digest ids (reference wire.crc_id)."""
    if isinstance(data, str):
        data = data.encode("utf-8")
    return b36(zlib.crc32(data), 6)


def book_id_of(selector):
    return b36(zlib.crc32(selector.encode("utf-8")) % 36 ** BOOK_ID_CHARS,
               BOOK_ID_CHARS)


def chunk_fixed(body, budget=BOOK_CHUNK_BUDGET):
    """UTF-8-boundary chunks; index-ordered join is byte-exact."""
    data = body.encode("utf-8")
    out, pos = [], 0
    while pos < len(data):
        piece = data[pos:pos + budget].decode("utf-8", errors="ignore")
        if not piece:
            break
        out.append(piece)
        pos += len(piece.encode("utf-8"))
    return out


_BOOK_CID_RE = re.compile(r"^[0-9A-Z]{4}$")


class BookShelf:
    """Upstream-backed, memory-cached, page-serving (bench-scale port of the
    rpi3 reference Library)."""

    def __init__(self, cfg):
        self.host = cfg["gopher_host"]
        self.port = cfg["gopher_port"]
        self.index_sel = cfg.get("books_index_selector", "/books/index")
        self.page_size = max(1, int(cfg.get("book_page_size", "20")))
        self.cap = int(cfg.get("book_max_bytes", str(2 * 1024 * 1024)))
        self._lock = threading.Lock()
        self.index = []     # ordered: {"id","selector","cid","bytes","title"}
        self.books = {}     # id -> {"cid","title","chunks","pages"}

    def refresh_index(self):
        raw = gopher_fetch(self.host, self.port, self.index_sel)
        entries = []
        for line in raw.decode("utf-8", errors="replace").splitlines():
            line = line.rstrip("\r")
            if not line or line.startswith("#") or line == ".":
                continue
            parts = line.split("\t", 3)
            if len(parts) < 4:
                continue
            sel, cid, size, title = (p.strip() for p in parts)
            if not _BOOK_CID_RE.match(cid):
                print(f"books: {sel} skipped: bad cid {cid!r}", flush=True)
                continue
            try:
                if int(size) > self.cap:
                    print(f"books: {sel} skipped: {size} B over the "
                          f"{self.cap} B cap", flush=True)
                    continue
            except ValueError:
                pass
            entries.append({"id": book_id_of(sel), "selector": sel,
                            "cid": cid, "title": title})
        with self._lock:
            self.index = entries
        return entries

    def ensure_cached(self, bid):
        with self._lock:
            entry = next((e for e in self.index if e["id"] == bid), None)
            book = self.books.get(bid)
        if entry is None:
            return None
        if book is not None and book["cid"] == entry["cid"]:
            return book
        body = gopher_body_text(gopher_fetch(self.host, self.port,
                                             entry["selector"]))
        chunks = chunk_fixed(body)
        book = {"cid": entry["cid"], "title": entry["title"],
                "chunks": chunks,
                "pages": max(1, -(-len(chunks) // self.page_size))}
        with self._lock:
            self.books[bid] = book
        return book

    def catalog_frames(self, seq):
        """(rev, [!BC, !BT...]) — mirrors the reference byte for byte."""
        with self._lock:
            entries = list(self.index)
        books = []
        for e in entries:
            b = self.ensure_cached(e["id"])
            if b is not None:
                books.append({"id": e["id"], "cid": b["cid"],
                              "pages": b["pages"], "title": b["title"]})
        identity = "\n".join(f"{b['id']}\t{b['cid']}\t{b['pages']}\t{b['title']}"
                             for b in books)
        rev = crc_id(identity)
        digest = crc_id("\n".join(b["id"] for b in books))
        lines = [f"!BC\t{rev}\t{b36(len(books))}\t{digest}\t{b36(seq)}"]
        for b in books:
            head = (f"!BT\t{rev}\t{b['id']}\t{b36(b['pages'])}\t{b['cid']}\t")
            budget = LINE_BUDGET - len(head.encode("utf-8"))
            lines.append(head + utf8_trunc(ascii_fold(b["title"]), budget))
        return rev, lines

    def page_frames(self, bid, page):
        book = self.ensure_cached(bid)
        if book is None:
            return None
        if page < 0 or page >= book["pages"]:
            print(f"books: page {page} outside 0..{book['pages']-1} of {bid}",
                  flush=True)
            return None
        chunks = book["chunks"][page * self.page_size:
                                (page + 1) * self.page_size]
        p36 = b36(page)
        frames = [f"!BD\t{bid}\t{p36}\t{b36(i)}\t{c}"
                  for i, c in enumerate(chunks)]
        crc = b36(zlib.crc32("".join(chunks).encode("utf-8")), 6)
        header = f"!BR\t{bid}\t{p36}\t{b36(len(frames))}\t{crc}"
        return header, frames


def rb_receive(state, text, ev):
    """A !RB beacon (v1.11). The console parser does not surface the envelope
    src, but we never hear our own TX — every received beacon is another
    router, so "our ns on the air" is a collision by definition."""
    p = (text.split("\t") + ["-"] * 9)[:9]
    ns = p[2].strip() or "-"
    state.routers[ns] = {"caps": p[1], "news_rev": p[3], "book_rev": p[4],
                         "lat": p[5], "lon": p[6], "floor": p[7],
                         "room": p[8], "rssi": ev.get("rssi"),
                         "ts": time.time()}
    if ns == state.alert_ns:
        state.ns_salt += 1
        try:
            with open(state.ns_salt_path, "w") as fh:
                fh.write(str(state.ns_salt))
        except Exception as e:
            print(f"ns salt persist failed ({e})", flush=True)
        was = state.alert_ns
        state.alert_ns = alert_ns(state.ns_identity, state.ns_salt)
        print(f"alert ns collision: a peer also uses {was} — rehashed to "
              f"{state.alert_ns}", flush=True)


def beacon_caps(state):
    """The `caps` field is normative — "services this router answers" (§5) —
    so it is derived, never asserted. Hardcoding "NBA" made this router the
    strongest beacon a T-Deck could hear while it held no news at all, and
    every addressed !GL went to the one node that could not answer it
    (observed 2026-09-08, gopher-over-lora#22).

    `A` is unconditional: alerts originate here and need no upstream."""
    caps = ""
    if state.gopher.get("items"):
        caps += "N"
    if state.books.get("items"):
        caps += "B"
    return caps + "A"


def beacon_thread(state, link, cfg):
    """!RB every beacon_interval_s ± jitter, always ttl=1 (v1.11 §5: the RSSI
    of a relayed beacon is the relay's — devices select on direct signal)."""
    import random
    interval = float(cfg.get("beacon_interval_s", "60"))
    jitter = float(cfg.get("beacon_jitter_s", "10"))
    while True:
        time.sleep(max(5.0, interval + random.uniform(-jitter, jitter)))
        if not state.port_connected:
            continue
        # §8a: yield to a running stream (theirs via nav_until, ours via the
        # stream lock) — but never sit out more than one own period.
        deadline = time.time() + interval
        while (time.time() < state.nav_until
               or state.stream_lock.locked()) and time.time() < deadline:
            time.sleep(1.0)
        try:
            line = "\t".join(["!RB", beacon_caps(state), state.alert_ns,
                              state.gopher.get("rev") or "-",
                              state.books.get("rev") or "-",
                              cfg.get("router_lat", "-") or "-",
                              cfg.get("router_lon", "-") or "-",
                              cfg.get("router_floor", "-") or "-",
                              cfg.get("router_room", "-") or "-"])
            send_l1_line(link, line, 1)
            print(f"tx: beacon {line!r}", flush=True)
        except Exception as e:
            print(f"beacon skipped ({e})", flush=True)


def cache_save(state, name, obj):
    """Persist a served plane (news menu, book catalog) so a daemon restart
    while the upstream is away does not empty the dashboard and the beacon.
    Both planes come from one gopher server on another machine; when that
    machine sleeps, this router used to come up with nothing to serve and
    nothing to advertise — 2026-09-15, 27 h of an empty shelf and news card
    while E01, which persists, kept serving from its cache."""
    path = os.path.join(getattr(state, "state_dir", "/var/lib/edge-router"),
                        name + ".json")
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp"
        with open(tmp, "w") as fh:
            json.dump(dict(obj, saved_ts=time.time()), fh, ensure_ascii=False)
        os.replace(tmp, path)
    except Exception as e:
        print(f"cache: {name} save failed ({e})", flush=True)


def car_vbat_append(state, dev):
    """One row per !CAR into state_dir/vbat_<car>.csv — the discharge curve
    for calibrating the percent table against this car's real cut-off."""
    path = os.path.join(getattr(state, "state_dir", "/var/lib/edge-router"),
                        f"vbat_{dev['car']}.csv")
    try:
        new = not os.path.exists(path)
        with open(path, "a") as fh:
            if new:
                fh.write("time,state,flags,vbat_mv,temp_c,hops,rssi,up_s\n")
            fh.write(f"{time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(dev['t']))},"
                     f"{dev['state']},{dev['flags'] or ''},{dev['vbat_mv'] if dev['vbat_mv'] is not None else ''},"
                     f"{dev['temp_c'] if dev['temp_c'] is not None else ''},"
                     f"{dev['hops'] if dev['hops'] is not None else ''},"
                     f"{dev['rssi'] if dev['rssi'] is not None else ''},"
                     f"{dev['up_s'] if dev['up_s'] is not None else ''}\n")
    except OSError as e:
        print(f"cars: vbat log failed ({e})", flush=True)


def cars_backfill(state, events_log, tail_bytes=4 * 1024 * 1024):
    """Replay the logged !CAR beacons (tail of the JSONL log, oldest first)
    into state.cars with their original timestamps. Derived events from the
    replay are dropped — they were already written when they happened."""
    try:
        with open(events_log, "rb") as fh:
            fh.seek(0, os.SEEK_END)
            fh.seek(max(0, fh.tell() - tail_bytes))
            raw = fh.read().decode("utf-8", "replace")
    except OSError:
        return 0
    n = 0
    for line in raw.splitlines():
        if '"!CAR' not in line:
            continue
        try:
            ev = json.loads(line)
            ts = datetime.datetime.fromisoformat(ev["ts"]).timestamp()
        except (ValueError, KeyError, TypeError):
            continue
        if ev.get("type") == "lora_message" and ev.get("text", "").startswith("!CAR\t"):
            state.note_car(ev, ts)
            n += 1
    state.pending_events = []
    state.cars_dirty = bool(state.cars)
    return n


def cache_load(state, name):
    """-> (obj, age_hours) or (None, None)."""
    path = os.path.join(getattr(state, "state_dir", "/var/lib/edge-router"),
                        name + ".json")
    try:
        with open(path) as fh:
            obj = json.load(fh)
        return obj, (time.time() - float(obj.get("saved_ts", 0))) / 3600.0
    except Exception:
        return None, None


def book_shelf_warm(state):
    """Load the upstream shelf once at startup so the dashboard shows it
    before any catalog broadcast — the card used to sit on '아직 없음' after
    every daemon restart until a !BL or the button repopulated it, which
    reads as 'endpoint down' when the service is in fact serving pages."""
    try:
        entries = state.shelf.refresh_index()
        state.books.update(items=[{"id": e["id"], "title": e["title"],
                                   "cid": e["cid"]} for e in entries])
        print(f"books: shelf warm — {len(entries)} books from upstream",
              flush=True)
    except Exception as e:
        cached, age_h = cache_load(state, "books")
        if cached and cached.get("items"):
            state.books.update(items=cached["items"], rev=cached.get("rev"),
                               count=cached.get("count"))
            print(f"books: upstream away ({e}) — restored rev "
                  f"{cached.get('rev')}, {len(cached['items'])} books, "
                  f"{age_h:.1f} h old", flush=True)
        else:
            print(f"books: shelf warm failed ({e}) — no cache, loads on "
                  f"first !BL instead", flush=True)
        return
    # The beacon's book_rev must be the revision we would actually serve, not
    # "whatever we last broadcast" — a router holding a shelf while beaconing
    # `-` is self-contradictory (§5 v1.19) and gets demoted for the plane it
    # is in fact the only server of. rev is a crc of the catalog and does not
    # consume a seq, so computing it here is free of on-air effect; it also
    # primes the page cache for the first !BQ.
    try:
        rev, lines = state.shelf.catalog_frames(state.book_seq.n)
        state.books.update(rev=rev, count=len(lines) - 1)
        cache_save(state, "books", {"rev": rev, "count": len(lines) - 1,
                                    "items": state.books["items"]})
        print(f"books: catalog rev {rev} available (not broadcast)", flush=True)
    except Exception as e:
        print(f"books: catalog rev unavailable ({e}) — beacon says '-'",
              flush=True)


def gopher_news_warm(state, cfg):
    """Fetch the news menu once at startup, without broadcasting it.

    Symmetric to book_shelf_warm, and for the same reason: until something
    pulled, `state.gopher` was empty, so the beacon advertised news it could
    not name. Nothing goes on air here — the menu reaches devices through the
    ordinary !GL reply or the dashboard button."""
    try:
        raw = gopher_fetch(cfg["gopher_host"], cfg["gopher_port"],
                           cfg["gopher_selector"])
        rev, lines = gopher_frames(raw)
        items = [{"id": b36(zlib.crc32(s.encode()), 6), "title": t,
                  "selector": s} for t, s in gopher_menu_items(raw)]
        state.gopher.update(rev=rev, count=len(lines) - 1, items=items)
        cache_save(state, "news", {"rev": rev, "count": len(lines) - 1,
                                   "items": items})
        print(f"gopher: news warm — rev {rev}, {len(items)} headlines "
              f"(not broadcast)", flush=True)
    except Exception as e:
        cached, age_h = cache_load(state, "news")
        if cached and cached.get("items"):
            state.gopher.update(rev=cached.get("rev"),
                                count=cached.get("count"),
                                items=cached["items"])
            print(f"gopher: upstream away ({e}) — restored rev "
                  f"{cached.get('rev')}, {len(cached['items'])} headlines, "
                  f"{age_h:.1f} h old", flush=True)
        else:
            print(f"gopher: news warm failed ({e}) — no cache, beacon drops "
                  f"'N' until a fetch succeeds", flush=True)


def book_catalog_reply(state, link, have_rev, req_ttl=None):
    """!BL: same shape as !GL — current rev gets a lone !BC, anything else a
    full catalog. Caller enforces the 30 s coalesce."""
    with state.gopher_lock:
        state.gopher["busy"] = True
        try:
            state.shelf.refresh_index()
            seq = state.book_seq.n or state.book_seq.next()
            rev, lines = state.shelf.catalog_frames(seq)
            if rev != state.books.get("rev"):
                seq = state.book_seq.next()
                rev, lines = state.shelf.catalog_frames(seq)
            if have_rev == rev:
                send_l1_line(link, lines[0], reply_ttl(req_ttl))
                print(f"bl: have_rev current — BC only at ttl "
                      f"{reply_ttl(req_ttl)}", flush=True)
            else:
                print(f"bl: have={have_rev} cur={rev} — full catalog "
                      f"({len(lines)-1} books)", flush=True)
                send_l1_stream(state, link, lines, "book-catalog",
                               ttl=reply_ttl(req_ttl))
            state.books.update(rev=rev, seq=b36(seq), count=len(lines) - 1,
                               ts=time.time(),
                               items=[{"id": e["id"], "title": e["title"],
                                       "cid": e["cid"]}
                                      for e in state.shelf.index])
            cache_save(state, "books", {"rev": rev, "count": len(lines) - 1,
                                        "items": state.books["items"]})
        except Exception as e:
            print(f"bl: failed: {e}", flush=True)
        finally:
            state.gopher["busy"] = False


def book_page_broadcast(state, link, bid, page, req_ttl=None):
    """!BQ: one page as !BR + !BD chunks. Pull only; alerts preempt via the
    shared stream sender; repeats coalesced by the caller."""
    key = (bid, page)
    with state.gopher_lock:
        state.gopher["busy"] = True
        try:
            got = state.shelf.page_frames(bid, page)
            if got is None:
                state.shelf.refresh_index()
                got = state.shelf.page_frames(bid, page)
            if got is None:
                print(f"bq: unknown book/page {bid}/{page}, ignored",
                      flush=True)
                return
            header, frames = got
            state.bd_last[key] = frames
            for stale in list(state.bd_last)[:-4]:
                del state.bd_last[stale]
            print(f"bq: streaming {bid} p{page} — {len(frames)} chunks",
                  flush=True)
            state.add_message("sys",
                              f"[책] {bid} p{page} — {len(frames)}청크")
            send_l1_stream(state, link, [header] + frames, f"bd:{bid}",
                           ttl=reply_ttl(req_ttl))
        except Exception as e:
            print(f"bq: failed for {bid}/{page}: {e}", flush=True)
        finally:
            state.gopher["busy"] = False
            state.bq_serving.discard(key)


def book_page_repair(state, link, bid, page, bitmap_b36, req_ttl=None):
    """!BN with the v1.10 range check: a bitmap that sets bits at or above n
    cannot describe this stream — resend the WHOLE stream rather than a
    subset built from a bitmap we cannot trust."""
    frames = state.bd_last.get((bid, page))
    if not frames:
        print(f"bn: {bid} p{page} not in the last-stream cache — ignoring "
              f"(reader should re-request with !BQ)", flush=True)
        return
    n = len(frames)
    resend = None
    try:
        have = int(bitmap_b36, 36)
        if have >> n:
            print(f"bn: bitmap {bitmap_b36!r} sets bits above chunk {n-1} "
                  f"of an {n}-chunk stream — cannot trust it, resending all "
                  f"(a reversed base36 digit order does exactly this)",
                  flush=True)
            resend = frames
        else:
            resend = [f for i, f in enumerate(frames) if not have >> i & 1]
    except ValueError:
        print(f"bn: bitmap {bitmap_b36!r} is not base36 — resending all",
              flush=True)
        resend = frames
    if not resend:
        print(f"bn: {bid} p{page} reports complete", flush=True)
        return
    print(f"bn: repairing {bid} p{page} — {len(resend)}/{n} chunks",
          flush=True)
    with state.gopher_lock:
        state.gopher["busy"] = True
        try:
            send_l1_stream(state, link, resend, f"bn:{bid}",
                           ttl=reply_ttl(req_ttl))
        finally:
            state.gopher["busy"] = False


def gopher_broadcast(state, link, cfg, force=False, req_ttl=None):
    """Fetch the news menu and broadcast GA/GH over LoRa. Runs on its own
    thread; one broadcast at a time, deduped by revision."""
    if not state.gopher_lock.acquire(blocking=False):
        print("gopher_update: busy, dropped", flush=True)
        return {"ok": False, "busy": True}
    try:
        state.gopher["busy"] = True
        raw = gopher_fetch(cfg["gopher_host"], cfg["gopher_port"],
                           cfg["gopher_selector"])
        rev, _ = gopher_frames(raw)
        if rev == state.gopher["rev"] and not force:
            print(f"gopher_update: rev {rev} unchanged, skipped", flush=True)
            return {"ok": True, "rev": rev, "skipped": "unchanged"}
        seq = state.seq_ctr.next()
        rev, lines = gopher_frames(raw, seq)
        print(f"gopher_update: broadcasting rev {rev} seq {b36(seq)} "
              f"({len(lines)-1} headlines, force={force}, "
              f"prev={state.gopher['rev']})", flush=True)
        send_l1_stream(state, link, lines, "menu", ttl=reply_ttl(req_ttl))
        items = [{"id": b36(zlib.crc32(s.encode()), 6), "title": t, "selector": s}
                 for t, s in gopher_menu_items(raw)]
        state.gopher.update(rev=rev, count=len(lines) - 1, ts=time.time(),
                            items=items, seq=b36(seq))
        cache_save(state, "news", {"rev": rev, "count": len(lines) - 1,
                                   "items": items})
        state.add_message("sys", f"[뉴스] rev {rev}, 헤드라인 {len(lines)-1}건")

        # Transitional fallback, default OFF: the endpoints speak protocol
        # v1.3 (L1 '!' lines) since 2026-08-11, so they consume !GA/!GH
        # directly. Set gopher_chat_digest=1 only if a legacy device that
        # renders chat-only needs a human-readable copy.
        if cfg.get("gopher_chat_digest", "0") == "1":
            titles = [t for t, _ in gopher_menu_items(raw)]
            digest = "[뉴스] " + " · ".join(utf8_trunc(t, 60) for t in titles)
            pieces = split_utf8(digest)
            for i, piece in enumerate(pieces, 1):
                tag = f"({i}/{len(pieces)}) " if len(pieces) > 1 else ""
                b64 = base64.b64encode((tag + piece).encode("utf-8")).decode()
                link.state.note_frame("tx", tag + piece)
                link.slow_send("pager sendb64 " + b64)
                if i < len(pieces):
                    time.sleep(SEND_PIECE_GAP_S)
        return {"ok": True, "rev": rev, "headlines": len(lines) - 1}
    except Exception as e:
        print(f"gopher_update: failed: {e}", flush=True)
        state.add_message("sys", f"[뉴스] 방송 실패: {e}")
        return {"ok": False, "error": str(e)}
    finally:
        state.gopher["busy"] = False
        state.gopher_lock.release()


REPEAT_MIN_INTERVAL_S = 15   # each chat send costs ~4-5 s of air ([SOF]+chunks+[EOF])


# ── Host clock (PROTOCOL §5 v1.31) ───────────────────────────────────────────
#
# The board's wall clock comes from outside and lives in RAM. This Pi keeps
# NTP all day, so it hands the board its time (`pager time <epoch> N`) when
# the serial link opens, after every board boot, and hourly - and only while
# its own clock is synchronised: a host that does not know the time says
# nothing, as a node does. The board then beacons !TM every 300 s.

CLOCK_PUSH_PERIOD_S = 3600
CLOCK_PUSH_SETTLE_S = 3     # after port_open / boot: let the shell come up
CLOCK_PUSH_RETRY_S = 60     # while this host is not synchronised
# The board answers `time set: ...` (or `time: kept ...`). A push with no
# answer is sent again: P10, 2026-12-09, power-cycled - the port came back
# 8 s into its boot, the push 3 s later, and the board never took it; with
# nothing to resend it, the next try would have been the hourly one. A board
# that never answers (firmware without `pager time`) gets a few tries per
# push, not one every few seconds for ever.
CLOCK_PUSH_ACK_S = 10
CLOCK_PUSH_ACK_TRIES = 3


def host_clock_synced():
    """True when this machine's clock is NTP-synchronised, False when it is
    not, None when neither timedatectl nor chrony could tell."""
    try:
        out = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"],
                             capture_output=True, text=True, timeout=5)
        v = out.stdout.strip().lower()
        if out.returncode == 0 and v in ("yes", "no"):
            return v == "yes"
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        out = subprocess.run(["chronyc", "tracking"], capture_output=True, text=True,
                             timeout=5)
        if out.returncode == 0:
            m = re.search(r"^Leap status\s*:\s*(.+)$", out.stdout, re.M)
            if m:
                return m[1].strip() == "Normal"
    except (OSError, subprocess.SubprocessError):
        pass
    return None


def clock_push_step(state, link, now, synced=None, wall=None):
    """One decision: push now or not. Returns the command sent, or None.
    now is time.monotonic(); synced/wall are injectable for tests."""
    with state._lock:
        if state.clock_push_ack_by is not None and now >= state.clock_push_ack_by:
            # No answer to the last push.
            state.clock_push_ack_by = None
            state.clock_push["acked"] = False
            state.clock_push["unacked"] += 1
            if state.clock_push["unacked"] < CLOCK_PUSH_ACK_TRIES and state.clock_push_due is None:
                state.clock_push_due = now - CLOCK_PUSH_SETTLE_S   # again, now
                state.clock_push_resend = True
        due = state.clock_push_due
        last = state.clock_push["last_ts"]
    want =(due is not None and now - due >= CLOCK_PUSH_SETTLE_S) or \
           (due is None and last is not None and now - last >= CLOCK_PUSH_PERIOD_S) or \
           (due is None and last is None and state.port_connected)
    if not want:
        return None
    if synced is None:
        synced = host_clock_synced()
    epoch = int(wall if wall is not None else time.time())
    with state._lock:
        state.clock_push["synced"] = synced
        state.clock_push_due = None
        if not synced:
            # Unsynced (or unknown): stay quiet and look again in a minute -
            # a Pi with no RTC boots unsynced and gets NTP a little later.
            state.clock_push["skipped"] += 1
            state.clock_push_due = now + CLOCK_PUSH_RETRY_S - CLOCK_PUSH_SETTLE_S
            return None
    cmd = f"pager time {epoch} N"
    try:
        link.slow_send(cmd)
    except Exception as e:
        with state._lock:
            state.clock_push["error"] = str(e)
            state.clock_push_due = now      # try again once the port is back
        return None
    with state._lock:
        state.clock_push.update(last_ts=now, last_epoch=epoch, error=None, acked=None,
                                pushes=state.clock_push["pushes"] + 1)
        if not state.clock_push_resend:
            state.clock_push["unacked"] = 0   # a fresh trigger gets fresh tries
        state.clock_push_resend = False
        state.clock_push_ack_by = now + CLOCK_PUSH_ACK_S
    return cmd


def clock_push_thread(state, link):
    while True:
        time.sleep(1)
        try:
            cmd = clock_push_step(state, link, time.monotonic())
            if cmd:
                print(f"clock: {cmd}", flush=True)
        except Exception as e:
            print(f"clock: push failed ({e})", flush=True)


# ── CS calibration plane (PROTOCOL §5 v1.32) ─────────────────────────────────
#
# This router holds the room's Channel Sounding calibration (space.json:
# range_model and offset_cm per tag, bias_cm per anchor) and hands each tag
# its own model over LoRa as !CAL, so the distance a tag shows (proximity
# LED, its !CS line) is the one this router solves with. The router itself
# keeps solving from the raw ranges with its model applied once.
#
#   !CAL\t<tag|*>\t<rev>\t<k>\t<anchor>:<cm>[\t<anchor>:<cm>...]
#   tag:  d = raw * 1000 / k - cm / 100
#
# The edged model is corrected = (m - c) / k - offset, so k -> k*1000 and
# cm = 100 * c / k + offset_cm. The anchors' own SYS CALIB biases go out as
# the "*" line. Only what was fitted is sent; an anchor (or a whole tag)
# that drops out of the table is sent as 0 for a day, never just left out -
# receivers keep entries until told otherwise. rev is per tag, persisted.

CAL_PERIOD_S = 600
CAL_JITTER_S = 10
CAL_CHANGE_S = 60          # a changed table goes out within this
CAL_START_S = (20, 90)     # first send after the daemon starts
CAL_LINE_GAP_S = 3.0       # between the lines of one send
CAL_LINE_MAX = 60
CAL_RETIRE_S = 86400
CAL_K_RANGE = (500, 2000)
CAL_CM_MAX = 2000
_CAL_ID = re.compile(r"[A-Z][0-9A-F]{2}")


def cal_desired(space):
    """space -> {tag or "*": (k1000, {anchor: cm})}, fitted values only."""
    out = {}
    room = list((space.get("anchors") or {}).keys())
    models = space.get("range_model") or {}
    offs = space.get("offset_cm") or {}
    for tag in sorted(set(models) | set(offs)):
        if not _CAL_ID.fullmatch(str(tag)):
            continue
        m = models.get(tag) or {}
        k1000 = int(round(float(m.get("k", 1.0)) * 1000))
        if not CAL_K_RANGE[0] <= k1000 <= CAL_K_RANGE[1]:
            print(f"cal: {tag} k={k1000} outside {CAL_K_RANGE}, not sent", flush=True)
            continue
        c = float(m.get("c", 0.0))
        off = offs.get(tag) or {}
        cms = {}
        for a in sorted(set(room) | set(off)):
            if not _CAL_ID.fullmatch(str(a)):
                continue
            cm = int(round(100.0 * c * 1000 / k1000 + float(off.get(a, 0))))
            if abs(cm) <= CAL_CM_MAX:
                cms[a] = cm
        if cms:
            out[tag] = (k1000, cms)
    bias = {a: int(round(float(v))) for a, v in (space.get("bias_cm") or {}).items()
            if _CAL_ID.fullmatch(str(a)) and abs(float(v)) <= CAL_CM_MAX}
    if bias:
        out["*"] = (1000, bias)
    return out


class CalTable:
    """What this router has told the tags, per tag: rev, k, the anchors'
    cm, and anchors retired (sent as 0) with when. Persisted (rev must not
    rewind across restarts: receivers take only a higher one)."""

    def __init__(self, path):
        self.path = path
        self._lock = threading.Lock()
        self.tags = {}
        try:
            with open(path) as fh:
                self.tags = json.load(fh).get("tags", {})
        except Exception:
            self.tags = {}

    def _save(self):
        if not self.path:
            return
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w") as fh:
                json.dump({"tags": self.tags}, fh)
            os.replace(tmp, self.path)
        except Exception as e:
            print(f"cal: persist failed ({e})", flush=True)

    def reconcile(self, desired, now):
        """Bring the table to `desired`; returns the tags whose values
        changed (their rev went up)."""
        changed = []
        with self._lock:
            for tag in sorted(set(desired) | set(self.tags)):
                cur = self.tags.get(tag)
                want = desired.get(tag)
                if want is None and cur is None:
                    continue
                if want is None:
                    # the whole tag is gone: every anchor to 0, k back to 1.0
                    k, cms = 1000, {}
                else:
                    k, cms = want
                old_cm = dict(cur["cm"]) if cur else {}
                retired = dict(cur["retired"]) if cur else {}
                for a in old_cm:
                    if a not in cms:
                        retired[a] = now
                for a in list(retired):
                    if a in cms or now - retired[a] > CAL_RETIRE_S:
                        retired.pop(a)
                if want is None and not retired:
                    self.tags.pop(tag, None)        # retired long enough: forget
                    continue
                if cur and cur["k"] == k and old_cm == cms and set(retired) <= set(cur["retired"]):
                    cur["retired"] = retired        # only expiries: no new rev
                    continue
                rev = (cur["rev"] if cur else 0) + 1
                self.tags[tag] = {"rev": rev, "k": k, "cm": cms, "retired": retired}
                changed.append(tag)
            if changed:
                self._save()
        return changed

    def lines(self, tag):
        """The !CAL lines for one tag: each <= CAL_LINE_MAX bytes and each a
        complete fragment (same header on every one)."""
        with self._lock:
            t = self.tags.get(tag)
            if not t:
                return []
            head = f"!CAL\t{tag}\t{b36(t['rev'])}\t{t['k']}"
            items = [f"{a}:{v}" for a, v in sorted(t["cm"].items())]
            items += [f"{a}:0" for a in sorted(t["retired"])]
        out, cur = [], head
        for it in items:
            if len(cur) + 1 + len(it) > CAL_LINE_MAX and cur != head:
                out.append(cur)
                cur = head
            cur += "\t" + it
        if cur != head:
            out.append(cur)
        return out

    def summary(self):
        with self._lock:
            return {tag: {"rev": b36(t["rev"]), "k": t["k"], "cm": dict(t["cm"]),
                          "retired": sorted(t["retired"])}
                    for tag, t in self.tags.items()}


def cal_step(state, link, due, now, wall=None, rng=random.random, send=None):
    """One pass of the !CAL sender. due: {tag: monotonic time of its next
    send}, kept by the caller. Returns the lines sent."""
    table = state.cal_table
    wall = time.time() if wall is None else wall
    with state._lock:
        desired = cal_desired(state.space)
    for tag in table.reconcile(desired, wall):
        soon = now + 2 + rng() * (CAL_CHANGE_S - 2)
        due[tag] = min(due.get(tag, soon), soon)
        print(f"cal: {tag} changed -> rev {table.summary().get(tag, {}).get('rev')}", flush=True)
    for tag in list(due):
        if tag not in table.tags:
            due.pop(tag)
    for tag in table.tags:
        due.setdefault(tag, now + CAL_START_S[0] + rng() * (CAL_START_S[1] - CAL_START_S[0]))
    sent = []
    if not state.port_connected:
        return sent
    for tag in sorted(due):
        if now < due[tag]:
            continue
        # §8a: a beacon-class line yields to a running stream, but not past
        # one of its own periods
        late = now - due[tag]
        busy = time.time() < state.nav_until or state.stream_lock.locked()
        if busy and late < CAL_PERIOD_S:
            continue
        for i, line in enumerate(table.lines(tag)):
            if i and send is None:
                time.sleep(CAL_LINE_GAP_S)
            (send or send_l1_line)(link, line, RELAY_TTL_MESH)
            sent.append(line)
            print(f"tx: cal {line!r}", flush=True)
        due[tag] = now + CAL_PERIOD_S + rng() * CAL_JITTER_S
    if sent:
        with state._lock:
            state.cal_tx["lines"] += len(sent)
            state.cal_tx["last_ts"] = wall
    with state._lock:
        state.cal_tx["next_s"] = {t: max(0, int(d - now)) for t, d in due.items()}
    return sent


def cal_thread(state, link):
    due = {}
    while True:
        time.sleep(1)
        try:
            cal_step(state, link, due, time.monotonic())
        except Exception as e:
            print(f"cal: {e}", flush=True)


def cal_set(state, tag, k=None, c=None, offset_cm=None, clear=False):
    """POST /cal: a tag's model fitted somewhere else (the track viewer on
    the Pi 5 measures the fast tags; this router broadcasts). Called under
    state._lock."""
    tag = str(tag or "").strip().upper()
    if not _CAL_ID.fullmatch(tag):
        raise ValueError("tag: a node id like P11")
    sp = state.space
    if clear:
        sp.get("range_model", {}).pop(tag, None)
        sp.get("offset_cm", {}).pop(tag, None)
    else:
        k = float(1.0 if k is None else k)
        c = float(0.0 if c is None else c)
        if not CAL_K_RANGE[0] <= round(k * 1000) <= CAL_K_RANGE[1]:
            raise ValueError("k: 0.5 .. 2.0")
        if abs(c) > CAL_CM_MAX / 100.0:
            raise ValueError("c: within +-20 m")
        off = {}
        for a, v in (offset_cm or {}).items():
            a = str(a).strip().upper()
            if not _CAL_ID.fullmatch(a) or abs(float(v)) > CAL_CM_MAX:
                raise ValueError(f"offset_cm: bad entry {a}")
            off[a] = int(round(float(v)))
        sp.setdefault("range_model", {})[tag] = {"k": round(k, 3), "c": round(c, 3)}
        sp.setdefault("offset_cm", {})[tag] = off
    for key in [key for key in state.range_hist if key[0] == tag]:
        del state.range_hist[key]           # taken under the old correction
    state.pf.pop(tag, None)
    return {"tag": tag, "range_model": sp.get("range_model", {}).get(tag),
            "offset_cm": sp.get("offset_cm", {}).get(tag)}


def repeat_thread(state, link):
    """Repeating LoRa chat broadcast: one slot, configured via POST /repeat.
    Volatile — a daemon restart clears it."""
    while True:
        time.sleep(1)
        r = state.repeat
        if not r["enabled"] or not r["text"]:
            continue
        now = time.time()
        if r["last_ts"] and now - r["last_ts"] < r["interval_s"]:
            continue
        r["last_ts"] = now  # stamp first so a slow send doesn't double-fire
        try:
            pieces = split_utf8(r["text"])
            for i, piece in enumerate(pieces, 1):
                tag = f"({i}/{len(pieces)}) " if len(pieces) > 1 else ""
                b64 = base64.b64encode((tag + piece).encode("utf-8")).decode()
                link.state.note_frame("tx", tag + piece)
                link.slow_send("pager sendb64 " + b64)
                if i < len(pieces):
                    time.sleep(SEND_PIECE_GAP_S)
            r["sent"] += 1
        except Exception as e:
            print(f"repeat: send failed ({e}) — retrying next interval",
                  flush=True)


def gopher_menu_reply(state, link, cfg, have_rev, req_ttl=None):
    """Answer !GL (v1.6): endpoint asks for the menu, stating the rev it
    holds ('-' = none). Same rev -> a lone !GA confirms it's current; stale
    or none -> full !GA+!GH rebroadcast (fresh fetch, may even pick up a
    newer rev). The caller enforces the 30 s coalesce window."""
    cur = state.gopher["rev"]
    if cur is not None and have_rev == cur:
        with state.gopher_lock:
            items = state.gopher["items"]
            digest = b36(zlib.crc32(
                "\n".join(it["selector"] for it in items).encode()), 6)
            line = (f"!GA\t{cur}\t{b36(len(items))}\t{digest}"
                    f"\t{state.gopher.get('seq') or b36(state.seq_ctr.n)}")
            send_l1_line(link, line, reply_ttl(req_ttl))
        print(f"gl: have_rev {have_rev} is current — GA only at ttl "
              f"{reply_ttl(req_ttl)} (requester arrived ttl {req_ttl})",
              flush=True)
    else:
        print(f"gl: have={have_rev} cur={cur} — full menu rebroadcast",
              flush=True)
        gopher_broadcast(state, link, cfg, force=True, req_ttl=req_ttl)


def gopher_repair(state, link, art_id, bitmap_b36, req_ttl=None):
    """!GN (v1.8): the receiver sends the bit set of chunks it HAS (LSB =
    chunk 0); re-send only the clear bits. Ends the old 'one lost chunk ->
    full re-request' loop."""
    frames = state.gd_last.get(art_id)
    if not frames:
        print(f"gn: #{art_id} not in the last-stream cache — ignoring "
              f"(receiver should re-request with !GQ)", flush=True)
        return
    try:
        have = int(bitmap_b36, 36)
    except ValueError:
        print(f"gn: bad bitmap {bitmap_b36!r}", flush=True)
        return
    missing = [f for i, f in enumerate(frames) if not have >> i & 1]
    if not missing:
        print(f"gn: #{art_id} reports complete — nothing to repair", flush=True)
        return
    print(f"gn: repairing #{art_id} — {len(missing)}/{len(frames)} chunks",
          flush=True)
    state.add_message("sys", f"[복구] #{art_id}, {len(missing)}청크 재송신")
    with state.gopher_lock:
        state.gopher["busy"] = True
        try:
            send_l1_stream(state, link, missing, f"gn:{art_id}", ttl=reply_ttl(req_ttl))
        finally:
            state.gopher["busy"] = False


def gopher_article_broadcast(state, link, cfg, art_id, req_ttl=None):
    """Answer !GQ: map art_id back to its selector, fetch the type-0 body,
    stream it as !GD chunks (PROTOCOL.md v1.5). Serialized with the headline
    broadcast via gopher_lock; repeats while a stream for the same art_id is
    active are coalesced by the caller."""
    with state.gopher_lock:
        try:
            state.gopher["busy"] = True
            selector = next((it["selector"] for it in state.gopher["items"]
                             if it["id"] == art_id), None)
            if selector is None:
                # daemon restarted since the last headline broadcast — rebuild
                # the map from a fresh menu fetch (no re-broadcast)
                raw = gopher_fetch(cfg["gopher_host"], cfg["gopher_port"],
                                   cfg["gopher_selector"])
                selector = next((s for _, s in gopher_menu_items(raw)
                                 if b36(zlib.crc32(s.encode()), 6) == art_id), None)
            if selector is None:
                print(f"gq: unknown art_id {art_id}, ignored", flush=True)
                return
            body = gopher_body_text(gopher_fetch(cfg["gopher_host"],
                                                 cfg["gopher_port"], selector))
            cap = int(cfg.get("gopher_article_max_bytes", "1600"))
            if len(body.encode("utf-8")) > cap:
                body = utf8_trunc(body, cap) + "[NL][이하 생략]"
            frames = gd_frames(art_id, body)
            # v1.8: a !GR header precedes the chunks so a receiver can tell a
            # finished document from a truncated one, and verify the whole
            # body end-to-end (crc mismatch = wrong bytes -> restart with
            # !GQ; missing chunks -> !GN bitmap repair).
            crc = b36(zlib.crc32(body.encode("utf-8")), 6)
            header = f"!GR\t{art_id}\t{b36(len(frames))}\t{crc}"
            state.gd_last[art_id] = frames
            for stale in list(state.gd_last)[:-4]:
                del state.gd_last[stale]
            print(f"gq: streaming #{art_id} ({selector}) — {len(frames)} chunks "
                  f"crc {crc}", flush=True)
            state.add_message("sys", f"[기사] #{art_id}, {len(frames)}청크")
            send_l1_stream(state, link, [header] + frames, f"gd:{art_id}",
                           ttl=reply_ttl(req_ttl))
        except Exception as e:
            print(f"gq: failed for {art_id}: {e}", flush=True)
            state.add_message("sys", f"[기사] 방송 실패 (#{art_id}): {e}")
        finally:
            state.gopher["busy"] = False
            state.gq_serving.discard(art_id)


def make_handler(state, link, cfg):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):  # quiet
            pass

        def _json(self, code, obj):
            body = json.dumps(obj, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _postest(self, method):
            """/postest...: the positioning accuracy test's screen and API."""
            if state.postest is None or not self.path.startswith("/postest"):
                return False
            n = int(self.headers.get("Content-Length", 0) or 0) if method == "POST" else 0
            out = state.postest.handle(method, self.path, self.rfile.read(n) if n else b"")
            if out is None:
                return False
            code, ctype, body, extra = out
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            for k, v in extra.items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)
            return True

        def do_GET(self):
            if self._postest("GET"):
                return
            if self.path == "/radar_stream":
                # SSE: one event per radar frame (~10 Hz). Slow clients get
                # frames dropped at the publisher, never buffered lag.
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()
                q = queue.Queue(maxsize=3)
                state.radar_subs.append(q)
                try:
                    while True:
                        try:
                            item = q.get(timeout=15)
                            self.wfile.write(
                                b"data: "
                                + json.dumps(item, ensure_ascii=False).encode()
                                + b"\n\n")
                        except queue.Empty:
                            self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
                except Exception:
                    pass
                finally:
                    try:
                        state.radar_subs.remove(q)
                    except ValueError:
                        pass
                return
            # !TX field probes heard here (v1.26): one row each, to merge with
            # the phones' CSVs on (run, seq).
            # Room positioning, for the phone app's calibration screen.
            if self.path == "/space":
                with state._lock:
                    return self._json(200, dict(state.space))
            if self.path == "/calib":
                with state._lock:
                    return self._json(200, state.calib_status(time.time()))
            if self.path == "/probes.csv":
                with state._lock:
                    rows = list(state.probes)
                out = ["time,run,seq,sender_ts,src,rssi,snr,ttl,hops,pwr,lat,lon"]
                for r in rows:
                    t = datetime.datetime.fromtimestamp(r["ts"]).strftime("%Y-%m-%dT%H:%M:%S")
                    out.append(",".join("" if v is None else str(v) for v in (
                        t, r["run"], r["seq"], r.get("sender_ts"),
                        r["src"], r["rssi"], r["snr"], r.get("ttl"), r["hops"], r["pwr"],
                        r["lat"], r["lon"])))
                body = ("\n".join(out) + "\n").encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", "attachment; filename=probes.csv")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path.startswith("/car_vbat.csv"):
                cid = (self.path.split("id=", 1)[1] if "id=" in self.path else "P01").split("&")[0]
                if not re.fullmatch(r"[A-Z][0-9A-F]{2}", cid):
                    return self._json(400, {"error": "id"})
                path = os.path.join(state.state_dir, f"vbat_{cid}.csv")
                try:
                    body = open(path, "rb").read()
                except OSError:
                    return self._json(404, {"error": "no data yet"})
                self.send_response(200)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", f"attachment; filename=vbat_{cid}.csv")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/track.csv":
                with state._lock:
                    rows = list(state.trail)
                out = io.StringIO()
                out.write("time,node,x_m,y_m,rms_m,anchors\n")
                for ts, node, x, y, rms, n in rows:
                    out.write(f"{time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(ts))},"
                              f"{node},{x},{y},{rms},{n}\n")
                body = out.getvalue().encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", "attachment; filename=track.csv")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path == "/status":
                self._json(200, state.snapshot())
            elif self.path == "/cal":
                with state._lock:
                    body = {k: state.space.get(k, {}) for k in ("range_model", "offset_cm", "bias_cm")}
                body["table"] = state.cal_table.summary() if state.cal_table else {}
                self._json(200, body)
            elif self.path in ("/", "/index.html"):
                body = DASHBOARD_HTML.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            if self._postest("POST"):
                return
            # Webhook from the gopher server: news menu changed -> fetch and
            # broadcast GA/GH headline frames over LoRa. Tailnet-only, so no
            # auth; ?force=1 rebroadcasts an unchanged revision.
            if self.path.split("?")[0] == "/gopher_update":
                force = "force=1" in (self.path.split("?", 1)[1:] or [""])[0]
                threading.Thread(target=gopher_broadcast,
                                 args=(state, link, cfg, force),
                                 daemon=True).start()
                return self._json(202, {"ok": True, "started": True})
            # !AL disaster alert (v1.8): {"text", "sev"?, "mtype"?, "area"?,
            # "exp_min"?, "ref"?}. Repeated 3x, preempts document streams.
            if self.path == "/alert":
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    req = json.loads(self.rfile.read(n)) if n else {}
                    text = str(req.get("text", "")).strip()
                    # mtype T = drill (proposed protocol extension, requested
                    # by the T-Deck side 2026-08-14). Drill-vs-real belongs in
                    # a field, not in the instruction text: string sniffing
                    # for a marker breaks on spacing and any other language,
                    # and the marker costs 8 B of a 60 B line.
                    mtype = str(req.get("mtype", "A")).upper()[:1] or "A"
                    if mtype not in ("A", "U", "C", "T"):
                        return self._json(400, {"error": "mtype must be A/U/C/T"})
                    if not text and mtype != "C":
                        return self._json(400, {"error": "empty text"})
                    sev = max(0, min(9, int(req.get("sev", 5))))
                    area = str(req.get("area", "0")).strip() or "0"
                    exp = str(req.get("exp_min", "60")).strip() or "60"
                    ref = str(req.get("ref", "-")).strip() or "-"
                    for f in (area, exp, ref, mtype):
                        if "\t" in f or "\n" in f:
                            return self._json(400, {"error": "tab in field"})
                    # Transitional belt-and-braces: until every receiver
                    # consumes mtype=T, a drill still carries the human
                    # marker so a T-unaware node cannot render it as real.
                    # Drop alert_drill_marker once the fleet speaks T — that
                    # also gives the instruction back its 8 bytes.
                    if (mtype == "T"
                            and cfg.get("alert_drill_marker", "1") == "1"
                            and "훈련" not in text):
                        text = "[훈련] " + text
                    res = alert_broadcast(state, link, mtype, sev, area, exp,
                                          ref, ascii_fold(text))
                    return self._json(200, res)
                except Exception as e:
                    return self._json(500, {"error": str(e)})
            # Repeating broadcast: {"text","interval_s"} starts (interval
            # clamped to >= 15 s — each send costs seconds of shared air),
            # {"enabled": false} stops. One slot, volatile.
            if self.path == "/repeat":
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    req = json.loads(self.rfile.read(n)) if n else {}
                    if req.get("enabled") is False:
                        state.repeat.update(enabled=False)
                        state.add_message("sys", "[반복] 송신 중지")
                        return self._json(200, {"ok": True, "enabled": False})
                    text = str(req.get("text", "")).strip()
                    if not text:
                        return self._json(400, {"error": "empty text"})
                    if len(text.encode("utf-8")) > SEND_MAX_BYTES:
                        return self._json(400, {"error":
                                                f"too long (max {SEND_MAX_BYTES} B)"})
                    interval = max(REPEAT_MIN_INTERVAL_S,
                                   int(req.get("interval_s", 60)))
                    state.repeat.update(text=text, interval_s=interval,
                                        enabled=True, sent=0, last_ts=None)
                    state.add_message("sys",
                                      f"[반복] 송신 시작 - {interval}s 간격")
                    return self._json(200, {"ok": True, "interval_s": interval})
                except Exception as e:
                    return self._json(500, {"error": str(e)})
            # Book catalog broadcast (v1.10): refetch the shelf index and
            # announce !BC + !BT. Manual/webhook trigger; readers normally
            # pull it themselves with !BL.
            if self.path == "/books_announce":
                threading.Thread(target=book_catalog_reply,
                                 args=(state, link, "-", None),
                                 daemon=True).start()
                return self._json(202, {"ok": True, "started": True})
            # Addressed PING (v1.21 <dst>): {"dst": "P01"}. For a parked car
            # this is the wake-up (v1.23 §10) — it PONGs and stays awake
            # 30 min. A broadcast PING does not wake it, so dst is required.
            # Room demo settings: {"w","h","anchor_z","tag_z","zone":[x1,y1,x2,y2],
            # "anchors":{"P14":[x,y],...}}; any subset. /track_clear empties
            # the trail and the zone log.
            if self.path == "/sim":
                n = int(self.headers.get("Content-Length", 0))
                req = json.loads(self.rfile.read(n)) if n else {}
                with state._lock:
                    state.sim_on = bool(req.get("on"))
                    if not state.sim_on:
                        state.pos.pop(SIM_NODE, None)
                        state.zone_in.pop(SIM_NODE, None)
                        state.sim_truth = None
                return self._json(200, {"ok": True, "on": state.sim_on})
            # Calibration (room positioning). Standing: mark the anchor the
            # tag is held under for dur_s, repeat per corner, then solve.
            # Auto: the anchors measure each other for dur_s (SYS CALIB),
            # then solve. Results go into space.json.
            # v1.32: a tag's model fitted elsewhere (the Pi 5 track viewer):
            # {"tag","k","c","offset_cm":{anchor: cm}} or {"tag","clear":true}.
            # Kept in space.json and broadcast as !CAL.
            if self.path == "/cal":
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    req = json.loads(self.rfile.read(n)) if n else {}
                    with state._lock:
                        r = cal_set(state, req.get("tag"), req.get("k"), req.get("c"),
                                    req.get("offset_cm"), bool(req.get("clear")))
                        snap = dict(state.space)
                    cache_save(state, "space", snap)
                    return self._json(200, dict(r, ok=True))
                except (ValueError, TypeError) as e:
                    return self._json(400, {"error": str(e)})
            if self.path.startswith("/calib/"):
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    req = json.loads(self.rfile.read(n)) if n else {}
                    now = time.time()
                    with state._lock:
                        if self.path == "/calib/mark":
                            tag = str(req.get("tag", "")).strip().upper()
                            anchor = str(req.get("anchor", "")).strip().upper() or None
                            dur = max(10, min(600, int(req.get("dur_s", 60))))
                            if not re.fullmatch(r"[A-Z][0-9A-F]{2}", tag):
                                return self._json(400, {"error": "tag: a node id like P11"})
                            x = float(req["x"]) if req.get("x") is not None else None
                            y = float(req["y"]) if req.get("y") is not None else None
                            until = state.calib_mark(tag, anchor, dur, now, x, y)
                            return self._json(200, {"ok": True, "until": until})
                        if self.path == "/calib/solve":
                            mode = str(req.get("mode", "stations"))
                            r = (state.calib_auto_solve(now) if mode == "auto"
                                 else state.calib_solve(now))
                            snap = dict(state.space)
                        elif self.path == "/calib/clear":
                            state.calib_clear(str(req.get("tag", "")).strip().upper() or None,
                                              bias=bool(req.get("bias")))
                            snap, r = dict(state.space), {"ok": True}
                        elif self.path == "/calib/auto":
                            dur = max(60, min(1800, int(req.get("dur_s", 300))))
                            state.calib_auto_start(dur, now)
                            snap, r = None, {"ok": True, "until": now + dur}
                        else:
                            return self._json(404, {"error": "not found"})
                    if self.path == "/calib/auto":
                        send_l1_line(link, f"SYS CALIB {dur}", 3)
                    if snap is not None:
                        cache_save(state, "space", snap)
                    return self._json(200, dict(r, ok=True))
                except ValueError as e:
                    return self._json(400, {"error": str(e)})
                except Exception as e:
                    return self._json(500, {"error": str(e)})
            if self.path in ("/space", "/track_clear"):
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    req = json.loads(self.rfile.read(n)) if n else {}
                    with state._lock:
                        if self.path == "/track_clear":
                            state.trail.clear()
                            state.zone_events.clear()
                            state.zone_entries = 0
                        else:
                            sp = state.space
                            for k in ("w", "h", "anchor_z", "tag_z", "fresh_s"):
                                if k in req:
                                    sp[k] = float(req[k])
                            if "zone" in req and len(req["zone"]) == 4:
                                sp["zone"] = [float(v) for v in req["zone"]]
                            if isinstance(req.get("anchors"), dict):
                                sp["anchors"] = {str(k).upper(): [float(v[0]), float(v[1])]
                                                 for k, v in req["anchors"].items()}
                            snap = dict(sp)
                    if self.path == "/space":
                        cache_save(state, "space", snap)
                    return self._json(200, {"ok": True, "space": state.space})
                except Exception as e:
                    return self._json(400, {"error": str(e)})
            if self.path == "/ping":
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    req = json.loads(self.rfile.read(n)) if n else {}
                    dst = str(req.get("dst", "")).strip().upper()
                    if not re.fullmatch(r"[A-Z][0-9A-F]{2}", dst):
                        return self._json(400, {"error": "dst: a node id like P01"})
                    with state._lock:
                        state.ping_seq = (state.ping_seq + 1) % 1000
                        seq = state.ping_seq
                        state.ping_pending[seq] = (dst, time.time(), set())
                    line = f"PING\t{seq}\t{cfg['anchor_id']}\t{dst}"
                    send_l1_line(link, line, 3)
                    return self._json(200, {"ok": True, "sent": line})
                except Exception as e:
                    return self._json(500, {"error": str(e)})
            # Addressed message (v1.27): {"dst": "P51", "text": "..."} ->
            # !MSG with up to three sends until the destination's !ACK.
            if self.path == "/amsg":
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    req = json.loads(self.rfile.read(n)) if n else {}
                    dst = str(req.get("dst", "")).strip().upper()
                    text = str(req.get("text", "")).strip().replace("\n", "[NL]")
                    if not re.fullmatch(r"[A-Z][0-9A-F]{2}", dst):
                        return self._json(400, {"error": "dst: a node id like P51"})
                    if not text:
                        return self._json(400, {"error": "empty message"})
                    with state._lock:
                        mid = state.amsg_send(dst, text, time.time())
                        cache_save(state, "amsg.json", {"mid": state.amsg_mid})
                    return self._json(200, {"ok": True, "mid": mid})
                except ValueError as e:
                    return self._json(400, {"error": str(e)})
                except Exception as e:
                    return self._json(500, {"error": str(e)})
            # Fan control over LoRa: {"target": "*"|"F00", "duty": 0-100}
            # -> !FAN SET; omit duty -> !FAN GET. The fan answers with a
            # broadcast !FS a couple of seconds later, which lands in
            # state.fans via the L1 parse above.
            if self.path == "/fan":
                try:
                    n = int(self.headers.get("Content-Length", 0))
                    req = json.loads(self.rfile.read(n)) if n else {}
                    target = str(req.get("target", "*")).strip() or "*"
                    if "\t" in target or "\n" in target or len(target) > 8:
                        return self._json(400, {"error": "bad target"})
                    if "duty" in req:
                        duty = int(req["duty"])
                        if not 0 <= duty <= 100:
                            return self._json(400, {"error": "duty 0-100"})
                        line = f"!FAN\t{target}\tSET\t{duty}"
                    elif "cmd" in req:
                        # Verbs beyond SET/GET that the fan node implements
                        # (lora-fan-control lora.cpp handle_fan_cmd): OTA arms
                        # its WiFi SoftAP for espota, HUNT runs the PWM-pin
                        # search. One unframed L1 packet — far more robust over
                        # a relayed link than the 3-frame L2 chat path.
                        cmd = str(req["cmd"]).strip().upper()
                        if cmd not in ("OTA", "HUNT"):
                            return self._json(400, {"error": "cmd OTA|HUNT"})
                        line = f"!FAN\t{target}\t{cmd}"
                    else:
                        line = f"!FAN\t{target}\tGET"
                    b64 = base64.b64encode(line.encode()).decode()
                    link.state.note_frame("tx", line, ttl=3)
                    link.slow_send("pager sysb64 " + b64)
                    return self._json(200, {"ok": True, "sent": line})
                except Exception as e:
                    return self._json(500, {"error": str(e)})
            # Same chat protocol on two radios: /send -> LoRa (`pager
            # sendb64`), /mesh_send -> BLE mesh (`pager msendb64`). Both
            # base64 the text past the board's shell (raw bytes >= 0x80 are
            # silently dropped there) and split long text into tagged pieces.
            if self.path == "/send":
                cmd, piece_bytes, gap_s, max_bytes, record = (
                    "pager sendb64", SEND_PIECE_BYTES, SEND_PIECE_GAP_S,
                    SEND_MAX_BYTES, state.add_message)
            elif self.path == "/mesh_send":
                cmd, piece_bytes, gap_s, max_bytes, record = (
                    "pager msendb64", MESH_PIECE_BYTES, MESH_PIECE_GAP_S,
                    MESH_MAX_BYTES, state.add_mesh_message)
            else:
                return self._json(404, {"error": "not found"})
            try:
                n = int(self.headers.get("Content-Length", 0))
                text = json.loads(self.rfile.read(n))["text"].strip()
                if not text:
                    return self._json(400, {"error": "empty message"})
                if len(text.encode("utf-8")) > max_bytes:
                    return self._json(400, {"error":
                                            f"too long (max {max_bytes} bytes)"})
                pieces = split_utf8(text, piece_bytes)

                def pump():
                    total = len(pieces)
                    for i, piece in enumerate(pieces, 1):
                        tag = f"({i}/{total}) " if total > 1 else ""
                        try:
                            b64 = base64.b64encode(
                                (tag + piece).encode("utf-8")).decode()
                            link.slow_send(cmd + " " + b64)
                            if "msendb64" not in cmd:
                                link.state.note_frame("tx", tag + piece)
                            record("tx", tag + piece)
                        except Exception as e:
                            record("tx", f"[전송 실패: {e}]")
                            return
                        if i < total:
                            time.sleep(gap_s)

                threading.Thread(target=pump, daemon=True).start()
                self._json(200, {"ok": True, "pieces": len(pieces)})
            except Exception as e:
                self._json(500, {"error": str(e)})

    return Handler


# ── Main ─────────────────────────────────────────────────────────────────────

def load_config(path):
    cfg = configparser.ConfigParser()
    cfg["edge"] = {
        "port": "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B42080090-if00",
        "anchor_id": "P10",
        "http_port": "8080",
        "events_log": "/var/log/edge-router/events.jsonl",
        "mqtt_broker": "",
        "mqtt_port": "1883",
        "gopher_host": "mac-macbook-pro-5.tail1112bc.ts.net",
        "gopher_port": "7070",
        "gopher_selector": "/news/now",
        "gopher_chat_digest": "0",
        "gopher_article_max_bytes": "1600",
        "baro_i2c_bus": "1",
        "baro_period_s": "10",
        "baro_sea_level_hpa": "1013.25",
        "radar_port": "/dev/ttyAMA0",
        "radar_baud": "256000",
        "radar_sse_period_s": "1.0",
        "state_dir": "/var/lib/edge-router",
        "alert_drill_marker": "1",
        "books_index_selector": "/books/index",
        # Router plane (v1.11): !RB beacon + alert namespace. P10 has no
        # GNSS, so position is configured — it is a fixed installation.
        "beacon_enabled": "1",
        "beacon_interval_s": "60",
        "beacon_jitter_s": "10",
        "router_lat": "-",
        "router_lon": "-",
        "router_floor": "-",
        "router_room": "-",
        "alert_ns_identity": "",   # empty = machine hostname

        "book_page_size": "20",
        "book_max_bytes": "2097152",
    }
    if path and os.path.exists(path):
        cfg.read(path)
    return cfg["edge"]


def replay(path):
    asm = LineAssembler()
    with open(path, "rb") as fh:
        for line in asm.feed(fh.read() + b"\n"):
            ev = parse_line(line)
            if ev:
                ev["ts"] = None
                print(json.dumps(ev, ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default="/etc/edge-router.conf")
    ap.add_argument("--replay", metavar="FILE", help="parse a captured log and exit")
    ap.add_argument("--port", help="serial port override")
    args = ap.parse_args()

    if args.replay:
        replay(args.replay)
        return 0

    cfg = load_config(args.config)
    port = args.port or cfg["port"]
    state = State(cfg["anchor_id"])
    # v1.8 monotonic issue counters — must survive daemon restarts (see the
    # Counter docstring: a seq that rewinds freezes every receiver's inbox).
    var = cfg.get("state_dir", "/var/lib/edge-router")
    state.seq_ctr = Counter(os.path.join(var, "gopher_seq"))
    state.alert_ctr = Counter(os.path.join(var, "alert_id"))
    state.book_seq = Counter(os.path.join(var, "book_seq"))
    state.cal_table = CalTable(os.path.join(var, "cal.json"))   # v1.32 !CAL revs
    # What this router advertises must survive the upstream being away
    # (news.json / books.json live here — see cache_save).
    state.state_dir = var
    _sp, _ = cache_load(state, "space")
    if _sp:
        _sp.pop("saved_ts", None)
        state.space.update({k: v for k, v in _sp.items() if k in SPACE_DEFAULT})
    # Positioning accuracy test (/postest): site file and raw record live in
    # state_dir, so a restart in the middle of a test loses nothing.
    state.postest = postest.PosTest(var, space_getter=lambda: state.space, live=True,
                                    solver=solve_xy_robust)
    _cars, _age = cache_load(state, "cars")
    # car_alias = CAR01=P01, CAR02=P02 — only needed until a wake-up PING
    # has been answered once; the learned mapping is kept in cars.json.
    for _pair in (cfg.get("car_alias", "") or "").split(","):
        if "=" in _pair:
            _k, _v = _pair.split("=", 1)
            state.car_alias[_k.strip()] = _v.strip().upper()
    if _cars and isinstance(_cars.get("alias"), dict):
        state.car_alias.update(_cars["alias"])
    if _cars and isinstance(_cars.get("cars"), dict):
        state.cars = _cars["cars"]
        print(f"cars: restored {len(state.cars)} vehicle(s), {_age:.1f} h old",
              flush=True)
    else:
        # No cache yet: rebuild from the event log. An awake car sends HB
        # and no !CAR for long stretches, so without this the card sat on
        # "no vehicle heard" for as long as the car stayed awake after a
        # restart, while its beacons from minutes earlier were on disk.
        _n = cars_backfill(state, cfg["events_log"])
        if _n:
            print(f"cars: rebuilt {len(state.cars)} vehicle(s) from {_n} logged "
                  f"!CAR beacon(s)", flush=True)
    # Router plane (v1.11): alert namespace from a stable host identity.
    state.ns_identity = cfg.get("alert_ns_identity") or socket.gethostname()
    state.ns_salt_path = os.path.join(var, "alert_ns_salt")
    try:
        with open(state.ns_salt_path) as fh:
            state.ns_salt = int(fh.read().strip() or 0)
    except Exception:
        state.ns_salt = 0
    state.alert_ns = alert_ns(state.ns_identity, state.ns_salt)
    print(f"router plane: ns={state.alert_ns} "
          f"(from {state.ns_identity!r} salt {state.ns_salt})", flush=True)
    state.shelf = BookShelf(cfg)
    jsonl = JsonlSink(cfg["events_log"])
    mqtt = None
    if cfg["mqtt_broker"]:
        mqtt = MqttSink(cfg["mqtt_broker"], int(cfg["mqtt_port"]), cfg["anchor_id"])

    def on_event(ev):
        ev = dict(ev, ts=time.strftime("%Y-%m-%dT%H:%M:%S%z"))
        state.apply(ev)
        jsonl.write(ev)
        if mqtt:
            mqtt.write(ev)
        # Events State derived while applying (car_in / car_out / car_hot).
        with state._lock:
            state.check_cars(time.time())
            derived, state.pending_events = state.pending_events, []
            save_cars = state.cars_dirty
            state.cars_dirty = False
            cars_copy = json.loads(json.dumps(state.cars)) if save_cars else None
            alias_copy = dict(state.car_alias)
        for dev in derived:
            if dev["type"] == "car_vbat":
                car_vbat_append(state, dev)
                continue
            dev = dict(dev, ts=ev["ts"])
            jsonl.write(dev)
            if mqtt:
                mqtt.write(dev)
            if dev["type"] == "car_hot":
                print(f"car {dev['car']} cabin {dev['temp_c']} C — overheat flag", flush=True)
        if save_cars:
            cache_save(state, "cars", {"cars": cars_copy, "alias": alias_copy})
        # Router plane (v1.11): note reply headers from other routers (a
        # queued `*` reply of ours yields to them), record beacons, and
        # ignore pulls addressed to another router.
        _serve = True
        if ev["type"] == "lora_message":
            _nav = nav_seconds(ev["text"], ev.get("ttl"))
            if _nav > 0:
                nav_note(state, link, _nav)
            _k = overheard_key(ev["text"])
            if _k:
                state.overheard[_k] = time.time()
                if len(state.overheard) > 64:
                    for _stale in list(state.overheard)[:-32]:
                        del state.overheard[_stale]
            if ev["text"].startswith("!RB\t"):
                rb_receive(state, ev["text"], ev)
            _serve, _, _ = request_meta(ev["text"], cfg["anchor_id"])
            if not _serve:
                print("pull addressed to another router — ignoring "
                      + ev["text"].split("\t")[0], flush=True)
        # !GQ over LoRa: an endpoint asked for an article body (v1.5).
        # Coalesce repeats for the same art_id while its stream is queued or
        # on the air; the stream itself runs on its own thread.
        if _serve and ev["type"] == "lora_message" and ev["text"].startswith("!GQ\t"):
            art_id = ev["text"].split("\t")[1].strip() if "\t" in ev["text"] else ""
            if art_id and art_id not in state.gq_serving:
                state.gq_serving.add(art_id)
                reply_after_hold(ev["text"], gopher_article_broadcast,
                                 state, link, cfg, art_id, ev.get("ttl"),
                                 state=state, own_id=cfg["anchor_id"])
        # !GN (v1.8): selective chunk repair for the last streamed article.
        if _serve and ev["type"] == "lora_message" and ev["text"].startswith("!GN\t"):
            p = ev["text"].split("\t")
            if len(p) >= 3:
                reply_after_hold(ev["text"], gopher_repair,
                                 state, link, p[1].strip(), p[2].strip(),
                                 ev.get("ttl"),
                                 state=state, own_id=cfg["anchor_id"])
        # ── Book plane (v1.10) ──
        if _serve and ev["type"] == "lora_message" and ev["text"].startswith("!BL"):
            have = (ev["text"].split("\t")[1].strip()
                    if "\t" in ev["text"] else "-") or "-"
            if time.time() - state.bl_ts < 30:
                print(f"bl: coalesced (have={have})", flush=True)
            else:
                state.bl_ts = time.time()
                reply_after_hold(ev["text"], book_catalog_reply,
                                 state, link, have, ev.get("ttl"),
                                 state=state, own_id=cfg["anchor_id"])
        if _serve and ev["type"] == "lora_message" and ev["text"].startswith("!BQ\t"):
            p = ev["text"].split("\t")
            if len(p) >= 3:
                try:
                    bid, page = p[1].strip(), int(p[2].strip(), 36)
                except ValueError:
                    bid = None
                if bid and (bid, page) not in state.bq_serving:
                    state.bq_serving.add((bid, page))
                    reply_after_hold(ev["text"], book_page_broadcast,
                                     state, link, bid, page, ev.get("ttl"),
                                     state=state, own_id=cfg["anchor_id"])
                elif bid:
                    print(f"bq: {bid} p{page} already in flight — coalesced",
                          flush=True)
        if _serve and ev["type"] == "lora_message" and ev["text"].startswith("!BN\t"):
            p = ev["text"].split("\t")
            if len(p) >= 4:
                try:
                    page = int(p[2].strip(), 36)
                except ValueError:
                    page = None
                if page is not None:
                    reply_after_hold(ev["text"], book_page_repair,
                                     state, link, p[1].strip(), page,
                                     p[3].strip(), ev.get("ttl"),
                                     state=state, own_id=cfg["anchor_id"])
        # !GL (v1.6): menu pull. The reply is a broadcast, so one answer
        # serves everyone — coalesce for 30 s to survive simultaneous
        # wake-ups without a menu storm.
        if _serve and ev["type"] == "lora_message" and ev["text"].startswith("!GL"):
            have = (ev["text"].split("\t")[1].strip()
                    if "\t" in ev["text"] else "-") or "-"
            if time.time() - state.gl_ts < 30:
                print(f"gl: coalesced (have={have}, within 30 s)", flush=True)
            else:
                state.gl_ts = time.time()
                reply_after_hold(ev["text"], gopher_menu_reply,
                                 state, link, cfg, have, ev.get("ttl"),
                                 state=state, own_id=cfg["anchor_id"])

    link = SerialLink(port, on_event, state)
    link.start()

    threading.Thread(target=baro_thread, args=(state, cfg), daemon=True).start()
    threading.Thread(target=repeat_thread, args=(state, link), daemon=True).start()
    threading.Thread(target=clock_push_thread, args=(state, link), daemon=True).start()
    threading.Thread(target=cal_thread, args=(state, link), daemon=True).start()
    _am = cache_load(state, "amsg.json")
    if isinstance(_am, dict):
        state.amsg_mid = int(_am.get("mid", 0))
    threading.Thread(target=amsg_thread, args=(state, link), daemon=True).start()
    threading.Thread(target=radar_thread, args=(state, cfg), daemon=True).start()
    threading.Thread(target=book_shelf_warm, args=(state,), daemon=True).start()
    threading.Thread(target=sim_thread, args=(state,), daemon=True).start()
    threading.Thread(target=gopher_news_warm, args=(state, cfg),
                     daemon=True).start()
    if cfg.get("beacon_enabled", "1") == "1":
        threading.Thread(target=beacon_thread, args=(state, link, cfg),
                         daemon=True).start()

    if mqtt:
        def status_loop():
            while True:
                time.sleep(30)
                mqtt.publish_status(state.snapshot())
        threading.Thread(target=status_loop, daemon=True).start()

    httpd = ThreadingHTTPServer(("0.0.0.0", int(cfg["http_port"])),
                                make_handler(state, link, cfg))
    print(f"edge-router up: anchor={cfg['anchor_id']} port={port} "
          f"http=:{cfg['http_port']}", flush=True)
    httpd.serve_forever()


if __name__ == "__main__":
    sys.exit(main())
