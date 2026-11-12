"""Collect Channel Sounding raw records from several initiators at once.

The positioning test (TRL RS-2026-25583687): three anchors are CS
initiators and take turns measuring one mask (the reflector). Each anchor
streams its raw records on the RAW characteristic of its phone link
(app/RAW_FORMAT.md). This connects to all of them from one computer,
reassembles and verifies the records, appends them to one file per anchor,
and keeps the sidecar: which spot and heading the mask stood at, delimited
by the mask's visit serials - the same number that orders the three files
into fixes (csraw.py --bundle), so no clock has to agree with any other.

    python3 cs_collect.py --mask P11 --anchors P14 P15 P16 \\
        --layout testdata/layout-example-2026-11-12.json --out captures/
    python3 cs_collect.py --selftest

While it runs:
    spot P3 0      the mask is now at spot P3 facing 0 deg; counting bundles
    end            done with this spot/heading
    status         links, records, serial, bundles so far
    quit           write the sidecar and file hashes, disconnect

Needs bleak (pip install bleak). The anchors advertise as "PAGER-<id>".
"""
import argparse
import asyncio
import datetime
import hashlib
import json
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import csraw  # noqa: E402

NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RAW = "6e400004-b5a3-f393-e0a9-e50e24dcca9e"
FRAG_MAGIC = 0xA5


class Reassembler:
    """RAW fragments -> verified records. One per anchor link."""

    def __init__(self):
        self.seq = None
        self.cnt = 0
        self.parts = {}
        self.dead = None       # a record already given up on: ignore the rest of it
        self.dropped = []      # record sequence numbers lost on this link, each once
        self.bad_frags = 0

    def _lose(self, seq):
        if seq is not None:
            if seq != self.dead:
                self.dropped.append(seq)
            self.dead = seq
        self.seq, self.cnt, self.parts = None, 0, {}

    def feed(self, frag):
        """Returns a whole record (bytes) when this fragment completes one."""
        ok = len(frag) >= 9 and frag[0] == FRAG_MAGIC
        if ok:
            seq, idx, cnt, ln = struct.unpack_from("<HBBH", frag, 1)
            payload = frag[7:7 + ln]
            ok = (len(frag) == 9 + ln and cnt > 0 and idx < cnt and
                  csraw.crc16(payload) == struct.unpack_from("<H", frag, 7 + ln)[0])
        if not ok:
            # Its header cannot be trusted either: the record in progress is the victim.
            self.bad_frags += 1
            self._lose(self.seq)
            return None
        if seq == self.dead:
            return None
        if seq != self.seq:
            if self.seq is not None:
                self._lose(self.seq)           # the previous one never finished
            if idx != 0:
                self._lose(seq)                # joined in the middle of this one
                return None
            self.seq, self.cnt, self.parts, self.dead = seq, cnt, {}, None
        if idx != len(self.parts) or cnt != self.cnt:    # a gap or a repeat
            self._lose(seq)
            return None
        self.parts[idx] = bytes(payload)
        if len(self.parts) < self.cnt:
            return None
        rec = b"".join(self.parts[i] for i in range(self.cnt))
        self.seq, self.cnt, self.parts = None, 0, {}
        try:
            next(csraw.parse(rec))
        except (ValueError, StopIteration):
            self._lose(seq)
            return None
        return rec


class Session:
    """Files, counters and the sidecar. No Bluetooth in here (testable)."""

    def __init__(self, mask, anchors, out_dir, layout=None, offsets_cm=None, hold="stand", now=None):
        self.mask, self.anchors, self.layout = mask, list(anchors), layout or {}
        self.stamp = (now or datetime.datetime.now()).strftime("%Y%m%d-%H%M%S")
        os.makedirs(out_dir, exist_ok=True)
        self.out_dir = out_dir
        self.paths = {a: os.path.join(out_dir, f"raw-{self.stamp}-{mask}-{a}.bin") for a in anchors}
        self.files = {a: open(p, "ab") for a, p in self.paths.items()}
        self.re = {a: Reassembler() for a in anchors}
        self.count = {a: 0 for a in anchors}
        self.board_dropped = {a: 0 for a in anchors}
        self.serial_by = {}        # mask serial -> anchor that had that visit
        self.max_serial = None
        self.other_peers = set()
        self.spots = []
        self.cur = None
        self.offsets_cm = offsets_cm or {}
        self.hold = hold

    def on_fragment(self, anchor, frag):
        rec = self.re[anchor].feed(frag)
        if rec is None:
            return None
        self.files[anchor].write(rec)
        self.files[anchor].flush()
        self.count[anchor] += 1
        r = next(csraw.parse(rec))
        self.board_dropped[anchor] = r["dropped"]
        if r["peer"] != self.mask:
            self.other_peers.add(r["peer"])
            return r
        s = r["serial"]
        if s is not None:
            self.serial_by[s] = r["by"]
            if self.max_serial is None or s > self.max_serial or s < self.max_serial - 0x8000:
                self.max_serial = s
        return r

    def bundles_done(self, lo=None):
        """Complete rotations among the CLOSED visits (serials below the newest)."""
        if self.max_serial is None:
            return 0
        n, cur = 0, set()
        for s in sorted(k for k in self.serial_by if k < self.max_serial and (lo is None or k >= lo)):
            a = self.serial_by[s]
            if a not in self.anchors:
                continue
            if a in cur:
                cur = set()
            cur.add(a)
            if len(cur) == len(self.anchors):
                n += 1
                cur = set()
        return n

    def spot_start(self, name, heading, now=None):
        self.spot_end(now)
        lay = (self.layout.get("spots") or {}).get(name, {})
        self.cur = dict({"spot": name, "heading_deg": heading, "hold": self.hold,
                         "t0": (now or datetime.datetime.now()).isoformat(timespec="seconds"),
                         "serial_from": None if self.max_serial is None else self.max_serial + 1},
                        **lay)
        return self.cur

    def spot_end(self, now=None):
        if self.cur is None:
            return None
        c, self.cur = self.cur, None
        c["t1"] = (now or datetime.datetime.now()).isoformat(timespec="seconds")
        c["serial_to"] = self.max_serial
        c["bundles_live"] = self.bundles_done(c["serial_from"]) if c["serial_from"] is not None else 0
        self.spots.append(c)
        self.write_sidecar()
        return c

    def sidecar(self, final=False):
        d = {"format": 2, "node_id": self.mask, "role": {"mask": "reflector", "anchors": "initiator"},
             "anchors": self.layout.get("anchors", [{"id": a} for a in self.anchors]),
             "offsets_cm": self.offsets_cm,
             "files": {a: {"name": os.path.basename(p), "records": self.count[a],
                           "dropped_seq": self.re[a].dropped, "bad_fragments": self.re[a].bad_frags,
                           "board_dropped": self.board_dropped[a]}
                       for a, p in self.paths.items()},
             "spots": self.spots, "other_peers": sorted(self.other_peers)}
        if final:
            for a, p in self.paths.items():
                self.files[a].flush()
                d["files"][a]["sha256"] = hashlib.sha256(open(p, "rb").read()).hexdigest()
        return d

    def write_sidecar(self, final=False):
        p = os.path.join(self.out_dir, f"raw-{self.stamp}-{self.mask}.json")
        with open(p, "w") as fh:
            json.dump(self.sidecar(final), fh, ensure_ascii=False, indent=1)
        return p

    def close(self):
        self.spot_end()
        p = self.write_sidecar(final=True)
        for f in self.files.values():
            f.close()
        return p


async def run(args):
    from bleak import BleakClient, BleakScanner

    layout = json.load(open(args.layout)) if args.layout else {}
    offsets = json.load(open(args.offsets)) if args.offsets else {}
    ses = Session(args.mask, args.anchors, args.out, layout, offsets, args.hold)
    names = {f"PAGER-{a}": a for a in args.anchors}
    print(f"찾는 중: {', '.join(names)} ...")
    found = {}
    for _ in range(6):
        for d in await BleakScanner.discover(timeout=5.0):
            if d.name in names and names[d.name] not in found:
                found[names[d.name]] = d
        if len(found) == len(names):
            break
    missing = [a for a in args.anchors if a not in found]
    if missing:
        print(f"못 찾음: {missing} - 전원과 거리 확인 후 다시 실행")
        return
    clients = {}
    loop = asyncio.get_running_loop()
    state = {"last": {}, "bundles": 0}

    def on_raw(anchor):
        def cb(_, data):
            r = ses.on_fragment(anchor, bytes(data))
            if r is None:
                return
            state["last"][anchor] = r
            if ses.cur is not None and ses.cur["serial_from"] is not None:
                n = ses.bundles_done(ses.cur["serial_from"])
                if n != state["bundles"]:
                    state["bundles"] = n
                    print(f"\a  묶음 {n} 완료 ({ses.cur['spot']} {ses.cur['heading_deg']}°)"
                          + (" - 마스크를 ±5 cm 옮기세요" if n < args.per_heading
                             else f" - {args.per_heading}회 끝. 'end' 후 방향을 바꾸거나 다음 지점으로"))
        return cb

    for a, dev in found.items():
        c = BleakClient(dev)
        await c.connect()
        await c.start_notify(NUS_TX, lambda *_: None)   # the board only drains while TX is subscribed
        await c.start_notify(NUS_RAW, on_raw(a))
        clients[a] = c
        print(f"연결: {a} (MTU {c.mtu_size})")
    print("명령: spot <이름> <방향>, end, status, quit")
    try:
        while True:
            line = (await loop.run_in_executor(None, sys.stdin.readline)).strip().split()
            if not line:
                continue
            if line[0] == "spot" and len(line) >= 2:
                state["bundles"] = 0
                c = ses.spot_start(line[1], int(line[2]) if len(line) > 2 else 0)
                print(f"  {c['spot']} {c['heading_deg']}° 시작 (serial {c['serial_from']}부터)")
            elif line[0] == "end":
                c = ses.spot_end()
                print(f"  끝: {c['spot']} 묶음 {c['bundles_live']}개" if c else "  진행 중인 지점 없음")
            elif line[0] == "status":
                for a in args.anchors:
                    r = state["last"].get(a)
                    print(f"  {a}: {'연결' if clients[a].is_connected else '끊김'} 레코드 {ses.count[a]}"
                          f" 누락 {len(ses.re[a].dropped)} 보드폐기 {ses.board_dropped[a]}"
                          + (f" 마지막 {r['peer']} serial {r['serial']} ifft {r['ifft']:.2f}" if r else ""))
                print(f"  마스크 serial {ses.max_serial}, 전체 묶음 {ses.bundles_done()}"
                      + (f", 다른 피어 {sorted(ses.other_peers)}" if ses.other_peers else ""))
            elif line[0] == "quit":
                break
    finally:
        for c in clients.values():
            try:
                await c.disconnect()
            except Exception:
                pass
        print("사이드카:", ses.close())


def selftest():
    import random
    import tempfile
    rng = random.Random(2)

    def frags(rec, seq, mtu_payload):
        cnt = -(-len(rec) // mtu_payload)
        for i in range(cnt):
            p = rec[i * mtu_payload:(i + 1) * mtu_payload]
            yield bytes([FRAG_MAGIC]) + struct.pack("<HBBH", seq, i, cnt, len(p)) + p + \
                struct.pack("<H", csraw.crc16(p))

    d = tempfile.mkdtemp(prefix="cs_collect_")
    ses = Session("P11", ["P14", "P15", "P16"], d,
                  {"anchors": [{"id": "P14", "x": 0, "y": 5, "z": 1.2}],
                   "spots": {"P3": {"x": -2.85, "y": -0.93, "z": 1.2, "los": {"P14": True}}}})
    ses.spot_start("P3", 0)
    seq = {a: 0 for a in ses.anchors}
    order = ["P14", "P15", "P16"] * 3 + ["P14"]
    for serial, a in enumerate(order, start=100):
        for p in range(4):
            rec = csraw.build(a, "P11", p, serial * 1000 + p, serial, 3, csraw._synth_tones(4.0, rng),
                              serial=serial, ifft=4.0, rssi=(-60, -60))
            fl = list(frags(rec, seq[a], 171))
            if a == "P15" and serial == 104 and p == 1:
                fl.pop(2)                       # a fragment lost on the air
            if a == "P16" and serial == 102 and p == 0:
                fl[1] = fl[1][:20] + bytes([fl[1][20] ^ 1]) + fl[1][21:]   # a corrupted one
            for f in fl:
                ses.on_fragment(a, f)
            seq[a] += 1
    assert ses.count == {"P14": 16, "P15": 11, "P16": 11}, ses.count
    assert ses.re["P15"].dropped == [5] and ses.re["P16"].dropped == [0], (ses.re["P15"].dropped,
                                                                         ses.re["P16"].dropped)
    assert ses.bundles_done() == 3
    c = ses.spot_end()
    assert c["serial_from"] is None or c["serial_to"] == 109
    side = json.load(open(ses.close()))
    assert side["spots"][0]["los"] == {"P14": True} and len(side["files"]["P14"]["sha256"]) == 64
    recs = []
    for a in ses.anchors:
        recs += list(csraw.parse(open(ses.paths[a], "rb").read()))
    bs = csraw.bundles(csraw.visits(recs), ses.anchors)
    assert sum(b["complete"] for b in bs) == 3, bs
    print(f"selftest ok: {sum(ses.count.values())} records in 3 files, 2 lost and logged, "
          f"{len(bs)} bundles ({sum(b['complete'] for b in bs)} complete)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mask")
    ap.add_argument("--anchors", nargs="+", default=["P14", "P15", "P16"])
    ap.add_argument("--out", default="captures")
    ap.add_argument("--layout", help="JSON: anchors [{id,x,y,z}], spots {name: {x,y,z,los,ref_r_m}}")
    ap.add_argument("--offsets", help="JSON from csraw.py --calib: {anchor: {offset_cm,...}}")
    ap.add_argument("--hold", default="stand")
    ap.add_argument("--per-heading", type=int, default=5)
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        selftest()
        return
    if not args.mask:
        ap.error("--mask <id> 필요")
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
