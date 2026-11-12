"""Channel Sounding raw records (app/RAW_FORMAT.md): parse session files,
recompute the board's cs_de distance from the tones, judge each record's
quality, and group several initiators' recordings of one reflector into
fixes ("bundles") by the reflector's visit serial.

    python3 csraw.py file.bin                 # one line per record
    python3 csraw.py file.bin --check         # recompute ifft, report mismatches
    python3 csraw.py --bundle a.bin b.bin c.bin [--expect P14,P15,P16]
                                              # one JSON line per bundle
    python3 csraw.py --calib a.bin b.bin c.bin --ref P14=3.02,P15=3.00,P16=3.02
                                              # per-anchor offsets at a known distance
    python3 csraw.py --selftest

Naming: a record's `by` is the node that measured and recorded (the CS
initiator), `peer` the node it measured (the reflector). In the positioning
test the anchors are `by` and the mask is `peer`.

The recompute follows nrf/subsys/bluetooth/cs_de/cs_de.c (NCS v3.4.0):
per channel slot the mean of the HIGH/HIGH tones, local x remote complex
product, 512-point IFFT magnitude, strongest peak unless an earlier peak
at >= 40 % follows the first rise, left-null compensation, 3-point
interpolation. Pure Python (the Pi has no numpy); a 512-point DFT per record
is fine at these rates.
"""
import argparse
import cmath
import json
import math
import struct
import sys

MAGIC = 0x5243
HDR_V1 = 60
HDR_V2 = 64
TONE = 13
NFFT = 512
NUM_CH = 75           # cs_de slots: channel index 2..76
CH_OFF = 2
C = 299_792_458.0
PEAK_TO_NULL = (NFFT + NUM_CH - 1) // NUM_CH   # 7
NO_SERIAL = 0xFFFF

# Quality filter defaults (docs/review-cs-test-plan-2026-11-12.md §5). The
# thresholds are first estimates: --bundle reports how many records each one
# rejects, so they can be judged against the data before they are trusted.
Q_MIN_IFFT_M = 1.0        # below this the estimator failed, it is not a place
Q_MIN_CHANNELS = 40       # distinct channels with a HIGH/HIGH tone, of 72
Q_MIN_RSSI_DBM = -85      # mean packet RSSI, both ends
Q_MAX_PHASE_SD = 0.5      # rad: spread of the tones about the fitted delay


def crc16(data, init=0xFFFF):
    c = init
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def parse(buf):
    """Yield dicts for each record in buf; raises on the first bad one."""
    off = 0
    while off + HDR_V1 <= len(buf):
        magic, ver, hlen, rlen = struct.unpack_from("<HBBH", buf, off)
        if magic != MAGIC or (ver, hlen) not in ((1, HDR_V1), (2, HDR_V2)) \
                or rlen < hlen + 2 or off + rlen > len(buf):
            raise ValueError(f"bad record at {off}: magic {magic:#x} ver {ver} hlen {hlen} rlen {rlen}")
        rec = buf[off:off + rlen]
        if crc16(rec[:-2]) != struct.unpack_from("<H", rec, rlen - 2)[0]:
            raise ValueError(f"crc mismatch at {off}")
        (by, peer, proc, uptime, visit, csmode, n_tones, chmap, dropped, hwm,
         rtt_acc, rtt_cnt, rssi_l, rssi_r, ifft, ps, rtt) = struct.unpack_from(
            "<4s4sHIHBB10sIHiHbbfff", rec, 6)
        serial = struct.unpack_from("<H", rec, 60)[0] if ver >= 2 else NO_SERIAL
        tones = []
        for i in range(n_tones):
            ch, mode, ap, li, lq, ri, rq, q, fl = struct.unpack_from("<BBBhhhhBB", rec, hlen + i * TONE)
            tones.append({"ch": ch, "mode": mode, "ap": ap, "li": li, "lq": lq, "ri": ri, "rq": rq,
                          "ql": q & 0xF, "qr": q >> 4, "flags": fl})
        yield {"ver": ver, "by": by.rstrip(b"\0").decode(), "peer": peer.rstrip(b"\0").decode(),
               "proc": proc, "uptime_ms": uptime, "visit": visit, "csmode": csmode,
               "serial": None if serial == NO_SERIAL else serial,
               "chmap": chmap, "dropped": dropped, "hwm": hwm * 16,
               "rtt_acc": rtt_acc, "rtt_cnt": rtt_cnt, "rssi_l": rssi_l, "rssi_r": rssi_r,
               "ifft": ifft, "ps": ps, "rtt": rtt, "tones": tones, "len": rlen}
        off += rlen


def build(by, peer, proc, uptime, visit, csmode, tones, ifft=float("nan"),
          ps=float("nan"), rtt=float("nan"), rtt_acc=0, rtt_cnt=0, rssi=(0x7F, 0x7F),
          dropped=0, hwm=0, serial=None, ver=2):
    """The inverse of parse, for tests and for re-serialising."""
    chmap = bytearray(10)
    body = bytearray()
    for t in tones:
        chmap[t["ch"] // 8] |= 1 << (t["ch"] % 8)
        fl = (1 if t["ql"] == 0 else 0) | (2 if t["qr"] == 0 else 0) | \
             (4 if t["ql"] == 0 and t["qr"] == 0 else 0)
        body += struct.pack("<BBBhhhhBB", t["ch"], t["mode"], t["ap"], t["li"], t["lq"],
                            t["ri"], t["rq"], (t["ql"] & 0xF) | (t["qr"] << 4), fl)
    hlen = HDR_V2 if ver >= 2 else HDR_V1
    rlen = hlen + len(body) + 2
    hdr = struct.pack("<HBBH4s4sHIHBB10sIHiHbbfff", MAGIC, ver, hlen, rlen, by.encode().ljust(4, b"\0"),
                      peer.encode().ljust(4, b"\0"), proc, uptime, visit, csmode, len(tones),
                      bytes(chmap), dropped, hwm // 16, rtt_acc, rtt_cnt, rssi[0], rssi[1],
                      ifft, ps, rtt)
    if ver >= 2:
        hdr += struct.pack("<HH", NO_SERIAL if serial is None else serial, 0)
    rec = hdr + body
    return rec + struct.pack("<H", crc16(rec))


# ── cs_de, re-done ─────────────────────────────────────────────────────────

def combined_iq(tones):
    """Per cs_de slot: mean of HIGH/HIGH local and remote, then the product."""
    acc = {}
    for t in tones:
        if t["ql"] != 0 or t["qr"] != 0:
            continue
        s = t["ch"] - CH_OFF
        if not 0 <= s < NUM_CH:
            continue
        a = acc.setdefault(s, [0.0, 0.0, 0.0, 0.0, 0])
        n = a[4] + 1
        # cs_de's cumulative mean, in the same order, so rounding matches
        for k, v in enumerate((t["li"], t["lq"], t["ri"], t["rq"])):
            a[k] = v if n == 1 else (1.0 / n) * v + (1.0 - 1.0 / n) * a[k]
        a[4] = n
    comb = [0j] * NUM_CH
    for s, (il, ql, ir, qr, n) in acc.items():
        comb[s] = complex(il * ir - ql * qr, il * qr + ir * ql)
    return comb, sorted(acc)


def ifft_mag(comb):
    """|IFFT| of the zero-padded combined tones, cs_de style (conjugate, FFT, /N)."""
    x = [z.conjugate() for z in comb]
    out = []
    for k in range(NFFT):
        s = 0j
        w = -2j * math.pi * k / NFFT
        for n, v in enumerate(x):
            if v:
                s += v * cmath.exp(w * n)
        out.append(abs(s) / NFFT)
    return out


def find_peak(mag):
    i_max = max(range(NFFT), key=lambda i: mag[i])
    m_max = mag[i_max]
    nw, nw_next = NFFT - 2, NFFT - 1
    shortest, found, rise = i_max, False, False
    while nw != i_max and not found:
        if mag[nw_next] < mag[nw]:
            if 2.5 * mag[nw] > m_max and rise:
                shortest, found = nw, True
        else:
            rise = True
        nw = nw_next
        nw_next = (nw_next + 1) % NFFT
    if shortest < NFFT - 2:
        shortest = left_null_compensation(shortest, mag)
    return shortest, i_max


def left_null_compensation(peak, mag):
    ln = peak
    while True:
        nxt = NFFT - 1 if ln == 0 else ln - 1
        if (mag[ln] * 2 > mag[peak] or mag[ln] > 1.10 * mag[nxt]) and mag[ln] * 10 > mag[peak] \
                and nxt != peak:
            ln = nxt
        else:
            break
    dist = (NFFT + peak - ln) if ln > peak else (peak - ln)
    if dist > PEAK_TO_NULL:
        if ln > peak:
            return (ln + PEAK_TO_NULL - NFFT) if (ln + PEAK_TO_NULL - NFFT) > 0 else 0
        return ln + PEAK_TO_NULL
    return peak


def peak_offset(peak, mag):
    prompt = mag[peak]
    early = mag[peak - 1] if peak != 0 else mag[NFFT - 1]
    late = mag[peak + 1] if peak != NFFT - 1 else mag[0]
    denom = 2 * prompt - early - late
    return 0.5 * (late - early) / denom if denom != 0 else 0.0


def analyse(rec):
    """Recompute cs_de's ifft and the numbers a quality filter wants.

    d: distance (NaN if cs_de would have refused), channels: distinct
    HIGH/HIGH channels, phase_sd: circular spread (rad) of the tones once the
    fitted delay is taken out - small when one path explains the phases,
    large when the tag moved during the procedure or several paths compete,
    peak_ratio: chosen peak / strongest peak (< 1: cs_de took an earlier,
    weaker one)."""
    comb, slots = combined_iq(rec["tones"])
    out = {"d": float("nan"), "channels": len(slots), "phase_sd": float("nan"),
           "peak_ratio": float("nan")}
    if len(slots) < 15:                    # TONE_QI_OK_TONE_COUNT_THRESHOLD
        return out
    mag = ifft_mag(comb)
    peak, i_max = find_peak(mag)
    k = peak + peak_offset(peak, mag)
    d = k * C / (2.0 * NFFT * 1e6)
    out["d"] = float("nan") if (peak >= NFFT - 2 or d < 0) else d
    out["peak_ratio"] = mag[peak] / mag[i_max] if mag[i_max] else float("nan")
    # z[s] ~ A exp(-j 2 pi k s / N): take the delay out, what is left should be constant
    sx = sy = 0.0
    for s in slots:
        z = comb[s] * cmath.exp(2j * math.pi * k * s / NFFT)
        if z:
            sx += z.real / abs(z)
            sy += z.imag / abs(z)
    r = math.hypot(sx, sy) / len(slots)
    out["phase_sd"] = math.sqrt(-2.0 * math.log(r)) if 0 < r < 1 else (0.0 if r >= 1 else float("inf"))
    return out


def recompute_ifft(rec):
    a = analyse(rec)
    return a["d"], a["channels"]


def quality(rec, a=None, min_ifft=Q_MIN_IFFT_M, min_ch=Q_MIN_CHANNELS, min_rssi=Q_MIN_RSSI_DBM,
            max_phase_sd=Q_MAX_PHASE_SD):
    """Reasons this record should not feed a fix; empty list = usable."""
    a = a or analyse(rec)
    why = []
    if not math.isfinite(rec["ifft"]):
        why.append("no_ifft")
    elif rec["ifft"] < min_ifft:
        why.append("ifft_low")
    if a["channels"] < min_ch:
        why.append("few_channels")
    if rec["rssi_l"] != 0x7F and min(rec["rssi_l"], rec["rssi_r"]) < min_rssi:
        why.append("weak")
    if math.isfinite(a["phase_sd"]) and a["phase_sd"] > max_phase_sd:
        why.append("phase_spread")
    return why


# ── Visits and bundles ─────────────────────────────────────────────────────

def _q(v, p):
    v = sorted(v)
    k = (len(v) - 1) * p
    f = math.floor(k)
    c = min(f + 1, len(v) - 1)
    return v[f] + (v[c] - v[f]) * (k - f)


def visits(records, **qargs):
    """Group records into visits (one link of one initiator to the peer).

    A visit is (by, peer, serial); without a serial (format v1, or a
    reflector that advertises none) it falls back to (by, peer, visit).
    Returns a list ordered by serial, each with the usable records' ifft
    statistics. Serials are 16-bit: a wrap within one initiator's file is
    unwrapped in order of appearance."""
    out = {}
    wrap = {}
    for r in records:
        s = r["serial"]
        if s is not None:
            last, base = wrap.get(r["by"], (s, 0))
            if s < last - 0x8000:
                base += 0x10000
            wrap[r["by"]] = (s, base)
            s += base
        key = (r["by"], r["peer"], s if s is not None else ("v", r["visit"]))
        v = out.setdefault(key, {"by": r["by"], "peer": r["peer"], "serial": s, "visit": r["visit"],
                                 "t_first_ms": r["uptime_ms"], "n": 0, "ifft": [], "rejects": {}})
        v["n"] += 1
        why = quality(r, **qargs)
        if why:
            for w in why:
                v["rejects"][w] = v["rejects"].get(w, 0) + 1
        else:
            v["ifft"].append(r["ifft"])
    res = []
    for v in out.values():
        iv = v.pop("ifft")
        v["n_ok"] = len(iv)
        if iv:
            v.update(ifft_med=round(_q(iv, 0.5), 3), ifft_p25=round(_q(iv, 0.25), 3),
                     ifft_min=round(min(iv), 3))
        res.append(v)
    res.sort(key=lambda v: (v["serial"] is None, v["serial"] if isinstance(v["serial"], int) else 0,
                            v["t_first_ms"]))
    return res


def bundles(vis, expect):
    """One fix = the expected initiators' consecutive visits to the peer.

    Walks the visits in serial order. A bundle closes when every expected
    initiator has one visit in it (complete), or when one comes round a
    second time before the others showed (incomplete: somebody missed a
    turn). Visits by nodes not in `expect` (a spare anchor) are skipped but
    noted. A visit with no usable record still takes its place and makes the
    bundle unusable for a fix (`usable` false)."""
    out, cur, extra = [], {}, []

    def close(complete):
        nonlocal cur, extra
        if cur:
            vs = [cur[a] for a in expect if a in cur]
            out.append({"bundle": len(out), "peer": vs[0]["peer"], "complete": complete,
                        "usable": complete and all(v["n_ok"] > 0 for v in vs),
                        "serials": [v["serial"] for v in vs],
                        "ranges": {v["by"]: {k: v[k] for k in ("ifft_med", "ifft_p25", "ifft_min",
                                                               "n", "n_ok", "serial") if k in v}
                                   for v in vs},
                        "others": extra})
        cur, extra = {}, []

    for v in vis:
        if v["by"] not in expect:
            extra.append(v["by"])
            continue
        if cur and (v["by"] in cur or v["peer"] != next(iter(cur.values()))["peer"]):
            close(False)
        cur[v["by"]] = v
        if len(cur) == len(expect):
            close(True)
    close(False)
    return out


def calibrate(vis, ref):
    """Per-initiator offset at a known distance: median of the visit medians
    minus the reference, cm. `ref` maps initiator id -> true slant metres."""
    out = {}
    for a, true_m in ref.items():
        meds = [v["ifft_med"] for v in vis if v["by"] == a and v.get("n_ok")]
        if meds:
            out[a] = {"offset_cm": round((_q(meds, 0.5) - true_m) * 100), "visits": len(meds),
                      "spread_cm": round((max(meds) - min(meds)) * 100)}
    return out


# ── CLI ───────────────────────────────────────────────────────────────────

def _synth_tones(d_true, rng, low=()):
    tones = []
    for ch in range(2, 79):
        if ch in (25, 26, 27):
            continue
        f = 2402e6 + ch * 1e6
        ph = -2 * math.pi * f * (2 * d_true / C)   # two-way phase lives in the product
        a = 900.0
        l = cmath.rect(a, ph / 2 + rng.uniform(-0.05, 0.05))
        r = cmath.rect(a, ph / 2 + rng.uniform(-0.05, 0.05))
        tones.append({"ch": ch, "mode": 2, "ap": 0, "li": int(l.real), "lq": int(l.imag),
                      "ri": int(r.real), "rq": int(r.imag), "ql": 2 if ch in low else 0, "qr": 0})
    return tones


def selftest():
    import random
    rng = random.Random(1)
    d_true = 6.4
    rec = build("P14", "P11", 123, 456789, 7, 3, _synth_tones(d_true, rng, low=(7,)), serial=41,
                ifft=6.41, rssi=(-60, -62))
    recs = list(parse(rec + rec))
    assert len(recs) == 2 and recs[0]["peer"] == "P11" and recs[0]["proc"] == 123
    assert recs[0]["serial"] == 41 and recs[0]["ver"] == 2
    a = analyse(recs[0])
    assert abs(a["d"] - d_true) < 0.3, (a, d_true)
    assert a["channels"] == 71 and a["phase_sd"] < 0.2, a
    assert quality(recs[0], a) == []
    v1 = list(parse(build("P11", "P14", 1, 2, 3, 3, _synth_tones(3.0, rng), ver=1)))[0]
    assert v1["ver"] == 1 and v1["serial"] is None
    bad = bytearray(rec)
    bad[70] ^= 1
    try:
        list(parse(bytes(bad)))
        raise AssertionError("corruption not caught")
    except ValueError:
        pass
    # three anchors take turns on one mask; P15 misses the second round; a spare shows up once
    order = [("P14", 10), ("P15", 11), ("P16", 12), ("P14", 13), ("P17", 14), ("P16", 15),
             ("P14", 16), ("P15", 17), ("P16", 18)]
    stream = []
    for by, s in order:
        for p in range(3):
            stream += list(parse(build(by, "P11", p, s * 1000 + p, s, 3, _synth_tones(5.0, rng),
                                       serial=s, ifft=5.0 + 0.1 * p, rssi=(-60, -61))))
    bs = bundles(visits(stream), ["P14", "P15", "P16"])
    assert [b["complete"] for b in bs] == [True, False, True], bs
    assert bs[0]["serials"] == [10, 11, 12] and bs[0]["ranges"]["P15"]["ifft_med"] == 5.1
    assert bs[1]["others"] == ["P17"] and bs[2]["usable"]
    cal = calibrate(visits(stream), {"P14": 4.9, "P16": 5.2})
    assert cal["P14"]["offset_cm"] == 20 and cal["P16"]["offset_cm"] == -10, cal
    print(f"selftest ok: {a['channels']} channels, recomputed {a['d']:.2f} m for {d_true} m, "
          f"phase sd {a['phase_sd']:.2f} rad, {len(bs)} bundles")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("files", nargs="*")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--bundle", action="store_true")
    ap.add_argument("--calib", action="store_true")
    ap.add_argument("--expect", default="P14,P15,P16")
    ap.add_argument("--ref", default="", help="P14=3.02,P15=3.00,... true slant metres")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        selftest()
        return
    recs = []
    for f in args.files:
        recs += list(parse(open(f, "rb").read()))
    if args.bundle or args.calib:
        vis = visits(recs)
        if args.calib:
            ref = {k: float(v) for k, v in (kv.split("=") for kv in args.ref.split(",") if kv)}
            print(json.dumps(calibrate(vis, ref), ensure_ascii=False, indent=1))
            return
        bs = bundles(vis, args.expect.split(","))
        for b in bs:
            print(json.dumps(b, ensure_ascii=False))
        rej = {}
        for v in vis:
            for k, n in v["rejects"].items():
                rej[k] = rej.get(k, 0) + n
        print(f"{len(recs)} records, {len(vis)} visits, {len(bs)} bundles "
              f"({sum(b['complete'] for b in bs)} complete, {sum(b['usable'] for b in bs)} usable); "
              f"rejected by: {rej or 'nothing'}", file=sys.stderr)
        return
    n = bad = 0
    for r in recs:
        n += 1
        line = (f"{r['by']}>{r['peer']} serial {r['serial']} proc {r['proc']:5d} visit {r['visit']:3d}"
                f" t {r['uptime_ms']/1000:9.1f} tones {len(r['tones']):2d} ifft {r['ifft']:6.2f}"
                f" ps {r['ps']:6.2f} rtt {r['rtt']:6.2f} rssi {r['rssi_l']}/{r['rssi_r']}"
                f" dropped {r['dropped']}")
        if args.check:
            a = analyse(r)
            ok = (math.isnan(a["d"]) and math.isnan(r["ifft"])) or abs(a["d"] - r["ifft"]) < 0.02
            bad += not ok
            line += (f" | recomputed {a['d']:6.2f} ({a['channels']} ch, phase sd {a['phase_sd']:.2f},"
                     f" peak {a['peak_ratio']:.2f}) {'ok' if ok else 'MISMATCH'}"
                     f" {','.join(quality(r, a)) or 'usable'}")
        print(line)
    print(f"{n} records" + (f", {bad} mismatches" if args.check else ""), file=sys.stderr)


if __name__ == "__main__":
    main()
