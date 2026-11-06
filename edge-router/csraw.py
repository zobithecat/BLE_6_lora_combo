"""Channel Sounding raw records (app/RAW_FORMAT.md): parse a session file,
recompute the board's cs_de distance from the tones, and check they agree.

    python3 csraw.py file.bin            # one line per record
    python3 csraw.py file.bin --check    # recompute ifft, report mismatches
    python3 csraw.py --selftest          # synthetic record round trip

The recompute follows nrf/subsys/bluetooth/cs_de/cs_de.c (NCS v3.4.0):
per channel slot the mean of the HIGH/HIGH tones, local x remote complex
product, 512-point IFFT magnitude, strongest peak unless an earlier peak
at >= 40 % follows the first rise, left-null compensation, 3-point
interpolation. Pure Python (the Pi has no numpy); 512-point DFT per record
is fine at these rates.
"""
import argparse
import cmath
import math
import struct
import sys

MAGIC = 0x5243
HDR = 60
TONE = 13
NFFT = 512
NUM_CH = 75           # cs_de slots: channel index 2..76
CH_OFF = 2
C = 299_792_458.0
PEAK_TO_NULL = (NFFT + NUM_CH - 1) // NUM_CH   # 7


def crc16(data, init=0xFFFF):
    c = init
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c


def parse(buf):
    """Yield dicts for each record in buf; stops at the first bad one."""
    off = 0
    while off + HDR <= len(buf):
        magic, ver, hlen, rlen = struct.unpack_from("<HBBH", buf, off)
        if magic != MAGIC or ver != 1 or hlen != HDR or rlen < HDR + 2 or off + rlen > len(buf):
            raise ValueError(f"bad record at {off}: magic {magic:#x} ver {ver} hlen {hlen} rlen {rlen}")
        rec = buf[off:off + rlen]
        if crc16(rec[:-2]) != struct.unpack_from("<H", rec, rlen - 2)[0]:
            raise ValueError(f"crc mismatch at {off}")
        (tag, anchor, proc, uptime, visit, csmode, n_tones, chmap, dropped, hwm,
         rtt_acc, rtt_cnt, rssi_l, rssi_r, ifft, ps, rtt) = struct.unpack_from(
            "<4s4sHIHBB10sIHiHbbfff", rec, 6)
        tones = []
        for i in range(n_tones):
            ch, mode, ap, li, lq, ri, rq, q, fl = struct.unpack_from("<BBBhhhhBB", rec, HDR + i * TONE)
            tones.append({"ch": ch, "mode": mode, "ap": ap, "li": li, "lq": lq, "ri": ri, "rq": rq,
                          "ql": q & 0xF, "qr": q >> 4, "flags": fl})
        yield {"tag": tag.rstrip(b"\0").decode(), "anchor": anchor.rstrip(b"\0").decode(),
               "proc": proc, "uptime_ms": uptime, "visit": visit, "csmode": csmode,
               "chmap": chmap, "dropped": dropped, "hwm": hwm * 16,
               "rtt_acc": rtt_acc, "rtt_cnt": rtt_cnt, "rssi_l": rssi_l, "rssi_r": rssi_r,
               "ifft": ifft, "ps": ps, "rtt": rtt, "tones": tones, "len": rlen}
        off += rlen


def build(tag, anchor, proc, uptime, visit, csmode, tones, ifft=float("nan"),
          ps=float("nan"), rtt=float("nan"), rtt_acc=0, rtt_cnt=0, rssi=(0x7F, 0x7F),
          dropped=0, hwm=0):
    """The inverse of parse, for tests and for re-serialising."""
    chmap = bytearray(10)
    body = bytearray()
    for t in tones:
        chmap[t["ch"] // 8] |= 1 << (t["ch"] % 8)
        fl = (1 if t["ql"] == 0 else 0) | (2 if t["qr"] == 0 else 0) | \
             (4 if t["ql"] == 0 and t["qr"] == 0 else 0)
        body += struct.pack("<BBBhhhhBB", t["ch"], t["mode"], t["ap"], t["li"], t["lq"],
                            t["ri"], t["rq"], (t["ql"] & 0xF) | (t["qr"] << 4), fl)
    rlen = HDR + len(body) + 2
    hdr = struct.pack("<HBBH4s4sHIHBB10sIHiHbbfff", MAGIC, 1, HDR, rlen, tag.encode().ljust(4, b"\0"),
                      anchor.encode().ljust(4, b"\0"), proc, uptime, visit, csmode, len(tones),
                      bytes(chmap), dropped, hwm // 16, rtt_acc, rtt_cnt, rssi[0], rssi[1],
                      ifft, ps, rtt)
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
    return comb, len(acc)


def ifft_mag(comb):
    """|IFFT| of the zero-padded combined tones, cs_de style (conjugate, FFT, /N)."""
    x = [z.conjugate() for z in comb] + [0j] * (NFFT - NUM_CH)
    out = []
    for k in range(NFFT):
        s = 0j
        w = -2j * math.pi * k / NFFT
        for n, v in enumerate(x[:NUM_CH]):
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
    return shortest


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


def peak_to_distance(peak, mag):
    prompt = mag[peak]
    early = mag[peak - 1] if peak != 0 else mag[NFFT - 1]
    late = mag[peak + 1] if peak != NFFT - 1 else mag[0]
    denom = 2 * prompt - early - late
    t_hat = 0.5 * (late - early) / denom if denom != 0 else 0.0
    d = (peak + t_hat) * C / (2.0 * NFFT * 1e6)
    if peak >= NFFT - 2 or d < 0:
        return float("nan")
    return d


def recompute_ifft(rec):
    comb, n_ch = combined_iq(rec["tones"])
    if n_ch < 15:                          # TONE_QI_OK_TONE_COUNT_THRESHOLD
        return float("nan"), n_ch
    mag = ifft_mag(comb)
    return peak_to_distance(find_peak(mag), mag), n_ch


# ── CLI ───────────────────────────────────────────────────────────────────

def selftest():
    import random
    rng = random.Random(1)
    d_true = 6.4
    tones = []
    for ch in range(2, 79):
        if ch in (25, 26, 27, 0, 1, 79):
            continue
        f = 2402e6 + ch * 1e6
        ph = -2 * math.pi * f * (2 * d_true / C)  # two-way phase lives in the product
        a = 900.0
        # split the phase between local and remote so the product carries it
        l = cmath.rect(a, ph / 2 + rng.uniform(-0.05, 0.05))
        r = cmath.rect(a, ph / 2 + rng.uniform(-0.05, 0.05))
        tones.append({"ch": ch, "mode": 2, "ap": 0, "li": int(l.real), "lq": int(l.imag),
                      "ri": int(r.real), "rq": int(r.imag), "ql": 0, "qr": 0})
    tones[5]["ql"] = 2                       # a LOW tone: must be ignored
    rec = build("P11", "P14", 123, 456789, 7, 3, tones)
    recs = list(parse(rec + rec))
    assert len(recs) == 2 and recs[0]["anchor"] == "P14" and recs[0]["proc"] == 123
    d, n = recompute_ifft(recs[0])
    assert abs(d - d_true) < 0.3, (d, d_true)
    bad = bytearray(rec)
    bad[70] ^= 1
    try:
        list(parse(bytes(bad)))
        raise AssertionError("corruption not caught")
    except ValueError:
        pass
    print(f"selftest ok: {n} channels, recomputed {d:.2f} m for {d_true} m")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file", nargs="?")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        selftest()
        return
    buf = open(args.file, "rb").read()
    n = bad = 0
    for r in parse(buf):
        n += 1
        line = (f"{r['tag']}>{r['anchor']} proc {r['proc']:5d} visit {r['visit']:3d} t {r['uptime_ms']/1000:9.1f}"
                f" tones {len(r['tones']):2d} ifft {r['ifft']:6.2f} ps {r['ps']:6.2f} rtt {r['rtt']:6.2f}"
                f" rssi {r['rssi_l']}/{r['rssi_r']} dropped {r['dropped']}")
        if args.check:
            d, nch = recompute_ifft(r)
            ok = (math.isnan(d) and math.isnan(r["ifft"])) or abs(d - r["ifft"]) < 0.02
            bad += not ok
            line += f" | recomputed {d:6.2f} ({nch} ch) {'ok' if ok else 'MISMATCH'}"
        print(line)
    print(f"{n} records" + (f", {bad} mismatches" if args.check else ""), file=sys.stderr)


if __name__ == "__main__":
    main()
