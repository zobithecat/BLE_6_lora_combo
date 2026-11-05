"""How much better is the particle filter than the windowed solver, and how
much does the fast CS mode buy? Replays the parked capture (real) and
synthetic walks (noise drawn from the model fitted to that capture) through
edged's real code path, with the filter on and off, at the slow tour
cadence and at the planned fast cadence.

    python3 eval_pf.py            # the table
    python3 eval_pf.py --seeds 5  # average over more random seeds
"""
import argparse
import datetime
import json
import math
import os
import random
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import edged  # noqa: E402
import pf  # noqa: E402

SP = edged.SPACE_DEFAULT
DZ = SP["anchor_z"] - SP["tag_z"]
ANCHORS = list(SP["anchors"])
FIX = os.path.join(os.path.dirname(os.path.abspath(__file__)), "testdata",
                   "p11-still-2026-11-05.jsonl")
TRUE_STILL = (2.41, 1.69)

# Cadences: slow = today's tour, one anchor every ~6 s round robin (one
# reading per anchor per ~25 s). Fast = the planned always-connected mode,
# every anchor at 5 Hz, reported per anchor once a second as the low
# quartile of its five procedures (what the firmware would send).
SLOW_STEP_S = 6.2
FAST_REPORT_S = 1.0
FAST_PROCS = 5


def fixture_readings():
    out = []
    for line in open(FIX):
        ev = json.loads(line)
        now = datetime.datetime.fromisoformat(ev["ts"]).timestamp()
        t = ev.get("text", "")
        i = t.find("!CSA")
        if i >= 0:
            for item in t[i:].split("\t")[2:]:
                aid, _, m = item.strip().partition(":")
                out.append((now, aid, float(m)))
        else:
            r = edged.CS_REPORT_RE.search(t)
            if r and r[5]:
                out.append((now, r[5], edged._num(r[1])))
    return out


def true_slant(aid, x, y):
    return edged.anchor_true_range(SP, aid, x, y)


def synth(truth, dur_s, cadence, rng):
    """[(t, aid, measured)] for truth(t) -> (x, y)."""
    out = []
    if cadence == "slow":
        t, k = 0.0, 0
        while t < dur_s:
            aid = ANCHORS[k % 4]
            x, y = truth(t)
            d = true_slant(aid, x, y)
            m = d + pf.sample_residual(d, rng)
            if d < 4 and rng.random() < 0.15:   # the near anchor's garbage reads
                m = rng.uniform(0.2, 0.8)
            out.append((t, aid, m))
            t += SLOW_STEP_S
            k += 1
    else:
        t = 0.0
        while t < dur_s:
            for aid in ANCHORS:
                vals = []
                for j in range(FAST_PROCS):
                    x, y = truth(t - FAST_REPORT_S + (j + 1) * FAST_REPORT_S / FAST_PROCS)
                    d = true_slant(aid, x, y)
                    vals.append(d + pf.sample_residual(d, rng))
                out.append((t, aid, edged._q(vals, 0.25)))
            t += FAST_REPORT_S
    return out


BASELINE_COMMIT = "8108069"   # edged before the particle filter (PR #15's solver)
_baseline = None


def baseline():
    """The previous edged, imported from git, so 'now' is the real old code."""
    global _baseline
    if _baseline is None:
        import importlib.util
        import subprocess
        import tempfile
        here = os.path.dirname(os.path.abspath(__file__))
        src = subprocess.check_output(["git", "-C", here, "show", BASELINE_COMMIT + ":edge-router/edged.py"])
        d = tempfile.mkdtemp(prefix="edged_old_")
        path = os.path.join(d, "edged_old.py")
        with open(path, "wb") as fh:
            fh.write(src)
        spec = importlib.util.spec_from_file_location("edged_old", path)
        _baseline = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(_baseline)
    return _baseline


def run(readings, use_pf, t0=1.7e9):
    """Feed readings through State.note_pair; return [(t, x, y)] shown."""
    s = (edged if use_pf else baseline()).State("P10")
    shown = []
    for t, aid, m in readings:
        s.note_pair("TAG", aid, m, None, None, t0 + t)
        p = s.pos.get("TAG")
        if p:
            shown.append((t, p["x"], p["y"]))
    return shown


def err_series(shown, truth):
    return [(t, math.hypot(x - truth(t)[0], y - truth(t)[1])) for t, x, y in shown]


def settle_time(errs, within_m, after_t=0.0, hold_s=20.0):
    """First t >= after_t from which the error stays under within_m for hold_s."""
    for i, (t, e) in enumerate(errs):
        if t < after_t or e > within_m:
            continue
        ok = all(e2 <= within_m for t2, e2 in errs[i:] if t2 <= t + hold_s)
        if ok:
            return t - after_t
    return None


def fmt(v, unit="", nd=1):
    return "-" if v is None else f"{v:.{nd}f}{unit}"


def scenario_still(seed):
    rng = random.Random(seed)
    truth = lambda t: TRUE_STILL  # noqa: E731
    return truth, {"slow": synth(truth, 300, "slow", rng), "fast": synth(truth, 300, "fast", rng)}


def scenario_step(seed):
    """Parked 150 s at A, then instantly at B 4 m away, parked 150 s."""
    rng = random.Random(seed)
    A, B = (2.5, 1.7), (6.5, 1.7)
    truth = lambda t: A if t < 150 else B  # noqa: E731
    return truth, {"slow": synth(truth, 300, "slow", rng), "fast": synth(truth, 300, "fast", rng)}


def scenario_walk(seed):
    """A loop through the room at 0.5 m/s for 240 s, after 60 s parked."""
    rng = random.Random(seed)
    w, h = SP["w"], SP["h"]

    def truth(t):
        if t < 60:
            return (w / 2 + (w / 2 - 1.2), h / 2)
        ph = (t - 60) * 0.5 / 12.0   # ~12 m per radian-ish lap scale
        return (w / 2 + (w / 2 - 1.2) * math.cos(ph), h / 2 + (h / 2 - 1.2) * math.sin(2 * ph))
    return truth, {"slow": synth(truth, 300, "slow", rng), "fast": synth(truth, 300, "fast", rng)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=3)
    args = ap.parse_args()
    rows = []

    # Real capture
    truth = lambda t: TRUE_STILL  # noqa: E731
    rd = fixture_readings()
    base = rd[0][0]
    rd = [(t - base, a, m) for t, a, m in rd]
    for use_pf in (False, True):
        shown = run(rd, use_pf)
        errs = err_series(shown, truth)
        late = [e for t, e in errs if t >= errs[-1][0] - 120]
        steps = [math.hypot(a[1] - b[1], a[2] - b[2]) for a, b in zip(shown, shown[1:]) if a[0] >= errs[-1][0] - 120]
        rows.append(("실측 정지 5분 (slow)", "PF" if use_pf else "현재",
                     settle_time(errs, 1.0), statistics.median(late), max(late),
                     max(steps) if steps else 0.0, None))

    for name, scen, metric in (("정지 (합성)", scenario_still, "still"),
                               ("4 m 점프 (합성)", scenario_step, "step"),
                               ("보행 0.5 m/s (합성)", scenario_walk, "walk")):
        for cad in ("slow", "fast"):
            for use_pf in (False, True):
                acc = {"settle": [], "med": [], "p90": [], "step": [], "lat": []}
                for seed in range(args.seeds):
                    truth, rs = scen(seed)
                    shown = run(rs[cad], use_pf)
                    errs = err_series(shown, truth)
                    if metric == "still":
                        late = [e for t, e in errs if t >= 180]
                        st = [math.hypot(a[1] - b[1], a[2] - b[2]) for a, b in zip(shown, shown[1:]) if a[0] >= 180]
                        acc["settle"].append(settle_time(errs, 1.0))
                        acc["med"].append(statistics.median(late)); acc["p90"].append(max(late))
                        acc["step"].append(max(st) if st else 0.0)
                    elif metric == "step":
                        acc["lat"].append(settle_time(errs, 1.0, after_t=150))
                        late = [e for t, e in errs if t >= 240]
                        acc["med"].append(statistics.median(late)); acc["p90"].append(max(late))
                    else:
                        mv = [e for t, e in errs if t >= 90]
                        acc["med"].append(statistics.median(mv))
                        acc["p90"].append(edged._q(mv, 0.9))

                def avg(v):
                    v = [x for x in v if x is not None]
                    return statistics.mean(v) if v else None
                rows.append((f"{name} {cad}", "PF" if use_pf else "현재",
                             avg(acc["settle"]) if metric == "still" else None,
                             avg(acc["med"]), avg(acc["p90"]),
                             avg(acc["step"]) if metric == "still" else None,
                             avg(acc["lat"]) if metric == "step" else None))

    print(f"{'시나리오':24} {'필터':4} {'안정화':>7} {'오차중앙':>8} {'오차최대/p90':>12} {'튐최대':>7} {'이동반영':>8}")
    for name, f, settle, med, p90, step, lat in rows:
        print(f"{name:24} {f:4} {fmt(settle,' s',0):>7} {fmt(med,' m',2):>8} {fmt(p90,' m',2):>12} "
              f"{fmt(step,' m',2):>7} {fmt(lat,' s',0):>8}")


if __name__ == "__main__":
    main()
