#!/usr/bin/env python3
"""Positioning accuracy test: CEP50 of the room fix at known spots.

The accredited test ("indoor positioning error", pass: CEP50 <= 5.0 m over
5 spots x 100 fixes) can be run two ways, and this module does both with
the same code path:

  A  on site    - the mask sits on a marked spot, the tester presses start,
                  ranges are recorded as the anchors measure them, and the
                  result is computed there;
  B  replay     - the ranges were recorded beforehand (the same recording as
                  in A), the file is uploaded, and only the computation is
                  run in front of the tester.

What makes B honest is that A is "record, then B": every range heard while
a spot is being collected goes into the raw record unfiltered (failed
estimates and discarded runs included), and the fixes are formed from that
record by one deterministic rule (`bundle`). The same record and the same
site file always give the same result, on any machine; the result's body
carries the SHA-256 of both.

One fix = one new range from every anchor ("a set"). A set that cannot be
used (an anchor did not answer in time, an estimate failed, a range longer
than the room) is counted as an excluded attempt and measured again; the
attempt and valid counts are both reported. Every fix is given twice:
unfiltered (the weighted least-squares solver's answer for that set alone)
and filtered. The filter is one particle filter per spot, started at the
first set's solver answer and carried through the spot's sets in order
(`filter: sequential`, what the dashboard does for a parked tag); fix k is
its estimate after set k, so it has seen sets 1..k of that spot and nothing
else. `filter: independent` instead starts a new filter at every set.

Pure Python like the rest of the edge router. Runs inside edged (live
collection, /postest) or on its own:

  python3 postest.py serve --dir ./postest-data        # method B on a PC
  python3 postest.py run --site site_config.json --raw ranges.jsonl --out positioning_result.csv
  python3 postest.py simulate --site site_config.json --out ranges.jsonl
"""
import argparse
import datetime
import hashlib
import json
import math
import os
import random
import sys
import threading
import time
import zlib

import pf

PRODUCT = "V-MESH Positioning v1.0"
MODULE_VERSION = "1.0.0"
RAW_VERSION = 1
ITEM = "비-GPS 실내 측위 오차 (CEP50)"

SITE_DEFAULT = {
    "product": PRODUCT,
    "room": {"w": 10.8, "h": 6.58},
    "anchor_z": 2.4,
    "tag_z": 1.5,
    "anchors": {"P14": [0.0, 0.0], "P15": [10.8, 0.0], "P16": [10.8, 6.58], "P17": [0.0, 6.58]},
    "tag": "P11",
    "points": [{"id": 1, "x": 1.8, "y": 1.6}, {"id": 2, "x": 9.0, "y": 1.6},
               {"id": 3, "x": 5.4, "y": 4.98}, {"id": 4, "x": 3.6, "y": 3.29},
               {"id": 5, "x": 10.0, "y": 3.29}],
    "trials_per_point": 100,
    "pass_cep50_m": 5.0,
    # Fixed before the test and not touched during it. Same meaning as in
    # edged's space: measured = k * true + c per tag, then cm per anchor.
    "calibration": {"range_model": {}, "offset_cm": {}, "bias_cm": {}},
    "exclusion": {
        "min_range_m": 1.0,       # an ifft below this is the engine failing, not a place
        "range_slack_m": 1.0,     # longer than the room's longest slant + this = damage
        "set_timeout_s": 30.0,    # a set not completed within this: an anchor did not answer
    },
    "estimator": {"filter": "sequential", "particles": 500, "seed": 20261215},
}


# ── site file ───────────────────────────────────────────────────────────────
def _num(v, name, lo=None, hi=None):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or v != v or abs(v) == float("inf"):
        raise ValueError(f"{name}: 숫자가 아닙니다.")
    if lo is not None and v < lo or hi is not None and v > hi:
        raise ValueError(f"{name}: {v} 는 허용 범위 밖입니다.")
    return float(v)


def validate_site(obj):
    """A complete, normalised site dict from user input, or ValueError."""
    if not isinstance(obj, dict):
        raise ValueError("site_config: JSON 객체가 아닙니다.")
    s = json.loads(json.dumps(SITE_DEFAULT))
    for k in ("room", "calibration", "exclusion", "estimator"):
        if k in obj:
            if not isinstance(obj[k], dict):
                raise ValueError(f"{k}: 객체가 아닙니다.")
            s[k].update(obj[k])
    for k in ("anchor_z", "tag_z", "anchors", "tag", "points", "trials_per_point", "pass_cep50_m"):
        if k in obj:
            s[k] = obj[k]
    w = _num(s["room"].get("w"), "공간 가로(w)", 0.5, 1000)
    h = _num(s["room"].get("h"), "공간 세로(h)", 0.5, 1000)
    s["room"] = {"w": w, "h": h}
    s["anchor_z"] = _num(s["anchor_z"], "앵커 높이", 0, 100)
    s["tag_z"] = _num(s["tag_z"], "단말 높이", 0, 100)
    if not isinstance(s["anchors"], dict) or len(s["anchors"]) < 3:
        raise ValueError("anchors: 앵커가 3대 이상이어야 합니다.")
    anchors = {}
    for aid, xy in s["anchors"].items():
        if not (isinstance(xy, (list, tuple)) and len(xy) == 2):
            raise ValueError(f"앵커 {aid}: 좌표는 [x, y] 여야 합니다.")
        anchors[str(aid)] = [_num(xy[0], f"앵커 {aid} x"), _num(xy[1], f"앵커 {aid} y")]
    s["anchors"] = anchors
    s["tag"] = str(s["tag"]).strip().upper()
    if not s["tag"] or s["tag"] in anchors:
        raise ValueError("tag: 단말 ID가 없거나 앵커 ID와 같습니다.")
    if not isinstance(s["points"], list) or not s["points"]:
        raise ValueError("points: 시료 위치가 없습니다.")
    pts, seen = [], set()
    for p in s["points"]:
        if not isinstance(p, dict):
            raise ValueError("points: 항목은 {id, x, y} 여야 합니다.")
        pid = p.get("id")
        if isinstance(pid, bool) or not isinstance(pid, int) or pid < 1 or pid in seen:
            raise ValueError(f"시료 위치 번호 {pid!r}: 1 이상의 서로 다른 정수여야 합니다.")
        seen.add(pid)
        pts.append({"id": pid, "x": _num(p.get("x"), f"시료 {pid} x", 0, w),
                    "y": _num(p.get("y"), f"시료 {pid} y", 0, h)})
    s["points"] = sorted(pts, key=lambda p: p["id"])
    n = s["trials_per_point"]
    if isinstance(n, bool) or not isinstance(n, int) or not 1 <= n <= 1000:
        raise ValueError("trials_per_point: 1~1000 사이의 정수여야 합니다.")
    s["pass_cep50_m"] = _num(s["pass_cep50_m"], "판정 기준", 0.01, 1000)
    ex = s["exclusion"]
    s["exclusion"] = {"min_range_m": _num(ex.get("min_range_m"), "최소 거리", 0, 100),
                      "range_slack_m": _num(ex.get("range_slack_m"), "최대 거리 여유", 0, 100),
                      "set_timeout_s": _num(ex.get("set_timeout_s"), "조 완성 제한 시간", 1, 3600)}
    es = s["estimator"]
    if es.get("filter") not in ("independent", "sequential"):
        raise ValueError("estimator.filter: independent 또는 sequential 이어야 합니다.")
    npart, seed = es.get("particles"), es.get("seed")
    if isinstance(npart, bool) or not isinstance(npart, int) or not 50 <= npart <= 5000:
        raise ValueError("estimator.particles: 50~5000 사이의 정수여야 합니다.")
    if isinstance(seed, bool) or not isinstance(seed, int):
        raise ValueError("estimator.seed: 정수여야 합니다.")
    s["estimator"] = {"filter": es["filter"], "particles": npart, "seed": seed}
    cal = s["calibration"]
    s["calibration"] = {k: cal.get(k) or {} for k in ("range_model", "offset_cm", "bias_cm")}
    s["product"] = PRODUCT
    return s


def site_bytes(site):
    """The site file as written to disk and hashed: sorted keys, one form."""
    return (json.dumps(site, ensure_ascii=False, sort_keys=True, indent=2) + "\n").encode()


def sha256_hex(data):
    return hashlib.sha256(data).hexdigest()


def site_from_space(space, base=None):
    """Room, anchors, heights and calibration as edged holds them now."""
    s = json.loads(json.dumps(base or SITE_DEFAULT))
    s["room"] = {"w": space["w"], "h": space["h"]}
    s["anchor_z"], s["tag_z"] = space["anchor_z"], space["tag_z"]
    s["anchors"] = {k: list(v) for k, v in space["anchors"].items()}
    s["calibration"] = {k: json.loads(json.dumps(space.get(k) or {}))
                        for k in ("range_model", "offset_cm", "bias_cm")}
    return s


def max_slant(site):
    dz = site["anchor_z"] - site["tag_z"]
    return math.sqrt(site["room"]["w"] ** 2 + site["room"]["h"] ** 2 + dz * dz)


def correct(site, aid, m):
    """Measured -> corrected metres; the rule of edged.State.range_correct."""
    cal, tag = site["calibration"], site["tag"]
    mdl = cal["range_model"].get(tag)
    if mdl:
        m = (m - mdl["c"]) / mdl["k"]
    per_tag = cal["offset_cm"].get(tag)
    if per_tag is not None or mdl:
        return m - (per_tag or {}).get(aid, 0) / 100.0
    return m - cal["bias_cm"].get(aid, 0) / 100.0


# ── raw record ──────────────────────────────────────────────────────────────
def raw_bytes(records):
    return "".join(json.dumps(r, ensure_ascii=False, sort_keys=True) + "\n" for r in records).encode()


def parse_raw(data):
    """Records from an uploaded file, or ValueError saying what is wrong."""
    try:
        text = data.decode("utf-8-sig") if isinstance(data, (bytes, bytearray)) else str(data)
    except UnicodeDecodeError:
        raise ValueError("기록 파일: UTF-8 글자가 아닙니다.")
    records = []
    for i, line in enumerate(text.splitlines(), 1):
        if not line.strip():
            continue
        try:
            r = json.loads(line)
        except ValueError:
            raise ValueError(f"기록 파일 {i}행: JSON이 아닙니다.")
        if not isinstance(r, dict) or "type" not in r:
            raise ValueError(f"기록 파일 {i}행: type이 없습니다.")
        records.append(r)
    if not records or records[0].get("type") != "postest_raw":
        raise ValueError("기록 파일: 첫 행이 postest_raw 머리말이 아닙니다.")
    if records[0].get("version") != RAW_VERSION:
        raise ValueError(f"기록 파일: 지원하지 않는 형식 버전 {records[0].get('version')!r}.")
    for i, r in enumerate(records[1:], 2):
        t = r["type"]
        if t == "range":
            if isinstance(r.get("point"), bool) or not isinstance(r.get("point"), int) \
                    or not isinstance(r.get("anchor"), str) \
                    or not isinstance(r.get("ts"), (int, float)) \
                    or not (r.get("ifft") is None or isinstance(r.get("ifft"), (int, float))):
                raise ValueError(f"기록 파일 {i}행: range 항목의 값이 올바르지 않습니다.")
        elif t not in ("point", "discard"):
            raise ValueError(f"기록 파일 {i}행: 알 수 없는 type {t!r}.")
    return records


def raw_header(site, tag=None, simulated=False, now=None):
    h = {"type": "postest_raw", "version": RAW_VERSION, "product": PRODUCT,
         "module_version": MODULE_VERSION, "tag": tag or site["tag"],
         "site_sha256": sha256_hex(site_bytes(site)),
         "created": _iso(now if now is not None else time.time())}
    if simulated:
        h["simulated"] = True
    return h


def _iso(ts):
    return datetime.datetime.fromtimestamp(ts, datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


# ── sets, fixes, statistics ─────────────────────────────────────────────────
EXCLUDED_TIMEOUT = "앵커 응답 누락"
EXCLUDED_FAILED = "거리 추정 실패"
EXCLUDED_SHORT = "최소 거리 미만"
EXCLUDED_LONG = "공간 최대 거리 초과"


def bundle(site, records, point):
    """The attempts of one spot, in order, from its raw ranges.

    A set is open from its first range until every anchor has given one new
    range (a repeat from the same anchor replaces the earlier one). It is
    excluded if it stays open longer than set_timeout_s or if any of its
    ranges cannot be a place. Collection stops counting at trials_per_point
    valid sets; anything recorded after that is left out and reported.
    Returns (attempts, extra_ranges).
    """
    anchors = sorted(site["anchors"])
    ex = site["exclusion"]
    limit = max_slant(site) + ex["range_slack_m"]
    want = site["trials_per_point"]
    attempts, cur, start, valid, extra = [], {}, None, 0, 0

    def close(reason, ts):
        attempts.append({"attempt": len(attempts) + 1, "valid": reason is None, "reason": reason,
                         "ts": ts, "ranges": {a: cur[a]["ifft"] for a in anchors if a in cur}})

    for r in records:
        if r.get("type") != "range" or r.get("point") != point or r.get("anchor") not in site["anchors"]:
            continue
        if valid >= want:
            extra += 1
            continue
        if cur and r["ts"] - start > ex["set_timeout_s"]:
            close(EXCLUDED_TIMEOUT, start)
            cur, start = {}, None
        if not cur:
            start = r["ts"]
        cur[r["anchor"]] = r
        if len(cur) < len(anchors):
            continue
        reason = None
        for a in anchors:
            d = cur[a]["ifft"]
            if d is None or d != d or d <= 0:
                reason = EXCLUDED_FAILED
            elif d < ex["min_range_m"]:
                reason = reason or EXCLUDED_SHORT
            elif correct(site, a, d) > limit:
                reason = reason or EXCLUDED_LONG
        close(reason, r["ts"])
        valid += reason is None
        cur, start = {}, None
    return attempts, extra


def _solver():
    import edged   # the dashboard's own solver; imported late, edged imports this module
    return edged.solve_xy_robust


def estimate_point(site, point, attempts, solver=None):
    """One fix per valid attempt of a spot: [(attempt, x, y, dropped, raw)].
    raw is the solver's own (x, y) before any filtering, or None if it found none."""
    solver = solver or _solver()
    es = site["estimator"]
    w, h = site["room"]["w"], site["room"]["h"]
    dz = site["anchor_z"] - site["tag_z"]
    anchors = sorted(site["anchors"])
    out, seq, trial = [], None, 0
    for at in attempts:
        if not at["valid"]:
            continue
        trial += 1
        rs = [(a, site["anchors"][a][0], site["anchors"][a][1], correct(site, a, at["ranges"][a]))
              for a in anchors]
        fix = solver(rs, w, h, dz, None, max_slant(site))
        dropped = fix[3] if fix else []
        if es["filter"] == "independent":
            f = pf.ParticleFilter(w, h, dz, n=es["particles"],
                                  seed=zlib.crc32(f"{es['seed']}:{point}:{trial}".encode()))
            if fix:
                f.seed_around(fix[0], fix[1], max(fix[2], 0.3))
        else:
            if seq is None:
                seq = pf.ParticleFilter(w, h, dz, n=es["particles"],
                                        seed=zlib.crc32(f"{es['seed']}:{point}".encode()))
                if fix:
                    seq.seed_around(fix[0], fix[1], max(fix[2], 0.3))
            f = seq
            f.predict(at["ts"])
        for _, ax, ay, d in rs:
            f.update(ax, ay, d)
        est = f.estimate()
        out.append((at, est["x"], est["y"], dropped, (fix[0], fix[1]) if fix else None))
    return out


def median(v):
    s = sorted(v)
    n = len(s)
    if not n:
        return None
    return s[n // 2] if n % 2 else (s[n // 2 - 1] + s[n // 2]) / 2.0


def _stats(errs):
    if not errs:
        return {"n": 0, "cep50": None, "mean": None, "min": None, "max": None}
    return {"n": len(errs), "cep50": round(median(errs), 3), "mean": round(sum(errs) / len(errs), 3),
            "min": round(min(errs), 3), "max": round(max(errs), 3)}


def evaluate(site, records, solver=None):
    """Everything the result file says, from the site file and the raw record."""
    want = site["trials_per_point"]
    trials, points, all_errs, all_raw = [], [], [], []
    for p in site["points"]:
        attempts, extra = bundle(site, records, p["id"])
        errs, raw_errs, excluded = [], [], {}
        for at in attempts:
            if not at["valid"]:
                excluded[at["reason"]] = excluded.get(at["reason"], 0) + 1
        for k, (at, x, y, dropped, raw) in enumerate(estimate_point(site, p["id"], attempts, solver), 1):
            err = math.hypot(x - p["x"], y - p["y"])
            errs.append(err)
            raw_err = math.hypot(raw[0] - p["x"], raw[1] - p["y"]) if raw else None
            if raw:
                raw_errs.append(raw_err)
            trials.append({"point": p["id"], "trial": k, "attempt": at["attempt"], "ts": at["ts"],
                           "ranges": at["ranges"], "x": round(x, 3), "y": round(y, 3),
                           "err": round(err, 3), "dropped": dropped,
                           "raw_x": round(raw[0], 3) if raw else None,
                           "raw_y": round(raw[1], 3) if raw else None,
                           "raw_err": round(raw_err, 3) if raw else None})
        st = _stats(errs)
        # The same fixes without the particle filter: the solver's answer as it is.
        st["raw"] = _stats(raw_errs)
        all_raw += raw_errs
        st.update(id=p["id"], x=p["x"], y=p["y"], attempts=len(attempts), valid=len(errs),
                  excluded=excluded, extra_ranges=extra, complete=len(errs) >= want)
        points.append(st)
        all_errs += errs
    overall = _stats(all_errs)
    overall["raw"] = _stats(all_raw)
    need = want * len(site["points"])
    complete = all(p["complete"] for p in points)
    if not complete:
        verdict = "판정 불가"
    else:
        verdict = "합격" if overall["cep50"] <= site["pass_cep50_m"] else "불합격"
    overall.update(required=need, complete=complete, verdict=verdict,
                   criterion=f"전체 {need}회 위치 오차(필터 적용)의 CEP50 ≤ {site['pass_cep50_m']:g} m")
    hdr = records[0] if records and records[0].get("type") == "postest_raw" else {}
    return {"points": points, "trials": trials, "overall": overall,
            "discards": [r for r in records if r.get("type") == "discard"],
            "simulated": bool(hdr.get("simulated")), "raw_site_sha256": hdr.get("site_sha256")}


# ── result file ─────────────────────────────────────────────────────────────
def _cell(v):
    s = "" if v is None else str(v)
    return '"' + s.replace('"', '""') + '"' if any(c in s for c in ',"\r\n') else s


def _row(*cells):
    return ",".join(_cell(c) for c in cells) + "\r\n"


def _f(v, nd=3):
    return "" if v is None else f"{v:.{nd}f}"


def csv_body(site, records, result):
    """The part of positioning_result.csv that depends only on the site file
    and the raw record (so method A's result and its replay hash the same)."""
    anchors = sorted(site["anchors"])
    es = site["estimator"]
    b = _row("제품", PRODUCT)
    b += _row("시험 모듈 버전", MODULE_VERSION)
    b += _row("시험 항목", ITEM)
    b += _row("site_config SHA-256", sha256_hex(site_bytes(site)))
    b += _row("거리 측정 기록 SHA-256", sha256_hex(raw_bytes(records)))
    b += _row("거리 측정 기록 종류", "모의 데이터(시험용 아님)" if result["simulated"] else "실측 수집")
    b += _row("수집 시 site_config SHA-256", result["raw_site_sha256"] or "")
    b += _row("단말", site["tag"])
    b += _row("공간 크기(m)", f"{site['room']['w']:g} × {site['room']['h']:g}")
    b += _row("앵커 높이 / 단말 높이(m)", f"{site['anchor_z']:g} / {site['tag_z']:g}")
    for a in anchors:
        b += _row(f"앵커 {a} 좌표(m)", f"({site['anchors'][a][0]:g}, {site['anchors'][a][1]:g})")
    b += _row("위치당 측정 횟수", site["trials_per_point"])
    b += _row("필터 미적용 위치", "조마다 그 조의 거리를 가중 최소제곱으로 푼 좌표")
    b += _row("필터 적용 위치", "시료 위치마다 파티클 필터 하나를 첫 조에서 시작해 조 순서대로 이어서 적용"
              "(회차 k는 그 위치의 1~k번째 조까지 반영)" if es["filter"] == "sequential"
              else "조마다 파티클 필터를 새로 시작, 그 조의 거리만 사용")
    b += _row("파티클 수 / 난수 시드", f"{es['particles']} / {es['seed']}")
    b += _row("거리 보정값", json.dumps(site["calibration"], ensure_ascii=False, sort_keys=True))
    ex = site["exclusion"]
    b += _row("측정 제외 기준", f"조 완성 {ex['set_timeout_s']:g}초 초과, 거리 추정 실패, "
              f"{ex['min_range_m']:g} m 미만, 공간 최대 거리 + {ex['range_slack_m']:g} m 초과")
    b += "\r\n"
    b += _row("번호", "시료 위치", "회차", "시도 번호", "수집 시각(UTC)",
              *[f"거리 {a}(m)" for a in anchors],
              "참값 x(m)", "참값 y(m)", "필터 적용 x(m)", "필터 적용 y(m)", "필터 적용 오차(m)",
              "필터 미적용 x(m)", "필터 미적용 y(m)", "필터 미적용 오차(m)", "풀이에서 제외된 앵커")
    truth = {p["id"]: p for p in site["points"]}
    for i, t in enumerate(result["trials"], 1):
        p = truth[t["point"]]
        b += _row(i, t["point"], t["trial"], t["attempt"], _iso(t["ts"]),
                  *[_f(t["ranges"].get(a), 2) for a in anchors],
                  _f(p["x"]), _f(p["y"]), _f(t["x"]), _f(t["y"]), _f(t["err"]),
                  _f(t["raw_x"]), _f(t["raw_y"]), _f(t["raw_err"]), " ".join(t["dropped"]))
    b += "\r\n"
    b += _row("시료 위치", "참값 x(m)", "참값 y(m)", "시도 횟수", "유효 횟수", "제외 횟수", "제외 사유",
              "필터 적용 CEP50(m)", "필터 적용 평균(m)", "필터 적용 최솟값(m)", "필터 적용 최댓값(m)",
              "필터 미적용 횟수", "필터 미적용 CEP50(m)", "필터 미적용 평균(m)",
              "필터 미적용 최솟값(m)", "필터 미적용 최댓값(m)")
    for p in result["points"]:
        why = "; ".join(f"{k} {v}" for k, v in sorted(p["excluded"].items()))
        r = p["raw"]
        b += _row(p["id"], _f(p["x"]), _f(p["y"]), p["attempts"], p["valid"], p["attempts"] - p["valid"],
                  why, _f(p["cep50"]), _f(p["mean"]), _f(p["min"]), _f(p["max"]),
                  r["n"], _f(r["cep50"]), _f(r["mean"]), _f(r["min"]), _f(r["max"]))
    b += "\r\n"
    o = result["overall"]
    b += _row("폐기한 수집", len(result["discards"]))
    for d in result["discards"]:
        b += _row("폐기", f"시료 위치 {d.get('point')}", f"거리 {d.get('ranges')}건", _iso(d.get("ts", 0)))
    b += _row("수행 횟수", o["n"])
    b += _row("필요 횟수", o["required"])
    b += _row("필터 적용 전체 CEP50(m)", _f(o["cep50"]))
    b += _row("필터 적용 전체 평균(m)", _f(o["mean"]))
    b += _row("필터 적용 전체 최댓값(m)", _f(o["max"]))
    b += _row("필터 미적용 횟수", o["raw"]["n"])
    b += _row("필터 미적용 전체 CEP50(m)", _f(o["raw"]["cep50"]))
    b += _row("필터 미적용 전체 평균(m)", _f(o["raw"]["mean"]))
    b += _row("필터 미적용 전체 최댓값(m)", _f(o["raw"]["max"]))
    b += _row("판정 기준", o["criterion"])
    b += _row("판정", o["verdict"])
    return b


def csv_file(body, method, run_at):
    tail = _row("결과 본문 SHA-256(이 줄 아래 제외)", sha256_hex(body.encode()))
    tail += _row("시험 방식", {"A": "A 현장 수집 시험", "B": "B 사전 수집 데이터 재생 시험"}.get(method, method))
    tail += _row("실행 시각", run_at)
    return ("﻿" + body + tail).encode()


# ── simulation (development and self-check only) ────────────────────────────
def simulate(site, seed=1, now=1797300000.0, fail_every=37):
    """A raw record as the collector would write it, from pf's measured error
    model. Marked simulated; the result file says so in its body."""
    rng = random.Random(seed)
    dz = site["anchor_z"] - site["tag_z"]
    recs = [raw_header(site, simulated=True, now=now)]
    t, n = now, 0
    for p in site["points"]:
        recs.append({"type": "point", "event": "start", "point": p["id"], "ts": round(t, 3)})
        # until the spot has its valid sets, as the collector would
        while sum(1 for at in bundle(site, recs, p["id"])[0] if at["valid"]) < site["trials_per_point"]:
            for a in sorted(site["anchors"]):
                ax, ay = site["anchors"][a]
                true = math.sqrt((p["x"] - ax) ** 2 + (p["y"] - ay) ** 2 + dz * dz)
                n += 1
                t += 0.5
                d = None if fail_every and n % fail_every == 0 else round(true + pf.sample_residual(true, rng), 2)
                recs.append({"type": "range", "point": p["id"], "ts": round(t, 3), "anchor": a,
                             "ifft": d, "ps": None, "rtt": None, "ifft_min": None})
        recs.append({"type": "point", "event": "stop", "point": p["id"], "ts": round(t, 3)})
        t += 60
    return recs


# ── session: what the test screen drives ────────────────────────────────────
class PosTest:
    """Site file, raw record, collection and result of one test session.

    `space_getter` (inside edged): the room as the dashboard holds it, taken
    into the site file when it is saved. `live`: ranges can arrive through
    `feed` (method A); without it only upload and replay work (method B).
    """
    DEDUP_S = 60   # the mesh uplink repeats one visit's value; edged's rule

    def __init__(self, state_dir=None, space_getter=None, live=False, solver=None):
        self._lock = threading.RLock()
        self.dir = state_dir
        self.space_getter = space_getter
        self.live = live
        self.solver = solver
        self.site = validate_site({})
        self.records = []
        self.source = None          # "collected" | "uploaded"
        self.collect = None         # {"point", "target", "started"}
        self.result = None          # (method, run_at, body, result)
        self._last = {}             # anchor -> (ts, ifft) for the repeat rule
        self._load()

    # persistence: the session survives a daemon restart mid-test
    def _path(self, name):
        return os.path.join(self.dir, name) if self.dir else None

    def _load(self):
        try:
            with open(self._path("postest_site.json"), "rb") as fh:
                self.site = validate_site(json.loads(fh.read().decode()))
        except (TypeError, OSError, ValueError):
            if self.space_getter:
                try:
                    self.site = validate_site(site_from_space(self.space_getter()))
                except (ValueError, KeyError):
                    pass
        try:
            with open(self._path("postest_raw.jsonl"), "rb") as fh:
                self.records = parse_raw(fh.read())
            with open(self._path("postest_raw.source")) as fh:
                self.source = fh.read().strip() or "collected"
        except (TypeError, OSError, ValueError):
            pass

    def _save(self, name, data):
        path = self._path(name)
        if not path:
            return
        try:
            os.makedirs(self.dir, exist_ok=True)
            with open(path + ".tmp", "wb") as fh:
                fh.write(data)
            os.replace(path + ".tmp", path)
        except OSError as e:
            print(f"postest: {name} not saved: {e}", file=sys.stderr, flush=True)

    def _save_raw(self):
        self._save("postest_raw.jsonl", raw_bytes(self.records))
        self._save("postest_raw.source", (self.source or "").encode())

    def _append(self, rec):
        self.records.append(rec)
        path = self._path("postest_raw.jsonl")
        if path:
            try:
                with open(path, "ab") as fh:
                    fh.write(raw_bytes([rec]))
            except OSError:
                self._save_raw()

    # operations
    def set_site(self, obj, from_space=True):
        with self._lock:
            if self.collect:
                raise ValueError("수집 중에는 시험 조건을 바꿀 수 없습니다.")
            merged = json.loads(json.dumps(self.site))
            merged.update(obj or {})
            if from_space and self.space_getter:
                merged = site_from_space(self.space_getter(), merged)
            self.site = validate_site(merged)
            self.result = None
            self._save("postest_site.json", site_bytes(self.site))
            return self.status()

    def load_site(self, data):
        """A whole site file as saved earlier (method B on another machine)."""
        with self._lock:
            if self.collect:
                raise ValueError("수집 중에는 시험 조건을 바꿀 수 없습니다.")
            try:
                obj = json.loads(data.decode("utf-8-sig"))
            except (UnicodeDecodeError, ValueError):
                raise ValueError("site_config: JSON이 아닙니다.")
            self.site = validate_site(obj)
            self.result = None
            self._save("postest_site.json", site_bytes(self.site))
            return self.status()

    def start(self, point, now=None):
        now = time.time() if now is None else now
        with self._lock:
            if not self.live:
                raise ValueError("이 실행 형태에서는 현장 수집(방식 A)을 할 수 없습니다. 기록 파일을 올려 주세요.")
            if self.collect:
                raise ValueError(f"시료 위치 {self.collect['point']} 수집이 진행 중입니다.")
            if point not in [p["id"] for p in self.site["points"]]:
                raise ValueError(f"시료 위치 {point!r} 가 없습니다.")
            if self.source == "uploaded":
                raise ValueError("올린 기록 파일이 있습니다. 새로 수집하려면 먼저 기록을 지워 주세요.")
            if any(r.get("type") == "range" and r.get("point") == point for r in self.records):
                raise ValueError(f"시료 위치 {point} 의 기록이 이미 있습니다. 다시 수집하려면 먼저 그 위치의 기록을 폐기해 주세요.")
            if not self.records:
                self.records = [raw_header(self.site, now=now)]
                self.source = "collected"
                self._save_raw()
            self._last = {}
            self._append({"type": "point", "event": "start", "point": point, "ts": round(now, 3)})
            self.collect = {"point": point, "target": self.site["trials_per_point"], "started": now}
            self.result = None
            return self.status()

    def stop(self, now=None, why="stop"):
        now = time.time() if now is None else now
        with self._lock:
            if self.collect:
                self._append({"type": "point", "event": why, "point": self.collect["point"], "ts": round(now, 3)})
                self.collect = None
            return self.status()

    def feed(self, by, peer, ifft, ps=None, rtt=None, ifft_min=None, now=None):
        """One measured pair from edged.note_pair. Recorded only while a spot
        is being collected and only for the test's tag against an anchor -
        but then always, failed estimates included."""
        c = self.collect
        if c is None:
            return
        now = time.time() if now is None else now
        with self._lock:
            c = self.collect
            if c is None:
                return
            tag, anchors = self.site["tag"], self.site["anchors"]
            if by == tag and peer in anchors:
                aid = peer
            elif peer == tag and by in anchors:
                aid = by
            else:
                return
            last = self._last.get(aid)
            if last and last[1] == ifft and now - last[0] < self.DEDUP_S:
                return
            self._last[aid] = (now, ifft)
            self._append({"type": "range", "point": c["point"], "ts": round(now, 3), "anchor": aid,
                          "ifft": ifft, "ps": ps, "rtt": rtt, "ifft_min": ifft_min})
            attempts, _ = bundle(self.site, self.records, c["point"])
            if sum(1 for a in attempts if a["valid"]) >= c["target"]:
                self.stop(now, why="complete")

    def discard(self, point=None, now=None):
        """Throw away one spot's record (or all of it). A discarded spot
        leaves a line behind: how much was thrown away, and when."""
        now = time.time() if now is None else now
        with self._lock:
            if self.collect:
                raise ValueError("수집 중에는 기록을 폐기할 수 없습니다.")
            if point is None:
                self.records, self.source, self.result = [], None, None
                self._save_raw()
                return self.status()
            if self.source == "uploaded":
                raise ValueError("올린 기록 파일은 일부만 폐기할 수 없습니다.")
            n = sum(1 for r in self.records if r.get("type") == "range" and r.get("point") == point)
            if not n:
                raise ValueError(f"시료 위치 {point} 의 기록이 없습니다.")
            self.records = [r for r in self.records
                            if not (r.get("type") in ("range", "point") and r.get("point") == point)]
            self.records.append({"type": "discard", "point": point, "ranges": n, "ts": round(now, 3)})
            self.result = None
            self._save_raw()
            return self.status()

    def upload(self, data):
        with self._lock:
            if self.collect:
                raise ValueError("수집 중에는 기록 파일을 올릴 수 없습니다.")
            records = parse_raw(data)
            self.records, self.source, self.result = records, "uploaded", None
            # Keep the uploaded bytes' meaning, not their spelling: the hash
            # shown is of the canonical form, the same one a download gives.
            self._save_raw()
            return self.status()

    def run(self, method=None, now=None):
        with self._lock:
            if self.collect:
                raise ValueError("수집이 끝난 뒤 실행해 주세요.")
            if len(self.records) < 2:
                raise ValueError("거리 측정 기록이 없습니다.")
            method = method or ("B" if self.source == "uploaded" else "A")
            result = evaluate(self.site, self.records, self.solver)
            body = csv_body(self.site, self.records, result)
            run_at = _iso(time.time() if now is None else now)
            self.result = (method, run_at, body, result)
            return self.result_json()

    def result_json(self):
        with self._lock:
            if not self.result:
                return None
            method, run_at, body, result = self.result
            return {"method": method, "run_at": run_at, "body_sha256": sha256_hex(body.encode()),
                    "points": result["points"], "overall": result["overall"],
                    "trials": [{k: t[k] for k in ("point", "trial", "x", "y", "err", "raw_x", "raw_y", "raw_err")}
                               for t in result["trials"]],
                    "simulated": result["simulated"], "discards": len(result["discards"])}

    def result_csv(self):
        with self._lock:
            if not self.result:
                raise ValueError("먼저 결과를 계산해 주세요.")
            method, run_at, body, _ = self.result
            return csv_file(body, method, run_at)

    def status(self):
        with self._lock:
            hdr = self.records[0] if self.records else {}
            counts = []
            for p in self.site["points"]:
                attempts, extra = bundle(self.site, self.records, p["id"]) if self.records else ([], 0)
                counts.append({"id": p["id"], "attempts": len(attempts),
                               "valid": sum(1 for a in attempts if a["valid"]),
                               "ranges": sum(1 for r in self.records
                                             if r.get("type") == "range" and r.get("point") == p["id"])})
            site_sha = sha256_hex(site_bytes(self.site))
            return {"product": PRODUCT, "module_version": MODULE_VERSION, "live": self.live,
                    "site": self.site, "site_sha256": site_sha,
                    "raw": {"present": len(self.records) > 1, "source": self.source,
                            "sha256": sha256_hex(raw_bytes(self.records)) if self.records else None,
                            "site_sha256": hdr.get("site_sha256"),
                            "site_matches": (hdr.get("site_sha256") == site_sha) if self.records else None,
                            "simulated": bool(hdr.get("simulated")), "created": hdr.get("created"),
                            "tag": hdr.get("tag"), "points": counts,
                            "discards": sum(1 for r in self.records if r.get("type") == "discard")},
                    "collect": dict(self.collect) if self.collect else None,
                    "result": self.result_json()}

    # HTTP: (status, content type, body, extra headers); None = not ours
    def handle(self, method, path, body=b""):
        route = path.split("?")[0].rstrip("/") or "/postest"
        if not route.startswith("/postest"):
            return None

        def js(code, obj):
            return code, "application/json", json.dumps(obj, ensure_ascii=False).encode(), {}

        def req():
            if not body:
                return {}
            obj = json.loads(body.decode("utf-8"))
            if not isinstance(obj, dict):
                raise ValueError("요청이 JSON 객체가 아닙니다.")
            return obj

        def attach(name, ctype, data):
            return 200, ctype, data, {"Content-Disposition": f'attachment; filename="{name}"',
                                      "Cache-Control": "no-store"}
        try:
            if method == "GET":
                if route == "/postest":
                    return 200, "text/html; charset=utf-8", PAGE_HTML.encode(), {"Cache-Control": "no-store"}
                if route == "/postest/status":
                    return js(200, self.status())
                if route == "/postest/site_config.json":
                    return attach("site_config.json", "application/json", site_bytes(self.site))
                if route == "/postest/raw.jsonl":
                    if len(self.records) < 2:
                        raise ValueError("거리 측정 기록이 없습니다.")
                    return attach("positioning_raw.jsonl", "application/x-ndjson", raw_bytes(self.records))
                if route == "/postest/result.csv":
                    return attach("positioning_result.csv", "text/csv; charset=utf-8", self.result_csv())
                return js(404, {"error": "not found"})
            if method == "POST":
                if route == "/postest/site":
                    return js(200, self.set_site(req()))
                if route == "/postest/site_file":
                    return js(200, self.load_site(body))
                if route == "/postest/start":
                    return js(200, self.start(req().get("point")))
                if route == "/postest/stop":
                    return js(200, self.stop())
                if route == "/postest/discard":
                    return js(200, self.discard(req().get("point")))
                if route == "/postest/upload":
                    return js(200, self.upload(body))
                if route == "/postest/run":
                    self.run(req().get("method"))
                    return js(200, self.status())
                return js(404, {"error": "not found"})
            return js(405, {"error": "method not allowed"})
        except ValueError as e:
            return js(400, {"error": str(e)})


PAGE_HTML = r"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>V-MESH Positioning v1.0 · 측위 시험</title>
<style>
:root{--bg:#f4f6f8;--card:#fff;--line:#d5dce3;--ink:#1c2733;--sub:#5b6b7a;--accent:#1f5fa8;--ok:#1b7f4b;--bad:#b3261e;--warn:#9a6700}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.5 -apple-system,"Segoe UI","Noto Sans KR",sans-serif}
header{background:#12283d;color:#fff;padding:14px 22px}header h1{margin:0;font-size:18px}header p{margin:3px 0 0;color:#b9c9d8;font-size:12.5px}
main{max-width:1180px;margin:0 auto;padding:18px 22px 60px;display:grid;gap:16px}
section{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:16px 18px}
h2{margin:0 0 4px;font-size:15.5px}h2 small{font-weight:400;color:var(--sub);margin-left:8px;font-size:12.5px}
h3{margin:14px 0 6px;font-size:13.5px}
p.note{margin:2px 0 10px;color:var(--sub);font-size:12.5px}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
th,td{border:1px solid var(--line);padding:6px 9px;text-align:left;font-size:13px}th{background:#eef2f6;font-weight:600}
td.num,th.num{text-align:right}
input[type=number],input[type=text]{width:92px;padding:5px 7px;border:1px solid #b6c1cc;border-radius:5px;font:inherit}
button{font:inherit;padding:7px 13px;border:1px solid #9fb0c0;border-radius:6px;background:#fff;cursor:pointer}
button.primary{background:var(--accent);border-color:var(--accent);color:#fff}button:disabled{opacity:.45;cursor:default}
button.danger{color:var(--bad);border-color:#e0b4b0}
.row{display:flex;flex-wrap:wrap;gap:10px;align-items:center;margin:8px 0}
.grid2{display:grid;grid-template-columns:minmax(0,1.15fr) minmax(0,1fr);gap:18px}@media(max-width:900px){.grid2{grid-template-columns:1fr}}
code,.hash{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:12px;word-break:break-all}
.kv{display:grid;grid-template-columns:150px 1fr;gap:3px 10px;font-size:13px}.kv span:nth-child(odd){color:var(--sub)}
.msg{padding:8px 11px;border-radius:6px;margin:8px 0;font-size:13px}.msg.err{background:#fdecea;color:var(--bad)}.msg.warn{background:#fff6df;color:var(--warn)}.msg.info{background:#eaf2fb;color:#1c4f8a}
.verdict{font-size:26px;font-weight:700;padding:10px 20px;border-radius:8px;display:inline-block}
.verdict.pass{background:#e3f4ea;color:var(--ok)}.verdict.fail{background:#fdecea;color:var(--bad)}.verdict.none{background:#eef2f6;color:var(--sub)}
.kpi{display:flex;gap:10px;flex-wrap:wrap;align-items:stretch;margin:10px 0}.kpi div.box{border:1px solid var(--line);border-radius:8px;padding:8px 14px}
.kpi small{display:block;color:var(--sub);font-size:12px}.kpi b{font-size:19px}
.bar{height:8px;background:#e4e9ee;border-radius:4px;overflow:hidden;min-width:120px}.bar i{display:block;height:100%;background:var(--accent)}
svg{width:100%;height:auto;border:1px solid var(--line);border-radius:6px;background:#fbfcfd}
.tabs{display:flex;gap:6px;margin:6px 0 10px}.tabs button.on{background:#12283d;color:#fff;border-color:#12283d}
[hidden]{display:none!important}
</style></head><body>
<header><h1>V-MESH Positioning v1.0 · 실내 측위 오차 시험</h1>
<p id="hdr">시험 모듈 불러오는 중…</p></header>
<main>
<div id="err" class="msg err" hidden></div>

<section><h2>① 시험 조건<small>site_config.json</small></h2>
<p class="note">시료 위치의 참값 좌표(m)를 넣고 저장합니다. 공간 크기, 앵커 좌표, 높이, 거리 보정값은 <span id="spaceSrc"></span></p>
<div class="grid2"><div>
<table id="ptTable"><thead><tr><th>시료 위치</th><th>x (m)</th><th>y (m)</th></tr></thead><tbody></tbody></table>
<div class="row"><label>단말 ID <input id="tag" type="text" style="width:70px"></label>
<label>위치당 횟수 <input id="trials" type="number" min="1" max="1000" step="1"></label>
<button id="saveSite" class="primary">조건 저장</button>
<a id="dlSite" href="/postest/site_config.json"><button type="button">site_config.json 내려받기</button></a>
<label><button type="button" id="pickSite">site_config.json 불러오기</button><input id="siteFile" type="file" accept=".json,application/json" hidden></label></div>
<div class="kv"><span>site_config SHA-256</span><span class="hash" id="siteSha"></span>
<span>공간 / 높이</span><span id="roomInfo"></span><span>앵커</span><span id="anchorInfo"></span>
<span>거리 보정값</span><span id="calInfo"></span><span>측정 제외 기준</span><span id="exInfo"></span>
<span>위치 추정</span><span id="estInfo"></span><span>판정 기준</span><span id="critInfo"></span></div>
</div><div><svg id="map" viewBox="0 0 400 260"></svg>
<p class="note">■ 앵커 · ○ 시료 위치(참값) · 작은 점: 추정 좌표(결과 계산 후)</p></div></div></section>

<section><h2>② 거리 측정 기록<small>수집하거나, 미리 수집한 파일을 올립니다</small></h2>
<div class="tabs"><button id="tabA">방식 A · 현장 수집</button><button id="tabB">방식 B · 사전 수집 파일 재생</button></div>
<div id="paneA"><p class="note">단말을 시료 위치에 두고 그 위치의 "수집 시작"을 한 번 누릅니다. 유효 횟수가 채워지면 자동으로 끝납니다. 수집하는 동안 들어온 거리는 실패한 것까지 모두 기록됩니다.</p>
<div id="liveOff" class="msg info" hidden>이 화면은 엣지 라우터에 연결되어 있지 않아 현장 수집을 할 수 없습니다. 방식 B로 기록 파일을 올려 주세요.</div></div>
<div id="paneB" hidden><p class="note">엣지 라우터에서 내려받은 기록 파일(positioning_raw.jsonl)과, 다른 PC라면 그때의 site_config.json을 올립니다. 올린 뒤 SHA-256이 제출값과 같은지 확인합니다.</p>
<div class="row"><button id="pickRaw" class="primary" type="button">기록 파일 올리기</button><input id="rawFile" type="file" accept=".jsonl,.json,.txt" hidden></div></div>
<table id="rawTable"><thead><tr><th>시료 위치</th><th class="num">받은 거리</th><th class="num">시도</th><th class="num">유효</th><th>진행</th><th></th></tr></thead><tbody></tbody></table>
<div class="kv" style="margin-top:10px"><span>기록 SHA-256</span><span class="hash" id="rawSha">-</span>
<span>기록 출처</span><span id="rawSrc">-</span><span>수집 시 site_config</span><span id="rawSite">-</span></div>
<div id="rawWarn" class="msg warn" hidden></div>
<div class="row"><a href="/postest/raw.jsonl"><button type="button" id="dlRaw">기록 파일 내려받기</button></a>
<button id="discardAll" class="danger" type="button">기록 전체 지우기</button></div></section>

<section><h2>③ 결과<small id="critHead"></small></h2>
<div class="row"><button id="run" class="primary">결과 계산</button>
<a href="/postest/result.csv"><button type="button" id="dlCsv" disabled>결과 저장 (positioning_result.csv)</button></a></div>
<div id="resBox" hidden>
<div class="kpi"><div id="verdict" class="verdict none">-</div>
<div class="box"><small>수행 횟수</small><b id="kN">-</b></div><div class="box"><small>필터 적용 CEP50 (판정)</small><b id="kCep">-</b></div>
<div class="box"><small>평균</small><b id="kMean">-</b></div><div class="box"><small>최댓값</small><b id="kMax">-</b></div>
<div class="box"><small>필터 미적용 CEP50</small><b id="kRawCep">-</b></div>
<div class="box"><small>평균</small><b id="kRawMean">-</b></div><div class="box"><small>최댓값</small><b id="kRawMax">-</b></div></div>
<div class="kv"><span>결과 본문 SHA-256</span><span class="hash" id="bodySha"></span><span>시험 방식 / 실행 시각</span><span id="runInfo"></span></div>
<h3>시료 위치별</h3>
<table id="resTable"><thead><tr><th rowspan="2">시료 위치</th><th rowspan="2" class="num">시도</th><th rowspan="2" class="num">유효</th><th rowspan="2" class="num">제외</th><th rowspan="2">제외 사유</th>
<th colspan="4">필터 적용 (m)</th><th colspan="4">필터 미적용 (m)</th></tr>
<tr><th class="num">CEP50</th><th class="num">평균</th><th class="num">최소</th><th class="num">최대</th>
<th class="num">CEP50</th><th class="num">평균</th><th class="num">최소</th><th class="num">최대</th></tr></thead><tbody></tbody></table>
<p class="note">필터 미적용: 그 조의 거리만 가중 최소제곱으로 푼 좌표 그대로. 판정은 필터 적용 결과로 합니다. 지도: 진한 점 = 필터 적용, × = 필터 미적용.</p>
</div></section>
</main>
<script>
const $ = id => document.getElementById(id);
let S = null, tab = null, busy = false;
const esc = s => String(s).replace(/[&<>"]/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
const f = (v, n = 3) => v == null ? '-' : Number(v).toFixed(n);
function fail(e) { $('err').textContent = e; $('err').hidden = !e; }
async function api(path, opt) {
  const r = await fetch(path, opt), j = await r.json();
  if (!r.ok) throw new Error(j.error || r.statusText);
  return j;
}
async function call(path, body, raw) {
  if (busy) return; busy = true; fail('');
  const running = path === '/postest/run';
  if (running) { $('run').textContent = '계산 중…'; $('run').disabled = true; }
  try { S = await api(path, { method: 'POST', body: raw ? body : JSON.stringify(body || {}) }); render(true); }
  catch (e) { fail(e.message); }
  finally { busy = false; if (running) { $('run').textContent = '결과 계산'; $('run').disabled = !!(S && S.collect); } }
}
function render(full) {
  const s = S.site, raw = S.raw, c = S.collect;
  $('hdr').textContent = `${S.product} · 측위 시험 모듈 v${S.module_version} · ` + (S.live ? '엣지 라우터 연결(방식 A·B)' : '단독 실행(방식 B)');
  if (tab === null) tab = S.live && raw.source !== 'uploaded' ? 'A' : 'B';
  $('tabA').classList.toggle('on', tab === 'A'); $('tabB').classList.toggle('on', tab === 'B');
  $('paneA').hidden = tab !== 'A'; $('paneB').hidden = tab !== 'B'; $('liveOff').hidden = S.live;
  $('spaceSrc').textContent = S.live ? '저장할 때 대시보드의 공간 설정에서 가져옵니다.' : '불러온 site_config.json의 값을 씁니다.';
  if (full) {
    $('ptTable').tBodies[0].innerHTML = s.points.map(p => `<tr><td>${p.id}</td><td><input type="number" step="0.01" data-p="${p.id}" data-k="x" value="${p.x}"></td><td><input type="number" step="0.01" data-p="${p.id}" data-k="y" value="${p.y}"></td></tr>`).join('');
    $('tag').value = s.tag; $('trials').value = s.trials_per_point;
  }
  $('siteSha').textContent = S.site_sha256;
  $('roomInfo').textContent = `${s.room.w} × ${s.room.h} m · 앵커 ${s.anchor_z} m / 단말 ${s.tag_z} m`;
  $('anchorInfo').textContent = Object.keys(s.anchors).sort().map(a => `${a} (${s.anchors[a][0]}, ${s.anchors[a][1]})`).join(' · ');
  const cal = s.calibration, hasCal = Object.values(cal).some(v => Object.keys(v).length);
  $('calInfo').textContent = hasCal ? JSON.stringify(cal) : '없음';
  $('exInfo').textContent = `조 완성 ${s.exclusion.set_timeout_s}초 초과 · 거리 추정 실패 · ${s.exclusion.min_range_m} m 미만 · 공간 최대 거리 + ${s.exclusion.range_slack_m} m 초과`;
  $('estInfo').textContent = (s.estimator.filter === 'sequential' ? '시료 위치마다 파티클 필터를 첫 조에서 시작해 이어서 적용(회차 k는 1~k번째 조까지 반영)' : '조마다 파티클 필터를 새로 시작(그 조의 거리만 사용)') + ` · 파티클 ${s.estimator.particles} · 시드 ${s.estimator.seed}`;
  const need = s.trials_per_point * s.points.length;
  $('critInfo').textContent = $('critHead').textContent = `전체 ${need}회 위치 오차(필터 적용)의 CEP50 ≤ ${s.pass_cep50_m} m`;
  const locked = !!c;
  for (const el of document.querySelectorAll('#ptTable input,#tag,#trials,#saveSite,#pickSite,#pickRaw,#discardAll,#run')) el.disabled = locked;
  $('rawTable').tBodies[0].innerHTML = raw.points.map(p => {
    const on = c && c.point === p.id, pct = Math.min(100, 100 * p.valid / s.trials_per_point);
    let btn = '';
    if (tab === 'A' && S.live && raw.source !== 'uploaded') {
      if (on) btn = `<button data-stop="1">수집 중지</button>`;
      else if (!p.ranges) btn = `<button class="primary" data-start="${p.id}" ${locked ? 'disabled' : ''}>수집 시작</button>`;
      else btn = `<button class="danger" data-discard="${p.id}" ${locked ? 'disabled' : ''}>이 위치 기록 폐기</button>`;
    }
    return `<tr><td>${p.id}${on ? ' · 수집 중' : ''}</td><td class="num">${p.ranges}</td><td class="num">${p.attempts}</td><td class="num">${p.valid} / ${s.trials_per_point}</td><td><div class="bar"><i style="width:${pct}%"></i></div></td><td>${btn}</td></tr>`;
  }).join('');
  $('rawSha').textContent = raw.present ? raw.sha256 : '-';
  $('rawSrc').textContent = !raw.present ? '기록 없음' : (raw.source === 'uploaded' ? '올린 파일' : '이 장치에서 수집') + ` · 단말 ${raw.tag} · ${raw.created}` + (raw.discards ? ` · 폐기 ${raw.discards}건` : '');
  $('rawSite').textContent = raw.present ? raw.site_sha256 : '-';
  const warn = [];
  if (raw.simulated) warn.push('모의 데이터입니다. 시험에 쓸 수 없습니다.');
  if (raw.present && raw.site_matches === false) warn.push('지금의 시험 조건이 기록을 수집할 때의 site_config와 다릅니다. 결과 파일에 두 해시가 모두 남습니다.');
  $('rawWarn').textContent = warn.join(' '); $('rawWarn').hidden = !warn.length;
  $('dlRaw').disabled = !raw.present;
  const r = S.result;
  $('resBox').hidden = !r; $('dlCsv').disabled = !r;
  if (r) {
    const o = r.overall, v = $('verdict');
    v.textContent = o.verdict; v.className = 'verdict ' + (o.verdict === '합격' ? 'pass' : o.verdict === '불합격' ? 'fail' : 'none');
    $('kN').textContent = `${o.n} / ${o.required}`; $('kCep').textContent = f(o.cep50) + ' m';
    $('kMean').textContent = f(o.mean) + ' m'; $('kMax').textContent = f(o.max) + ' m';
    $('kRawCep').textContent = f(o.raw.cep50) + ' m'; $('kRawMean').textContent = f(o.raw.mean) + ' m'; $('kRawMax').textContent = f(o.raw.max) + ' m';
    $('bodySha').textContent = r.body_sha256;
    $('runInfo').textContent = `방식 ${r.method} · ${r.run_at}`;
    $('resTable').tBodies[0].innerHTML = r.points.map(p => `<tr><td>${p.id}</td><td class="num">${p.attempts}</td><td class="num">${p.valid}</td><td class="num">${p.attempts - p.valid}</td><td>${esc(Object.entries(p.excluded).map(([k, n]) => `${k} ${n}`).join(', '))}</td><td class="num">${f(p.cep50)}</td><td class="num">${f(p.mean)}</td><td class="num">${f(p.min)}</td><td class="num">${f(p.max)}</td><td class="num">${f(p.raw.cep50)}</td><td class="num">${f(p.raw.mean)}</td><td class="num">${f(p.raw.min)}</td><td class="num">${f(p.raw.max)}</td></tr>`).join('');
  }
  drawMap();
}
function drawMap() {
  const s = S.site, W = 400, pad = 24, k = Math.min((W - 2 * pad) / s.room.w, (260 - 2 * pad) / s.room.h);
  const X = x => pad + x * k, Y = y => 260 - pad - y * k;
  let g = `<rect x="${X(0)}" y="${Y(s.room.h)}" width="${s.room.w * k}" height="${s.room.h * k}" fill="#fff" stroke="#8a99a8"/>`;
  const col = ['#1f5fa8', '#b3261e', '#1b7f4b', '#9a6700', '#6b3fa0', '#0e7c86'];
  if (S.result) for (const t of S.result.trials) if (t.raw_x != null) { const x = X(t.raw_x), y = Y(t.raw_y); g += `<path d="M${(x - 2).toFixed(1)} ${(y - 2).toFixed(1)}l4 4m0 -4l-4 4" stroke="${col[(t.point - 1) % col.length]}" stroke-width=".7" opacity=".3"/>`; }
  if (S.result) for (const t of S.result.trials) g += `<circle cx="${X(t.x).toFixed(1)}" cy="${Y(t.y).toFixed(1)}" r="1.6" fill="${col[(t.point - 1) % col.length]}" opacity=".35"/>`;
  for (const a of Object.keys(s.anchors)) { const [x, y] = s.anchors[a]; g += `<rect x="${X(x) - 5}" y="${Y(y) - 5}" width="10" height="10" fill="#12283d"/><text x="${X(x) + (x > s.room.w / 2 ? -8 : 8)}" y="${Y(y) + (y > s.room.h / 2 ? 16 : -8)}" font-size="10" text-anchor="${x > s.room.w / 2 ? 'end' : 'start'}" fill="#12283d">${esc(a)}</text>`; }
  s.points.forEach((p, i) => { g += `<circle cx="${X(p.x)}" cy="${Y(p.y)}" r="6" fill="none" stroke="${col[i % col.length]}" stroke-width="2"/><text x="${X(p.x) + 9}" y="${Y(p.y) + 4}" font-size="11" font-weight="700" fill="${col[i % col.length]}">${p.id}</text>`; });
  $('map').innerHTML = g;
}
$('tabA').onclick = () => { tab = 'A'; render(); }; $('tabB').onclick = () => { tab = 'B'; render(); };
$('saveSite').onclick = () => {
  const pts = S.site.points.map(p => ({ id: p.id, x: p.x, y: p.y }));
  for (const el of document.querySelectorAll('#ptTable input')) pts.find(p => p.id === Number(el.dataset.p))[el.dataset.k] = Number(el.value);
  call('/postest/site', { points: pts, tag: $('tag').value, trials_per_point: Number($('trials').value) });
};
$('pickSite').onclick = () => $('siteFile').click(); $('pickRaw').onclick = () => $('rawFile').click();
$('siteFile').onchange = async e => { const file = e.target.files[0]; e.target.value = ''; if (file) call('/postest/site_file', await file.arrayBuffer(), true); };
$('rawFile').onchange = async e => { const file = e.target.files[0]; e.target.value = ''; if (file) call('/postest/upload', await file.arrayBuffer(), true); };
$('rawTable').onclick = e => {
  const b = e.target.closest('button'); if (!b) return;
  if (b.dataset.start) call('/postest/start', { point: Number(b.dataset.start) });
  else if (b.dataset.stop) call('/postest/stop');
  else if (b.dataset.discard && confirm(`시료 위치 ${b.dataset.discard} 의 기록을 폐기합니다. 폐기한 사실은 기록과 결과 파일에 남습니다.`)) call('/postest/discard', { point: Number(b.dataset.discard) });
};
$('discardAll').onclick = () => { if (confirm('거리 측정 기록 전체를 지웁니다.')) call('/postest/discard', {}); };
$('run').onclick = () => call('/postest/run', { method: tab });
async function poll() {
  if (!busy) { try { const full = S === null; S = await api('/postest/status'); render(full); } catch (e) { fail('시험 모듈에 연결할 수 없습니다: ' + e.message); } }
  setTimeout(poll, S && S.collect ? 1000 : 4000);
}
poll();
</script></body></html>
"""


# ── on its own ──────────────────────────────────────────────────────────────
def serve(directory, port, host="127.0.0.1"):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    test = PosTest(directory, live=False)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _do(self, method):
            n = int(self.headers.get("Content-Length", 0) or 0)
            path = "/postest" if self.path.split("?")[0] in ("/", "/index.html") else self.path
            out = test.handle(method, path, self.rfile.read(n) if n else b"")
            code, ctype, body, extra = out or (404, "application/json", b'{"error": "not found"}', {})
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            for k, v in extra.items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            self._do("GET")

        def do_POST(self):
            self._do("POST")

    httpd = ThreadingHTTPServer((host, port), Handler)
    print(f"postest: http://{host}:{port}/postest  (data in {directory})", flush=True)
    httpd.serve_forever()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("serve", help="the test screen on this computer (method B)")
    s.add_argument("--dir", default="./postest-data")
    s.add_argument("--port", type=int, default=8088)
    s.add_argument("--host", default="127.0.0.1")
    r = sub.add_parser("run", help="compute the result file from a site file and a raw record")
    r.add_argument("--site", required=True)
    r.add_argument("--raw", required=True)
    r.add_argument("--out")
    r.add_argument("--method", default="B", choices=["A", "B"])
    m = sub.add_parser("simulate", help="write a simulated raw record (not for the test)")
    m.add_argument("--site")
    m.add_argument("--out", required=True)
    m.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    if a.cmd == "serve":
        return serve(a.dir, a.port, a.host)
    if a.cmd == "simulate":
        site = validate_site(json.load(open(a.site, encoding="utf-8")) if a.site else {})
        with open(a.out, "wb") as fh:
            fh.write(raw_bytes(simulate(site, a.seed)))
        return 0
    site = validate_site(json.load(open(a.site, encoding="utf-8")))
    records = parse_raw(open(a.raw, "rb").read())
    result = evaluate(site, records)
    body = csv_body(site, records, result)
    if a.out:
        with open(a.out, "wb") as fh:
            fh.write(csv_file(body, a.method, _iso(time.time())))
    o = result["overall"]
    print(json.dumps({"verdict": o["verdict"], "n": o["n"], "required": o["required"], "cep50": o["cep50"],
                      "mean": o["mean"], "max": o["max"], "unfiltered": o["raw"], "body_sha256": sha256_hex(body.encode()),
                      "points": [{k: p[k] for k in ("id", "attempts", "valid", "cep50")} for p in result["points"]]},
                     ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
