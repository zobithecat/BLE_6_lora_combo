"""Positioning accuracy test: sets, fixes, CEP50, and A == B."""
import json
import math
import os
import tempfile
import unittest

import edged
import postest

T0 = 1797300000.0


def small_site(**kw):
    s = json.loads(json.dumps(postest.SITE_DEFAULT))
    s["trials_per_point"] = 12
    s.update(kw)
    return postest.validate_site(s)


def rng_rec(point, ts, anchor, ifft):
    return {"type": "range", "point": point, "ts": ts, "anchor": anchor, "ifft": ifft,
            "ps": None, "rtt": None, "ifft_min": None}


def true_range(site, point, anchor):
    p = next(q for q in site["points"] if q["id"] == point)
    ax, ay = site["anchors"][anchor]
    dz = site["anchor_z"] - site["tag_z"]
    return math.sqrt((p["x"] - ax) ** 2 + (p["y"] - ay) ** 2 + dz * dz)


class SiteTests(unittest.TestCase):
    def test_default_is_the_planned_room(self):
        s = postest.validate_site({})
        self.assertEqual(len(s["points"]), 5)
        self.assertEqual(s["trials_per_point"], 100)
        self.assertEqual(s["pass_cep50_m"], 5.0)

    def test_rejects_what_cannot_be_a_site(self):
        bad = [{"points": []}, {"points": [{"id": 1, "x": 99, "y": 1}]},
               {"points": [{"id": 1, "x": 1, "y": 1}, {"id": 1, "x": 2, "y": 2}]},
               {"tag": "P14"}, {"trials_per_point": 0}, {"anchors": {"P14": [0, 0]}},
               {"estimator": {"filter": "magic"}}, {"room": {"w": "wide"}}]
        for obj in bad:
            with self.assertRaises(ValueError, msg=obj):
                postest.validate_site(obj)

    def test_hash_follows_content_not_key_order(self):
        a = postest.validate_site({"tag": "P11", "trials_per_point": 7})
        b = postest.validate_site({"trials_per_point": 7, "tag": "p11 "})
        self.assertEqual(postest.site_bytes(a), postest.site_bytes(b))
        c = postest.validate_site({"trials_per_point": 8})
        self.assertNotEqual(postest.sha256_hex(postest.site_bytes(a)), postest.sha256_hex(postest.site_bytes(c)))

    def test_correction_is_edgeds(self):
        st = edged.State("P10")
        st.space["range_model"] = {"P11": {"k": 1.1, "c": 0.4}}
        st.space["offset_cm"] = {"P11": {"P14": 25}}
        st.space["bias_cm"] = {"P15": 40}
        site = postest.validate_site(postest.site_from_space(st.space))
        for aid in ("P14", "P15"):
            self.assertAlmostEqual(postest.correct(site, aid, 6.0), st.range_correct("P11", aid, 6.0))
        st.space["range_model"], st.space["offset_cm"] = {}, {}
        site = postest.validate_site(postest.site_from_space(st.space))
        self.assertAlmostEqual(postest.correct(site, "P15", 6.0), st.range_correct("P11", "P15", 6.0))


class BundleTests(unittest.TestCase):
    def setUp(self):
        self.site = small_site()
        self.anchors = sorted(self.site["anchors"])

    def sets(self, n, point=1, t=T0, step=0.5):
        out = []
        for _ in range(n):
            for a in self.anchors:
                t += step
                out.append(rng_rec(point, t, a, round(true_range(self.site, point, a), 2)))
        return out, t

    def test_one_new_range_from_every_anchor_is_one_attempt(self):
        recs, _ = self.sets(3)
        attempts, extra = postest.bundle(self.site, recs, 1)
        self.assertEqual([a["valid"] for a in attempts], [True] * 3)
        self.assertEqual(extra, 0)
        self.assertEqual(sorted(attempts[0]["ranges"]), self.anchors)

    def test_a_repeat_replaces_and_does_not_close_the_set(self):
        recs = [rng_rec(1, T0 + 1, "P14", 3.0), rng_rec(1, T0 + 2, "P14", 3.3),
                rng_rec(1, T0 + 3, "P15", 8.0), rng_rec(1, T0 + 4, "P16", 9.0), rng_rec(1, T0 + 5, "P17", 5.0)]
        attempts, _ = postest.bundle(self.site, recs, 1)
        self.assertEqual(len(attempts), 1)
        self.assertEqual(attempts[0]["ranges"]["P14"], 3.3)

    def test_a_silent_anchor_times_the_set_out(self):
        recs = [rng_rec(1, T0 + 1, "P14", 3.0), rng_rec(1, T0 + 2, "P15", 8.0), rng_rec(1, T0 + 3, "P16", 9.0)]
        more, _ = self.sets(1, t=T0 + 100)
        attempts, _ = postest.bundle(self.site, recs + more, 1)
        self.assertEqual([(a["valid"], a["reason"]) for a in attempts],
                         [(False, postest.EXCLUDED_TIMEOUT), (True, None)])

    def test_failed_short_and_impossible_ranges_exclude_the_set(self):
        for bad, why in ((None, postest.EXCLUDED_FAILED), (-1.0, postest.EXCLUDED_FAILED),
                         (0.4, postest.EXCLUDED_SHORT), (40.0, postest.EXCLUDED_LONG)):
            recs, _ = self.sets(1)
            recs[2]["ifft"] = bad
            attempts, _ = postest.bundle(self.site, recs, 1)
            self.assertEqual((attempts[0]["valid"], attempts[0]["reason"]), (False, why))

    def test_counting_stops_at_the_wanted_number(self):
        recs, _ = self.sets(15)
        attempts, extra = postest.bundle(self.site, recs, 1)
        self.assertEqual(sum(a["valid"] for a in attempts), 12)
        self.assertEqual(extra, 3 * len(self.anchors))

    def test_other_spots_and_strangers_are_not_this_spots(self):
        recs, _ = self.sets(2, point=2)
        recs.append(rng_rec(1, T0, "P99", 3.0))
        self.assertEqual(postest.bundle(self.site, recs, 1), ([], 0))


class EvaluateTests(unittest.TestCase):
    def test_exact_ranges_give_the_spot(self):
        site = small_site()
        recs = [postest.raw_header(site, now=T0)]
        t = T0
        for p in site["points"]:
            for _ in range(site["trials_per_point"]):
                for a in sorted(site["anchors"]):
                    t += 0.5
                    recs.append(rng_rec(p["id"], t, a, true_range(site, p["id"], a)))
        res = postest.evaluate(site, recs)
        self.assertEqual(res["overall"]["n"], 60)
        self.assertLess(res["overall"]["max"], 0.6)
        self.assertEqual(res["overall"]["verdict"], "합격")

    def test_simulated_room_passes_and_reports_what_it_excluded(self):
        site = small_site()
        recs = postest.simulate(site, seed=3)
        res = postest.evaluate(site, recs)
        self.assertTrue(res["simulated"])
        self.assertEqual(res["overall"]["n"], 60)
        self.assertEqual(res["overall"]["verdict"], "합격")
        self.assertLess(res["overall"]["cep50"], 2.0)
        self.assertTrue(any(p["excluded"] for p in res["points"]))
        for p in res["points"]:
            self.assertEqual(p["valid"], 12)
            self.assertGreaterEqual(p["attempts"], p["valid"])

    def test_cep50_is_the_median_of_the_errors(self):
        self.assertEqual(postest.median([3, 1, 2]), 2)
        self.assertEqual(postest.median([4, 1, 2, 3]), 2.5)
        site = small_site()
        res = postest.evaluate(site, postest.simulate(site, seed=5))
        errs = [t["err"] for t in res["trials"]]
        self.assertAlmostEqual(res["overall"]["cep50"], postest.median(errs), delta=0.001)   # both rounded to mm
        one = [t["err"] for t in res["trials"] if t["point"] == 2]
        self.assertAlmostEqual(res["points"][1]["cep50"], postest.median(one), delta=0.001)

    def test_unfiltered_result_is_the_solvers_and_sits_beside_the_filtered(self):
        site = small_site()
        recs = postest.simulate(site, seed=3)
        res = postest.evaluate(site, recs)
        t = res["trials"][0]
        p = site["points"][0]
        rs = [(a, site["anchors"][a][0], site["anchors"][a][1], postest.correct(site, a, t["ranges"][a]))
              for a in sorted(site["anchors"])]
        fix = edged.solve_xy_robust(rs, site["room"]["w"], site["room"]["h"],
                                    site["anchor_z"] - site["tag_z"], None, postest.max_slant(site))
        self.assertEqual((t["raw_x"], t["raw_y"]), (round(fix[0], 3), round(fix[1], 3)))
        self.assertAlmostEqual(t["raw_err"], math.hypot(fix[0] - p["x"], fix[1] - p["y"]), places=3)
        raw = [x["raw_err"] for x in res["trials"] if x["raw_err"] is not None]
        self.assertEqual(res["overall"]["raw"]["n"], len(raw))
        self.assertAlmostEqual(res["overall"]["raw"]["cep50"], postest.median(raw), places=3)
        self.assertEqual(res["overall"]["verdict"], "합격")          # judged on the filtered result
        body = postest.csv_body(site, recs, res)
        for label in ("필터 적용 전체 CEP50(m)", "필터 미적용 전체 CEP50(m)", "필터 미적용 오차(m)"):
            self.assertIn(label, body)

    def test_too_few_fixes_is_no_verdict(self):
        site = small_site()
        recs = [r for r in postest.simulate(site, seed=3) if r.get("point") != 5]
        res = postest.evaluate(site, recs)
        self.assertEqual(res["overall"]["verdict"], "판정 불가")
        self.assertFalse(res["points"][4]["complete"])

    def test_same_record_same_result(self):
        site = small_site()
        recs = postest.simulate(site, seed=9)
        a = postest.csv_body(site, recs, postest.evaluate(site, recs))
        again = postest.parse_raw(postest.raw_bytes(recs))
        b = postest.csv_body(site, again, postest.evaluate(site, again))
        self.assertEqual(a, b)
        other = postest.simulate(site, seed=10)
        self.assertNotEqual(a, postest.csv_body(site, other, postest.evaluate(site, other)))

    def test_default_filter_runs_through_the_spot_and_never_looks_ahead(self):
        site = small_site()
        self.assertEqual(site["estimator"]["filter"], "sequential")
        recs = postest.simulate(site, seed=4, fail_every=0)
        res = postest.evaluate(site, recs)
        n = len(site["anchors"])
        # Cut spot 1 after its 6th set: the fixes up to there stay exactly as they were.
        keep, seen = [], 0
        for r in recs:
            if r.get("type") == "range" and r["point"] == 1:
                seen += 1
                if seen > 6 * n:
                    continue
            keep.append(r)
        cut = postest.evaluate(site, keep)
        pick = lambda res: [(t["x"], t["y"]) for t in res["trials"] if t["point"] == 1]
        m = len(pick(cut))                       # a set with an impossible range is not a fix
        self.assertTrue(4 <= m <= 6)
        self.assertEqual(pick(res)[:m], pick(cut))
        # and another spot's record does not reach it
        other = [r for r in recs if r.get("point") != 2]
        self.assertEqual(pick(res), pick(postest.evaluate(site, other)))
        # it is a different thing from the unfiltered fix, and steadier on a still tag
        o = res["overall"]
        self.assertLess(o["cep50"], o["raw"]["cep50"])

    def test_independent_filter_uses_its_own_set_only(self):
        site = small_site(estimator={"filter": "independent", "particles": 500, "seed": 1})
        recs = postest.simulate(site, seed=4, fail_every=0)
        res = postest.evaluate(site, recs)
        first = res["trials"][0]
        # Drop every set of spot 1 after the one that gave the first fix: it must not move.
        keep, seen = [], 0
        for r in recs:
            if r.get("type") == "range" and r["point"] == 1:
                seen += 1
                if seen > first["attempt"] * len(site["anchors"]):
                    continue
            keep.append(r)
        alone = postest.evaluate(site, keep)["trials"][0]
        self.assertEqual((first["x"], first["y"]), (alone["x"], alone["y"]))

    def test_independent_filter_is_selectable(self):
        site = small_site(estimator={"filter": "independent", "particles": 300, "seed": 1})
        res = postest.evaluate(site, postest.simulate(site, seed=3))
        self.assertEqual(res["overall"]["n"], 60)
        self.assertLess(res["overall"]["cep50"], 2.0)

    def test_csv_carries_hashes_counts_and_verdict(self):
        site = small_site()
        recs = postest.simulate(site, seed=3)
        body = postest.csv_body(site, recs, postest.evaluate(site, recs))
        self.assertIn(postest.sha256_hex(postest.site_bytes(site)), body)
        self.assertIn(postest.sha256_hex(postest.raw_bytes(recs)), body)
        self.assertIn("모의 데이터", body)
        self.assertIn("판정,합격", body)
        out = postest.csv_file(body, "B", "2026-12-15T00:00:00Z").decode("utf-8-sig")
        self.assertTrue(out.startswith(body))
        self.assertIn(postest.sha256_hex(body.encode()), out[len(body):])
        self.assertIn("B 사전 수집 데이터 재생 시험", out[len(body):])


class RawFileTests(unittest.TestCase):
    def test_round_trip(self):
        site = small_site()
        recs = postest.simulate(site, seed=2)
        self.assertEqual(postest.parse_raw(postest.raw_bytes(recs)), recs)

    def test_rejects_other_files(self):
        for data in (b"", b"hello\n", b'{"type": "range"}\n', b'{"type": "postest_raw", "version": 9}\n',
                     b'{"type": "postest_raw", "version": 1}\n{"type": "range", "point": "1"}\n',
                     b'{"type": "postest_raw", "version": 1}\n{"type": "surprise"}\n', b"\xff\xfe"):
            with self.assertRaises(ValueError, msg=data):
                postest.parse_raw(data)


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.t = postest.PosTest(self.dir, live=True)
        self.t.set_site({"trials_per_point": 6})
        self.site = self.t.site

    def collect(self, test, point, t, fail_at=None):
        test.start(point, now=t)
        n = 0
        while test.collect:
            for a in sorted(self.site["anchors"]):
                t += 0.5
                n += 1
                d = None if n == fail_at else round(true_range(self.site, point, a) + 0.1 * ((n % 5) - 2), 2)
                test.feed(a, self.site["tag"], d, None, None, None, now=t)   # the anchor measures the mask
        return t

    def collect_all(self, test):
        t = T0
        for p in self.site["points"]:
            t = self.collect(test, p["id"], t + 60, fail_at=3 if p["id"] == 2 else None)

    def test_collection_stops_itself_at_the_wanted_number(self):
        self.collect(self.t, 1, T0)
        st = self.t.status()
        self.assertIsNone(st["collect"])
        self.assertEqual(st["raw"]["points"][0]["valid"], 6)
        self.assertEqual(st["raw"]["source"], "collected")

    def test_only_the_tag_against_an_anchor_while_collecting(self):
        self.t.feed("P14", "P11", 3.0, now=T0)                 # nothing being collected
        self.t.start(1, now=T0)
        self.t.feed("P14", "P15", 10.8, now=T0 + 1)            # anchor to anchor
        self.t.feed("P14", "P22", 3.0, now=T0 + 2)             # another tag
        self.t.feed("P11", "P14", 3.0, now=T0 + 3)             # the mask measuring: either way round
        self.t.feed("P14", "P11", 3.0, now=T0 + 4)             # the uplink repeating it
        self.t.feed("P14", "P11", None, now=T0 + 5)            # a failed estimate: on the record
        ranges = [r for r in self.t.records if r["type"] == "range"]
        self.assertEqual([(r["anchor"], r["ifft"]) for r in ranges], [("P14", 3.0), ("P14", None)])

    def test_replay_of_the_download_is_the_same_result(self):
        self.collect_all(self.t)
        a = self.t.run()
        self.assertEqual(a["method"], "A")
        self.assertEqual(a["overall"]["n"], 30)
        self.assertEqual(a["overall"]["verdict"], "합격")
        raw, site = postest.raw_bytes(self.t.records), postest.site_bytes(self.t.site)
        pc = postest.PosTest(tempfile.mkdtemp(), live=False)    # another machine
        pc.load_site(site)
        st = pc.upload(raw)
        self.assertEqual(st["raw"]["sha256"], postest.sha256_hex(raw))
        self.assertTrue(st["raw"]["site_matches"])
        b = pc.run()
        self.assertEqual(b["method"], "B")
        self.assertEqual(b["body_sha256"], a["body_sha256"])
        self.assertEqual(pc.run()["body_sha256"], b["body_sha256"])
        self.assertIn("B 사전 수집", pc.result_csv().decode("utf-8-sig"))

    def test_changed_coordinates_show(self):
        self.collect(self.t, 1, T0)
        pts = [dict(p) for p in self.site["points"]]
        pts[0]["x"] += 0.5
        st = self.t.set_site({"points": pts})
        self.assertFalse(st["raw"]["site_matches"])
        self.t.stop()
        body = postest.csv_body(self.t.site, self.t.records, postest.evaluate(self.t.site, self.t.records))
        self.assertIn(self.t.records[0]["site_sha256"], body)
        self.assertIn(st["site_sha256"], body)

    def test_a_spot_is_collected_once_unless_discarded_on_the_record(self):
        self.collect(self.t, 1, T0)
        with self.assertRaises(ValueError):
            self.t.start(1, now=T0 + 500)
        self.t.discard(1, now=T0 + 600)
        self.assertEqual([r["type"] for r in self.t.records], ["postest_raw", "discard"])
        self.collect(self.t, 1, T0 + 700)
        self.collect_all_but_first()
        res = self.t.run()
        self.assertEqual(res["discards"], 1)
        self.assertIn("폐기한 수집,1", self.t.result_csv().decode("utf-8-sig"))

    def collect_all_but_first(self):
        t = T0 + 2000
        for p in self.site["points"][1:]:
            t = self.collect(self.t, p["id"], t + 60)

    def test_guards(self):
        with self.assertRaises(ValueError):
            self.t.start(9)
        with self.assertRaises(ValueError):
            self.t.run()
        self.t.start(1, now=T0)
        for call in (lambda: self.t.start(2), lambda: self.t.set_site({}), lambda: self.t.discard(),
                     lambda: self.t.upload(b""), lambda: self.t.run()):
            with self.assertRaises(ValueError):
                call()
        self.t.stop()
        with self.assertRaises(ValueError):
            postest.PosTest(None, live=False).start(1)

    def test_session_survives_a_restart(self):
        self.collect(self.t, 1, T0)
        again = postest.PosTest(self.dir, live=True)
        self.assertEqual(again.site, self.t.site)
        self.assertEqual(again.records, self.t.records)
        self.assertEqual(again.source, "collected")
        self.assertTrue(os.path.exists(os.path.join(self.dir, "postest_raw.jsonl")))

    def test_http(self):
        code, ctype, body, _ = self.t.handle("GET", "/postest")
        self.assertEqual((code, ctype), (200, "text/html; charset=utf-8"))
        self.assertIn("V-MESH Positioning v1.0", body.decode())
        self.assertIsNone(self.t.handle("GET", "/status"))
        self.assertEqual(self.t.handle("GET", "/postest/nope")[0], 404)
        self.assertEqual(self.t.handle("GET", "/postest/result.csv")[0], 400)
        code, _, body, _ = self.t.handle("POST", "/postest/site", json.dumps(
            {"points": [{"id": 1, "x": 2.0, "y": 2.0}], "tag": "P12", "trials_per_point": 3}).encode())
        st = json.loads(body)
        self.assertEqual((code, st["site"]["tag"], len(st["site"]["points"])), (200, "P12", 1))
        self.assertEqual(self.t.handle("POST", "/postest/site", b'{"points": []}')[0], 400)
        self.assertEqual(self.t.handle("POST", "/postest/start", b'{"point": 1}')[0], 200)
        self.assertEqual(json.loads(self.t.handle("POST", "/postest/stop")[2])["collect"], None)
        raw = self.t.handle("GET", "/postest/raw.jsonl")
        self.assertEqual(raw[0], 200)
        self.assertIn("attachment", raw[3]["Content-Disposition"])
        site = postest.validate_site({"trials_per_point": 4})
        self.assertEqual(self.t.handle("POST", "/postest/discard", b"{}")[0], 200)
        self.assertEqual(self.t.handle("POST", "/postest/site_file", postest.site_bytes(site))[0], 200)
        self.assertEqual(self.t.handle("POST", "/postest/upload", postest.raw_bytes(postest.simulate(site)))[0], 200)
        code, _, body, _ = self.t.handle("POST", "/postest/run", b'{"method": "B"}')
        self.assertEqual((code, json.loads(body)["result"]["overall"]["verdict"]), (200, "합격"))
        self.assertTrue(self.t.handle("GET", "/postest/result.csv")[2].startswith(b"\xef\xbb\xbf"))


class EdgedHookTests(unittest.TestCase):
    def test_note_pair_feeds_the_recorder_before_its_own_gates(self):
        st = edged.State("P10")
        st.postest = postest.PosTest(None, space_getter=lambda: st.space, live=True,
                                     solver=edged.solve_xy_robust)
        st.postest.set_site({"tag": "P11", "trials_per_point": 2})
        self.assertEqual(st.postest.site["anchors"], {k: list(v) for k, v in st.space["anchors"].items()})
        st.postest.start(1, now=T0)
        st.note_pair("P14", "P11", 2.5, 3.0, 4.0, T0 + 1, ifft_min=2.4)
        st.note_pair("P15", "P11", -1.0, None, None, T0 + 2)      # edged drops this one; the record keeps it
        st.note_pair("P11", "P00", 3.0, None, None, T0 + 3)       # not a pair at all
        ranges = [r for r in st.postest.records if r["type"] == "range"]
        self.assertEqual([(r["anchor"], r["ifft"], r["ifft_min"]) for r in ranges],
                         [("P14", 2.5, 2.4), ("P15", -1.0, None)])


if __name__ == "__main__":
    unittest.main()
