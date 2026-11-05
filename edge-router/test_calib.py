"""Room positioning: outlier handling, standing calibration, anchor
self-calibration (2026-11-04, first real walk)."""
import random
import unittest

import edged

SP = edged.SPACE_DEFAULT
DZ = SP["anchor_z"] - SP["tag_z"]


def true_ranges(x, y):
    return {aid: edged.anchor_true_range(SP, aid, x, y) for aid in SP["anchors"]}


class RobustFixTests(unittest.TestCase):
    def test_one_wild_anchor_is_dropped(self):
        x, y = 3.0, 2.5
        tr = true_ranges(x, y)
        tr["P16"] += 5.0          # the P16 of the 2026-11-04 walk
        rng = [(a, *SP["anchors"][a], d) for a, d in tr.items()]
        fx, fy, rms, dropped = edged.solve_xy_robust(rng, SP["w"], SP["h"], DZ,
                                                     max_d=edged.max_slant(SP))
        self.assertEqual(dropped, ["P16"])
        self.assertLess(((fx - x) ** 2 + (fy - y) ** 2) ** 0.5, 0.1)

    def test_impossible_range_never_enters(self):
        tr = true_ranges(2.0, 2.0)
        tr["P15"] = 16.4          # longer than the room's diagonal
        rng = [(a, *SP["anchors"][a], d) for a, d in tr.items()]
        r = edged.solve_xy_robust(rng, SP["w"], SP["h"], DZ, max_d=edged.max_slant(SP))
        self.assertIn("P15", r[3])

    def test_still_tag_stays_still(self):
        """P11 parked next to P10: per-reading noise must not walk the fix."""
        rnd = random.Random(4)
        s = edged.State("P10")
        x, y = 2.0, 3.0
        t = 1000.0
        fixes = []
        for k in range(30):
            for aid, (ax, ay) in SP["anchors"].items():
                d = edged.anchor_true_range(SP, aid, x, y) + rnd.gauss(0, 0.5)
                if rnd.random() < 0.15:
                    d += rnd.uniform(3, 6)     # multipath
                t += 3
                s.note_pair("P11", aid, d, None, None, t)
            fixes.append((s.pos["P11"]["x"], s.pos["P11"]["y"]))
        late = fixes[10:]
        err = max(((fx - x) ** 2 + (fy - y) ** 2) ** 0.5 for fx, fy in late)
        self.assertLess(err, 1.2)


class StationCalibTests(unittest.TestCase):
    def test_offsets_recovered_and_error_drops(self):
        bias = {"P14": 0.3, "P15": 1.8, "P16": 2.4, "P17": 0.6}   # metres, per anchor
        rnd = random.Random(1)
        stations = {}
        for under, (ux, uy) in SP["anchors"].items():
            smp = []
            for _ in range(3):
                for aid in SP["anchors"]:
                    d = edged.anchor_true_range(SP, aid, ux, uy) + bias[aid] + rnd.gauss(0, 0.1)
                    smp.append((aid, d))
            stations[under] = smp
        r = edged.calib_station_solve(SP, stations)
        for aid, b in bias.items():
            self.assertAlmostEqual(r["offset_cm"][aid] / 100.0, b, delta=0.15)
        self.assertLess(r["err_after_m"], r["err_before_m"])
        self.assertLess(r["err_after_m"], 0.3)

    def test_session_flow_applies_offsets(self):
        s = edged.State("P10")
        bias = {"P14": 0.0, "P15": 2.0, "P16": 2.0, "P17": 0.0}
        t = 100.0
        for under, (ux, uy) in list(SP["anchors"].items())[:2]:
            s.calib_mark("P11", under, 60, t)
            for k in range(3):
                for aid in SP["anchors"]:
                    t += 1
                    s.note_pair("P11", aid,
                                edged.anchor_true_range(SP, aid, ux, uy) + bias[aid] + 0.01 * k,
                                None, None, t)
        st = s.calib_status(t)
        self.assertTrue(st["stations"]["P14"]["done"])
        self.assertEqual(st["stations"]["P16"]["n"], 0)
        r = s.calib_solve(t)
        self.assertAlmostEqual(r["offset_cm"]["P15"], 200, delta=5)
        self.assertAlmostEqual(s.range_offset_m("P11", "P15"), 2.0, delta=0.05)
        self.assertEqual(s.range_offset_m("P12", "P15"), 0.0)   # other tags untouched
        s.calib_clear()
        self.assertEqual(s.range_offset_m("P11", "P15"), 0.0)

    def test_one_station_is_not_enough(self):
        s = edged.State("P10")
        s.calib_mark("P11", "P14", 60, 0.0)
        for aid in SP["anchors"]:
            s.note_pair("P11", aid, 3.0, None, None, 1.0)
        with self.assertRaises(ValueError):
            s.calib_solve(2.0)


class ClearTests(unittest.TestCase):
    def test_clear_drops_tag_history_and_optionally_bias(self):
        s = edged.State("P10")
        s.space["bias_cm"] = {"P14": -84}
        s.calib_mark("P11", "P14", 60, 0.0)
        s.note_pair("P11", "P14", 3.0, None, None, 1.0)
        s.note_pair("P12", "P14", 3.0, None, None, 1.0)
        s.calib_clear()
        self.assertFalse([k for k in s.range_hist if k[0] == "P11"])
        self.assertTrue([k for k in s.range_hist if k[0] == "P12"])
        self.assertEqual(s.space["bias_cm"], {"P14": -84})
        s.calib_clear(bias=True)
        self.assertEqual(s.space["bias_cm"], {})


class AnchorSelfCalibTests(unittest.TestCase):
    def test_pair_biases_recovered(self):
        bias = {"P14": 0.2, "P15": 0.9, "P16": 1.4, "P17": 0.1}
        ids = sorted(SP["anchors"])
        pairs = []
        for i, a in enumerate(ids):
            for b in ids[i + 1:]:
                (ax, ay), (bx, by) = SP["anchors"][a], SP["anchors"][b]
                d = ((ax - bx) ** 2 + (ay - by) ** 2) ** 0.5 + bias[a] + bias[b]
                pairs += [(a, b, d), (b, a, d + 0.05)]
        r = edged.calib_anchor_solve(SP, pairs)
        for a, b in bias.items():
            self.assertAlmostEqual(r["bias_cm"][a] / 100.0, b, delta=0.05)

    def test_too_few_pairs_says_so(self):
        r = edged.calib_anchor_solve(SP, [("P14", "P15", 11.0)])
        self.assertEqual(r["bias_cm"], {})
        self.assertIn("pairs", r["error"])

    def test_window_collects_only_inside(self):
        s = edged.State("P10")
        s.calib_auto_start(300, 1000.0)
        s.note_pair("P14", "P15", 11.2, None, None, 1100.0)   # inside
        s.note_pair("P14", "P16", 13.0, None, None, 1400.0)   # after
        self.assertEqual(len(s.calib["auto"]["pairs"]), 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
