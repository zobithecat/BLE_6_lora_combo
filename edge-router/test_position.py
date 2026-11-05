"""Room positioning from CS ranges: solver accuracy and the danger zone."""
import math
import random
import unittest

import edged

SP = edged.SPACE_DEFAULT
DZ = SP["anchor_z"] - SP["tag_z"]


def slant(ax, ay, x, y):
    return math.sqrt((x - ax) ** 2 + (y - ay) ** 2 + DZ ** 2)


class SolverTests(unittest.TestCase):
    def test_exact_ranges_recover_the_point(self):
        for x, y in [(1.0, 1.0), (5.4, 3.3), (9.8, 5.9), (0.3, 6.2)]:
            r = [(ax, ay, slant(ax, ay, x, y)) for ax, ay in SP["anchors"].values()]
            fx, fy, rms = edged.solve_xy(r, SP["w"], SP["h"], DZ)
            self.assertAlmostEqual(fx, x, places=2)
            self.assertAlmostEqual(fy, y, places=2)
            self.assertLess(rms, 0.01)

    def test_cs_like_noise_stays_sub_metre(self):
        # ±0.3 m per range, the spread measured on this bench (2026-09-21)
        rng = random.Random(7)
        errs = []
        for _ in range(300):
            x, y = rng.uniform(0.5, 10.3), rng.uniform(0.5, 6.1)
            r = [(ax, ay, slant(ax, ay, x, y) + rng.gauss(0, 0.3))
                 for ax, ay in SP["anchors"].values()]
            fx, fy, _ = edged.solve_xy(r, SP["w"], SP["h"], DZ)
            errs.append(math.hypot(fx - x, fy - y))
        errs.sort()
        self.assertLess(errs[len(errs) // 2], 0.5)      # median
        self.assertLess(errs[int(len(errs) * 0.9)], 1.0)  # 90th percentile

    def test_three_anchors_is_enough_two_is_not(self):
        a = list(SP["anchors"].values())
        r = [(ax, ay, slant(ax, ay, 3, 3)) for ax, ay in a]
        self.assertIsNotNone(edged.solve_xy(r[:3], SP["w"], SP["h"], DZ))
        self.assertIsNone(edged.solve_xy(r[:2], SP["w"], SP["h"], DZ))

    def test_height_correction_matters_up_close(self):
        # 0.5 m from an anchor in plan, where the 0.9 m height gap distorts
        # that anchor's range most. Measured: ~12 cm off without correction,
        # the other three (distant) anchors pull most of it back.
        x, y = 0.5, 0.5
        r = [(ax, ay, slant(ax, ay, x, y)) for ax, ay in SP["anchors"].values()]
        good = edged.solve_xy(r, SP["w"], SP["h"], DZ)
        bad = edged.solve_xy(r, SP["w"], SP["h"], 0.0)
        self.assertLess(math.hypot(good[0] - x, good[1] - y), 0.02)
        self.assertGreater(math.hypot(bad[0] - x, bad[1] - y), 0.08)


class ZoneTests(unittest.TestCase):
    def walk(self, s, x, y, t):
        # Dwell at a spot: a reading per anchor per second for 30 s, as the
        # fast mode reports (tiny jitter: identical repeats within a minute
        # are the mesh uplink echoing, not readings). The filter carries a
        # tag at walking pace, so the spots below are seconds apart.
        for k in range(30):
            for aid, (ax, ay) in s.space["anchors"].items():
                s.note_pair("P12", aid, slant(ax, ay, x, y) + 0.001 * k, None, None, t + 1.0 * k)

    def test_enter_exit_with_hysteresis(self):
        s = edged.State("P10")
        x1, y1, x2, y2 = s.space["zone"]
        t = 1000.0
        self.walk(s, 1.0, 1.0, t)
        self.assertFalse(s.zone_in.get("P12", False))
        self.walk(s, (x1 + x2) / 2, (y1 + y2) / 2, t + 35)
        self.assertTrue(s.zone_in["P12"])
        self.walk(s, x2 + 0.15, (y1 + y2) / 2, t + 70)   # inside the margin
        self.assertTrue(s.zone_in["P12"])
        self.walk(s, x2 + 0.6, (y1 + y2) / 2, t + 105)    # clearly out
        self.assertFalse(s.zone_in["P12"])
        kinds = [e["event"] for e in s.zone_events]
        self.assertEqual(kinds, ["enter", "exit"])
        self.assertEqual([e["type"] for e in s.pending_events], ["zone_enter", "zone_exit"])
        self.assertGreaterEqual(len(s.trail), 4)

    def test_stale_ranges_are_dropped(self):
        s = edged.State("P10")
        a = list(s.space["anchors"].items())
        for aid, (ax, ay) in a[:2]:
            s.note_pair("P12", aid, slant(ax, ay, 3, 3), None, None, 0.0)
        for aid, (ax, ay) in a[2:3]:
            s.note_pair("P12", aid, slant(ax, ay, 3, 3), None, None, 500.0)
        self.assertNotIn("P12", s.pos)   # only one range is fresh at t=500

    def test_anchor_to_anchor_pairs_do_not_make_positions(self):
        s = edged.State("P10")
        s.note_pair("P14", "P15", 10.8, None, None, 1.0)
        self.assertEqual(s.pos, {})


class CsaTests(unittest.TestCase):
    def test_tag_round_line_places_the_tag(self):
        s = edged.State("P10")
        x, y = 4.5, 0.8
        items = "\t".join(f"{aid}:{slant(ax, ay, x, y):.2f}"
                          for aid, (ax, ay) in s.space["anchors"].items())
        line = f"!CSA\tP12\t{items}"
        self.assertLessEqual(len(line.encode()), 60)
        ev = edged.parse_line(f"I: message [-40 dBm / 10 dB / ttl 3]: {line}")
        s.apply(ev)
        p = s.pos["P12"]
        # The filter expects ranges to read long (pf.range_lik), so exact
        # ones place it a decimetre toward the far anchors; the solver's own
        # fix is exact.
        self.assertAlmostEqual(p["x"], x, delta=0.15)
        self.assertAlmostEqual(p["y"], y, delta=0.15)
        self.assertAlmostEqual(p["raw"][0], x, delta=0.05)
        self.assertAlmostEqual(p["raw"][1], y, delta=0.05)
        self.assertEqual(p["n"], 4)
        self.assertEqual(s.snapshot()["lora_messages"], [])   # not chat
        self.assertEqual(edged.hop_label(line, 3), "direct")

    def test_garbage_items_are_skipped(self):
        s = edged.State("P10")
        ev = edged.parse_line("I: message [-40 dBm / 10 dB / ttl 3]: !CSA\tP12\tP14:x\tjunk\tP15:3.1")
        s.apply(ev)
        self.assertIn("P12|P15", s.cs_matrix)
        self.assertNotIn("P12|P14", s.cs_matrix)


if __name__ == "__main__":
    unittest.main(verbosity=2)
