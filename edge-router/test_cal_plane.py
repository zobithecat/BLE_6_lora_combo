"""PROTOCOL §5 v1.32 !CAL: the router broadcasts each tag's CS model."""
import os
import tempfile
import unittest

import edged


class FakeLink:
    def __init__(self):
        self.sent = []


def make_state(tmp):
    s = edged.State("P10")
    s.port_connected = True
    s.cal_table = edged.CalTable(os.path.join(tmp, "cal.json"))
    return s


def sender(link):
    def send(_link, line, ttl):
        link.sent.append((line, ttl))
    return send


def tag_apply(line, peer, raw):
    """What a receiver does with one line (spec: d = raw*1000/k - cm/100)."""
    p = line.split("\t")
    k = int(p[3])
    cms = dict(e.split(":") for e in p[4:])
    return raw * 1000 / k - int(cms[peer]) / 100


class CalPlane(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def test_nothing_fitted_nothing_sent(self):
        s, link = make_state(self.tmp), FakeLink()
        due = {}
        for t in range(0, 200, 1):
            edged.cal_step(s, link, due, float(t), wall=1e9 + t, rng=lambda: 0.5,
                           send=sender(link))
        self.assertEqual(link.sent, [])

    def test_tag_applies_the_same_correction_as_the_router(self):
        s = make_state(self.tmp)
        s.space["range_model"] = {"P11": {"k": 1.25, "c": 0.4}}
        s.space["offset_cm"] = {"P11": {"P14": 30, "P16": -12}}
        want = edged.cal_desired(s.space)
        self.assertEqual(want["P11"][0], 1250)
        s.cal_table.reconcile(want, 0)
        lines = s.cal_table.lines("P11")
        for peer in ("P14", "P15", "P16", "P17"):
            raw = 4.2
            router = s.range_correct("P11", peer, raw)
            line = next(l for l in lines if f"\t{peer}:" in l)
            self.assertAlmostEqual(tag_apply(line, peer, raw), router, delta=0.006)

    def test_lines_fit_the_budget_and_repeat_the_header(self):
        s = make_state(self.tmp)
        s.space["anchors"] = {f"P{i:02X}": [0, 0] for i in range(0x14, 0x1C)}
        s.space["range_model"] = {"P51": {"k": 1.1, "c": -1.5}}
        s.space["offset_cm"] = {"P51": {f"P{i:02X}": -1800 for i in range(0x14, 0x1C)}}
        s.cal_table.reconcile(edged.cal_desired(s.space), 0)
        lines = s.cal_table.lines("P51")
        self.assertGreater(len(lines), 1)
        for l in lines:
            self.assertLessEqual(len(l.encode()), edged.CAL_LINE_MAX)
            self.assertTrue(l.startswith("!CAL\tP51\t1\t1100\t"))
        entries = [e for l in lines for e in l.split("\t")[4:]]
        self.assertEqual(len(entries), 8)

    def test_rev_rises_only_on_change_and_survives_restart(self):
        s = make_state(self.tmp)
        s.space["range_model"] = {"P11": {"k": 1.0, "c": 0.3}}
        self.assertEqual(s.cal_table.reconcile(edged.cal_desired(s.space), 0), ["P11"])
        self.assertEqual(s.cal_table.reconcile(edged.cal_desired(s.space), 10), [])
        s.space["range_model"]["P11"]["c"] = 0.35
        self.assertEqual(s.cal_table.reconcile(edged.cal_desired(s.space), 20), ["P11"])
        again = edged.CalTable(os.path.join(self.tmp, "cal.json"))
        self.assertEqual(again.summary()["P11"]["rev"], "2")

    def test_retired_anchor_and_tag_go_out_as_zero_then_drop(self):
        s = make_state(self.tmp)
        s.space["anchors"] = {"P14": [0, 0], "P15": [1, 0]}
        s.space["range_model"] = {"P11": {"k": 1.0, "c": 0.5}}
        s.cal_table.reconcile(edged.cal_desired(s.space), 0)
        s.space["range_model"].pop("P11")           # calibration cleared
        self.assertEqual(s.cal_table.reconcile(edged.cal_desired(s.space), 100), ["P11"])
        (line,) = s.cal_table.lines("P11")
        self.assertEqual(line, "!CAL\tP11\t2\t1000\tP14:0\tP15:0")
        s.cal_table.reconcile(edged.cal_desired(s.space), 100 + edged.CAL_RETIRE_S + 1)
        self.assertEqual(s.cal_table.lines("P11"), [])

    def test_anchor_bias_is_the_star_line(self):
        s = make_state(self.tmp)
        s.space["bias_cm"] = {"P14": 23, "P16": -7}
        s.cal_table.reconcile(edged.cal_desired(s.space), 0)
        self.assertEqual(s.cal_table.lines("*"), ["!CAL\t*\t1\t1000\tP14:23\tP16:-7"])

    def test_cadence_change_and_period(self):
        s, link = make_state(self.tmp), FakeLink()
        s.space["range_model"] = {"P11": {"k": 1.0, "c": 0.2}}
        due, t = {}, 0.0
        sent_at = []
        while t < 1500:
            if edged.cal_step(s, link, due, t, wall=1e9 + t, rng=lambda: 0.5, send=sender(link)):
                sent_at.append(t)
            t += 1
        self.assertLessEqual(sent_at[0], edged.CAL_CHANGE_S)
        gaps = [b - a for a, b in zip(sent_at, sent_at[1:])]
        self.assertTrue(all(edged.CAL_PERIOD_S <= g <= edged.CAL_PERIOD_S + edged.CAL_JITTER_S + 1
                            for g in gaps), gaps)
        self.assertTrue(all(ttl == 3 for _, ttl in link.sent))

    def test_yields_to_a_stream_but_not_past_a_period(self):
        s, link = make_state(self.tmp), FakeLink()
        s.space["range_model"] = {"P11": {"k": 1.0, "c": 0.2}}
        due = {}
        s.nav_until = 1e18                       # someone else's stream, for ever
        sent_at = []
        for t in range(0, 900):
            if edged.cal_step(s, link, due, float(t), wall=1e9 + t, rng=lambda: 0.5,
                              send=sender(link)):
                sent_at.append(t)
        self.assertEqual(len(sent_at), 1)
        self.assertGreaterEqual(sent_at[0], edged.CAL_PERIOD_S)

    def test_cal_set_validates_and_feeds_the_table(self):
        s = make_state(self.tmp)
        with self.assertRaises(ValueError):
            edged.cal_set(s, "P11", k=3.0)
        with self.assertRaises(ValueError):
            edged.cal_set(s, "nope", k=1.0)
        edged.cal_set(s, "p11", k=1.2, c=0.3, offset_cm={"P14": 10})
        self.assertIn("P11", edged.cal_desired(s.space))
        edged.cal_set(s, "P11", clear=True)
        self.assertNotIn("P11", edged.cal_desired(s.space))


if __name__ == "__main__":
    unittest.main()
