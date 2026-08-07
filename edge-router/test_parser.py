#!/usr/bin/env python3
"""Parser tests against the real hardware captures in fixtures/."""

import os
import unittest

from edged import LineAssembler, parse_line

HERE = os.path.dirname(os.path.abspath(__file__))


def events_of(fixture):
    asm = LineAssembler()
    with open(os.path.join(HERE, "fixtures", fixture), "rb") as fh:
        data = fh.read() + b"\n"
    out = []
    for line in asm.feed(data):
        ev = parse_line(line)
        if ev:
            out.append(ev)
    return out


def count(evs, etype):
    return sum(1 for e in evs if e["type"] == etype)


class FixtureTests(unittest.TestCase):
    def test_distance_stream(self):
        evs = events_of("final.log")
        self.assertGreater(count(evs, "cs_distance"), 100)
        d = next(e for e in evs if e["type"] == "cs_distance")
        self.assertAlmostEqual(d["ifft"], 1.17, places=2)

    def test_cross_mesh_rx(self):
        evs = events_of("x-p10.log")
        rx = [e for e in evs if e["type"] == "mesh_rx" and e["addr"] == 0x0011]
        self.assertTrue(rx, "P11's MHB must be parsed")
        self.assertTrue(all(e["rssi"] < 0 for e in rx), "over-the-air rssi is negative")
        self.assertTrue(any(e["type"] == "mesh_tx" for e in evs))

    def test_reflector_side_mix(self):
        evs = events_of("meshp11.log")
        self.assertTrue(count(evs, "cs_report") >= 3, "LoRa-borne CS reports")
        r = next(e for e in evs if e["type"] == "cs_report")
        self.assertIsNotNone(r["ifft"])
        self.assertTrue(count(evs, "mesh_tx") >= 1)

    def test_boot_sequence(self):
        evs = events_of("meshrun.log")
        self.assertEqual(count(evs, "boot"), 1)
        self.assertTrue(any(e["type"] == "ble_connected" and e["err"] == 0 for e in evs))

    def test_failure_and_recovery(self):
        evs = events_of("p11heal.log")
        self.assertTrue(count(evs, "tx_fail") >= 1)
        self.assertTrue(count(evs, "radio_unwedge") >= 1)

    def test_mixed_ear(self):
        evs = events_of("p10ear.log")
        self.assertTrue(count(evs, "cs_distance") > 10)
        self.assertTrue(count(evs, "mesh_rx") >= 1)

    def test_hb_with_cs_field(self):
        ev = parse_line("I: >>> HB\tP10\trssi=-51\tcs=0.81")
        self.assertEqual(ev["type"], "hb_tx")
        self.assertEqual(ev["rssi"], -51)
        self.assertAlmostEqual(ev["cs"], 0.81)

    def test_ansi_and_prompt_noise(self):
        ev = parse_line("\x1b[1;32mpager:~$ \x1b[mI: <<< mesh MHB \"P11\" "
                        "from 0x0011 (ttl 7, rssi -43)")
        self.assertEqual(ev["type"], "mesh_rx")
        self.assertEqual(ev["addr"], 0x0011)

    def test_sys_applied(self):
        ev = parse_line("I: sweep retuned: 20 s connected / 10 s mesh gap")
        self.assertEqual(ev["type"], "sys_applied")
        self.assertEqual(ev["connected_s"], 20)
        self.assertEqual(ev["gap_s"], 10)

    def test_noise_is_dropped(self):
        self.assertIsNone(parse_line("\x1b[1;32mpager:~$ \x1b[m"))
        self.assertIsNone(parse_line("`bVbV�g{V�"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
