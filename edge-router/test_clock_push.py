"""PROTOCOL §5 v1.31 host clock: edged pushes its NTP time to the board."""
import unittest

import edged


class FakeLink:
    def __init__(self, fail=False):
        self.sent, self.fail = [], fail

    def slow_send(self, text):
        if self.fail:
            raise IOError("serial not connected")
        self.sent.append(text)


def make_state():
    s = edged.State("P10")
    s.port_connected = True
    return s


WALL = 1797000000  # 2026-12-xx


class ClockPush(unittest.TestCase):
    def test_port_open_pushes_after_settle(self):
        s, link = make_state(), FakeLink()
        s.apply(edged.parse_line("*** Booting nRF Connect SDK v3.4.0 ***"))
        t0 = s.clock_push_due
        self.assertIsNone(edged.clock_push_step(s, link, t0 + 1, synced=True, wall=WALL))
        cmd = edged.clock_push_step(s, link, t0 + 3, synced=True, wall=WALL)
        self.assertEqual(cmd, f"pager time {WALL} N")
        self.assertEqual(link.sent, [cmd])
        self.assertEqual(s.clock_push["pushes"], 1)

    def test_hourly_and_not_before(self):
        s, link = make_state(), FakeLink()
        s.apply({"type": "port_open", "raw": "/dev/ttyACM0"})
        t0 = s.clock_push_due
        edged.clock_push_step(s, link, t0 + 3, synced=True, wall=WALL)
        s.apply(edged.parse_line(f"time set: {WALL} N"))
        self.assertIsNone(edged.clock_push_step(s, link, t0 + 3 + 3599, synced=True, wall=WALL))
        self.assertIsNotNone(edged.clock_push_step(s, link, t0 + 3 + 3600, synced=True,
                                                   wall=WALL + 3600))
        self.assertEqual(len(link.sent), 2)

    def test_unsynced_says_nothing_and_retries_in_a_minute(self):
        s, link = make_state(), FakeLink()
        s.apply({"type": "port_open", "raw": "x"})
        t0 = s.clock_push_due
        self.assertIsNone(edged.clock_push_step(s, link, t0 + 3, synced=False, wall=WALL))
        self.assertIsNone(edged.clock_push_step(s, link, t0 + 3, synced=None, wall=WALL))
        self.assertEqual(link.sent, [])
        self.assertEqual(s.clock_push["skipped"], 1)
        self.assertIsNone(edged.clock_push_step(s, link, t0 + 30, synced=True, wall=WALL))
        self.assertIsNotNone(edged.clock_push_step(s, link, t0 + 63, synced=True, wall=WALL))

    def test_failed_send_retries(self):
        s = make_state()
        s.apply({"type": "port_open", "raw": "x"})
        t0 = s.clock_push_due
        self.assertIsNone(edged.clock_push_step(s, FakeLink(fail=True), t0 + 3, synced=True,
                                                wall=WALL))
        self.assertIsNotNone(s.clock_push["error"])
        ok = FakeLink()
        self.assertIsNotNone(edged.clock_push_step(s, ok, t0 + 6, synced=True, wall=WALL))

    def test_own_tm_goes_to_frames_and_clocks(self):
        s = make_state()
        ev = edged.parse_line(f"I: sent !TM\tP10\t{WALL}\tN\t12\t-")
        self.assertEqual(ev["type"], "tm_tx")
        s.apply(ev)
        self.assertEqual(s.frames[-1]["dir"], "tx")
        self.assertTrue(s.frames[-1]["line"].startswith("!TM\tP10\t"))
        c = s.clocks["P10"]
        self.assertEqual((c["src"], c["age_s"], c["own"]), ("N", 12, True))

    def test_unanswered_push_is_sent_again(self):
        s, link = make_state(), FakeLink()
        s.apply({"type": "port_open", "raw": "x"})
        t0 = s.clock_push_due
        self.assertIsNotNone(edged.clock_push_step(s, link, t0 + 3, synced=True, wall=WALL))
        # 2026-12-09: the board was still booting and never answered.
        self.assertIsNone(edged.clock_push_step(s, link, t0 + 12, synced=True, wall=WALL))
        self.assertIsNotNone(edged.clock_push_step(s, link, t0 + 13, synced=True, wall=WALL))
        self.assertEqual(len(link.sent), 2)
        self.assertEqual(s.clock_push["unacked"], 1)
        s.apply(edged.parse_line(f"time set: {WALL} N"))
        self.assertTrue(s.clock_push["acked"])
        self.assertEqual(s.clock_push["unacked"], 0)
        self.assertIsNone(edged.clock_push_step(s, link, t0 + 60, synced=True, wall=WALL))
        self.assertEqual(len(link.sent), 2)

    def test_kept_counts_as_an_answer(self):
        ev = edged.parse_line("time: kept - a better clock was set less than 7200 s ago")
        self.assertEqual(ev["type"], "time_ack")
        ev = edged.parse_line("time: refused (-22) - outside 2024-01-01 .. 2100-01-01")
        self.assertTrue(ev is None or ev["type"] != "time_ack")

    def test_board_that_never_answers_gets_a_few_tries(self):
        s, link = make_state(), FakeLink()
        s.apply({"type": "port_open", "raw": "x"})
        t = s.clock_push_due + 3
        for _ in range(20):
            edged.clock_push_step(s, link, t, synced=True, wall=WALL)
            t += 11
        self.assertEqual(len(link.sent), edged.CLOCK_PUSH_ACK_TRIES)
        self.assertFalse(s.clock_push["acked"])
        # the next fresh trigger starts over
        s.apply({"type": "port_open", "raw": "x"})
        t = s.clock_push_due + 3
        for _ in range(20):
            edged.clock_push_step(s, link, t, synced=True, wall=WALL)
            t += 11
        self.assertEqual(len(link.sent), 2 * edged.CLOCK_PUSH_ACK_TRIES)

    def test_sync_probe_never_raises(self):
        self.assertIn(edged.host_clock_synced(), (True, False, None))


if __name__ == "__main__":
    unittest.main()
