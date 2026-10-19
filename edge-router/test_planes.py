"""PROTOCOL v1.24-v1.27 planes on the edge router: !POS, !TM, !TX, !SOS,
!MSG / !ACK, the four-field PONG and node classes."""
import unittest

import edged


def rx(text, rssi=-60, snr=8, ttl=3, src="P51"):
    return edged.parse_line(f"I: message [{rssi} dBm / {snr} dB / ttl {ttl} / from {src}]: {text}")


class ParserTests(unittest.TestCase):
    def test_console_line_with_and_without_origin(self):
        self.assertEqual(rx("hi")["src"], "P51")
        old = edged.parse_line("I: message [-60 dBm / 8 dB / ttl 3]: hi")
        self.assertIsNone(old["src"])
        self.assertEqual(old["text"], "hi")

    def test_pos(self):
        r = edged.parse_pos("!POS\tP21\t37.50566\t127.02139\t11\tP\t99\t3")
        self.assertEqual((r["id"], r["acc_m"], r["src"], r["age_s"], r["floor"]), ("P21", 11, "P", 99, "3"))
        self.assertAlmostEqual(r["lat"], 37.50566)
        # '-' = unknown, never a crash; extra fields ignored
        r = edged.parse_pos("!POS\tP21\t-\t-\t-\t-\t-\t-\textra")
        self.assertIsNone(r["lat"])
        self.assertIsNone(edged.parse_pos("!POS\tP21\t1\t2"))

    def test_tm_tx_sos_msg_ack(self):
        t = edged.parse_tm("!TM\tP50\t1791442900\tP\t1210\t+0900")
        self.assertEqual((t["epoch"], t["src"], t["age_s"], t["tz"]), (1791442900, "P", 1210, "+0900"))
        x = edged.parse_tx("!TX\tR1\t7\t-\t-\t-\t22")
        self.assertEqual((x["run"], x["seq"], x["sender_ts"], x["pwr"]), ("R1", 7, None, 22))
        self.assertIsNone(edged.parse_tx("!TX\tbad run!\t1\t-\t-\t-\t-"))
        s = edged.parse_sos("!SOS\tP21\tA\t37.5\t127.0\t40\tTRAPPED\t2F")
        self.assertEqual((s["alarm"], s["batt"], s["text"]), ("A", 40, "TRAPPED\t2F"))
        m = edged.parse_msg("!MSG\tP10\t1Z\thello\tworld")
        self.assertEqual((m["dst"], m["mid"], m["text"]), ("P10", "1Z", "hello\tworld"))
        self.assertIsNone(edged.parse_msg("!MSG\tP10\ttoolong1\tx"))
        self.assertEqual(edged.parse_ack("!ACK\tP51\t1Z"), {"dst": "P51", "mid": "1Z"})

    def test_node_classes(self):
        self.assertEqual(edged.node_class("P01"), "vehicle")
        self.assertEqual(edged.node_class("P10"), "mask")
        self.assertEqual(edged.node_class("P50"), "mask")
        self.assertEqual(edged.node_class("RBB"), "relay")
        self.assertEqual(edged.node_class("F00"), "fan")
        self.assertEqual(edged.node_class("XIAO50"), "")


class StateTests(unittest.TestCase):
    def test_pos_tm_probe_land_in_state_and_events(self):
        s = edged.State("P10")
        s.apply(rx("!POS\tP21\t37.50566\t127.02139\t11\tP\t99\t3", ttl=2, src="P21"))
        s.apply(rx("!TM\tP50\t1791442900\tP\t1210\t+0900", src="P50"))
        s.apply(rx("!TX\tR1\t3\t-\t-\t-\t22", ttl=1, src="P51"))
        self.assertEqual(s.positions["P21"]["hops"], 1)
        self.assertEqual(s.clocks["P50"]["src"], "P")
        self.assertEqual(s.probes[0]["src"], "P51")
        self.assertEqual(s.probes[0]["hops"], 2)
        self.assertEqual([e["type"] for e in s.pending_events], ["pos", "tm", "probe"])
        self.assertEqual(s.snapshot()["lora_messages"], [])   # never chat

    def test_sos_shown_once_per_alarm_but_counted(self):
        s = edged.State("P10")
        for _ in range(3):
            s.apply(rx("!SOS\tP21\tA\t-\t-\t40\tTRAPPED 2F", src="P21"))
        self.assertEqual(s.sos["P21/A"]["copies"], 3)
        self.assertEqual([e["type"] for e in s.pending_events].count("sos"), 1)
        self.assertEqual(len([m for m in s.lora_messages if m["dir"] == "sys"]), 1)

    def test_msg_for_us_is_receipted_every_copy_and_shown_once(self):
        s = edged.State("P10")
        s.apply(rx("!MSG\tP10\t1Z\thi", src="P51", ttl=3))
        s.apply(rx("!MSG\tP10\t1Z\thi", src="P51", ttl=3))   # resend, new pktid
        self.assertEqual(len(s.amsg_ack_q), 2)
        self.assertEqual(s.amsg_ack_q[0]["ttl"], 1)          # direct, strong
        self.assertEqual(len(s.amsgs), 1)
        self.assertEqual(s.amsgs[0]["dir"], "rx")
        # a weak arrival gets relay cover on the receipt
        s.apply(rx("!MSG\tP10\t2A\tweak", src="P51", ttl=3, rssi=-101))
        self.assertEqual(s.amsg_ack_q[-1]["ttl"], 2)
        # someone else's message is overheard, never receipted
        s.apply(rx("!MSG\tP52\t1\tnot ours", src="P51"))
        self.assertEqual(len(s.amsg_ack_q), 3)
        self.assertEqual(s.amsgs[-1]["dir"], "heard")
        # receipts go out only after the hold
        self.assertEqual(s.amsg_tick(0.0), [])
        out = s.amsg_tick(1e12)
        self.assertEqual([l for l, _ in out][:2], ["!ACK\tP51\t1Z", "!ACK\tP51\t1Z"])

    def test_our_message_resends_then_gives_up_or_is_acked(self):
        s = edged.State("P10")
        mid = s.amsg_send("P51", "hello", 1000.0)
        self.assertEqual(mid, "1")
        with self.assertRaises(ValueError):
            s.amsg_send("P51", "x" * 41, 1000.0)
        first = s.amsg_tick(1000.0)
        self.assertEqual(first, [("!MSG\tP51\t1\thello", 3)])
        self.assertEqual(s.amsg_tick(1000.5), [])              # waiting one rtt
        t = 1000.0
        sends = 1
        for _ in range(6):
            t += 60
            sends += len(s.amsg_tick(t))
        self.assertEqual(sends, 3)
        self.assertEqual(s.amsg_out["1"]["state"], "undelivered")
        self.assertEqual(s.amsgs[0]["state"], "undelivered")
        # a late receipt still marks it delivered
        s.apply(rx("!ACK\tP10\t1", src="P51"))
        self.assertEqual(s.amsgs[0]["state"], "acked")
        self.assertEqual(s.amsgs[0]["ack_from"], "P51")

    def test_four_field_pong_records_the_far_end(self):
        s = edged.State("P10")
        import time
        s.ping_seq = 5
        s.ping_pending[5] = ("P51", time.time(), set())
        s.apply(rx("PONG\t5\tP51\t-88\t7", src="P51"))
        self.assertEqual(s.pongs[-1]["prssi"], -88)
        self.assertEqual(s.pongs[-1]["psnr"], 7)
        # a two-field PONG stays valid
        s.ping_pending[6] = ("P52", time.time(), set())
        s.apply(rx("PONG\t6\tP52", src="P52"))
        self.assertIsNone(s.pongs[-1]["prssi"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
