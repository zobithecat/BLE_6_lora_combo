"""Vehicle plane (!CAR, PROTOCOL.md v1.23 §5) on the P10 edge daemon."""
import unittest

import edged

BEACON = "!CAR\tP01\tPH\t61.2\t48\t-\t3905\t1234\t3"
MSG = "I: message [-71 dBm / 9 dB / ttl 2]: "


def feed(state, text, ttl=2, rssi=-71):
    ev = edged.parse_line(f"I: message [{rssi} dBm / 9 dB / ttl {ttl}]: {text}")
    assert ev is not None and ev["type"] == "lora_message", ev
    state.apply(ev)
    return ev


class CarTests(unittest.TestCase):
    def test_parse_fields(self):
        c = edged.parse_car(BEACON)
        self.assertEqual(c["id"], "P01")
        self.assertTrue(c["parked"])
        self.assertTrue(c["hot"])
        self.assertFalse(c["low"])
        self.assertEqual(c["temp"], 61.2)
        self.assertEqual(c["hum"], 48.0)
        self.assertIsNone(c["hpa"])          # '-' is not measured, never 0
        self.assertEqual(c["vbat_mv"], 3905)
        self.assertEqual(c["pct"], 64)        # 3870..3910 -> 60..65
        self.assertEqual(c["up_s"], 1234)
        self.assertEqual(c["nbr"], 3)

    def test_lipo_table_edges(self):
        self.assertEqual(edged.lipo_pct(4300), 100)
        self.assertEqual(edged.lipo_pct(4200), 100)
        self.assertEqual(edged.lipo_pct(2850), 0)
        self.assertEqual(edged.lipo_pct(2500), 0)
        # CAR01's measured end: hours near 3.37 V, dead 25 min after 3.2 V
        self.assertLessEqual(edged.lipo_pct(3371), 8)
        self.assertLessEqual(edged.lipo_pct(3200), 4)
        self.assertEqual(edged.lipo_pct(2806), 0)
        # monotonic, no step up on the way down
        pcts = [edged.lipo_pct(mv) for mv in range(4200, 2800, -10)]
        self.assertEqual(pcts, sorted(pcts, reverse=True))

    def test_unknown_flag_and_trailing_field(self):
        c = edged.parse_car("!CAR\tP01\tDXL\t25\t40\t-\t-\t10\t0\tFUTURE\tMORE")
        self.assertFalse(c["parked"])
        self.assertTrue(c["low"])
        self.assertFalse(c["hot"])
        self.assertIsNone(c["vbat_mv"])
        self.assertIsNone(c["pct"])

    def test_short_line_rejected(self):
        self.assertIsNone(edged.parse_car("!CAR\tP01\tP\t25"))

    def test_state_hops_chat_and_neighbour(self):
        s = edged.State("P10")
        feed(s, BEACON, ttl=2)
        snap = s.snapshot()
        car = snap["cars"]["P01"]
        self.assertEqual(car["hops"], 1)       # fixed ttl 3 origin, arrived 2
        self.assertEqual(car["beacons"], 1)
        self.assertEqual(snap["lora_messages"], [])   # never enters the chat
        self.assertIn("P01", snap["lora_neighbours"])  # asleep still counts as heard
        self.assertEqual(edged.hop_label(BEACON, 2), "1hop")

    def test_first_sighting_is_not_an_event(self):
        s = edged.State("P10")
        feed(s, BEACON)
        kinds = [e["type"] for e in s.pending_events]
        self.assertNotIn("car_in", kinds)
        self.assertNotIn("car_out", kinds)
        self.assertIn("car_hot", kinds)       # H seen for the first time

    def test_transitions_and_hot_once(self):
        s = edged.State("P10")
        feed(s, BEACON)
        s.pending_events.clear()
        feed(s, BEACON)                        # still parked, still hot
        self.assertEqual(sorted(e["type"] for e in s.pending_events), ["car", "car_vbat"])
        s.pending_events.clear()
        feed(s, "!CAR\tP01\tD\t30\t40\t-\t4150\t20\t2")
        self.assertIn("car_out", [e["type"] for e in s.pending_events])
        s.pending_events.clear()
        feed(s, "!CAR\tP01\tP\t30\t40\t-\t4100\t25\t2")
        self.assertIn("car_in", [e["type"] for e in s.pending_events])
        log = s.snapshot()["cars"]["P01"]["log"]
        self.assertEqual([x["event"] for x in log], ["out", "in"])

    def test_car_is_not_a_stream_announce(self):
        # §8a: a beacon-class frame must not reserve the channel or look
        # like an inbound pull / someone else's reply.
        self.assertEqual(edged.nav_seconds(BEACON, 3), 0.0)
        self.assertIsNone(edged.overheard_key(BEACON))
        self.assertEqual(edged.request_meta(BEACON, "P10"), (True, False, None))



class BackfillTests(unittest.TestCase):
    def test_rebuild_from_jsonl(self):
        import json, os, tempfile
        rows = [
            {"type": "lora_message", "text": "!CAR\tP01\tP\t26.6\t44.9\t-\t4009\t100\t1",
             "ttl": 3, "rssi": -52, "ts": "2026-09-28T17:18:32+0900"},
            {"type": "lora_beacon", "id": "CAR01", "ts": "2026-09-28T17:18:40+0900"},
            {"type": "lora_message", "text": "!CAR\tP01\tD\t26.7\t45.1\t-\t4017\t135\t2",
             "ttl": 2, "rssi": -43, "ts": "2026-09-28T17:19:07+0900"},
        ]
        with tempfile.NamedTemporaryFile("w", suffix=".jsonl", delete=False) as fh:
            for r in rows:
                fh.write(json.dumps(r, ensure_ascii=False) + "\n")
        s = edged.State("P10")
        try:
            self.assertEqual(edged.cars_backfill(s, fh.name), 2)
        finally:
            os.unlink(fh.name)
        car = s.cars["P01"]
        self.assertFalse(car["parked"])
        self.assertEqual(car["beacons"], 2)
        self.assertEqual(car["hops"], 1)
        self.assertEqual([x["event"] for x in car["log"]], ["out"])
        self.assertEqual(s.pending_events, [])   # replay emits nothing
        import datetime
        want = datetime.datetime.fromisoformat("2026-09-28T17:19:07+0900").timestamp()
        self.assertEqual(car["ts"], want)        # the beacon's time, not now


class AliasTests(unittest.TestCase):
    def test_pong_teaches_alias_and_hb_keeps_driving_car_fresh(self):
        import time
        s = edged.State("P10")
        feed(s, "!CAR\tP01\tD\t26.7\t45.1\t-\t4017\t135\t2", ttl=3)
        s.ping_pending[7] = ("P01", time.time(), set())
        feed(s, "PONG\t7\tCAR01", ttl=3)
        s.resolve_pongs(time.time() + 20)
        self.assertEqual(s.car_alias, {"CAR01": "P01"})
        s.cars["P01"].pop("hb_ts", None)
        s.apply(edged.parse_line('I: <<< beacon from "CAR01" (reported rssi -16 dBm)'))
        self.assertIn("hb_ts", s.cars["P01"])
        self.assertEqual(s.cars["P01"]["hb_rssi"], -16)
        # a sleeping car's !CAR now refreshes the CAR01 row, not a new P01 row
        feed(s, BEACON)
        self.assertIn("CAR01", s.lora_neighbours)
        self.assertNotIn("P01", s.lora_neighbours)

    def test_unsolicited_pong_teaches_nothing(self):
        s = edged.State("P10")
        feed(s, "PONG\t9\tE01", ttl=3)
        self.assertEqual(s.car_alias, {})

    def test_two_answers_teach_nothing(self):
        # 2026-09-29: the fan (FAN1) answered a wake-up meant for P01 with
        # the same seq, and was learned as the car.
        import time
        s = edged.State("P10")
        s.car_alias = {"CAR01": "P01"}
        s.ping_pending[3] = ("P01", time.time(), set())
        feed(s, "PONG\t3\tFAN1", ttl=3)
        feed(s, "PONG\t3\tCAR01", ttl=3)
        s.resolve_pongs(time.time() + 20)
        self.assertEqual(s.car_alias, {"CAR01": "P01"})

    def test_lone_wrong_answer_does_not_replace_the_car(self):
        # The car is out of range and only the fan answers: one answer, but
        # the wrong one. A car keeps the name it was first learned under.
        import time
        s = edged.State("P10")
        s.car_alias = {"CAR01": "P01"}
        s.ping_pending[4] = ("P01", time.time(), set())
        feed(s, "PONG\t4\tFAN1", ttl=3)
        s.resolve_pongs(time.time() + 20)
        self.assertEqual(s.car_alias, {"CAR01": "P01"})


class BatteryTests(unittest.TestCase):
    def test_min_voltage_parked_only_and_silence_record(self):
        s = edged.State("P10")
        s.note_car({"text": "!CAR\tP01\tP\t20\t40\t-\t3700\t10\t1", "ttl": 2, "rssi": -84}, 1000.0)
        s.note_car({"text": "!CAR\tP01\tD\t20\t40\t-\t3500\t20\t1", "ttl": 2, "rssi": -84}, 1100.0)
        s.note_car({"text": "!CAR\tP01\tP\t20\t40\t-\t3590\t30\t1", "ttl": 2, "rssi": -84}, 1200.0)
        c = s.cars["P01"]
        self.assertEqual(c["vmin"], 3590)                  # the D reading is ignored
        s.check_cars(1200.0 + 500)
        self.assertNotIn("silent_since", [k for k, v in c.items() if v])  # not yet
        s.check_cars(1200.0 + s.CAR_SILENT_S + 1)
        c = s.cars["P01"]
        self.assertEqual(c["silent_since"], 1200.0)
        self.assertEqual(c["deaths"][-1]["last_mv"], 3590)
        self.assertIn("car_silent", [e["type"] for e in s.pending_events])
        s.pending_events.clear()
        s.note_car({"text": "!CAR\tP01\tP\t20\t40\t-\t3900\t5\t1", "ttl": 3, "rssi": -50}, 9000.0)
        self.assertIn("car_back", [e["type"] for e in s.pending_events])
        self.assertIsNone(s.cars["P01"]["silent_since"])
        self.assertEqual(s.cars["P01"]["deaths"][-1]["back_mv"], 3900)

    def test_driving_car_is_never_silent(self):
        s = edged.State("P10")
        s.note_car({"text": "!CAR\tP01\tD\t20\t40\t-\t4100\t10\t1", "ttl": 3, "rssi": -50}, 0.0)
        s.check_cars(100000.0)
        self.assertFalse(s.cars["P01"].get("silent_since"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
