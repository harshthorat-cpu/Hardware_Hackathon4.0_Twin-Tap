"""Offline tests of the read-only sense tool. No serial ports are opened."""
import unittest
from sense_five import watch
from test_jog_five import Bench, IDLE

SENSE = "SENSE L=FLOAT R=HIGH RAW=3350 MV=2690 SPREAD=12"


class SenseTests(unittest.TestCase):
    def test_only_sense_queries_after_banner(self):
        bench = Bench(["noise", IDLE, SENSE, SENSE, SENSE])
        seen = watch(bench, 1.0, clock=bench.clock, log=lambda _: None)
        self.assertEqual(seen, [SENSE] * 3)
        self.assertTrue(bench.writes)
        self.assertEqual({d for _, d in bench.writes}, {b"SENSE\n"})

    def test_wrong_role_sends_nothing(self):
        bench = Bench(["FIVE B SAFE fault=0 plan=0 left=0 pins=00000 pos=UNKNOWN"])
        with self.assertRaises(RuntimeError):
            watch(bench, 1.0, clock=bench.clock, log=lambda _: None)
        self.assertEqual(bench.writes, [])

    def test_silent_port_sends_nothing(self):
        bench = Bench([])
        with self.assertRaises(TimeoutError):
            watch(bench, 1.0, clock=bench.clock, log=lambda _: None)
        self.assertEqual(bench.writes, [])


if __name__ == "__main__":
    unittest.main()
