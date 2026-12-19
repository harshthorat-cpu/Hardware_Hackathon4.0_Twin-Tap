"""Offline tests of the continuity helper. No serial port is opened."""
import unittest
from cont_five import watch
from test_jog_five import Bench, IDLE


class ContTests(unittest.TestCase):
    def test_beep_then_cont_on_and_reports(self):
        bench = Bench(["noise", IDLE, "OK BEEP", "OK CONT ON", "CONT OPEN RAW=4095",
                       "CONT SHORT RAW=3", "CONT OPEN RAW=4095"])
        seen = []
        watch(bench, clock=bench.clock, log=seen.append, seconds=1.0)
        self.assertEqual([d for _, d in bench.writes], [b"BEEP\n", b"CONT ON\n"])
        self.assertIn("CONT SHORT RAW=3", seen)

    def test_wrong_role_sends_nothing(self):
        bench = Bench(["FIVE B SAFE fault=0 plan=0 left=0 pins=00000 pos=UNKNOWN"])
        with self.assertRaises(RuntimeError):
            watch(bench, clock=bench.clock, log=lambda _: None, seconds=1.0)
        self.assertEqual(bench.writes, [])

    def test_refusal_is_raised(self):
        bench = Bench([IDLE, "ERR BUSY"])
        with self.assertRaises(RuntimeError):
            watch(bench, clock=bench.clock, log=lambda _: None, seconds=1.0)


if __name__ == "__main__":
    unittest.main()
