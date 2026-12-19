"""Offline tests of the demo sequencer. No serial ports are opened."""
import unittest
from demo_five import demo, SEQUENCE
from test_jog_five import Bench, IDLE, LATCHED, READY


def script(moves):
    lines = []
    for axis, steps in moves:
        plan = axis * 4096 + abs(steps)
        plan = plan if steps > 0 else -plan
        lines += [LATCHED.replace("online=0", "online=0"), IDLE, "OK MANUAL DOWN",
                  READY.replace("plan=12292", f"plan={plan}"), "OK DONE STEPS", LATCHED]
    return lines


class DemoTests(unittest.TestCase):
    def test_sequence_is_balanced_and_valid(self):
        for axis in range(1, 6):
            self.assertEqual(sum(s for a, s in SEQUENCE if a == axis), 0)
        self.assertEqual([a for a, _ in SEQUENCE][-1], 5)  # Cam moves last.

    def test_group_sequence_is_balanced(self):
        from demo_five import GROUP
        self.assertEqual(sum(s for _, s in GROUP), 0)
        self.assertTrue(all(a == 6 for a, _ in GROUP))

    def test_runs_all_moves_in_order(self):
        moves = [(1, 64), (1, -64), (5, 512)]
        bench = Bench(script(moves))
        demo(bench, moves, confirm=lambda: True, clock=bench.clock, log=lambda _: None, pause=0)
        arms = [c for c in bench.commands() if c.startswith(b"ARM")]
        self.assertEqual(arms, [b"ARM M1 +64", b"ARM M1 -64", b"ARM M5 +512"])

    def test_declined_sends_nothing(self):
        bench = Bench(script(SEQUENCE))
        with self.assertRaises(RuntimeError):
            demo(bench, confirm=lambda: False, clock=bench.clock, log=lambda _: None, pause=0)
        self.assertEqual(bench.writes, [])

    def test_failure_stops_the_demo(self):
        moves = [(1, 64), (1, -64)]
        lines = script(moves[:1]) + [IDLE, "OK MANUAL DOWN", "ERR REJECTED"]
        bench = Bench(lines)
        with self.assertRaises(RuntimeError):
            demo(bench, moves, confirm=lambda: True, clock=bench.clock, log=lambda _: None, pause=0)
        self.assertEqual(bench.commands()[-1], b"!")
        self.assertEqual(sum(c.startswith(b"ARM") for c in bench.commands()), 2)


if __name__ == "__main__":
    unittest.main()
