"""Offline tests of the combined jog host tool. No serial ports are opened."""
import unittest
from jog_five import jog, plan_for

IDLE = "FIVE A FAULT fault=1 online=1 bed=UNKNOWN token=00000000 plan=0 left=0 pins=00000 pos=UNKNOWN"
INDEXED = IDLE.replace("bed=UNKNOWN", "bed=MANUAL_DOWN")
ARMING = "FIVE A ARMING fault=1 online=1 bed=MANUAL_DOWN token=00000000 plan=12292 left=0 pins=00000 pos=UNKNOWN"
READY = "FIVE A READY fault=0 online=1 bed=MANUAL_DOWN token=1A2B3C4D plan=12292 left=0 pins=00000 pos=UNKNOWN"
WAIT = "FIVE A WAIT_ACK fault=0 online=1 bed=UNKNOWN token=00000000 plan=12292 left=0 pins=00000 pos=UNKNOWN"
RUNNING = "FIVE A RUNNING fault=0 online=1 bed=UNKNOWN token=00000000 plan=12292 left=0 pins=00000 pos=UNKNOWN"
LATCHED = "FIVE A FAULT fault=1 online=0 bed=UNKNOWN token=00000000 plan=0 left=0 pins=00000 pos=UNKNOWN"


class Bench:
    """Scripted master: each read returns one line and advances a fake clock."""

    def __init__(self, lines, step=0.02, gap=0):
        self.lines = list(lines)
        self.now = 0.0
        self.step = step
        self.gap = gap  # Empty reads between lines.
        self.idle = 0
        self.writes = []

    def clock(self):
        return self.now

    def read(self, size):
        self.now += self.step
        if self.lines and self.idle >= self.gap:
            self.idle = 0
            return (self.lines.pop(0) + "\r\n").encode()
        self.idle += 1
        return b""

    def write(self, data):
        self.writes.append((self.now, data))

    def commands(self):
        return [d.strip() for _, d in self.writes if d != b"~"]


def run(bench, axis=3, steps=4, confirm=True):
    return jog(bench, axis, steps, confirm=lambda a, s: confirm,
               clock=bench.clock, log=lambda _: None)


class JogTests(unittest.TestCase):
    def test_plan_encoding_and_caps(self):
        self.assertEqual(plan_for(1, 16), ("ARM M1 +16", 4112))
        self.assertEqual(plan_for(5, -1), ("ARM M5 -1", -20481))
        self.assertEqual(plan_for(2, -512), ("ARM M2 -512", -8704))
        self.assertEqual(plan_for(6, 1), ("ARM M6 +1", 24577))
        self.assertEqual(plan_for(6, -1), ("ARM M6 -1", -24577))
        for axis, steps in ((1, 65), (3, -65), (2, 513), (4, -513), (5, 513), (5, 0), (6, 2), (7, 1), (0, 1)):
            with self.assertRaises(ValueError):
                plan_for(axis, steps)

    def test_successful_jog(self):
        bench = Bench(["boot noise", IDLE, "OK MANUAL DOWN", INDEXED, ARMING, READY,
                       WAIT, RUNNING, "OK DONE STEPS", LATCHED], gap=3)
        run(bench)
        self.assertEqual(bench.commands(),
                         [b"INDEX DOWN_ZERO", b"ARM M3 +4", b"GO 1A2B3C4D", b"!"])
        times = [t for t, d in bench.writes]
        data = [d for _, d in bench.writes]
        arm, go = data.index(b"ARM M3 +4\n"), data.index(b"GO 1A2B3C4D\n")
        self.assertEqual(data[go - 1], b"~")  # Fresh beat right before GO.
        beats = [t for t, d in bench.writes[arm:go] if d == b"~"]
        self.assertTrue(beats and beats[0] - times[arm] < 0.25)
        self.assertLess(max(b - a for a, b in zip(beats, beats[1:])), 0.25)

    def test_negative_plan_matches(self):
        ready = READY.replace("plan=12292", "plan=-20481")
        bench = Bench([IDLE, "OK MANUAL DOWN", ready, "OK DONE STEPS", LATCHED])
        run(bench, axis=5, steps=-1)
        self.assertIn(b"ARM M5 -1", bench.commands())

    def test_wrong_role_sends_nothing(self):
        for banner in ("FIVE B SAFE fault=1 plan=0 left=0 pins=00000 pos=UNKNOWN",
                       "SIM A SAFE fault=0", "M1 A SAFE limit=56"):
            bench = Bench([banner])
            with self.assertRaises(RuntimeError):
                run(bench)
            self.assertEqual(bench.writes, [])

    def test_not_idle_sends_nothing(self):
        for line in (IDLE.replace("pins=00000", "pins=00010"),
                     READY):
            bench = Bench([line])
            with self.assertRaises(RuntimeError):
                run(bench)
            self.assertEqual(bench.writes, [])

    def test_waits_for_rediscovery(self):
        offline = IDLE.replace("online=1", "online=0")
        bench = Bench([offline, offline, IDLE, "OK MANUAL DOWN", READY, "OK DONE STEPS", LATCHED])
        run(bench)
        self.assertEqual(bench.commands()[0], b"INDEX DOWN_ZERO")
        bench = Bench([offline] * 3)
        with self.assertRaises(TimeoutError):
            run(bench)
        self.assertEqual(bench.writes, [])

    def test_silent_port_sends_nothing(self):
        bench = Bench([])
        with self.assertRaises(TimeoutError):
            run(bench)
        self.assertEqual(bench.writes, [])

    def test_declined_confirmation_sends_nothing(self):
        bench = Bench([IDLE])
        with self.assertRaises(RuntimeError):
            run(bench, confirm=False)
        self.assertEqual(bench.writes, [])

    def test_arm_rejected_stops_without_go(self):
        bench = Bench([IDLE, "OK MANUAL DOWN", "ERR REJECTED"])
        with self.assertRaises(RuntimeError):
            run(bench)
        self.assertEqual(bench.commands(), [b"INDEX DOWN_ZERO", b"ARM M3 +4", b"!"])

    def test_fault_while_arming_stops(self):
        lost = LATCHED.replace("fault=1", "fault=4")
        bench = Bench([IDLE, "OK MANUAL DOWN", ARMING, lost])
        with self.assertRaisesRegex(RuntimeError, "ACK_LOST"):
            run(bench)
        self.assertEqual(bench.commands()[-1], b"!")
        self.assertNotIn(b"GO", b" ".join(bench.commands()))

    def test_no_ready_times_out_and_stops(self):
        bench = Bench([IDLE, "OK MANUAL DOWN", ARMING])
        with self.assertRaises(TimeoutError):
            run(bench)
        self.assertEqual(bench.commands()[-1], b"!")

    def test_fault_during_jog_stops(self):
        lost = LATCHED.replace("fault=1", "fault=2")
        bench = Bench([IDLE, "OK MANUAL DOWN", READY, WAIT, RUNNING, lost])
        with self.assertRaisesRegex(RuntimeError, "LINK_LOST"):
            run(bench)
        self.assertEqual(bench.commands()[-1], b"!")

    def test_go_rejected_stops(self):
        bench = Bench([IDLE, "OK MANUAL DOWN", READY, "ERR REJECTED"])
        with self.assertRaises(RuntimeError):
            run(bench)
        self.assertEqual(bench.commands()[-1], b"!")

    def test_completion_must_release_pins(self):
        bad = LATCHED.replace("pins=00000", "pins=00100")
        bench = Bench([IDLE, "OK MANUAL DOWN", READY, "OK DONE STEPS", bad])
        with self.assertRaises(RuntimeError):
            run(bench)

    def test_io_error_without_done_fails(self):
        io = LATCHED.replace("fault=1", "fault=12")
        bench = Bench([IDLE, "OK MANUAL DOWN", READY, RUNNING, io])
        with self.assertRaisesRegex(RuntimeError, "IO_ERROR"):
            run(bench)

    def test_long_jog_keeps_beating(self):
        # A 512-step rack jog takes several seconds; beats must continue throughout.
        ready = READY.replace("plan=12292", "plan=8704")
        # 30 status lines 0.18 s apart: about 5.4 s of motion.
        bench = Bench([IDLE, "OK MANUAL DOWN", ready] + [RUNNING.replace("plan=12292", "plan=8704")] * 30
                      + ["OK DONE STEPS", LATCHED], gap=8)
        run(bench, axis=2, steps=512)
        data = bench.writes
        go = [i for i, (_, d) in enumerate(data) if d.startswith(b"GO ")][0]
        beats = [t for t, d in data[go:] if d == b"~"]
        self.assertGreater(beats[-1] - beats[0], 4.0)
        self.assertLess(max(b - a for a, b in zip(beats, beats[1:])), 0.25)

    def test_heartbeats_stop_after_done(self):
        bench = Bench([IDLE, "OK MANUAL DOWN", READY, "OK DONE STEPS", LATCHED], gap=10)
        run(bench)
        done_time = bench.now - 11 * bench.step  # Approximate time DONE was read.
        late = [t for t, d in bench.writes if d == b"~" and t > done_time + 0.05]
        self.assertEqual(late, [])


if __name__ == "__main__":
    unittest.main()
