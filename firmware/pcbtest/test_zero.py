"""Offline tests of the zeroing tool. No serial port is opened."""
import unittest
import zero


class Port:
    def __init__(self):
        self.writes = []

    def write(self, data):
        self.writes.append(data)


class ZeroTests(unittest.TestCase):
    def drive(self, keys):
        it, jogs = iter(keys), []
        port = Port()
        moved = zero.run(port, keys=lambda: next(it), log=lambda _: None,
                         jog=lambda p, axis, steps, **kw: jogs.append((axis, steps)))
        return moved, jogs, port

    def test_directions_match_measured_signs(self):
        moved, jogs, _ = self.drive(list("adws") + ["2"] + list("adws") + list("zxq"))
        # M1/M3 + = clockwise, M2/M4 + = retract (all measured on the machine).
        self.assertEqual(jogs, [(1, -4), (1, 4), (2, -16), (2, 16),
                                (3, -4), (3, 4), (4, -16), (4, 16), (5, -32), (5, 32)])
        self.assertEqual(moved, {1: 0, 2: 0, 3: 0, 4: 0, 5: 0})

    def test_step_sizes_are_bounded(self):
        _, jogs, _ = self.drive(list("]]]]d[[[[[d") + ["q"])
        self.assertEqual(jogs, [(1, 64), (1, 4)])
        for swing, rack, cam in zero.SIZES:
            self.assertLessEqual(swing, 64)
            self.assertLessEqual(rack, 512)
            self.assertLessEqual(cam, 512)

    def test_stop_key_sends_raw_stop(self):
        moved, jogs, port = self.drive(["d", "!"])
        self.assertIsNone(moved)
        self.assertEqual(port.writes, [b"!"])

    def test_unknown_keys_do_nothing(self):
        _, jogs, port = self.drive(list("pk9 ") + ["q"])
        self.assertEqual(jogs, [])
        self.assertEqual(port.writes, [])

    def test_failed_jog_stops_machine(self):
        port = Port()

        def bad_jog(*a, **k):
            raise RuntimeError("Fault during jog (LINK_LOST)")
        it = iter(["d"])
        with self.assertRaises(RuntimeError):
            zero.run(port, keys=lambda: next(it), log=lambda _: None, jog=bad_jog)
        self.assertEqual(port.writes, [b"!"])


if __name__ == "__main__":
    unittest.main()
