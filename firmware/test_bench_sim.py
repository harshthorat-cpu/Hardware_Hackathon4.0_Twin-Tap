"""Offline tests of the Phase 2 USB bench tool. No serial ports are opened."""
import unittest
from bench_sim import exercise


class Transcript:
    def __init__(self, lines):
        self.lines = iter(lines)
        self.commands = []

    def readline(self):
        return (next(self.lines) + "\r\n").encode()

    def write(self, command):
        self.commands.append(command)


class BenchTests(unittest.TestCase):
    def test_round_trip_and_faults(self):
        port = Transcript([
            "SIM A SAFE fault=0 session=00000000",
            "SIM A FAULT fault=1 valid=0 session=00000000",
            "SIM A FAULT fault=1 valid=0 session=000000AB",
            "SIM A READY valid=1 pos=0",
            "SIM A RUNNING valid=1 pos=0",
            "SIM DONE",
            "SIM A READY valid=1 pos=50",
            "SIM A RUNNING valid=1 pos=50",
            "SIM DONE",
            "SIM A READY valid=1 pos=0",
            "SIM A FAULT fault=3 valid=0 session=00000000",
            "SIM A FAULT fault=3 valid=0 session=000000AC",
            "SIM A READY valid=1 pos=0",
            "SIM A RUNNING valid=1 pos=0",
            "SIM A FAULT fault=1 valid=0 session=00000000",
        ])
        exercise(port)
        self.assertIn(b"~", port.commands)
        self.assertEqual([b.strip() for b in port.commands if b != b"~"],
                         [b"!", b"SIM ARM", b"SIM +50", b"SIM -50",
                          b"SIM ARM", b"SIM +50", b"!", b"!"])

    def test_rejection_stops(self):
        port = Transcript(["SIM A SAFE fault=0", "SIM A FAULT fault=1 valid=0 session=000000AB",
                           "ERR REJECTED"])
        with self.assertRaises(RuntimeError):
            exercise(port)
        self.assertEqual(port.commands[-1], b"!")

    def test_wrong_role_sends_nothing(self):
        port = Transcript(["SIM B SAFE fault=0", "ERR WRONG ROLE"])
        with self.assertRaises(RuntimeError):
            exercise(port)
        self.assertEqual(port.commands, [])


if __name__ == "__main__":
    unittest.main()
