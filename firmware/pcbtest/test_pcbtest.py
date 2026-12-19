"""Offline tests: Gerber parsing, connectivity, kinematics, planning and the runner.
No serial port is opened. Run from this folder: python -B -m unittest -v test_pcbtest
"""
import math
import unittest

import gerber
import machine
import netlist
import plan
import run

TOP = """G04 synthetic KiCad-style top copper*
%FSLAX46Y46*%
%MOMM*%
%TA.AperFunction,SMDPad,CuDef*%
%ADD10R,1.500000X1.500000*%
%TD*%
%TA.AperFunction,ViaPad*%
%ADD11C,0.800000*%
%TD*%
%ADD12C,0.250000*%
%ADD13RoundRect,0.250000X-0.625000X-0.400000X0.625000X-0.400000X0.625000X0.400000X-0.625000X0.400000X0*%
G01*
D10*
X-10000000Y0D03*
X10000000Y0D03*
X-10000000Y5000000D03*
D13*
X10000000Y5000000D03*
D12*
X-10000000Y0D02*
X10000000Y0D01*
D11*
X0Y-5000000D03*
G36*
X-12000000Y-8000000D02*
X-8000000Y-8000000D01*
X-8000000Y-6000000D01*
X-12000000Y-6000000D01*
X-12000000Y-8000000D01*
G37*
M02*
"""

BOTTOM = """%FSLAX46Y46*%
%MOMM*%
%ADD10C,1.500000*%
%ADD11C,0.300000*%
D10*
X-10000000Y5000000D03*
X10000000Y5000000D03*
D11*
X-10000000Y5000000D02*
G03X10000000Y5000000I10000000J0D01*
M02*
"""

DRILL = """M48
METRIC,TZ
T1C0.800
%
G90
T1
X-10.0Y5.0
X10.0Y5.0
M30
"""


def ipc_line(code, net, ref, pin, access, x, y, w, h):
    return f"{code}{net:<14}   {ref:<6}-{pin:<4}   A0{access}X{x:+07d}Y{y:+07d}X{w:04d}Y{h:04d}R000 S2"


IPC = "\n".join([
    "C  IPC-D-356 synthetic",
    "P  UNITS CUST 0",
    ipc_line("327", "GND", "R1", "1", 1, -3937, 0, 590, 590),     # (-10, 0) mm
    ipc_line("327", "GND", "R2", "1", 1, 3937, 0, 590, 590),      # (10, 0) mm
    ipc_line("327", "VCC", "R1", "2", 1, -3937, 1969, 590, 590),  # (-10, 5) mm
    ipc_line("327", "VCC", "U1", "4", 2, 3937, 1969, 590, 590),   # bottom only: excluded
    ipc_line("317", "N/C", "J1", "1", 0, 0, 0, 590, 590),
    "999",
])


class GerberTests(unittest.TestCase):
    def test_flashes_draws_regions_units(self):
        layer = gerber.parse_gerber(TOP)
        self.assertEqual(len(layer.flashes), 5)
        self.assertEqual(len(layer.draws), 1)
        self.assertEqual(len(layer.regions), 1)
        x, y, shape, func = layer.flashes[0]
        self.assertAlmostEqual(x, -10.0)
        self.assertEqual(shape, ("R", 1.5, 1.5))
        self.assertEqual(layer.flashes[3][2][0], "R")              # RoundRect macro
        self.assertAlmostEqual(layer.flashes[3][2][1], 1.75)
        self.assertIn("ViaPad", layer.flashes[4][3])

    def test_inch_trailing_zero_and_arc(self):
        text = "%FSTAX24Y24*%\n%MOIN*%\n%ADD10C,0.01*%\nD10*\nX01Y0D02*\nG03X-01Y0I-01J0D01*\nM02*\n"
        layer = gerber.parse_gerber(text)
        self.assertGreater(len(layer.draws), 5)                    # Arc approximated
        self.assertAlmostEqual(layer.draws[0][0], 25.4)            # 1 inch
        self.assertAlmostEqual(layer.draws[-1][2], -25.4)
        top = max(d[3] for d in layer.draws)
        self.assertAlmostEqual(top, 25.4, delta=0.5)               # Upper half-circle

    def test_excellon(self):
        holes = gerber.parse_excellon(DRILL)
        self.assertEqual(holes, [(-10.0, 5.0, 0.8), (10.0, 5.0, 0.8)])

    def test_clear_polarity_reported(self):
        text = "%FSLAX46Y46*%\n%MOMM*%\n%ADD10C,1*%\n%LPC*%\nD10*\nX0Y0D03*\n%LPD*%\nX1000000Y0D03*\nM02*\n"
        layer = gerber.parse_gerber(text)
        self.assertEqual(len(layer.flashes), 1)
        self.assertTrue(any("clear-polarity" in w for w in layer.warnings))


class NetTests(unittest.TestCase):
    def test_single_layer_connectivity(self):
        pads, _ = netlist.pads_from_copper(gerber.parse_gerber(TOP))
        self.assertEqual(len(pads), 4)                             # Via excluded
        net = {(round(p.x), round(p.y)): p.net for p in pads}
        self.assertEqual(net[(-10, 0)], net[(10, 0)])              # Joined by the trace
        self.assertNotEqual(net[(-10, 5)], net[(10, 5)])
        self.assertNotEqual(net[(-10, 0)], net[(-10, 5)])

    def test_vias_join_layers(self):
        pads, warnings = netlist.pads_from_copper(
            gerber.parse_gerber(TOP), gerber.parse_gerber(BOTTOM), gerber.parse_excellon(DRILL))
        net = {(round(p.x), round(p.y)): p.net for p in pads}
        self.assertEqual(net[(-10, 5)], net[(10, 5)])              # Bottom arc + plated holes
        self.assertNotEqual(net[(-10, 0)], net[(-10, 5)])
        self.assertFalse(any("drill" in w for w in warnings))

    def test_bottom_without_drill_warns(self):
        _, warnings = netlist.pads_from_copper(gerber.parse_gerber(TOP), gerber.parse_gerber(BOTTOM))
        self.assertTrue(any("drill" in w for w in warnings))

    def test_ipc356(self):
        pads, _ = netlist.pads_from_ipc356(IPC)
        self.assertEqual([p.name for p in pads], ["R1.1", "R2.1", "R1.2"])
        self.assertAlmostEqual(pads[1].x, 10.0, places=2)
        self.assertEqual(pads[0].net, pads[1].net)

    def test_ipc356_side_round_pads_vias_names(self):
        lines = ["P  UNITS CUST 0",
                 "317GND              R2    -2    D0315PA00X+062879Y-038797X0591Y0000R180S0",
                 "317NET-(J2-PIN_1)   VIA        MD0118PA00X+067972Y-045079X0236Y0000R000S-1",
                 "327NET-(BT1-+)      BT1   -1          A02X+054656Y-042884X0984Y2008R000S1",
                 "327NET-(BT1-+)      BT1   -1          A02X+063671Y-042884X0984Y2008R000S1",
                 "327NET-(D1-K)       D1    -1          A01X+068307Y-041161X0374Y0689R270S1",
                 "999"]
        text = "\n".join(lines)
        top, _ = netlist.pads_from_ipc356(text, side="top")
        self.assertEqual([p.name for p in top], ["R2.2", "D1.1"])       # A00 + A01 only
        self.assertAlmostEqual(top[0].h, top[0].w)                      # Y0000 = round
        bottom, _ = netlist.pads_from_ipc356(text, side="bottom")
        self.assertEqual([p.name for p in bottom], ["R2.2", "BT1.1", "BT1.1#2"])
        vias, _ = netlist.pads_from_ipc356(text, min_pad=0.5, side="top", include_vias=True)
        self.assertIn("VIA", [p.name for p in vias])

    def test_place_centres_and_mirrors(self):
        pads = [netlist.Pad("a", "N", 10, 20, 1, 1), netlist.Pad("b", "N", 30, 24, 1, 1)]
        self.assertEqual(plan.place(pads, "bottom"), (20.0, 22.0))
        self.assertEqual([(p.x, p.y) for p in pads], [(10.0, -2.0), (-10.0, 2.0)])

    def test_touch_primitives(self):
        sq = netlist.flash_shape(0, 0, ("R", 2, 2))
        self.assertTrue(netlist.touches(sq, netlist.Shape(cap=((1.2, 0), (3, 0), 0.25))))
        self.assertFalse(netlist.touches(sq, netlist.Shape(cap=((1.3, 0), (3, 0), 0.25))))
        self.assertTrue(netlist.touches(sq, netlist.flash_shape(1.9, 1.9, ("R", 2, 2))))
        self.assertFalse(netlist.touches(sq, netlist.flash_shape(2.1, 0, ("C", 0.1, 0.1))))


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.cfg = machine.load(None)
        self.kin = machine.Kinematics(self.cfg)

    def test_cad_zero_pose_is_zero_steps(self):
        self.assertEqual(self.kin.ik("left", -10.0, -10.0), {1: 0, 2: 0})
        self.assertEqual(self.kin.ik("right", 10.0, 10.0), {3: 0, 4: 0})

    def test_straight_ahead(self):
        t = self.kin.ik("left", -10.0, 0.0)          # 8.615 deg anticlockwise of zero
        self.assertEqual(t[1], -round(8.615 * self.cfg["swing_steps_per_deg"]))
        self.assertEqual(t[2], round((66.753 - 66.0) * self.cfg["rack_steps_per_mm"]))  # retract

    def test_swing_signs_mirror(self):
        left = self.kin.ik("left", -10.0, 5.0)
        right = self.kin.ik("right", 10.0, -5.0)    # Point-symmetric target
        self.assertLess(left[1], 0)                  # Anticlockwise; M1 + is clockwise
        self.assertLess(right[3], 0)                 # Anticlockwise; M3 + is clockwise too
        self.assertEqual(left[1], right[3])
        self.assertEqual(left[2], right[4])

    def test_limits(self):
        with self.assertRaises(machine.Unreachable):
            self.kin.ik("left", -10.0, 19.0)                       # 16 deg > 15
        with self.assertRaises(machine.Unreachable):
            self.kin.ik("left", 40.0, 0.0)                         # Off the bed
        with self.assertRaises(machine.Unreachable):
            self.kin.plan_pair(0.0, 0.0, 5.0, 0.0)                 # Tips too close
        with self.assertRaises(machine.Unreachable):
            self.kin.ik("left", math.nan, 0.0)
        self.kin.ik("left", 30.0, 0.0)                             # Far reach, still engaged

    def test_registration(self):
        self.cfg["board"] = {"origin": [1.0, 2.0], "rotation_deg": 90.0, "mirror_x": False}
        mx, my = machine.Kinematics(self.cfg).board_to_machine(3.0, 0.0)
        self.assertAlmostEqual(mx, 1.0)
        self.assertAlmostEqual(my, 5.0)


class PlanTests(unittest.TestCase):
    def test_plan_and_gcode_roundtrip(self):
        import tempfile, os
        pads, warnings = netlist.pads_from_copper(gerber.parse_gerber(TOP))
        cfg = machine.load(None)
        tests, skipped = plan.plan(pads, cfg)
        self.assertEqual([t[0] for t in tests], ["M20", "M21", "M21", "M21"])  # 3 nets -> 3 net pairs
        for _, left, right in tests:
            self.assertGreaterEqual(right.x - left.x, cfg["min_tip_gap"])
        nets = [frozenset((t[1].net, t[2].net)) for t in tests if t[0] == "M21"]
        self.assertEqual(len(set(nets)), 3)
        self.assertEqual(skipped, [])
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "job.gcode")
            plan.write_gcode(path, tests, ["top.gbr"], cfg, warnings)
            with open(path, encoding="utf-8") as f:
                program = run.parse_gcode(f.read())
        self.assertEqual(program[0][:2], ("M20", 1))
        self.assertEqual(program[-1], ("M30",))

    def test_spanning_forest_avoids_close_pairs(self):
        P = netlist.Pad
        # One net in a row: the nearest neighbours are too close for the tips,
        # but every pad can still be linked through reachable pairs.
        pads = [P("a", "N", -16, 0, 1, 1), P("b", "N", -8, 0, 1, 1),
                P("c", "N", 4, 0, 1, 1), P("d", "N", 12, 0, 1, 1)]
        tests, skipped = plan.plan(pads, machine.load(None))
        self.assertEqual(len(tests), 3)                           # n - 1 links
        self.assertEqual(skipped, [])
        linked = {p.name for _, l, r in tests for p in (l, r)}
        self.assertEqual(linked, {"a", "b", "c", "d"})

    def test_unlinkable_pad_reported(self):
        P = netlist.Pad
        pads = [P("a", "N", -16, 0, 1, 1), P("b", "N", 12, 0, 1, 1), P("c", "N", 0, 23.5, 1, 1)]
        tests, skipped = plan.plan(pads, machine.load(None))
        self.assertEqual(len(tests), 1)
        self.assertTrue(any("c cannot be linked" in s[3] for s in skipped))

    def test_gcode_rejects_unknown(self):
        with self.assertRaises(ValueError):
            run.parse_gcode("G1 X10\n")
        with self.assertRaises(ValueError):
            run.parse_gcode("M20 1 0 0 1\n")


class FakeHardware:
    """Records moves and answers SENSE from a scenario: reading(lifted, try_no)."""

    def __init__(self, reading, cfg):
        self.reading, self.cfg = reading, cfg
        self.pos = {a: 0 for a in run.AXES}
        self.moves, self.lifts = [], 0

    def move(self, axis, steps):
        cam = self.cfg["cam"]
        if axis != cam["axis"]:
            assert self.pos[cam["axis"]] % cam["rev_steps"] == 0, "arm moved with the bed up"
        if axis == cam["axis"] and self.pos[axis] % cam["rev_steps"] == 0:
            self.lifts += 1
        self.pos[axis] += steps
        self.moves.append((axis, steps))

    def sense(self):
        cam = self.cfg["cam"]
        lifted = self.pos[cam["axis"]] % cam["rev_steps"] != 0
        return self.reading(lifted, self.lifts)

    def pause(self, ms):
        pass

    def stop(self):
        pass


def scenario(when_lifted, idle=4095):
    return lambda lifted, n: (when_lifted(n) if callable(when_lifted) else when_lifted) if lifted else idle


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.cfg = machine.load(None)

    def runner(self, reading, **kw):
        hw = FakeHardware(reading, self.cfg)
        return hw, run.Runner(hw, self.cfg, log=lambda _: None, **kw)

    def test_continuity_pass(self):
        hw, r = self.runner(scenario(0))
        res = r.run([("M20", 1, -10.0, 0.0, 10.0, 0.0)])
        self.assertEqual(res[0][2:], ("PASS", 0, 1))
        self.assertTrue(r.bed_down())

    def test_open_is_retried_once(self):
        hw, r = self.runner(scenario(4095))
        res = r.run([("M20", 1, -10.0, 0.0, 10.0, 0.0)])
        self.assertEqual(res[0][2], "OPEN_SUSPECT")
        self.assertEqual(res[0][4], 2)
        self.assertEqual(hw.lifts, 2)

    def test_open_then_contact_passes(self):
        hw, r = self.runner(scenario(lambda n: 4095 if n == 1 else 10))
        self.assertEqual(r.run([("M20", 1, -10.0, 0.0, 10.0, 0.0)])[0][2:], ("PASS", 10, 2))

    def test_isolation_results(self):
        _, r = self.runner(scenario(5))
        self.assertEqual(r.run([("M21", 1, -10.0, 0.0, 10.0, 0.0)])[0][2], "SHORT")
        _, r = self.runner(scenario(4095))
        res = r.run([("M21", 1, -10.0, 0.0, 10.0, 0.0)])[0]
        self.assertEqual(res[2:], ("ISOLATED_UNVERIFIED", 4095, 1))   # Never retried

    def test_in_between_is_retest(self):
        _, r = self.runner(scenario(2000))
        self.assertEqual(r.run([("M20", 1, -10.0, 0.0, 10.0, 0.0)])[0][2], "RETEST")

    def test_closed_before_lift_stops(self):
        hw, r = self.runner(lambda lifted, n: 0)
        with self.assertRaises(run.MachineError):
            r.run([("M20", 1, -10.0, 0.0, 10.0, 0.0)])
        self.assertEqual(hw.moves, [])                               # Nothing moved

    def test_unreachable_moves_nothing(self):
        hw, r = self.runner(scenario(0))
        res = r.run([("M20", 1, -10.0, 19.0, 10.0, 0.0)])
        self.assertEqual(res[0][2], "UNREACHABLE")
        self.assertEqual(hw.moves, [])

    def test_backlash_approach_and_park(self):
        hw, r = self.runner(scenario(0))
        r.run([("M20", 1, -10.0, 5.0, 10.0, 5.0), ("M30",)])
        # M1 had to go negative: overshoot by the backlash, then come back +backlash.
        m1 = [s for a, s in hw.moves if a == 1]
        lash = self.cfg["backlash_steps"]["1"]
        self.assertEqual(m1[1], lash)
        self.assertEqual(m1[0], r.kin.ik("left", -10.0, 5.0)[1] - lash)
        self.assertTrue(all(r.pos[a] == 0 for a in (1, 2, 3, 4)))  # Arms parked at zero
        self.assertEqual(r.pos[5], 4096)                           # Cam one full turn: down

    def test_arms_refuse_when_bed_up(self):
        _, r = self.runner(scenario(0))
        r.pos[5] = 2048
        with self.assertRaises(run.MachineError):
            r.move_arms({1: 0, 2: 0, 3: 0, 4: 0})

    def test_dry_run_never_lifts_or_senses(self):
        prompts = []
        hw, r = self.runner(lambda lifted, n: self.fail("sensed in dry run"),
                            dry_run=True, confirm=prompts.append)
        res = r.run([("M20", 1, -10.0, 0.0, 10.0, 0.0)])
        self.assertEqual(res[0][2], "DRY_RUN")
        self.assertEqual(hw.lifts, 0)
        self.assertEqual(len(prompts), 1)

    def test_serial_machine_chunks_moves(self):
        calls = []
        sm = run.SerialMachine.__new__(run.SerialMachine)
        sm._jog = lambda port, axis, steps, **kw: calls.append((axis, steps))
        sm.port, sm.caps, sm.log = None, self.cfg["jog_caps"], lambda _: None
        sm.move(2, -1300)
        sm.move(1, 150)
        self.assertEqual(calls, [(2, -512), (2, -512), (2, -276), (1, 64), (1, 64), (1, 22)])


if __name__ == "__main__":
    unittest.main()
