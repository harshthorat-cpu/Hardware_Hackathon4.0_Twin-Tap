"""Offline tests of two-pad registration. No hardware."""
import math
import random
import unittest

import machine
import register


def steps_for(cfg, side, theta0, r0, target):
    """Inverse of register.tip: steps that put this arm's tip on target."""
    (px, py), ks, kr = register._arm_consts(cfg, side)
    th = math.atan2(target[1] - py, target[0] - px)
    r = math.hypot(target[0] - px, target[1] - py)
    d = (th - theta0 + math.pi) % (2 * math.pi) - math.pi
    return round(d / ks), round((r - r0) / kr)


class RegisterTests(unittest.TestCase):
    def setUp(self):
        self.cfg = machine.load(None)

    def scenario(self, truth, refs, noise=0.0, rng=None):
        th = {"left": math.radians(truth["thL"]), "right": math.radians(truth["thR"])}
        r0 = {"left": truth["rL"], "right": truth["rR"]}
        touches = []
        for side in ("left", "right"):
            for b in refs:
                g = register.board_point(truth["tx"], truth["ty"], math.radians(truth["phi"]), *b)
                if rng:
                    g = (g[0] + rng.gauss(0, noise), g[1] + rng.gauss(0, noise))
                sw, rk = steps_for(self.cfg, side, th[side], r0[side], g)
                touches.append((side, b, sw, rk))
        return touches

    def test_recovers_placement_and_arm_zeros(self):
        # Exact (fractional) steps: the solver must be exact.
        global steps_for
        truth = {"thL": 23.0, "rL": 55.0, "thR": 150.0, "rR": 80.0, "tx": 2.5, "ty": -1.5, "phi": 4.0}
        refs = [(-17.0, -8.0), (17.0, -8.0), (0.0, 8.0)]
        saved = steps_for
        steps_for = lambda cfg, side, th, r0, g: register._exact_steps(cfg, side, th, r0, g)
        try:
            sol = register.solve(self.cfg, self.scenario(truth, refs))
        finally:
            steps_for = saved
        self.assertAlmostEqual(sol["tx"], 2.5, places=6)
        self.assertAlmostEqual(sol["phi_deg"], 4.0, places=5)
        self.assertAlmostEqual(sol["left"]["theta0_deg"], 23.0, places=5)
        self.assertAlmostEqual(sol["right"]["r0"], 80.0, places=5)
        self.assertLess(sol["rms"], 1e-6)

    def test_triangle_beats_line(self):
        truth = {"thL": 5.0, "rL": 60.0, "thR": 175.0, "rR": 60.0, "tx": 1, "ty": -1, "phi": 2}
        sol = register.solve(self.cfg, self.scenario(truth, [(-17.0, -8.0), (17.0, -8.0), (0.0, 8.0)]))
        grid = [(x, y) for x in range(-17, 18, 4) for y in range(-8, 9, 4)]
        tri = register.accuracy(self.cfg, sol, [(-17.0, -8.0), (17.0, -8.0), (0.0, 8.0)], grid, aim=0.25)
        line = register.accuracy(self.cfg, sol, [(-10.0, 0.0), (10.0, 0.0)], grid, aim=0.25)
        self.assertLess(tri, 0.6)                          # Good references: sub-millimetre
        self.assertGreater(line, 5.0)                      # Pads on the pivot line: useless

    def test_bad_touch_shows_large_error(self):
        truth = {"thL": 0.0, "rL": 66.0, "thR": 180.0, "rR": 66.0, "tx": 0, "ty": 0, "phi": 0}
        refs = [(-17.0, -8.0), (17.0, -8.0), (0.0, 8.0)]
        touches = self.scenario(truth, refs)
        side, b, sw, rk = touches[1]
        touches[1] = (side, b, sw + 30, rk)                # Left arm 2.6 deg off on pad 2
        sol = register.solve(self.cfg, touches)
        self.assertGreater(sol["max"], 0.5)

    def test_more_refs_and_noise(self):
        rng = random.Random(4)
        truth = {"thL": -10.0, "rL": 60.0, "thR": 175.0, "rR": 70.0, "tx": -1, "ty": 2, "phi": -3}
        refs = [(-17.0, -8.0), (17.0, -8.0), (0.0, 8.0)]
        sol = register.solve(self.cfg, self.scenario(truth, refs, 0.1, rng))
        self.assertLess(sol["rms"], 0.3)
        self.assertLess(register.accuracy(self.cfg, sol, refs, refs, aim=0.1), 0.5)

    def test_apply_then_ik_reproduces_touch_steps(self):
        truth = {"thL": 23.0, "rL": 55.0, "thR": 150.0, "rR": 80.0, "tx": 2.5, "ty": -1.5, "phi": 4.0}
        refs = [(-17.0, -8.0), (17.0, -8.0), (0.0, 8.0)]
        touches = self.scenario(truth, refs)
        cfg2 = register.apply(self.cfg, register.solve(self.cfg, touches))
        cfg2["swing_limit_deg"] = 90                      # The truth here is not a physical pose.
        cfg2["envelope"] = {"x": [-99, 99], "y": [-99, 99]}
        kin = machine.Kinematics(cfg2)
        for side, (bx, by), sw, rk in touches:
            mx, my = kin.board_to_machine(bx, by)
            t = kin.ik(side, mx, my)
            axes = (1, 2) if side == "left" else (3, 4)
            self.assertLessEqual(abs(t[axes[0]] - sw), 1)
            self.assertLessEqual(abs(t[axes[1]] - rk), 1)

    def test_rejects_insufficient_touches(self):
        with self.assertRaises(register.RegistrationError):
            register.solve(self.cfg, [("left", (0, 0), 0, 0), ("left", (10, 0), 5, 5)])
        with self.assertRaises(register.RegistrationError):
            register.solve(self.cfg, [("left", (0, 0), 0, 0), ("right", (0, 0), 0, 0),
                                      ("left", (0, 0), 1, 1), ("right", (0, 0), 1, 1)])
        with self.assertRaises(register.RegistrationError):
            register.solve(self.cfg, [("left", (0, 0), 0, 0), ("left", (3, 0), 0, 0),
                                      ("right", (0, 0), 0, 0), ("right", (3, 0), 0, 0)])

    def test_suggest_refs(self):
        import netlist
        P = netlist.Pad
        pads = [P("a", "N1", -15, -8, 1.5, 1.5), P("b", "N1", 15, -8, 1.5, 1.5),
                P("c", "N2", 0, 8, 1.5, 1.5), P("d", "N2", 0, -6, 1.5, 1.5),
                P("tiny", "N3", 15, 8, 0.5, 0.5), P("far", "N3", 0, 30, 2, 2)]
        refs = register.suggest_refs(pads, self.cfg)
        self.assertEqual({p.name for p in refs}, {"a", "b", "c"})


if __name__ == "__main__":
    unittest.main()
