"""Offline tests of the TwinTap app: full workflow on a simulated machine, plus HTTP."""
import json
import math
import threading
import time
import unittest
import urllib.request

import app
import machine
import register


def ipc(pads):
    """pads: [(net, ref, pin, x_mm, y_mm, size_mm)] -> IPC-D-356 text (top side, CUST 0)."""
    u = lambda mm: round(mm / 0.00254)
    lines = ["P  UNITS CUST 0"]
    for net, ref, pin, x, y, s in pads:
        lines.append(f"327{net:<14}   {ref:<6}-{pin:<4}   A01X{u(x):+07d}Y{u(y):+07d}X{u(s):04d}Y{u(s):04d}R000 S2")
    return "\n".join(lines + ["999"])


BOARD = ipc([("GND", "J1", "1", -16, -7, 1.6), ("GND", "J2", "1", 16, -7, 1.6),
             ("VCC", "J1", "2", 0, 7, 1.6), ("VCC", "R1", "1", -12, 6, 1.2),
             ("SIG", "R1", "2", 12, 6, 1.2), ("SIG", "U1", "3", 6, -2, 1.2)])

# The simulated machine: arms start somewhere unknown, board placed slightly off and rotated.
TRUTH = {"left": (math.radians(-3.0), 62.0), "right": (math.radians(176.0), 70.0),
         "tx": 1.2, "ty": -0.8, "phi": math.radians(1.5)}


class SimHardware:
    def __init__(self, cfg):
        self.cfg, self.pos, self.stopped, self.moves = cfg, {a: 0 for a in range(1, 6)}, 0, []
        self.fail_next = False

    def move(self, axis, steps):
        if self.fail_next:
            self.fail_next = False
            self.pos[axis] += steps // 2              # Interrupted halfway: position now unknown
            raise RuntimeError("Fault during jog (LINK_LOST)")
        if axis != 5:
            assert self.pos[5] % self.cfg["cam"]["rev_steps"] == 0, "arm moved with the bed up"
        self.pos[axis] += steps
        self.moves.append((axis, steps))

    def tip(self, side):
        th0, r0 = TRUTH[side]
        sw, rk = (self.pos[1], self.pos[2]) if side == "left" else (self.pos[3], self.pos[4])
        return register.tip(self.cfg, side, th0, r0, sw, rk)

    def sense(self):
        return 0 if self.pos[5] % self.cfg["cam"]["rev_steps"] else 4095

    def pause(self, ms):
        pass

    def stop(self):
        self.stopped += 1


def make_session():
    cfg = machine.load(None)
    hw = SimHardware(cfg)
    s = app.Session(cfg, connector=lambda port: (None, hw))
    return s, hw, cfg


def jog_to(session, axis, target):
    cap = int(session.cfg["jog_caps"][str(axis)])
    while session.pos[axis] != target:
        d = max(-cap, min(cap, target - session.pos[axis]))
        session.jog(axis, d)


def touch_all(session, hw, cfg):
    for ref in session.refs:
        p = session.pad(ref)
        g = register.board_point(TRUTH["tx"], TRUTH["ty"], TRUTH["phi"], p.x, p.y)
        for side, (sa, ra) in (("left", (1, 2)), ("right", (3, 4))):
            sw, rk = register._exact_steps(cfg, side, *TRUTH[side], g)
            jog_to(session, sa, round(sw))
            jog_to(session, ra, round(rk))
            session.touch(side, ref)


class SessionTests(unittest.TestCase):
    def test_full_workflow(self):
        s, hw, cfg = make_session()
        s.load("demo.d356", BOARD, "top")
        self.assertEqual(len(s.refs), 3)
        s.connect("COM_SIM")
        with self.assertRaises(app.SessionError):
            s.jog(1, 10)                                    # Bed not confirmed down
        s.confirm_bed_down()
        with self.assertRaises(app.SessionError):
            s.solve()                                       # No touches yet
        touch_all(s, hw, cfg)
        sol = s.solve()
        self.assertLess(sol["max"], 0.2)
        self.assertLess(s.accuracy, 0.8)
        self.assertAlmostEqual(sol["tx"], TRUTH["tx"], delta=0.6)
        self.assertTrue(s.tests)
        # Every planned pair must put BOTH true tips on their true pads.
        kin = machine.Kinematics(s.cfg2)
        for code, a, b in s.tests:
            t = kin.plan_pair(a.x, a.y, b.x, b.y)
            for side, pad, (sa, ra) in (("left", a, (1, 2)), ("right", b, (3, 4))):
                g = register.board_point(TRUTH["tx"], TRUTH["ty"], TRUTH["phi"], pad.x, pad.y)
                x, y = register.tip(cfg, side, *TRUTH[side], t[sa], t[ra])
                self.assertLess(math.hypot(x - g[0], y - g[1]), 0.5, f"{side} misses {pad.name}")
        # Real run on the simulator: continuity PASS, isolation SHORT (sim always reads closed when up).
        s.start(dry=False)
        for _ in range(500):
            if not s.running:
                break
            time.sleep(0.01)
        self.assertFalse(s.running)
        results = {r["result"] for r in s.results.values()}
        self.assertEqual(len(s.results), len(s.tests))
        self.assertTrue(results <= {"PASS", "SHORT"})
        self.assertTrue(s.bed_down)
        self.assertIn("id,code,pad_a", s.results_csv())

    def test_dry_run_waits_for_next(self):
        s, hw, cfg = make_session()
        s.load("demo.d356", BOARD, "top")
        s.connect("COM_SIM")
        s.confirm_bed_down()
        touch_all(s, hw, cfg)
        s.solve()
        s.start(dry=True)
        for _ in range(200):
            if s.waiting:
                break
            time.sleep(0.01)
        self.assertTrue(s.waiting)
        self.assertEqual(hw.pos[5] % 4096, 0)               # Never lifted
        s.stop()
        for _ in range(200):
            if not s.running:
                break
            time.sleep(0.01)
        self.assertFalse(s.running)
        self.assertIsNotNone(s.solution)                     # Stopped while paused: nothing lost
        self.assertTrue(s.bed_down)
        self.assertEqual(s.pos, hw.pos)                      # App still knows where everything is

    def test_negative_jog_takes_up_backlash(self):
        s, hw, cfg = make_session()
        s.load("demo.d356", BOARD, "top")
        s.connect("COM_SIM")
        s.confirm_bed_down()
        s.jog(1, -16)
        lash = cfg["backlash_steps"]["1"]
        self.assertEqual(hw.moves[-2:], [(1, -16 - lash), (1, lash)])
        self.assertEqual(s.pos[1], -16)
        with self.assertRaises(app.SessionError):
            s.jog(1, 65)                                     # Over the M1 cap

    def test_refs_validation(self):
        s, _, _ = make_session()
        s.load("demo.d356", BOARD, "top")
        with self.assertRaises(app.SessionError):
            s.set_refs(["J1.1", "J1.1", "J2.1"])
        with self.assertRaises(app.SessionError):
            s.set_refs(["J1.1", "nope", "J2.1"])
        s.set_refs(["J1.1", "J2.1", "J1.2"])
        self.assertEqual(s.refs, ["J1.1", "J2.1", "J1.2"])
        self.assertEqual(s.ref_quality["verdict"], "good")
        # Three pads bunched together cannot locate the board: refused before any touch.
        with self.assertRaises(app.SessionError):
            s.set_refs(["R1.1", "J1.2", "R1.2"])
        self.assertEqual(s.refs, ["J1.1", "J2.1", "J1.2"])         # Previous choice kept

    def test_suggested_refs_are_judged(self):
        s, _, _ = make_session()
        s.load("demo.d356", BOARD, "top")
        self.assertIn(s.ref_quality["verdict"], ("good", "fair"))
        self.assertIsNotNone(s.ref_quality["accuracy"])


class ResetTests(unittest.TestCase):
    def registered(self, store=None):
        cfg = machine.load(None)
        hw = SimHardware(cfg)
        s = app.Session(cfg, connector=lambda port: (None, hw), store=store)
        s.load("demo.d356", BOARD, "top")
        s.connect("COM_SIM")
        s.confirm_bed_down()
        touch_all(s, hw, cfg)
        s.solve()
        return s, hw, cfg

    def test_idle_stop_and_reconnect_keep_everything(self):
        s, hw, _ = self.registered()
        pos = dict(s.pos)
        s.stop()
        s.connect("COM_SIM")
        self.assertIsNotNone(s.solution)
        self.assertEqual(s.pos, pos)
        self.assertTrue(s.bed_down)

    def test_interrupted_jog_then_quick_reregister(self):
        s, hw, cfg = self.registered()
        board = dict(s.board_pose)
        hw.fail_next = True
        with self.assertRaises(app.SessionError):
            s.jog(2, 200)
        self.assertIsNone(s.solution)
        self.assertTrue(s.state()["quick_ready"])
        # Arms are somewhere unknown now; the app restarts its count from zero.
        s.confirm_bed_down()
        global TRUTH
        saved = dict(TRUTH)
        try:
            # Re-express the truth relative to the new count origin (= where the arms are now).
            for side, (sw_axis, rk_axis) in (("left", (1, 2)), ("right", (3, 4))):
                (px, py), ks, kr = register._arm_consts(cfg, side)
                th0, r0 = TRUTH[side]
                TRUTH[side] = (th0 + hw.pos[sw_axis] * ks, r0 + hw.pos[rk_axis] * kr)
            hw.pos = {a: 0 for a in hw.pos}
            ref = s.refs[0]
            p = s.pad(ref)
            g = register.board_point(TRUTH["tx"], TRUTH["ty"], TRUTH["phi"], p.x, p.y)
            for side, (sa, ra) in (("left", (1, 2)), ("right", (3, 4))):
                sw, rk = register._exact_steps(cfg, side, *TRUTH[side], g)
                jog_to(s, sa, round(sw))
                jog_to(s, ra, round(rk))
                s.touch(side, ref)                         # ONE reference per arm
            sol = s.solve()
            self.assertTrue(sol.get("quick"))
            self.assertEqual((sol["tx"], sol["ty"]), (board["tx"], board["ty"]))
            kin = machine.Kinematics(s.cfg2)
            for code, a, b in s.tests:
                t = kin.plan_pair(a.x, a.y, b.x, b.y)
                for side, pad, (sa, ra) in (("left", a, (1, 2)), ("right", b, (3, 4))):
                    gg = register.board_point(TRUTH["tx"], TRUTH["ty"], TRUTH["phi"], pad.x, pad.y)
                    x, y = register.tip(cfg, side, *TRUTH[side], t[sa], t[ra])
                    self.assertLess(math.hypot(x - gg[0], y - gg[1]), 0.6)
        finally:
            TRUTH.clear()
            TRUTH.update(saved)

    def test_session_survives_app_restart(self):
        import tempfile, os
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "session.json")
            s, hw, cfg = self.registered(store)
            s2 = app.Session(cfg, connector=lambda port: (None, hw), store=store)
            self.assertEqual(s2.board_name, "demo.d356")
            self.assertEqual(s2.pos, s.pos)
            self.assertTrue(s2.bed_down)
            self.assertIsNotNone(s2.solution)
            self.assertEqual(len(s2.tests), len(s.tests))
            s2.forget_positions()
            self.assertIsNone(s2.solution)
            self.assertTrue(s2.state()["quick_ready"])
            s2.new_registration()
            self.assertFalse(s2.state()["quick_ready"])


class ManualTests(unittest.TestCase):
    def test_lift_locks_arms_and_lower_restores(self):
        s, hw, cfg = make_session()
        s.load("demo.d356", BOARD, "top")
        s.connect("COM_SIM")
        with self.assertRaises(app.SessionError):
            s.lift()                                      # Bed not confirmed down
        s.confirm_bed_down()
        s.lift()
        self.assertTrue(s.state()["lifted"])
        with self.assertRaises(app.SessionError):
            s.jog(1, 4)                                   # Arms locked while lifted
        s.lower()
        self.assertEqual(hw.pos[5] % 4096, 0)
        self.assertTrue(s.bed_down)
        s.jog(1, 4)

    def test_continuity_mode_is_reenabled_after_moves(self):
        s, hw, cfg = make_session()
        sent = []
        hw.command = lambda text, expect=None: sent.append(text) or True
        s.load("demo.d356", BOARD, "top")
        s.connect("COM_SIM")
        s.confirm_bed_down()
        s.set_cont(True)
        s.jog(1, 4)
        s.lift()
        self.assertEqual(sent, ["CONT ON", "CONT ON", "CONT ON"])
        s.set_cont(False)
        self.assertEqual(sent[-1], "CONT OFF")

    def test_tip_markers_follow_registration(self):
        s, hw, cfg = make_session()
        s.load("demo.d356", BOARD, "top")
        s.connect("COM_SIM")
        s.confirm_bed_down()
        touch_all(s, hw, cfg)
        s.solve()
        # After touching, the right probe sits on the last reference: marker must be on that pad.
        last = s.pad(s.refs[-1])
        x, y = s.tips()["right"]
        self.assertLess(math.hypot(x - last.x, y - last.y), 0.3)


class AimTests(unittest.TestCase):
    def test_goto_puts_true_tip_on_pad(self):
        s, hw, cfg = make_session()
        s.load("demo.d356", BOARD, "top")
        s.connect("COM_SIM")
        s.confirm_bed_down()
        with self.assertRaises(app.SessionError):
            s.goto("left", s.pads[0].name)                 # Not registered yet
        touch_all(s, hw, cfg)
        s.solve()
        hits = 0
        for side in ("left", "right"):
            for p in s.pads:
                try:
                    s.goto(side, p.name)
                except app.SessionError:
                    continue                               # Unreachable, or other tip in the way
                hits += 1
                g = register.board_point(TRUTH["tx"], TRUTH["ty"], TRUTH["phi"], p.x, p.y)
                x, y = hw.tip(side)
                self.assertLess(math.hypot(x - g[0], y - g[1]), 0.5, f"{side} misses {p.name}")
                self.assertEqual(hw.pos, {a: s.pos[a] for a in range(1, 6)})
        self.assertGreater(hits, 4)
        s.aim_report("left", s.pads[0].name, 1.0, -0.5)
        self.assertIn("AIM left", s.log[-1])


class SerialCommandTests(unittest.TestCase):
    def test_command_waits_for_ack_and_settles(self):
        import run

        class Port:
            def __init__(self, replies):
                self.replies, self.writes, self.t = list(replies), [], []

            def write(self, data):
                self.writes.append(data)
                self.t.append(time.monotonic())

            def read(self, n):
                return (self.replies.pop(0) + "\r\n").encode() if self.replies else b""
        sm = run.SerialMachine.__new__(run.SerialMachine)
        sm.log = lambda _: None
        sm.port = Port(["FIVE A FAULT fault=1", "OK CONT ON"])
        start = time.monotonic()
        self.assertTrue(sm.command("CONT ON", expect="OK CONT ON"))
        self.assertGreaterEqual(sm.port.t[0] - start, 0.14)         # Settled before sending
        sm.port = Port(["ERR BUSY"])
        self.assertFalse(sm.command("CONT ON", expect="OK CONT ON"))
        sm.port = Port([])
        self.assertFalse(sm.command("CONT ON", expect="OK CONT ON", timeout=0.2))


class HttpTests(unittest.TestCase):
    def setUp(self):
        self.session, self.hw, _ = make_session()
        self.server = app.ThreadingHTTPServer(("127.0.0.1", 0), app.make_handler(self.session))
        self.base = f"http://127.0.0.1:{self.server.server_port}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def post(self, path, body, origin=None):
        req = urllib.request.Request(self.base + path, data=json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"}, method="POST")
        if origin:
            req.add_header("Origin", origin)
        try:
            with urllib.request.urlopen(req) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            with e:
                return e.code, json.loads(e.read())

    def test_page_state_and_load(self):
        with urllib.request.urlopen(self.base + "/") as r:
            self.assertIn(b"TwinTap", r.read())
        self.assertEqual(self.post("/api/load", {"name": "d.d356", "text": BOARD, "side": "top"})[0], 200)
        with urllib.request.urlopen(self.base + "/api/state") as r:
            st = json.loads(r.read())
        self.assertEqual(len(st["pads"]), 6)
        self.assertEqual(len(st["refs"]), 3)

    def test_errors_and_foreign_origin(self):
        code, body = self.post("/api/jog", {"axis": 1, "steps": 4})
        self.assertEqual(code, 400)
        self.assertIn("Connect", body["error"])
        code, _ = self.post("/api/stop", {}, origin="http://evil.example")
        self.assertEqual(code, 403)
        self.assertEqual(self.post("/api/stop", {}, origin=self.base)[0], 200)


if __name__ == "__main__":
    unittest.main()
