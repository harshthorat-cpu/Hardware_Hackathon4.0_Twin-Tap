"""TwinTap local web app: load a board, register it with three reference pads, test it.

    python app.py            then open http://127.0.0.1:8765 in a browser

Runs only on this laptop (127.0.0.1); nothing is sent anywhere. One user at a time.
Workflow: load .d356 -> connect board A -> confirm bed down -> pick 3 reference
pads -> jog each probe onto each reference and press its touch button (6 touches)
-> solve (shows fit error and predicted accuracy) -> dry run -> run test.
"""
import json
import math
import threading
import time
import traceback
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

try:
    from . import machine, netlist, plan, register, run
except ImportError:
    import machine, netlist, plan, register, run

HERE = Path(__file__).resolve().parent
SWING = {"left": 1, "right": 3}
RACK = {"left": 2, "right": 4}
CAM = 5


class SessionError(RuntimeError):
    pass


class Session:
    """All machine state for one browser session. Hardware is injected for tests."""

    def __init__(self, cfg, connector=None, store=None):
        self.cfg = cfg
        self.store = Path(store) if store else None
        self.board_text = None
        self.board_pose = None      # Survives a lost arm position: enables quick re-register.
        self.ref_quality = None     # Predicted accuracy of the chosen references, before any touch.
        self.cont_mode = False      # Continuity buzzer requested by the operator.
        self.connector = connector or self._serial_connector
        self.lock = threading.RLock()
        self.log = deque(maxlen=300)
        self.hw = self.port = None
        self.port_name = None
        self.board_name = None
        self.side = "bottom"
        self.pads = []
        self.refs = []
        self.reset_position("start")
        self.tests, self.skipped, self.results = [], [], {}
        self.running = False
        self.waiting = None
        self._next = threading.Event()
        self._abort = False
        self.last_raw = None
        self.restore()

    # ------------------------------------------------------------ helpers
    def say(self, text):
        line = f"{time.strftime('%H:%M:%S')} {text}"
        self.log.append(line)
        if self.store:   # Permanent record for diagnosis: pcbtest/app.log
            try:
                with open(self.store.with_name("app.log"), "a", encoding="utf-8") as f:
                    f.write(time.strftime("%Y-%m-%d ") + line + "\n")
            except OSError:
                pass

    def reset_position(self, why):
        """Forget where the motors are. The board placement is kept for a quick re-register."""
        if self.__dict__.get("solution"):
            sol = self.solution
            self.board_pose = {"tx": sol["tx"], "ty": sol["ty"], "phi_deg": sol["phi_deg"]}
        self.pos = {a: 0 for a in (1, 2, 3, 4, 5)}
        self.bed_down = False
        self.touches = {}
        self.solution = self.accuracy = self.cfg2 = None
        if why != "start":
            quick = " (quick: one reference per arm)" if self.board_pose else ""
            self.say(f"Arm positions lost ({why}): confirm bed down, then touch references{quick}")
            self.save()

    def new_registration(self):
        with self.lock:
            self._need(not self.running, "A test is running")
            self.board_pose = None
            self.reset_position("full re-registration requested")

    def forget_positions(self):
        with self.lock:
            self._need(not self.running, "A test is running")
            self.reset_position("operator moved something by hand")

    # ------------------------------------------------------------ persistence
    def save(self):
        if not self.store:
            return
        data = {"board_name": self.board_name, "board_text": self.board_text, "side": self.side,
                "refs": self.refs, "touches": [[s, r, *v] for (s, r), v in self.touches.items()],
                "pos": self.pos, "bed_down": self.bed_down, "solution": self.solution,
                "board_pose": self.board_pose}
        tmp = self.store.with_suffix(".tmp")
        tmp.write_text(json.dumps(data), encoding="utf-8")
        tmp.replace(self.store)

    def restore(self):
        if not self.store or not self.store.exists():
            return
        try:
            d = json.loads(self.store.read_text(encoding="utf-8"))
            if d.get("board_text"):
                self.load(d["board_name"], d["board_text"], d["side"], keep_refs=True)
            self.refs = d.get("refs") or self.refs
            if len(self.refs) == 3:
                self.ref_quality = self._check_refs(self.refs)
            self.touches = {(t[0], t[1]): (t[2], t[3]) for t in d.get("touches", [])}
            self.pos = {int(k): v for k, v in d.get("pos", {}).items()} or self.pos
            self.bed_down = bool(d.get("bed_down"))
            self.board_pose = d.get("board_pose")
            if d.get("solution"):
                self._adopt(d["solution"])
            self.say("Restored the previous session. This assumes nothing was moved by hand "
                     "since; if unsure, press 'Forget positions'.")
        except Exception as e:
            self.say(f"Could not restore the previous session ({e}); starting fresh")

    def _need(self, cond, msg):
        if not cond:
            raise SessionError(msg)

    def state(self):
        with self.lock:
            return {
                "board": self.board_name, "side": self.side,
                "pads": [{"name": p.name, "net": p.net, "x": p.x, "y": p.y, "w": p.w, "h": p.h}
                         for p in self.pads],
                "connected": self.hw is not None, "port": self.port_name,
                "pos": self.pos, "bed_down": self.bed_down,
                "refs": self.refs, "ref_quality": self.ref_quality,
                "touches": [f"{s}:{r}" for s, r in self.touches],
                "solution": self.solution, "accuracy": self.accuracy,
                "quick_ready": self.board_pose is not None and self.solution is None,
                "cont": self.cont_mode, "tips": self.tips(),
                "lifted": bool(self.pos[CAM] % self.cfg["cam"]["rev_steps"]),
                "tests": [{"id": i + 1, "code": c, "a": a.name, "b": b.name}
                          for i, (c, a, b) in enumerate(self.tests)],
                "skipped": len(self.skipped),
                "results": self.results, "running": self.running, "waiting": self.waiting,
                "raw": self.last_raw, "log": list(self.log)[-40:],
            }

    # ------------------------------------------------------------ board
    def load(self, name, text, side, keep_refs=False):
        with self.lock:
            self._need(not self.running, "Busy")
            self._need(side in ("top", "bottom"), "side must be top or bottom")
            pads, _ = netlist.pads_from_ipc356(text, side=side)
            self._need(len(pads) >= 3, f"Only {len(pads)} probe-able pads on the {side} side")
            plan.place(pads, side)
            self.pads, self.board_name, self.side, self.board_text = pads, name, side, text
            self.refs = [p.name for p in register.suggest_refs(pads, self.cfg)]
            self.ref_quality = self._check_refs(self.refs) if len(self.refs) == 3 else None
            if not keep_refs:
                self.touches, self.solution, self.accuracy, self.cfg2 = {}, None, None, None
                self.board_pose = None
            self.tests, self.skipped, self.results = [], [], {}
            self.say(f"Loaded {name}: {len(pads)} pads, {len({p.net for p in pads})} nets, "
                     f"{side} side up. Suggested references: {', '.join(self.refs) or 'none'}")
            if not keep_refs:
                self.save()

    def _check_refs(self, names):
        """Judge reference pads before any touch, assuming the board is roughly centred."""
        refs = [self.pad(n) for n in names]
        kin = machine.Kinematics(self.cfg)
        unreachable = []
        for p in refs:
            for side in ("left", "right"):
                try:
                    kin.ik(side, p.x, p.y)
                except machine.Unreachable:
                    unreachable.append(f"{p.name} ({side})")
        nominal = {s: {"theta0_deg": self.cfg[s]["zero_angle_deg"], "r0": self.cfg[s]["r_zero"]}
                   for s in ("left", "right")}
        nominal.update(tx=0.0, ty=0.0, phi_deg=0.0)
        acc = register.accuracy(self.cfg, nominal, [(p.x, p.y) for p in refs],
                                [(p.x, p.y) for p in self.pads], aim=0.25, trials=20)
        small = [p.name for p in refs if min(p.w, p.h) < 1.0]
        if acc == float("inf") or acc > 2.0:
            verdict = "bad"
        elif acc > 0.8 or unreachable or small:
            verdict = "fair"
        else:
            verdict = "good"
        return {"accuracy": None if acc == float("inf") else acc, "verdict": verdict,
                "unreachable": unreachable, "small": small}

    def pad(self, name):
        for p in self.pads:
            if p.name == name:
                return p
        raise SessionError(f"No pad {name}")

    def set_refs(self, names):
        with self.lock:
            self._need(len(names) == 3 and len(set(names)) == 3, "Pick exactly 3 different pads")
            for n in names:
                self.pad(n)
            quality = self._check_refs(names)
            self._need(quality["verdict"] != "bad",
                       "Those 3 pads cannot locate the board reliably (too close together or nearly "
                       "in a line). Pick pads spread out in a wide triangle.")
            self.refs, self.ref_quality = list(names), quality
            self.touches = {k: v for k, v in self.touches.items() if k[1] in names}
            self.solution = self.accuracy = self.cfg2 = None
            self.say(f"References: {', '.join(names)}")
            self.save()

    # ------------------------------------------------------------ hardware
    def _serial_connector(self, port_name):
        import serial
        port = serial.Serial(port_name, 115200, timeout=0.03, write_timeout=0.5)
        end, buf = time.monotonic() + 3.0, b""
        while time.monotonic() < end:
            buf += port.read(256)
            for raw in buf.split(b"\n"):
                line = raw.decode("ascii", "replace").strip()
                if line.startswith("FIVE A "):
                    return port, run.SerialMachine(port, self.cfg["jog_caps"], self.say)
                if line.startswith(("FIVE B", "SIM ", "M1 ")):
                    port.close()
                    raise SessionError(f"{port_name} is not the combined master: {line}")
        port.close()
        raise SessionError(f"No FIVE A status from {port_name}")

    def connect(self, port_name):
        with self.lock:
            self._need(not self.running, "Busy")
            self.disconnect()
            self.port, self.hw = self.connector(port_name)
            self.port_name = port_name
            self.say(f"Connected to {port_name}. Board A restarted, motors did not move: "
                     "positions and registration kept.")

    def disconnect(self):
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass
        self.port = self.hw = self.port_name = None

    def stop(self):
        """Raw STOP. Does not take the lock: it must work while a move is running."""
        self._abort = True
        if self.hw is not None:
            try:
                self.hw.stop()
            except Exception:
                pass
        self._next.set()
        self.say("STOP sent")

    def jog(self, axis, steps):
        with self.lock:
            self._need(self.hw is not None, "Connect board A first")
            self._need(not self.running, "A test is running")
            self._need(axis in (1, 2, 3, 4, 5) and steps, "Bad jog")
            caps = self.cfg["jog_caps"]
            self._need(abs(steps) <= int(caps[str(axis)]), "Jog larger than the cap")
            if axis != CAM:
                self._need(self.bed_down, "Confirm the bed is fully down before moving the arms")
            self._abort = False
            try:
                lash = self.cfg["backlash_steps"].get(str(axis), 0) if axis != CAM else 0
                if steps < 0 and lash:
                    # Finish every move in the + direction so backlash is always taken up the same way.
                    self.hw.move(axis, steps - lash)
                    self.hw.move(axis, lash)
                else:
                    self.hw.move(axis, steps)
            except BaseException as e:
                self.hw.stop()
                self.reset_position(f"jog failed: {e}")
                raise SessionError(f"Jog stopped: {e}")
            self.pos[axis] += steps
            self.say(f"jog M{axis} {steps:+d} -> pos {self.pos}")
            self._cont_refresh()
            if axis == CAM and self.bed_down:
                self.bed_down = self.pos[CAM] % self.cfg["cam"]["rev_steps"] == 0
            self.save()

    def _cont_refresh(self):
        """Board A silences continuity mode on any motion command: switch it back on,
        and confirm board A accepted it (retry once)."""
        if self.cont_mode and self.hw is not None and hasattr(self.hw, "command"):
            for _ in range(2):
                if self.hw.command("CONT ON", expect="OK CONT ON") is not False:
                    return
            self.say("WARNING continuity beep could not be re-enabled: untick and tick it again")

    def set_cont(self, on):
        with self.lock:
            self._need(self.hw is not None, "Connect board A first")
            self._need(not self.running, "A test is running")
            self.cont_mode = bool(on)
            if hasattr(self.hw, "command"):
                text = "CONT ON" if on else "CONT OFF"
                if self.hw.command(text, expect="OK " + text) is False:
                    self.cont_mode = False
                    raise SessionError(f"Board A did not accept {text} (busy?): try again")
            self.say("Continuity beep ON: board A beeps while the probes read shorted" if on
                     else "Continuity beep OFF")

    def lift(self):
        """Manual bed lift (half a cam turn). The arms are locked until it is lowered."""
        with self.lock:
            self._need(self.hw is not None and not self.running, "Not available now")
            self._need(self.bed_down, "Confirm the bed is fully down first")
            try:
                self.hw.move(CAM, self.cfg["cam"]["lift_steps"])
            except BaseException as e:
                self.hw.stop()
                self.reset_position(f"lift failed: {e}")
                raise SessionError(f"Lift stopped: {e}")
            self.pos[CAM] += self.cfg["cam"]["lift_steps"]
            self.bed_down = False
            self.say("Bed LIFTED: arms locked until it is lowered")
            self._cont_refresh()
            self.save()

    def lower(self):
        with self.lock:
            self._need(self.hw is not None and not self.running, "Not available now")
            rev = self.cfg["cam"]["rev_steps"]
            steps = (-self.pos[CAM]) % rev
            self._need(steps, "The bed is already at its counted down position")
            try:
                self.hw.move(CAM, steps)      # Forward to the end of the turn: no cam backlash.
            except BaseException as e:
                self.hw.stop()
                self.reset_position(f"lower failed: {e}")
                raise SessionError(f"Lower stopped: {e}")
            self.pos[CAM] += steps
            self.bed_down = True
            self.say("Bed lowered")
            self._cont_refresh()
            self.save()

    def tips(self):
        """Where the probe tips are, in board coordinates (only once registered)."""
        if not self.solution:
            return None
        out = {}
        phi = math.radians(self.solution["phi_deg"])
        c, s_ = math.cos(phi), math.sin(phi)
        for side, (sa, ra) in (("left", (1, 2)), ("right", (3, 4))):
            x, y = register.tip(self.cfg, side, math.radians(self.solution[side]["theta0_deg"]),
                                self.solution[side]["r0"], self.pos[sa], self.pos[ra])
            dx, dy = x - self.solution["tx"], y - self.solution["ty"]
            out[side] = [c * dx + s_ * dy, -s_ * dx + c * dy]
        return out

    def confirm_bed_down(self):
        with self.lock:
            self._need(not self.running, "A test is running")
            self.pos[CAM] = 0
            self.bed_down = True
            self.say("Bed confirmed fully down (cam zero)")
            self.save()

    def touch(self, side, ref):
        with self.lock:
            self._need(ref in self.refs, "Not a reference pad")
            self._need(side in SWING, "side must be left or right")
            self._need(self.bed_down, "Bed must be down")
            self.touches[(side, ref)] = (self.pos[SWING[side]], self.pos[RACK[side]])
            self.solution = self.accuracy = self.cfg2 = None
            self.say(f"{side} probe on {ref} recorded at swing {self.pos[SWING[side]]}, "
                     f"rack {self.pos[RACK[side]]}")
            self.save()

    def goto(self, side, name):
        """Aim check: move one arm's tip over one pad (bed stays down), using the
        registration. The operator then looks how far off it lands."""
        with self.lock:
            self._need(self.hw is not None, "Connect board A first")
            self._need(not self.running, "A test is running")
            self._need(self.cfg2 is not None, "Register the board first")
            self._need(side in SWING, "side must be left or right")
            self._need(self.bed_down, "Bed must be down")
            p = self.pad(name)
            kin = machine.Kinematics(self.cfg2)
            mx, my = kin.board_to_machine(p.x, p.y)
            try:
                targets = kin.ik(side, mx, my)
            except machine.Unreachable as e:
                raise SessionError(f"{name} is out of reach for the {side} arm: {e}")
            other = "right" if side == "left" else "left"
            ox, _ = register.tip(self.cfg, other, math.radians(self.solution[other]["theta0_deg"]),
                                 self.solution[other]["r0"], self.pos[SWING[other]],
                                 self.pos[RACK[other]])
            gap = (ox - mx) if side == "left" else (mx - ox)   # both in the machine frame
            self._need(gap >= self.cfg["min_tip_gap"],
                       f"The {other} tip is in the way ({gap:.1f} mm apart): move it aside first")
            runner = run.Runner(self.hw, self.cfg2, self.say)
            runner.pos = dict(self.pos)
            self._abort = False
            try:
                runner._goto(RACK[side], 0)
                runner._goto(SWING[side], targets[SWING[side]])
                runner._goto(RACK[side], targets[RACK[side]])
            except BaseException as e:
                self.hw.stop()
                self.reset_position(f"go-to failed: {e}")
                raise SessionError(f"Move stopped: {e}")
            self.pos = dict(runner.pos)
            self.say(f"GOTO {side} -> {name} ({p.x:.2f}, {p.y:.2f}) pos {self.pos}")
            self._cont_refresh()
            self.save()

    def aim_report(self, side, name, dx, dy):
        """Record where the tip actually landed relative to the pad (operator's estimate, mm)."""
        with self.lock:
            self.say(f"AIM {side} {name}: landed dx={dx:+.1f} mm dy={dy:+.1f} mm (board view) "
                     f"pos {self.pos}")

    def probe(self):
        with self.lock:
            self._need(self.hw is not None and not self.running, "Not available now")
            self.last_raw = self.hw.sense()
            return self.last_raw

    # ------------------------------------------------------------ solve and plan
    def solve(self):
        """Full registration with all 6 touches, or a quick arm-only re-registration
        (one touch per arm) when the board placement is still known."""
        with self.lock:
            missing = [f"{s} on {r}" for r in self.refs for s in ("left", "right")
                       if (s, r) not in self.touches]
            data = [(s, (self.pad(r).x, self.pad(r).y), sw, rk)
                    for (s, r), (sw, rk) in self.touches.items()]
            quick = bool(missing) and self.board_pose is not None
            if not quick:
                self._need(not missing, "Touch still needed: " + ", ".join(missing))
            try:
                sol = register.solve_arms(self.cfg, self.board_pose, data) if quick \
                    else register.solve(self.cfg, data)
            except register.RegistrationError as e:
                raise SessionError(str(e))
            self._adopt(sol)
            self.save()
            self.say(f"{'Quick re-registration' if quick else 'Registered'}: fit error "
                     f"{sol['rms']:.2f} mm rms ({sol['max']:.2f} max), predicted worst miss "
                     f"{self.accuracy:.2f} mm. {len(self.tests)} tests planned, "
                     f"{len(self.skipped)} pairs unreachable.")
            return sol

    def _adopt(self, sol):
        refs = [(self.pad(r).x, self.pad(r).y) for r in self.refs]
        full = sol if not sol.get("quick") else None
        self.accuracy = register.accuracy(self.cfg, sol, refs, [(p.x, p.y) for p in self.pads],
                                          aim=0.25) if full else sol["max"] + 0.25
        self.solution = sol
        self.board_pose = {"tx": sol["tx"], "ty": sol["ty"], "phi_deg": sol["phi_deg"]}
        self.cfg2 = register.apply(self.cfg, sol)
        self.tests, self.skipped = plan.plan(self.pads, self.cfg2)
        self.results = {}

    # ------------------------------------------------------------ run
    def start(self, dry):
        with self.lock:
            self._need(self.hw is not None, "Connect board A first")
            self._need(self.cfg2 is not None and self.tests, "Register the board first")
            self._need(not self.running, "Already running")
            self._need(self.bed_down, "Bed must be down")
            if self.cont_mode:
                self.set_cont(False)
            self.running, self._abort, self.results = True, False, {}
        threading.Thread(target=self._run, args=(dry,), daemon=True).start()

    def next(self):
        self._next.set()

    class _StoppedAtPrompt(Exception):
        """STOP pressed while paused: no motor was moving, positions are still known."""

    def _confirm(self, message):
        self.waiting = message
        self._next.clear()
        self._next.wait()
        self.waiting = None
        if self._abort:
            raise Session._StoppedAtPrompt("Stopped by operator while paused")

    def _run(self, dry):
        program = [(c, i + 1, a.x, a.y, b.x, b.y) for i, (c, a, b) in enumerate(self.tests)]
        program.append(("M30",))
        runner = run.Runner(self.hw, self.cfg2, self.say, dry_run=dry, confirm=self._confirm)
        runner.pos = dict(self.pos)

        def record(step, res, raw, tries):
            self.results[str(step[1])] = {"result": res, "raw": raw, "tries": tries}
            c, a, b = self.tests[step[1] - 1]
            self.say(f"TEST {step[1]} {c} {a.name}-{b.name}: {res} RAW={raw} TRIES={tries}")
        try:
            runner.run(program, record)
            self.say("Dry run complete: arms parked" if dry else "Test complete: arms parked")
            with self.lock:
                self.pos = dict(runner.pos)
                self.bed_down = runner.bed_down()
                self.save()
        except Session._StoppedAtPrompt as e:
            self.say(f"{e}: positions kept")
            with self.lock:
                self.pos = dict(runner.pos)
                self.bed_down = runner.bed_down()
                self.save()
        except BaseException as e:
            try:
                self.hw.stop()
            except Exception:
                pass
            self.say(f"STOPPED: {e}")
            with self.lock:
                self.reset_position("run stopped during a move")
        finally:
            self.running = False
            self.waiting = None

    def results_csv(self):
        lines = ["id,code,pad_a,net_a,pad_b,net_b,result,raw,tries"]
        for i, (c, a, b) in enumerate(self.tests, 1):
            r = self.results.get(str(i), {})
            lines.append(f"{i},{c},{a.name},{a.net},{b.name},{b.net},{r.get('result', '')},"
                         f"{r.get('raw', '')},{r.get('tries', '')}")
        return "\n".join(lines) + "\n"


# ---------------------------------------------------------------- HTTP

def make_handler(session):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, kind="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                return self._send(200, (HERE / "app.html").read_bytes(), "text/html; charset=utf-8")
            if self.path == "/api/state":
                return self._send(200, session.state())
            if self.path == "/api/ports":
                try:
                    from serial.tools import list_ports
                    ports = [{"device": p.device, "serial": p.serial_number or "",
                              "desc": p.description} for p in list_ports.comports()]
                except Exception:
                    ports = []
                return self._send(200, ports)
            if self.path == "/api/results.csv":
                return self._send(200, session.results_csv().encode(), "text/csv")
            self._send(404, {"error": "not found"})

        def do_POST(self):
            # Same-origin only: refuse requests from other web pages.
            origin = self.headers.get("Origin")
            if origin and origin not in (f"http://127.0.0.1:{self.server.server_port}",
                                         f"http://localhost:{self.server.server_port}"):
                return self._send(403, {"error": "forbidden origin"})
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                return self._send(400, {"error": "bad json"})
            routes = {
                "/api/load": lambda: session.load(body["name"], body["text"], body.get("side", "bottom")),
                "/api/connect": lambda: session.connect(body["port"]),
                "/api/stop": session.stop,
                "/api/jog": lambda: session.jog(int(body["axis"]), int(body["steps"])),
                "/api/bed_down": session.confirm_bed_down,
                "/api/refs": lambda: session.set_refs(body["refs"]),
                "/api/touch": lambda: session.touch(body["side"], body["ref"]),
                "/api/probe": session.probe,
                "/api/solve": session.solve,
                "/api/start": lambda: session.start(bool(body.get("dry"))),
                "/api/next": session.next,
                "/api/forget": session.forget_positions,
                "/api/cont": lambda: session.set_cont(bool(body.get("on"))),
                "/api/lift": session.lift,
                "/api/lower": session.lower,
                "/api/new_registration": session.new_registration,
                "/api/goto": lambda: session.goto(body["side"], body["pad"]),
                "/api/aim": lambda: session.aim_report(body["side"], body["pad"],
                                                       float(body["dx"]), float(body["dy"])),
            }
            fn = routes.get(self.path)
            if not fn:
                return self._send(404, {"error": "not found"})
            try:
                fn()
                self._send(200, {"ok": True})
            except (SessionError, ValueError, KeyError) as e:
                session.say(f"ERROR {e}")
                self._send(400, {"error": str(e)})
            except Exception as e:
                session.say(f"ERROR {e}")
                traceback.print_exc()
                self._send(500, {"error": str(e)})
    return Handler


def main():
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(HERE / "machine.json"))
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args()
    session = Session(machine.load(a.config), store=HERE / "session.json")
    server = ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(session))
    print(f"TwinTap app running: open http://127.0.0.1:{a.port}  (Ctrl+C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        session.stop()
        session.disconnect()


if __name__ == "__main__":
    main()
