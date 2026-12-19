"""Execute a TwinTap G-code test program on the combined master.

    python run.py --master COM8 job.gcode [--config machine.json] [--dry-run] [--only 1-5]

Before starting, the operator sets every axis to its zero mark by hand:
both arms at their zero-angle marks, both racks at their zero marks and the
cam marks aligned (bed fully down). Position is then counted in steps.

Per test (M20 continuity / M21 isolation):
  1. probe must read OPEN with the bed down (else ERR: tips touching / short to frame)
  2. retract both racks to zero, swing both arms, extend both racks
     (every final approach comes from the same side to take up backlash)
  3. lift the bed (cam), settle, read the probe twice
  4. lower the bed; an open continuity reading is retried once
  5. probe must read OPEN again with the bed down
Results: PASS / OPEN_SUSPECT for M20, SHORT / ISOLATED_UNVERIFIED for M21,
RETEST when readings disagree or are in between. Missing contact can never
prove isolation, so an open M21 is reported as ISOLATED_UNVERIFIED.

Arms move only when the step count says the bed is down. Any error, fault
or Ctrl+C stops the machine (raw STOP) and ends the run; nothing is retried
automatically except the single re-contact of an open continuity test.
"""
import argparse
import csv
import re
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
try:
    from . import machine
except ImportError:
    import machine

AXES = (1, 2, 3, 4, 5)


class MachineError(RuntimeError):
    pass


# ---------------------------------------------------------------- G-code

def parse_gcode(text):
    """Return a list of ('M20'|'M21', id, ax, ay, bx, by) and ('M30',)."""
    program = []
    for n, raw in enumerate(text.splitlines(), 1):
        line = re.sub(r"\(.*?\)", "", raw.split(";", 1)[0]).strip().upper()
        if not line:
            continue
        words = line.split()
        op = words[0]
        if op in ("G21", "G90"):
            continue
        if op in ("M20", "M21"):
            if len(words) != 6:
                raise ValueError(f"line {n}: {op} needs id ax ay bx by")
            try:
                tid = int(words[1])
                coords = [float(w) for w in words[2:]]
            except ValueError:
                raise ValueError(f"line {n}: bad number in {raw.strip()}")
            program.append((op, tid, *coords))
        elif op == "M30":
            program.append(("M30",))
        else:
            raise ValueError(f"line {n}: unsupported command {op}")
    return program


# ---------------------------------------------------------------- hardware

class SerialMachine:
    """Moves through jog_five transactions and reads the probe with SENSE."""

    def __init__(self, port, caps, log):
        from jog_five import jog
        self._jog, self.port, self.caps, self.log = jog, port, caps, log

    def move(self, axis, steps):
        cap = self.caps[str(axis)]
        while steps:
            chunk = max(-cap, min(cap, steps))
            self._jog(self.port, axis, chunk, confirm=lambda a, s: True, log=self.log)
            steps -= chunk

    def sense(self, timeout=3.0):
        self.port.write(b"SENSE\n")
        end, buf = time.monotonic() + timeout, b""
        while time.monotonic() < end:
            buf += self.port.read(256)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line.startswith("SENSE "):
                    self.log(line)
                    m = re.search(r"RAW=(-?\d+)", line)
                    raw_value = int(m.group(1)) if m else -1
                    if raw_value < 0 or "ADC=ERR" in line:
                        raise MachineError(f"ADC failure: {line}")
                    return raw_value
                if line.startswith("ERR"):
                    raise MachineError(f"SENSE refused: {line}")
        raise MachineError("No SENSE reply")

    def stop(self):
        self.port.write(b"!")

    def command(self, text, expect=None, timeout=1.0, settle=0.15):
        """Send one plain USB command and, if `expect` is given, wait for that reply.

        The settle delay matters: a raw STOP byte sent just before (every jog ends with
        one) makes board A discard the rest of that USB packet, which would swallow
        this command. Returns True when the expected reply arrived (or none expected)."""
        time.sleep(settle)
        self.port.write(text.encode("ascii") + b"\n")
        if not expect:
            return True
        end, buf = time.monotonic() + timeout, b""
        while time.monotonic() < end:
            buf += self.port.read(256)
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line == expect:
                    return True
                if line.startswith("ERR"):
                    self.log(f"{text}: {line}")
                    return False
        return False

    def pause(self, ms):
        time.sleep(ms / 1000.0)


# ---------------------------------------------------------------- runner

class Runner:
    def __init__(self, hw, cfg, log=print, dry_run=False, confirm=input):
        self.hw, self.cfg, self.log, self.dry, self.confirm = hw, cfg, log, dry_run, confirm
        self.kin = machine.Kinematics(cfg)
        self.pos = {a: 0 for a in AXES}

    # -- motion
    def _move(self, axis, steps):
        if steps:
            self.hw.move(axis, steps)
            self.pos[axis] += steps

    def _goto(self, axis, target):
        """Final approach always in the + direction, so backlash is taken up."""
        lash = self.cfg["backlash_steps"].get(str(axis), 0)
        delta = target - self.pos[axis]
        if delta < 0 and lash:
            self._move(axis, delta - lash)
            self._move(axis, lash)
        else:
            self._move(axis, delta)

    def bed_down(self):
        cam = self.cfg["cam"]
        return self.pos[cam["axis"]] % cam["rev_steps"] == 0

    def move_arms(self, targets):
        if not self.bed_down():
            raise MachineError("Refusing to move the arms: bed is not down")
        left, right = self.cfg["left"], self.cfg["right"]
        for arm in (left, right):                       # 1. retract both racks
            self._goto(arm["rack_axis"], 0)
        for arm in (left, right):                       # 2. swing
            self._goto(arm["swing_axis"], targets[arm["swing_axis"]])
        for arm in (left, right):                       # 3. extend
            self._goto(arm["rack_axis"], targets[arm["rack_axis"]])

    def lift(self):
        cam = self.cfg["cam"]
        self._move(cam["axis"], cam["lift_steps"])

    def lower(self):
        cam = self.cfg["cam"]
        if cam["lower"] == "forward":
            rev = cam["rev_steps"]
            self._move(cam["axis"], (-self.pos[cam["axis"]]) % rev)
        else:
            self._move(cam["axis"], -cam["lift_steps"])
        if not self.bed_down():
            raise MachineError("Cam did not return to its zero count")

    def park(self):
        self.move_arms({self.cfg["left"]["swing_axis"]: 0, self.cfg["left"]["rack_axis"]: 0,
                        self.cfg["right"]["swing_axis"]: 0, self.cfg["right"]["rack_axis"]: 0})

    # -- probe
    def state(self, raw):
        p = self.cfg["probe"]
        if raw <= p["short_max_raw"]:
            return "CLOSED"
        if raw >= p["open_min_raw"]:
            return "OPEN"
        return "UNSURE"

    def read(self):
        a, b = self.hw.sense(), self.hw.sense()
        sa, sb = self.state(a), self.state(b)
        return (sa if sa == sb else "UNSURE"), a

    def test(self, code, tid, ax, ay, bx, by):
        targets = self.kin.plan_pair(ax, ay, bx, by)
        if not self.dry:
            before, raw0 = self.read()
            if before != "OPEN":
                raise MachineError(f"test {tid}: probe reads {before} (RAW={raw0}) before lift; "
                                   "check the tips are not touching each other or the frame")
        self.move_arms(targets)
        if self.dry:
            self.confirm(f"[dry run] test {tid}: tips should be over ({ax},{ay}) and ({bx},{by}). "
                         "Check, then press Enter ")
            return "DRY_RUN", -1, 0
        tries = 0
        retries = self.cfg["probe"]["retries_on_open"]
        while True:
            tries += 1
            self.lift()
            self.hw.pause(self.cfg["cam"]["settle_ms"])
            seen, raw = self.read()
            self.lower()
            if seen == "OPEN" and code == "M20" and tries <= retries:
                continue
            break
        after, raw_after = self.read()
        if after != "OPEN":
            seen = "UNSURE"
            self.log(f"test {tid}: probe not OPEN after lowering (RAW={raw_after})")
        result = {("M20", "CLOSED"): "PASS", ("M20", "OPEN"): "OPEN_SUSPECT",
                  ("M21", "CLOSED"): "SHORT", ("M21", "OPEN"): "ISOLATED_UNVERIFIED"}
        return result.get((code, seen), "RETEST"), raw, tries

    def run(self, program, writer=None, only=None):
        results = []
        for step in program:
            if step[0] == "M30":
                self.park()
                self.log("OK PARK")
                continue
            code, tid = step[0], step[1]
            if only and tid not in only:
                continue
            try:
                res, raw, tries = self.test(*step)
            except machine.Unreachable as why:
                res, raw, tries = "UNREACHABLE", -1, 0
                self.log(f"test {tid}: unreachable: {why}")
            line = f"OK TEST {tid} {res} RAW={raw} TRIES={tries}"
            self.log(line)
            results.append((tid, code, res, raw, tries))
            if writer:
                writer(step, res, raw, tries)
        return results


def _ids(spec):
    out = set()
    for part in spec.split(","):
        a, _, b = part.partition("-")
        out.update(range(int(a), int(b or a) + 1))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("program")
    ap.add_argument("--master", required=True, help="Confirmed combined master COM port")
    ap.add_argument("--config", default=str(HERE / "machine.json"))
    ap.add_argument("--dry-run", action="store_true", help="Aim only: no lift, no probing")
    ap.add_argument("--only", help="Test ids to run, e.g. 1-3,7")
    ap.add_argument("--results", help="CSV output (default results_<time>.csv)")
    a = ap.parse_args(argv)

    cfg = machine.load(a.config)
    program = parse_gcode(Path(a.program).read_text(encoding="utf-8"))
    kin = machine.Kinematics(cfg)
    for step in program:   # Reject unreachable targets before anything moves.
        if step[0] != "M30":
            kin.plan_pair(*step[2:])
    out = Path(a.results or f"results_{datetime.now():%Y%m%d_%H%M%S}.csv")
    log_path = out.with_suffix(".log")

    print(f"{sum(s[0] != 'M30' for s in program)} tests. Results -> {out}")
    print("Set ALL axes to their zero marks: arms at zero angle, racks at zero, cam marks aligned.")
    print("No PCB powered. Hand on the motor power cutoff. Ctrl+C stops the machine.")
    if input("Type ZEROED to confirm and start: ").strip() != "ZEROED":
        raise SystemExit("Not started.")

    import serial
    with serial.Serial(a.master, 115200, timeout=0.03, write_timeout=0.5) as port, \
            open(log_path, "a", encoding="utf-8") as logf, \
            open(out, "w", newline="", encoding="utf-8") as f:
        def log(text):
            logf.write(text + "\n")
            logf.flush()
            if text.startswith(("OK ", "test ", "[dry")):
                print(text, flush=True)
        w = csv.writer(f)
        w.writerow(["id", "code", "ax", "ay", "bx", "by", "result", "raw", "tries"])

        def write(step, res, raw, tries):
            w.writerow([step[1], step[0], *step[2:], res, raw, tries])
            f.flush()

        hw = SerialMachine(port, cfg["jog_caps"], log)
        runner = Runner(hw, cfg, log, a.dry_run)
        try:
            runner.run(program, write, _ids(a.only) if a.only else None)
        except BaseException as e:
            hw.stop()
            print(f"STOPPED: {e}. Machine position is now unknown: re-zero by hand.")
            raise SystemExit(1)
    print(f"Done. Results in {out}")


if __name__ == "__main__":
    main()
