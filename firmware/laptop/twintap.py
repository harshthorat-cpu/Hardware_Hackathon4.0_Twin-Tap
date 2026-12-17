"""TwinTap laptop program.
  python twintap.py plan board.json                       show the test plan, no hardware needed
  python twintap.py demo board.json [faults]              full run on a pretend machine, no hardware needed
  python twintap.py console COM4                          type firmware commands by hand, or "run board.json"
  python twintap.py run board.json COM4                   run the job and write report.csv
  python twintap.py import design.d356 board.json CX CY [ANGLE]
                                                          make board.json from a KiCad netlist export
Faults for demo: short=N1,N2 joins two nets, open=P3 disconnects a pad.
CX CY is the point of the design that sits at the centre of the deck, in mm as written in the .d356 file.
Real hardware needs pyserial, which the ESP-IDF terminal already has."""
import csv, itertools, json, math, os, re, subprocess, sys, tempfile, time

PIVOT, R_MIN, R_MAX, SWING_MAX, MIN_DX = 76, 56, 96, 15, 16  # keep equal to main/config.h
MAX_ISO = 4    # most isolation tests for one pair of nets
MIN_PAD = 1.5  # mm. Smaller pads are left out when importing a design


def reach(dx, dy):
    return R_MIN - .05 < math.hypot(dx, dy) < R_MAX + .05 and abs(math.degrees(math.atan2(dy, dx))) <= SWING_MAX


def order(p, q):
    """Left pad goes to tip A. Returns (A, B), or None if this pair can't be probed."""
    a, b = sorted((p, q), key=lambda k: k["x"])
    ok = b["x"] - a["x"] >= MIN_DX and reach(PIVOT + a["x"], a["y"]) and reach(PIVOT - b["x"], -b["y"])
    return (a, b) if ok else None


def travel(t, pos):
    """Roughly how far the arms go from the last test to this one."""
    return 0 if pos is None else max(abs(t[1]["x"] - pos[0]["x"]) + abs(t[1]["y"] - pos[0]["y"]),
                                     abs(t[2]["x"] - pos[1]["x"]) + abs(t[2]["y"] - pos[1]["y"]))


def nearest(tests, pos=None):
    """Order tests so the arms travel less."""
    out, tests = [], list(tests)
    while tests:
        t = min(tests, key=lambda t: travel(t, pos))
        tests.remove(t)
        out.append(t)
        pos = t[1:]
    return out


class LinkTests:
    """Chooses link tests one at a time, until every pad is joined to the rest of its net.
    If a test fails, other pairs are tried, so one broken pad doesn't leave the good pads unproven."""
    GIVE_UP = 2   # failures before a pad that never passed is left alone

    def __init__(self, board):
        self.pairs = [("LINK", *ab) for p, q in itertools.combinations(board["pads"], 2)
                      if p["net"] == q["net"] and (ab := order(p, q))]
        self.group = {p["pad"]: p["pad"] for p in board["pads"]}
        self.fails = dict.fromkeys(self.group, 0)
        self.proven = set()

    def root(self, k):
        while self.group[k] != k: k = self.group[k]
        return k

    def next(self, pos):
        tired = {k for k, n in self.fails.items() if n >= self.GIVE_UP} - self.proven
        self.pairs = [t for t in self.pairs if self.root(t[1]["pad"]) != self.root(t[2]["pad"])]
        usable = [t for t in self.pairs if not {t[1]["pad"], t[2]["pad"]} & tired]
        return min(usable, key=lambda t: travel(t, pos), default=None)

    def result(self, t, passed):
        self.pairs.remove(t)
        pads = [p["pad"] for p in t[1:]]
        if passed:
            self.group[self.root(pads[0])] = self.root(pads[1])
            self.proven |= set(pads)
        else:
            for k in pads: self.fails[k] += 1


def plan(board, proven=None):
    """proven: pads that passed a link test. Isolation tests prefer them, because a broken pad hides a short."""
    nets, skipped = {}, []
    for p in board["pads"]:
        nets.setdefault(p["net"], []).append(p)
    links, isos = [], []
    for net, pads in nets.items():  # enough links to join every pad of the net
        group = {p["pad"]: p["pad"] for p in pads}
        def root(k):
            while group[k] != k: k = group[k]
            return k
        for p, q in itertools.combinations(pads, 2):
            ab = order(p, q)
            if ab and root(p["pad"]) != root(q["pad"]):
                group[root(p["pad"])] = root(q["pad"])
                links.append(("LINK", *ab))
        parts = len({root(k) for k in group})
        if parts > 1: skipped.append(f"net {net}: {parts} groups of pads can't be checked against each other")
    linked = proven if proven is not None else {p["pad"] for t in links for p in t[1:]}
    for m, n in itertools.combinations(nets, 2):  # one isolation test for each pair of nets, if it uses proven pads
        pairs = [ab for p in nets[m] for q in nets[n] if (ab := order(p, q))]
        if pairs:
            best = max(sum(p["pad"] in linked for p in ab) for ab in pairs)
            choice = {}   # any unproven pad could be the broken one, so try each of them
            for ab in pairs:
                unproven = frozenset(p["pad"] for p in ab if p["pad"] not in linked)
                if len(ab) - len(unproven) == best: choice.setdefault(unproven, ab)
            isos += [("ISO", *ab) for ab in list(choice.values())[:MAX_ISO]]
        else: skipped.append(f"nets {m} and {n}: no reachable pad pair")
    return nearest(links), nearest(isos), skipped


class Link:
    """The connection to the machine. Every command gets exactly one final "ok" or "error: ..." line."""
    def __init__(self, port):
        self.sim = None
        if port.startswith("sim:"):
            self.sim = subprocess.Popen(port[4:].split("|"), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, text=True)
        else:
            import serial
            self.s = serial.Serial(None, 115200, timeout=0.2)  # short, so Ctrl+C is noticed quickly
            self.s.dtr = self.s.rts = False                    # these lines can reset the ESP32
            self.s.port = port
            self.s.open()
            self.s.reset_input_buffer()

    def write(self, text):
        if self.sim: self.sim.stdin.write(text); self.sim.stdin.flush()
        else: self.s.write(text.encode())

    def reply(self, cmd, seconds):
        """Lines up to the final one. Returns (lines, error or None)."""
        out, buf, end = [], b"", time.monotonic() + seconds
        while True:
            if self.sim:
                t = self.sim.stdout.readline()
                if not t: raise RuntimeError(f"no reply to {cmd}")
            else:
                buf += self.s.readline()
                if not buf.endswith(b"\n"):
                    if time.monotonic() > end: raise RuntimeError(f"no reply to {cmd}")
                    continue
                t, buf = buf.decode(errors="replace"), b""
            t = t.strip()
            if t == "ok": return out, None
            if t.startswith("error"): return out, t
            if t: out.append(t)

    def send(self, cmd):
        """Send one command and wait for it to finish. Returns its output lines. Ctrl+C stops the machine."""
        self.write(cmd + "\n")
        try:
            out, error = self.reply(cmd, 90)
        except KeyboardInterrupt:
            self.write("!")
            while self.reply("stop", 5)[1]: pass   # the cut-off command's error, then the stop's own ok
            raise RuntimeError("stopped by Ctrl+C. Check the machine, then send M999 and M710 P0") from None
        if error: raise RuntimeError(f"{cmd}: {error}")
        return out


def run(board, dev, out="report.csv"):
    skipped = plan(board)[2]
    state = " ".join(dev.send("M114"))
    if not all(k in state for k in ("camZero=1", "swingZero=1", "homed=1", "stopped=0")):
        raise RuntimeError("machine isn't ready. In the console: jog the cam low, M702, align the swing marks, M701, G28")
    rows, links = [], LinkTests(board)
    proven = links.proven

    def test(i, kind, a, b):
        dev.send(f"G0 X{a['x']} Y{a['y']} U{b['x']} V{b['y']}")
        res = next(l for l in dev.send(f"M700 P{int(kind == 'LINK')} I{i}") if l.startswith("RESULT"))
        r = dict(w.split("=", 1) for w in res.split()[1:])
        if r["id"] != str(i) or r["bed"] != "DOWN": raise RuntimeError("bad reply: " + res)
        return r

    reference, healthy = None, True
    try:
        i, pos, isos = 0, None, None
        while True:
            t = links.next(pos) if isos is None else None
            if t is None:
                if isos is None: isos = nearest(plan(board, proven)[1], pos)   # now it's known which pads work
                if not isos: break
                t = isos.pop(0)
            kind, a, b = t
            pos, i = (a, b), i + 1
            r = test(i, kind, a, b)
            if kind == "LINK": links.result(t, r["verdict"] == "PASS")
            v = r["verdict"]
            if kind == "LINK" and v == "PASS":
                reference = reference or (kind, a, b)
            if kind == "ISO" and v == "PASS" and not {a["pad"], b["pad"]} <= proven:
                v = "PASS, CONTACT NOT CONFIRMED"
            rows.append([i, a["pad"], a["net"], a["x"], a["y"], b["pad"], b["net"], b["x"], b["y"], kind, r["mv"], v])
            print(f"{i:3} {a['pad']:>4}({a['net']}) - {b['pad']:>4}({b['net']})  expect {kind:4}  {r['mv']:>4} mV  {v}")
        if reference: healthy = test(0, *reference)["verdict"] == "PASS"
    finally:
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow("id,padA,netA,xA,yA,padB,netB,xB,yB,expected,mV,verdict".split(","))
            w.writerows(rows)
            for s in skipped: w.writerow(["UNTESTED", s])
            if not reference or not healthy: w.writerow(["WARNING", "probe contact check failed: don't trust the isolation passes"])
    dev.send("M30")
    bad = [r for r in rows if not r[-1].startswith("PASS")]
    for s in skipped: print("UNTESTED:", s)
    if not reference or not healthy: print("WARNING: probe contact check failed. Don't trust the isolation passes.")
    result = "FAIL" if bad else "INCOMPLETE" if skipped or not reference or not healthy or any("NOT" in r[-1] for r in rows) else "PASS"
    print(f"\nBOARD {result}: {len(rows)} tests, {len(bad)} faults. Saved {out}")
    return result


def load(name):
    with open(name, encoding="utf-8") as f: return json.load(f)


def console(port):
    dev = Link(port)
    print('Type commands, or "run board.json". Ctrl+C stops a move, or quits when nothing is moving.')
    while True:
        try: cmd = input("> ").strip() or "M114"
        except (KeyboardInterrupt, EOFError): return
        try:
            if cmd.lower().startswith("run "): run(load(cmd[4:].strip()), dev)
            else: print("\n".join(dev.send(cmd) + ["ok"]))
        except (RuntimeError, OSError, ValueError) as e: print(e)


def demo(board, faults, out="report.csv"):
    """Runs the job on the real firmware code with a pretend machine and a pretend board."""
    exe = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "test", "twintap_sim.exe")
    if not os.path.exists(exe): raise RuntimeError("build the pretend machine first with test\\run.ps1")
    group = {p["pad"]: p["net"] for p in board["pads"]}   # how the pretend board is really wired
    for f in faults:
        kind, _, what = f.partition("=")
        names = what.split(",")
        if kind == "short" and len(names) == 2 and set(names) <= set(group.values()):
            group = {k: names[0] if n == names[1] else n for k, n in group.items()}
        elif kind == "open" and what in group: group[what] = "open " + what
        else: raise RuntimeError(f"unknown fault {f}. Use short=N1,N2 or open=P3")
    number = {n: i for i, n in enumerate(sorted(set(group.values())))}
    with tempfile.TemporaryDirectory() as d:
        pads = os.path.join(d, "pads.txt")
        with open(pads, "w") as f:
            for p in board["pads"]: f.write(f"{p['x']} {p['y']} {number[group[p['pad']]]}\n")
        dev = Link(f"sim:{exe}|{pads}")
        try:
            for cmd in ("M702", "M701", "G28"): dev.send(cmd)   # a person does this on the real machine
            result = run(board, dev, out)
        finally:
            dev.sim.stdin.close()
            took = re.search(r"machine time (\d+)", dev.sim.stderr.read())
            dev.sim.wait()
            dev.sim.stdout.close()
            dev.sim.stderr.close()
        if took: print(f"The real machine would take about {int(took[1]) / 60:.0f} minutes, including homing.")
        return result


def read_d356(name, centre, angle=0):
    """Pads on the top side of a KiCad IPC-D-356 export. Returns (pads, how many were left out and why)."""
    with open(name, encoding="utf-8", errors="replace") as f: lines = f.read().splitlines()
    if not any(l.startswith("P  UNITS CUST 0") for l in lines): raise RuntimeError("not a KiCad IPC-D-356 file")
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    pads, seen, left = [], {}, {"through-hole or via": 0, "no net": 0, "not open on top": 0, "too small": 0}
    for l in lines:
        if l.startswith("317"): left["through-hole or via"] += 1
        if not l.startswith("327"): continue
        net, ref, pin = l[3:17].strip(), l[20:26].strip(), l[27:31].strip()
        m = re.search(r"A(\d\d)X([+-]\d+)Y([+-]\d+)X(\d+)Y(\d+)R\d+\s*S(\d)", l)
        if not net or net.upper() in ("N/C", "NC"): left["no net"] += 1; continue
        if not m or m[1] != "01" or m[6] not in "02": left["not open on top"] += 1; continue
        x, y, w, h = (int(v) * 0.00254 for v in m.groups()[1:5])   # file units are 0.0001 inch
        if min(w, h or w) < MIN_PAD: left["too small"] += 1; continue
        x, y = x - centre[0], y - centre[1]
        pad = f"{ref}.{pin}"
        seen[pad] = seen.get(pad, 0) + 1
        if seen[pad] > 1: pad += f"#{seen[pad]}"
        pads.append({"pad": pad, "x": round(c * x - s * y, 3), "y": round(s * x + c * y, 3), "net": net})
    return pads, left


def import_board(src, dst, cx, cy, angle=0):
    pads, left = read_d356(src, (cx, cy), angle)
    if not pads: raise RuntimeError("no usable pads found")
    if os.path.exists(dst): raise RuntimeError(f"{dst} already exists, choose another name")
    with open(dst, "w", encoding="utf-8") as f: json.dump({"name": os.path.basename(src), "pads": pads}, f, indent=1)
    near = sum(reach(PIVOT + p["x"], p["y"]) or reach(PIVOT - p["x"], -p["y"]) for p in pads)
    print(f"{len(pads)} pads saved to {dst}, {near} of them within reach.")
    for why, n in left.items():
        if n: print(f"left out, {why}: {n}")


def main(a):
    if len(a) == 2 and a[0] == "plan":
        L, I, S = plan(load(a[1]))
        for t in L + I: print(f"{t[0]:4} A={t[1]['pad']}({t[1]['net']}) B={t[2]['pad']}({t[2]['net']})")
        print(f"{len(L)} link tests, {len(I)} isolation tests")
        for s in S: print("UNTESTED:", s)
    elif len(a) >= 2 and a[0] == "demo": demo(load(a[1]), a[2:])
    elif len(a) == 2 and a[0] == "console": console(a[1])
    elif len(a) == 3 and a[0] == "run": run(load(a[1]), Link(a[2]))
    elif len(a) in (5, 6) and a[0] == "import": import_board(a[1], a[2], *map(float, a[3:]))
    else: print(__doc__)


if __name__ == "__main__":
    try: main(sys.argv[1:])
    except (RuntimeError, OSError, ValueError) as e: sys.exit(f"Error: {e}")
