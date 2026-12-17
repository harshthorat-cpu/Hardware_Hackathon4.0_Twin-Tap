"""Runs the laptop program against the real firmware code on a pretend machine."""
import contextlib, csv, io, os, re, sys, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "laptop"))
sys.dont_write_bytecode = True
import twintap as tt

board = tt.load(os.path.join(HERE, "..", "laptop", "board.json"))
tmp = tempfile.mkdtemp()
report = os.path.join(tmp, "report.csv")
count = 0


def check(ok, what):
    global count
    count += 1
    if not ok: sys.exit(f"FAILED laptop test: {what}")


def job(*faults, b=board):
    """Returns (overall result, [(net, net, expected, verdict)], printed text)."""
    text = io.StringIO()
    with contextlib.redirect_stdout(text): result = tt.demo(b, faults, report)
    with open(report, newline="") as f: rows = [r for r in csv.reader(f) if r[0].isdigit()]
    return result, [(r[2], r[6], r[9], r[11], r[1], r[5]) for r in rows], text.getvalue()


# The limits in the laptop program are the same as in the firmware
config = open(os.path.join(HERE, "..", "main", "config.h")).read()
limit = lambda name: float(re.search(rf"#define {name}\s+([\d.]+)", config)[1])
check((tt.PIVOT, tt.R_MIN, tt.R_MAX, tt.SWING_MAX, tt.MIN_DX) ==
      tuple(limit(n) for n in ("PIVOT_X_MM", "R_MIN_MM", "R_MAX_MM", "SWING_MAX_DEG", "MIN_TIP_DX_MM")), "limits match config.h")

# A good board passes, and every pair of nets was tested
result, rows, text = job()
check(result == "PASS" and "UNTESTED" not in text, "good board passes")
check(all(v == "PASS" for *_, v, _, _ in rows), "every test on a good board passes")
nets = sorted({p["net"] for p in board["pads"]})
check({frozenset(r[:2]) for r in rows if r[2] == "ISO"} == {frozenset((a, b)) for a in nets for b in nets if a < b}, "all net pairs")

# Every possible short is found, and nothing else is blamed
for i, a in enumerate(nets):
    for b in nets[i + 1:]:
        result, rows, _ = job(f"short={a},{b}")
        bad = [r for r in rows if not r[3].startswith("PASS")]
        check(result == "FAIL" and bad and all({r[0], r[1]} == {a, b} and r[3] == "SHORT" for r in bad), f"short {a} {b}")

# Every possible broken pad is found
for p in board["pads"]:
    result, rows, _ = job(f"open={p['pad']}")
    bad = [r for r in rows if not r[3].startswith("PASS")]
    check(result == "FAIL" and bad and all(r[3] == "OPEN" and p["pad"] in r[4:] for r in bad), f"open {p['pad']}")

# Two faults at once
result, rows, _ = job("short=N1,N5", "open=P8")
check({r[3] for r in rows if not r[3].startswith("PASS")} == {"SHORT", "OPEN"}, "short and open together")

# A broken pad must not hide a short: for every broken pad, every short involving its net is still found
for p in board["pads"]:
    for other in nets:
        if other == p["net"]: continue
        _, rows, _ = job(f"short={p['net']},{other}", f"open={p['pad']}")
        check(any(r[3] == "SHORT" and {r[0], r[1]} == {p["net"], other} for r in rows), f"short {p['net']} {other} with {p['pad']} broken")

# A board with no connection tests can't prove that the probes touched
result, rows, text = job(b={"pads": [{"pad": "A", "x": -10, "y": 0, "net": "1"}, {"pad": "B", "x": 10, "y": 0, "net": "2"}]})
check(result == "INCOMPLETE" and rows[0][3] == "PASS, CONTACT NOT CONFIRMED", "unproven contact is flagged")

# KiCad import
src = os.path.join(tmp, "t.d356")
with open(src, "w") as f:
    f.write("P  CODE 00\nP  UNITS CUST 0\n"
            "327GND              R1    -1          A01X+010000Y-020000X0787Y0787R000 S2\n"
            "327VCC              R1    -2          A01X+014000Y-020000X0787Y0787R000 S2\n"
            "327VCC              R2    -1          A01X+014000Y-020000X0197Y0197R000 S2\n"
            "327VCC              R3    -1          A02X+014000Y-020000X0787Y0787R000 S1\n"
            "317GND              VIA         D0157PA00X+010000Y-020000X0315Y0000R000S3\n999\n")
pads, left = tt.read_d356(src, (25.4, -50.8))
check(pads == [{"pad": "R1.1", "x": 0.0, "y": 0.0, "net": "GND"}, {"pad": "R1.2", "x": 10.16, "y": 0.0, "net": "VCC"}], "d356 pads")
check(left == {"through-hole or via": 1, "no net": 0, "not open on top": 1, "too small": 1}, "d356 left out")
check(tt.read_d356(src, (25.4, -50.8), 90)[0][1]["y"] == 10.16, "d356 rotation")

print(f"PASSED: {count} laptop checks")
