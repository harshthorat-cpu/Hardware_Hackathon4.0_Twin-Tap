"""Gerber (+ drill, + optional IPC-D-356) -> TwinTap G-code test program.

    python plan.py --top board-F_Cu.gbr [--bottom board-B_Cu.gbr] [--drill board.drl]
                   [--ipc board.d356] [--config machine.json] --out job.gcode

Coordinates in the G-code are BOARD coordinates (mm, from the Gerber origin).
run.py converts them to motor steps using machine.json, so the same program can
be re-run after the board is re-registered without re-planning.

Every pad pair that cannot be reached is written to <out>.skipped.csv with the reason.
"""
import argparse
import csv
import math
from datetime import datetime
from pathlib import Path

try:
    from . import gerber, netlist, machine
except ImportError:  # Run as a script.
    import gerber, netlist, machine


def _orient(kin, a, b):
    """Return (left_pad, right_pad) or raise Unreachable with both reasons."""
    reasons = []
    for left, right in ((a, b), (b, a)):
        try:
            kin.plan_pair(left.x, left.y, right.x, right.y)
            return left, right
        except machine.Unreachable as why:
            reasons.append(str(why))
    raise machine.Unreachable("; ".join(reasons))


def _feasible(kin, a, b):
    try:
        return _orient(kin, a, b)
    except machine.Unreachable:
        return None


def place(pads, side="top", center=True):
    """Move pads into bed coordinates as the board will lie, probed side up.

    Centring puts the middle of the pad bounding box at the board origin.
    A board probed from the bottom lies flipped, so X is mirrored.
    Returns the (cx, cy) offset that was subtracted.
    """
    cx = cy = 0.0
    if center and pads:
        xs, ys = [p.x for p in pads], [p.y for p in pads]
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    for p in pads:
        p.x, p.y = p.x - cx, p.y - cy
        if side == "bottom":
            p.x = -p.x
    return cx, cy


def plan(pads, cfg, max_iso=50, max_tests=250):
    """Choose test pairs the two arms can actually reach.

    Continuity: for each net, a spanning forest over reachable pad pairs, so
    every pad is linked to the others through tested pairs (shortest pairs
    first). Pads that cannot be paired with any other pad are reported.
    Isolation: one test per pair of nets, using any reachable pad pair (the
    largest pads first). A short anywhere between two nets shows between any
    of their pads, provided each net is itself continuous.
    """
    kin = machine.Kinematics(cfg)
    by_net = {}
    for p in pads:
        by_net.setdefault(p.net, []).append(p)
    tests, skipped = [], []

    for net in sorted(by_net):
        group = by_net[net]
        if len(group) < 2:
            continue
        edges = []
        for i in range(len(group)):
            for j in range(i + 1, len(group)):
                pair = _feasible(kin, group[i], group[j])
                if pair:
                    d = math.hypot(group[i].x - group[j].x, group[i].y - group[j].y)
                    edges.append((d, i, j, pair))
        parent = list(range(len(group)))

        def find(k):
            while parent[k] != k:
                parent[k] = parent[parent[k]]
                k = parent[k]
            return k
        for d, i, j, pair in sorted(edges, key=lambda e: e[0]):
            ri, rj = find(i), find(j)
            if ri != rj:
                parent[rj] = ri
                tests.append(("M20", *pair))
        roots = {}
        for k in range(len(group)):
            roots.setdefault(find(k), []).append(group[k])
        parts = sorted(roots.values(), key=len, reverse=True)
        for part in parts[1:]:
            for p in part:
                skipped.append(("CONT", p, parts[0][0],
                                f"{p.name} cannot be linked to the rest of {net} by any reachable pair"))

    iso = []
    nets = sorted(by_net)
    size = lambda p: min(p.w, p.h)
    for i in range(len(nets)):
        for j in range(i + 1, len(nets)):
            candidates = sorted(((a, b) for a in by_net[nets[i]] for b in by_net[nets[j]]),
                                key=lambda ab: -min(size(ab[0]), size(ab[1])))
            pair = next((pr for pr in (_feasible(kin, a, b) for a, b in candidates) if pr), None)
            if pair:
                iso.append(("M21", *pair))
            else:
                a, b = candidates[0]
                skipped.append(("ISO", a, b, f"no reachable pad pair between {nets[i]} and {nets[j]}"))
    if len(iso) > max_iso:
        skipped += [("LIMIT", t[1], t[2], f"over --max-iso {max_iso}") for t in iso[max_iso:]]
        iso = iso[:max_iso]
    tests += iso
    if len(tests) > max_tests:
        skipped += [("LIMIT", t[1], t[2], f"over --max-tests {max_tests}") for t in tests[max_tests:]]
        tests = tests[:max_tests]
    return tests, skipped


def write_gcode(path, tests, sources, cfg, warnings):
    lines = [
        "; TwinTap test program",
        f"; generated {datetime.now():%Y-%m-%d %H:%M} from {', '.join(sources)}",
        "; M20 id ax ay bx by = continuity (expect connected)",
        "; M21 id ax ay bx by = isolation  (expect NOT connected)",
        "; a = LEFT probe pad, b = RIGHT probe pad, board coordinates in mm",
        f"; board registration: origin {cfg['board']['origin']} rotation "
        f"{cfg['board']['rotation_deg']} deg mirror {cfg['board']['mirror_x']}",
    ]
    lines += [f"; WARNING {w}" for w in warnings]
    lines += ["G21 ; millimetres", "G90 ; absolute"]
    for i, (code, a, b) in enumerate(tests, 1):
        lines.append(f"{code} {i} {a.x:.3f} {a.y:.3f} {b.x:.3f} {b.y:.3f} "
                     f"; {a.name}({a.net}) - {b.name}({b.net})")
    lines.append("M30 ; park")
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_skipped(path, skipped):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["kind", "pad_a", "net_a", "ax", "ay", "pad_b", "net_b", "bx", "by", "reason"])
        for kind, a, b, why in skipped:
            w.writerow([kind, a.name, a.net, f"{a.x:.3f}", f"{a.y:.3f}",
                        b.name, b.net, f"{b.x:.3f}", f"{b.y:.3f}", why])


def load_pads(top=None, bottom=None, drill=None, ipc=None, min_pad=0.6, include_vias=False,
              side="top"):
    if ipc:
        return netlist.pads_from_ipc356(Path(ipc).read_text(encoding="ascii", errors="replace"),
                                        min_pad, side, include_vias)
    if side != "top":
        raise ValueError("--side bottom is supported with --ipc only (use --top for the probed copper)")
    if not top:
        raise ValueError("Give --top (copper Gerber) or --ipc (IPC-D-356 netlist)")
    read = lambda p: Path(p).read_text(encoding="ascii", errors="replace")
    t = gerber.parse_gerber(read(top))
    b = gerber.parse_gerber(read(bottom)) if bottom else None
    holes = gerber.parse_excellon(read(drill)) if drill else []
    return netlist.pads_from_copper(t, b, holes, min_pad, include_vias)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--top", help="Top copper Gerber (probed side)")
    ap.add_argument("--bottom", help="Bottom copper Gerber (for connectivity through vias)")
    ap.add_argument("--drill", help="Excellon drill file (plated holes join layers)")
    ap.add_argument("--ipc", help="IPC-D-356 netlist: preferred source of nets and pads")
    ap.add_argument("--config", default="machine.json")
    ap.add_argument("--out", default="job.gcode")
    ap.add_argument("--min-pad", type=float, default=0.6, help="Smallest probe-able pad (mm)")
    ap.add_argument("--include-vias", action="store_true")
    ap.add_argument("--max-iso", type=int, default=50)
    ap.add_argument("--max-tests", type=int, default=250)
    ap.add_argument("--side", choices=["top", "bottom"], default="top",
                    help="Board face the probes touch (bottom = board lies flipped, X mirrored)")
    ap.add_argument("--no-center", action="store_true", help="Keep CAD coordinates (no centring)")
    a = ap.parse_args(argv)

    cfg = machine.load(a.config)
    pads, warnings = load_pads(a.top, a.bottom, a.drill, a.ipc, a.min_pad, a.include_vias, a.side)
    if len(pads) < 2:
        raise SystemExit("Fewer than two probe-able pads found. Check layers, --side and --min-pad.")
    cx, cy = place(pads, a.side, not a.no_center)
    xs, ys = [p.x for p in pads], [p.y for p in pads]
    warnings.append(f"pads placed for the {a.side} side up; CAD offset ({cx:.3f}, {cy:.3f}) removed; "
                    f"extent {max(xs) - min(xs):.1f} x {max(ys) - min(ys):.1f} mm")
    tests, skipped = plan(pads, cfg, a.max_iso, a.max_tests)
    sources = [Path(p).name for p in (a.ipc, a.top, a.bottom, a.drill) if p]
    write_gcode(a.out, tests, sources, cfg, warnings)
    skip_path = str(Path(a.out).with_suffix(".skipped.csv"))
    write_skipped(skip_path, skipped)
    nets = len({p.net for p in pads})
    cont = sum(t[0] == "M20" for t in tests)
    print(f"{len(pads)} pads on {nets} nets -> {cont} continuity + {len(tests) - cont} isolation tests")
    print(f"{len(skipped)} pairs skipped (see {skip_path})")
    for w in warnings:
        print("WARNING", w)
    print(f"Wrote {a.out}. Review it, then dry-run with run.py --dry-run first.")


if __name__ == "__main__":
    main()
