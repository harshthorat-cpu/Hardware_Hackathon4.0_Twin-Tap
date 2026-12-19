"""Print-at-100% bed template: zero crosshairs and board placement, no ruler needed.

    python template.py --ipc board.d356 --side bottom --out template.svg

Cut along the bed outline (74 x 48 mm) so the paper fits the bed exactly. If the
cut paper matches the bed edges, the print scale is right. Then:
  * zero: jog each arm until its probe hole is over its crosshair (L / R)
  * place the bare board so its pads sit over the pad outline (centre mark = bed centre)
Machine coordinates: +X right, +Y away from the operator (top of the page).
"""
import argparse
from pathlib import Path

try:
    from . import machine, plan
except ImportError:
    import machine, plan

BED_W, BED_H = 74.0, 48.0            # Bed 74 x 48 mm (operator update; CAD had 68 x 48)
BED_HOLES = []
CARD_W, CARD_H = 85.60, 53.98         # ISO/IEC 7810 ID-1: every bank / ATM / Aadhaar card                        # Hole positions of the new bed are not in the CAD export


def shapes(cfg, pads, title, ox=10.0, oy=10.0):
    """Drawing in page millimetres (y down). (ox, oy) = top-left of the bed outline."""
    import math
    X = lambda x: ox + BED_W / 2 + x
    Y = lambda y: oy + BED_H / 2 - y
    kin = machine.Kinematics(cfg)
    K, R, B, G = (0, 0, 0), (0.85, 0, 0), (0, 0, 0.8), (0.5, 0.5, 0.5)
    out = [("rect", X(-BED_W / 2), Y(BED_H / 2), BED_W, BED_H, K, 0.25, None)]
    for hx, hy in BED_HOLES:
        out.append(("circle", X(hx), Y(hy), 1.7, K, 0.15))
    out += [("line", X(-2), Y(0), X(2), Y(0), G, 0.15), ("line", X(0), Y(-2), X(0), Y(2), G, 0.15)]
    for side, label in (("left", "L"), ("right", "R")):
        arm = cfg[side]
        a = math.radians(arm["zero_angle_deg"])
        zx = arm["pivot"][0] + arm["r_zero"] * math.cos(a)
        zy = arm["pivot"][1] + arm["r_zero"] * math.sin(a)
        out += [("circle", X(zx), Y(zy), 1.15, R, 0.2),
                ("line", X(zx - 3), Y(zy), X(zx + 3), Y(zy), R, 0.12),
                ("line", X(zx), Y(zy - 3), X(zx), Y(zy + 3), R, 0.12),
                ("text", X(zx + 1.6), Y(zy - 2.6), 2.2, R, f"{label} zero", "start")]
    if pads:
        pts = [kin.board_to_machine(p.x, p.y) for p in pads]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        out.append(("rect", X(min(xs)), Y(max(ys)), max(xs) - min(xs), max(ys) - min(ys), B, 0.12, 1.0))
        for p, (mx, my) in zip(pads, pts):
            out.append(("rect", X(mx - p.w / 2), Y(my + p.h / 2), p.w, p.h, B, 0.1, None))
            out.append(("text", X(mx), Y(my) + 0.4, 1.2, B, p.name, "middle"))
    notes = [title, "PRINT AT 100% / ACTUAL SIZE (no fit-to-page).",
             f"Cut on the black outline: it must match the {BED_W:g} x {BED_H:g} mm bed.",
             "Top of page = away from you.",
             "Red: probe-hole zero (L / R). Blue: pads of the board as it lies."]
    for k, text in enumerate(notes):
        out.append(("text", ox, oy + BED_H + 10 + 4 * k, 2.6 if k == 0 else 2.2, K, text, "start"))
    # Scale check without a ruler: ISO/IEC 7810 ID-1 (bank / ATM / Aadhaar card) 85.60 x 53.98 mm.
    cy = oy + BED_H + 34
    out.append(("rect", ox, cy, CARD_W, CARD_H, K, 0.3, None))
    out.append(("text", ox + 4, cy + 8, 3.0, K, "SCALE CHECK: place any bank / ATM / Aadhaar card here.", "start"))
    out.append(("text", ox + 4, cy + 13, 3.0, K, "Its edges must match this box exactly.", "start"))
    out.append(("text", ox + 4, cy + 18, 3.0, K, "If not, the print was scaled: reprint at 100%.", "start"))
    out.append(("text", ox + 4, cy + 26, 2.4, K, f"Box = {CARD_W} x {CARD_H} mm (ID-1 card standard)", "start"))
    return out


def _hex(c):
    return "#%02x%02x%02x" % tuple(int(v * 255) for v in c)


def svg(cfg, pads, title):
    margin = 10.0
    W, H = max(BED_W, CARD_W) + 2 * margin + 60, BED_H + 2 * margin + 34 + CARD_H + 6
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" '
           f'viewBox="0 0 {W} {H}" font-family="Arial">']
    for s in shapes(cfg, pads, title, margin, margin):
        if s[0] == "rect":
            dash = f' stroke-dasharray="{s[7]} {s[7] * 0.6}"' if s[7] else ""
            out.append(f'<rect x="{s[1]}" y="{s[2]}" width="{s[3]}" height="{s[4]}" fill="none" '
                       f'stroke="{_hex(s[5])}" stroke-width="{s[6]}"{dash}/>')
        elif s[0] == "circle":
            out.append(f'<circle cx="{s[1]}" cy="{s[2]}" r="{s[3]}" fill="none" '
                       f'stroke="{_hex(s[4])}" stroke-width="{s[5]}"/>')
        elif s[0] == "line":
            out.append(f'<line x1="{s[1]}" y1="{s[2]}" x2="{s[3]}" y2="{s[4]}" '
                       f'stroke="{_hex(s[5])}" stroke-width="{s[6]}"/>')
        else:
            out.append(f'<text x="{s[1]}" y="{s[2]}" font-size="{s[3]}" fill="{_hex(s[4])}" '
                       f'text-anchor="{s[6]}">{s[5]}</text>')
    out.append("</svg>")
    return "\n".join(out)


def pdf(cfg, pads, title):
    """Exact-scale single A4 page (vector). 1 mm = 72 / 25.4 pt."""
    k = 72 / 25.4
    PH = 297.0
    P = lambda x, y: (x * k, (PH - y) * k)
    ops = ["1 J 1 j"]
    for line, (y, size) in zip(("PRINT AT 100% / ACTUAL SIZE", "DO NOT FIT TO PAGE OR SHRINK"),
                               ((14.0, 6.0), (21.0, 4.5))):
        px, py = P(20.0, y)
        ops.append(f"BT /F1 {size * k:.2f} Tf 0.85 0 0 rg {px:.2f} {py:.2f} Td ({line}) Tj ET")
    for s in shapes(cfg, pads, title, 20.0, 30.0):
        if s[0] == "text":
            _, x, y, size, c, text, anchor = s
            if anchor == "middle":
                x -= 0.5 * size * 0.5 * len(text)   # Helvetica average glyph ~0.5 em
            px, py = P(x, y)
            safe = text.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")
            ops.append(f"BT /F1 {size * k:.2f} Tf {c[0]} {c[1]} {c[2]} rg {px:.2f} {py:.2f} Td ({safe}) Tj ET")
            continue
        color, width = (s[5], s[6]) if s[0] in ("rect", "line") else (s[4], s[5])
        ops.append(f"{color[0]} {color[1]} {color[2]} RG {width * k:.3f} w")
        dash = s[7] if s[0] == "rect" else None
        ops.append(f"[{dash * k:.2f} {dash * 0.6 * k:.2f}] 0 d" if dash else "[] 0 d")
        if s[0] == "rect":
            x, y = P(s[1], s[2] + s[4])
            ops.append(f"{x:.3f} {y:.3f} {s[3] * k:.3f} {s[4] * k:.3f} re S")
        elif s[0] == "line":
            (x1, y1), (x2, y2) = P(s[1], s[2]), P(s[3], s[4])
            ops.append(f"{x1:.3f} {y1:.3f} m {x2:.3f} {y2:.3f} l S")
        else:
            cx, cy = P(s[1], s[2])
            r, c = s[3] * k, s[3] * k * 0.5523
            ops.append(f"{cx + r:.3f} {cy:.3f} m "
                       f"{cx + r:.3f} {cy + c:.3f} {cx + c:.3f} {cy + r:.3f} {cx:.3f} {cy + r:.3f} c "
                       f"{cx - c:.3f} {cy + r:.3f} {cx - r:.3f} {cy + c:.3f} {cx - r:.3f} {cy:.3f} c "
                       f"{cx - r:.3f} {cy - c:.3f} {cx - c:.3f} {cy - r:.3f} {cx:.3f} {cy - r:.3f} c "
                       f"{cx + c:.3f} {cy - r:.3f} {cx + r:.3f} {cy - c:.3f} {cx + r:.3f} {cy:.3f} c S")
    stream = "\n".join(ops).encode("latin-1", "replace")
    objs = [b"<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>",
            b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
            b"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 595.28 841.89] "
            b"/Resources << /Font << /F1 5 0 R >> >> /Contents 4 0 R >>",
            b"<< /Length %d >>\nstream\n" % len(stream) + stream + b"\nendstream",
            b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
    out, offsets = bytearray(b"%PDF-1.4\n"), []
    for i, body in enumerate(objs, 1):
        offsets.append(len(out))
        out += b"%d 0 obj\n" % i + body + b"\nendobj\n"
    xref = len(out)
    out += b"xref\n0 %d\n0000000000 65535 f \n" % (len(objs) + 1)
    out += b"".join(b"%010d 00000 n \n" % o for o in offsets)
    out += b"trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n" % (len(objs) + 1, xref)
    return bytes(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ipc", help="IPC-D-356 netlist of the board to place (optional)")
    ap.add_argument("--side", choices=["top", "bottom"], default="top")
    ap.add_argument("--config", default="machine.json")
    ap.add_argument("--out", default="template.pdf", help="Output .pdf (A4, exact scale) or .svg")
    a = ap.parse_args(argv)
    cfg = machine.load(a.config)
    pads = []
    if a.ipc:
        pads, _ = plan.load_pads(ipc=a.ipc, side=a.side)
        plan.place(pads, a.side)
    title = f"TwinTap bed template - {Path(a.ipc).name + ' (' + a.side + ' up)' if a.ipc else 'zero only'}"
    if a.out.lower().endswith(".pdf"):
        Path(a.out).write_bytes(pdf(cfg, pads, title))
        print(f"Wrote {a.out} (A4). Print at 100% / Actual size, never fit-to-page.")
    else:
        Path(a.out).write_text(svg(cfg, pads, title), encoding="utf-8")
        print(f"Wrote {a.out}. Open it in a browser and print at 100% scale.")


if __name__ == "__main__":
    main()
