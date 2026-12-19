"""Turn copper geometry (or an IPC-D-356 netlist) into test pads grouped by net.

Copper connectivity is geometric: two objects on the same layer are connected
when their shapes touch; plated holes join everything they touch on both layers.
An IPC-D-356 netlist, when supplied, is used instead because it is the designer's
intended connectivity, not an inference from artwork.
"""
import math
import re
from collections import defaultdict

EPS = 1e-6


class Pad:
    def __init__(self, name, net, x, y, w, h):
        self.name, self.net, self.x, self.y, self.w, self.h = name, net, x, y, w, h

    def __repr__(self):
        return f"Pad({self.name}, {self.net}, {self.x:.3f}, {self.y:.3f})"


# ---------------------------------------------------------------- geometry

def _seg_point(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L < EPS else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _cross(ax, ay, bx, by, cx, cy):
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _seg_seg(a, b, c, d):
    """Distance between segments ab and cd."""
    d1 = _cross(*a, *b, *c)
    d2 = _cross(*a, *b, *d)
    d3 = _cross(*c, *d, *a)
    d4 = _cross(*c, *d, *b)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 and d2 and d3 and d4:
        return 0.0
    return min(_seg_point(*a, *c, *d), _seg_point(*b, *c, *d),
               _seg_point(*c, *a, *b), _seg_point(*d, *a, *b))


def _inside(px, py, poly):
    hit = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > py) != (y2 > py) and px < x1 + (py - y1) * (x2 - x1) / (y2 - y1):
            hit = not hit
    return hit


class Shape:
    """Either a capsule (segment p-q with radius r) or a polygon."""

    def __init__(self, cap=None, poly=None):
        self.cap, self.poly = cap, poly
        if cap:
            (ax, ay), (bx, by), r = cap
            self.box = (min(ax, bx) - r, min(ay, by) - r, max(ax, bx) + r, max(ay, by) + r)
        else:
            xs, ys = [p[0] for p in poly], [p[1] for p in poly]
            self.box = (min(xs), min(ys), max(xs), max(ys))

    def edges(self):
        p = self.poly
        return [(p[i], p[(i + 1) % len(p)]) for i in range(len(p))]


def touches(s, t):
    a, b = s.box, t.box
    if a[2] < b[0] - EPS or b[2] < a[0] - EPS or a[3] < b[1] - EPS or b[3] < a[1] - EPS:
        return False
    if s.cap and t.cap:
        return _seg_seg(s.cap[0], s.cap[1], t.cap[0], t.cap[1]) <= s.cap[2] + t.cap[2] + EPS
    if s.cap or t.cap:
        cap, poly = (s, t) if s.cap else (t, s)
        p, q, r = cap.cap
        if _inside(*p, poly.poly) or _inside(*q, poly.poly):
            return True
        return any(_seg_seg(p, q, e0, e1) <= r + EPS for e0, e1 in poly.edges())
    if any(_inside(*v, t.poly) for v in s.poly) or any(_inside(*v, s.poly) for v in t.poly):
        return True
    return any(_seg_seg(a0, a1, b0, b1) <= EPS for a0, a1 in s.edges() for b0, b1 in t.edges())


def flash_shape(x, y, shape):
    kind, w, h = shape
    if kind == "C" or abs(w - h) < EPS and kind == "O":
        return Shape(cap=((x, y), (x, y), w / 2))
    if kind == "O":
        if w >= h:
            d = (w - h) / 2
            return Shape(cap=((x - d, y), (x + d, y), h / 2))
        d = (h - w) / 2
        return Shape(cap=((x, y - d), (x, y + d), w / 2))
    hw, hh = w / 2, h / 2
    return Shape(poly=[(x - hw, y - hh), (x + hw, y - hh), (x + hw, y + hh), (x - hw, y + hh)])


# ---------------------------------------------------------------- union-find

class _Union:
    def __init__(self, n):
        self.parent = list(range(n))

    def find(self, i):
        while self.parent[i] != i:
            self.parent[i] = self.parent[self.parent[i]]
            i = self.parent[i]
        return i

    def join(self, i, j):
        i, j = self.find(i), self.find(j)
        if i != j:
            self.parent[j] = i


def _grid_pairs(shapes, cell=2.0):
    grid = defaultdict(list)
    for k, s in enumerate(shapes):
        x0, y0, x1, y1 = s.box
        for gx in range(int(math.floor(x0 / cell)), int(math.floor(x1 / cell)) + 1):
            for gy in range(int(math.floor(y0 / cell)), int(math.floor(y1 / cell)) + 1):
                grid[(gx, gy)].append(k)
    seen = set()
    for members in grid.values():
        for i in range(len(members)):
            for j in range(i + 1, len(members)):
                pair = (members[i], members[j])
                if pair not in seen:
                    seen.add(pair)
                    yield pair


def pads_from_copper(top, bottom=None, holes=(), min_pad=0.6, include_vias=False):
    """Return (pads, warnings). Pads are flashes on the probed (top) layer."""
    objects = []   # (layer_index, shape, pad_info or None)
    for li, layer in enumerate([top] + ([bottom] if bottom else [])):
        for x, y, shape, func in layer.flashes:
            info = (x, y, shape, func) if li == 0 else None
            objects.append((li, flash_shape(x, y, shape), info))
        for x1, y1, x2, y2, w in layer.draws:
            objects.append((li, Shape(cap=((x1, y1), (x2, y2), w / 2)), None))
        for poly in layer.regions:
            objects.append((li, Shape(poly=poly), None))
    hole_base = len(objects)
    for hx, hy, d in holes:
        objects.append((-1, Shape(cap=((hx, hy), (hx, hy), d / 2)), None))
    shapes = [o[1] for o in objects]
    u = _Union(len(objects))
    for i, j in _grid_pairs(shapes):
        li, lj = objects[i][0], objects[j][0]
        if li == lj and li >= 0 or li < 0 <= lj or lj < 0 <= li:
            if touches(shapes[i], shapes[j]):
                u.join(i, j)
    warnings = list(top.warnings) + (list(bottom.warnings) if bottom else [])
    if bottom and not holes:
        warnings.append("Bottom layer given without a drill file: vias cannot join layers")
    nets, pads = {}, []
    order = sorted((o for o in range(hole_base) if objects[o][2]),
                   key=lambda k: (round(objects[k][2][0], 3), round(objects[k][2][1], 3)))
    for k in order:
        x, y, shape, func = objects[k][2]
        if func and "ViaPad" in func and not include_vias:
            continue
        if min(shape[1], shape[2]) < min_pad:
            continue
        root = u.find(k)
        net = nets.setdefault(root, f"N{len(nets) + 1}")
        pads.append(Pad(f"P{len(pads) + 1}", net, x, y, shape[1], shape[2]))
    return pads, warnings


def pads_from_ipc356(text, min_pad=0.6, side="top", include_vias=False):
    """Parse IPC-D-356 test records (317 through-hole, 327 SMD).

    side selects the probed face: access code A01 = top, A02 = bottom, A00 = both.
    A zero height means a round pad. Vias are skipped unless include_vias.
    """
    if side not in ("top", "bottom"):
        raise ValueError("side must be top or bottom")
    keep = "01" if side == "top" else "02"
    lines = text.splitlines()
    if not any(s.startswith("P  UNITS") for s in lines):
        raise ValueError("No IPC-D-356 UNITS record found")
    # CUST 1 = metric (0.001 mm units); CUST 0 / 2 = English (0.0001 in units).
    unit = 0.001 if any(s.startswith("P  UNITS CUST 1") for s in lines) else 0.00254
    pads, names = [], {}
    for line in lines:
        if not line.startswith("317") and not line.startswith("327"):
            continue
        net = line[3:17].strip()
        ref, pin = line[20:26].strip(), line[27:31].strip()
        m = re.search(r"A0(\d)X([+-]\d+)Y([+-]\d+)X(\d+)Y?(\d*)", line)
        if not m or not net or net.upper() in ("N/C", "NC") or not ref:
            continue
        if m.group(1) not in keep:
            continue  # Pad not accessible from the probed side.
        if ref.upper() == "VIA" and not include_vias:
            continue
        m = re.search(r"A0\dX([+-]\d+)Y([+-]\d+)X(\d+)Y?(\d*)", line)
        x, y = int(m.group(1)) * unit, int(m.group(2)) * unit
        w = int(m.group(3)) * unit
        h = int(m.group(4)) * unit if m.group(4) else 0.0
        if h <= 0:
            h = w  # Round pad.
        if min(w, h) < min_pad:
            continue
        name = f"{ref}.{pin.lstrip('-')}" if pin.strip("-") else ref
        if name in names:
            names[name] += 1
            name = f"{name}#{names[name]}"
        else:
            names[name] = 1
        pads.append(Pad(name, net, x, y, w, h))
    return pads, []
