"""Small RS-274X Gerber and Excellon drill reader for TwinTap test planning.

Supported: FS and MO, apertures C/R/O/P, KiCad RoundRect-style macros, D01/D02/D03,
G01/G02/G03 (multi-quadrant arcs approximated by segments), G36/G37 regions,
LPD/LPC (clear-polarity objects are skipped and reported), X2 aperture functions.
Not supported: step-and-repeat (SR), block apertures (AB), image transforms.
Everything is returned in millimetres. Unsupported input is reported, never guessed silently.
"""
import math
import re

INCH = 25.4


class Layer:
    """Copper objects of one Gerber file."""

    def __init__(self):
        self.flashes = []   # (x, y, shape, function) with shape = (kind, w, h)
        self.draws = []     # (x1, y1, x2, y2, width)
        self.regions = []   # [(x, y), ...] closed polygons
        self.warnings = []


def _blocks(text):
    """Yield (extended, block) pairs. Extended blocks come from %...% sections."""
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        if c == "%":
            j = text.index("%", i + 1)
            body = text[i + 1:j]
            if body.startswith("AM"):
                yield True, body.replace("\n", "").replace("\r", "")
            else:
                for part in body.split("*"):
                    part = part.strip()
                    if part:
                        yield True, part
            i = j + 1
        elif c in " \r\n\t":
            i += 1
        else:
            j = text.index("*", i)
            yield False, text[i:j].strip()
            i = j + 1


def _number(raw, fmt, zeros, scale):
    if "." in raw:
        return float(raw) * scale
    sign = -1 if raw.startswith("-") else 1
    digits = raw.lstrip("+-")
    integer, decimal = fmt
    if zeros == "T":
        digits = digits.ljust(integer + decimal, "0")
    return sign * int(digits) / 10 ** decimal * scale


def _aperture(kind, params, macros, function, warnings, code):
    """Return (kind, w, h) in file units (scaled later)."""
    if kind == "C":
        return ("C", params[0], params[0])
    if kind in ("R", "O"):
        w = params[0]
        h = params[1] if len(params) > 1 else w
        return (kind, w, h)
    if kind == "P":
        return ("C", params[0], params[0])
    # Macro aperture. KiCad RoundRect: radius, four corner points, rotation.
    if len(params) >= 9:
        r = params[0]
        xs, ys = params[1:9:2], params[2:9:2]
        if len(params) > 9 and abs(params[9]) > 1e-9:
            warnings.append(f"D{code}: macro rotation {params[9]} ignored")
        return ("R", max(xs) - min(xs) + 2 * r, max(ys) - min(ys) + 2 * r)
    if params:
        warnings.append(f"D{code}: macro {kind} approximated as circle {params[0]}")
        return ("C", params[0], params[0])
    warnings.append(f"D{code}: macro {kind} without parameters approximated as 0.5 mm circle")
    return ("C", 0.5, 0.5)


def _arc(x0, y0, x1, y1, i, j, clockwise, step_deg=10.0):
    cx, cy = x0 + i, y0 + j
    r = math.hypot(x0 - cx, y0 - cy)
    a0 = math.atan2(y0 - cy, x0 - cx)
    a1 = math.atan2(y1 - cy, x1 - cx)
    if clockwise:
        sweep = a0 - a1
        if sweep <= 1e-9:
            sweep += 2 * math.pi
        sweep = -sweep
    else:
        sweep = a1 - a0
        if sweep <= 1e-9:
            sweep += 2 * math.pi
    n = max(1, int(abs(math.degrees(sweep)) / step_deg))
    pts = [(cx + r * math.cos(a0 + sweep * k / n), cy + r * math.sin(a0 + sweep * k / n))
           for k in range(1, n)]
    return pts + [(x1, y1)]


def parse_gerber(text):
    layer = Layer()
    fmt, zeros, scale = (3, 6), "L", 1.0
    apertures, macros = {}, {}
    function = None
    current = None
    x = y = 0.0
    interp = "G01"
    last_op = None
    in_region = False
    contour = []
    dark = True
    cleared = 0

    def close_contour():
        nonlocal contour
        if len(contour) >= 3:
            if dark:
                layer.regions.append(contour)
        contour = []

    for extended, block in _blocks(text):
        if extended:
            if block.startswith("FS"):
                m = re.match(r"FS([LT])([AI])X(\d)(\d)Y(\d)(\d)", block)
                if not m:
                    raise ValueError(f"Unsupported format statement {block}")
                if m.group(2) != "A":
                    raise ValueError("Incremental coordinates are not supported")
                zeros, fmt = m.group(1), (int(m.group(3)), int(m.group(4)))
            elif block.startswith("MO"):
                scale = INCH if block == "MOIN" else 1.0
            elif block.startswith("AM"):
                name = block[2:].split("*", 1)[0]
                macros[name] = block
            elif block.startswith("AD"):
                m = re.match(r"ADD(\d+)([A-Za-z_$][\w.$]*),?(.*)", block)
                if not m:
                    layer.warnings.append(f"Unparsed aperture {block}")
                    continue
                code, kind, rest = int(m.group(1)), m.group(2), m.group(3)
                params = [float(p) for p in rest.split("X") if p.strip()] if rest else []
                shape = _aperture(kind, params, macros, function, layer.warnings, code)
                apertures[code] = ((shape[0], shape[1] * scale, shape[2] * scale), function)
            elif block.startswith("TA.AperFunction"):
                function = block.split(",", 1)[1] if "," in block else None
            elif block.startswith("TD"):
                function = None
            elif block in ("LPD", "LPC"):
                dark = block == "LPD"
            elif block.startswith("SR") and block not in ("SR",) and "X1Y1" not in block:
                layer.warnings.append("Step-and-repeat is not supported")
            continue

        if not block or block.startswith("G04"):
            continue
        if block.startswith("M02") or block.startswith("M00"):
            break
        for g in re.findall(r"G0*(\d+)", block.split("X")[0].split("Y")[0].split("D")[0]):
            g = int(g)
            if g in (1, 2, 3):
                interp = f"G0{g}"
            elif g == 36:
                in_region, contour = True, []
            elif g == 37:
                close_contour()
                in_region = False
            elif g == 74:
                layer.warnings.append("G74 single-quadrant arcs treated as multi-quadrant")
        coords = dict(re.findall(r"([XYIJ])([+-]?[\d.]+)", block))
        dm = re.search(r"D0*(\d+)$", block)
        d = int(dm.group(1)) if dm else None
        if d is not None and d >= 10:
            if d not in apertures:
                raise ValueError(f"Aperture D{d} used before definition")
            current = d
            continue
        if not coords and d is None:
            continue
        op = d if d is not None else last_op
        last_op = op
        nx = _number(coords["X"], fmt, zeros, scale) if "X" in coords else x
        ny = _number(coords["Y"], fmt, zeros, scale) if "Y" in coords else y
        ci = _number(coords["I"], fmt, zeros, scale) if "I" in coords else 0.0
        cj = _number(coords["J"], fmt, zeros, scale) if "J" in coords else 0.0
        if op == 2:
            if in_region:
                close_contour()
                contour = [(nx, ny)]
        elif op == 1:
            path = [(nx, ny)] if interp == "G01" else _arc(x, y, nx, ny, ci, cj, interp == "G02")
            if in_region:
                if not contour:
                    contour = [(x, y)]
                contour.extend(path)
            elif current is not None:
                shape, _ = apertures[current]
                width = min(shape[1], shape[2])
                px, py = x, y
                for qx, qy in path:
                    if dark:
                        layer.draws.append((px, py, qx, qy, width))
                    else:
                        cleared += 1
                    px, py = qx, qy
        elif op == 3 and current is not None:
            shape, func = apertures[current]
            if dark:
                layer.flashes.append((nx, ny, shape, func))
            else:
                cleared += 1
        x, y = nx, ny
    if in_region:
        close_contour()
    if cleared:
        layer.warnings.append(f"{cleared} clear-polarity objects ignored (pour cut-outs)")
    return layer


def parse_excellon(text):
    """Return holes [(x, y, diameter)] in mm. Assumes plated holes unless told otherwise."""
    scale, tools, holes, tool = 1.0, {}, [], None
    fmt = (3, 3)
    zeros = "L"
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith(";"):
            m = re.search(r"FORMAT\s*\{?(\d):(\d)", line)
            if m:
                fmt = (int(m.group(1)), int(m.group(2)))
            continue
        if line.startswith(("METRIC", "M71")):
            scale = 1.0
            zeros = "T" if "TZ" in line else "L"
            continue
        if line.startswith(("INCH", "M72")):
            scale = INCH
            fmt = (2, 4)
            zeros = "T" if "TZ" in line else "L"
            continue
        m = re.match(r"T(\d+)C([\d.]+)", line)
        if m:
            tools[int(m.group(1))] = float(m.group(2)) * scale
            continue
        m = re.match(r"T(\d+)$", line)
        if m:
            tool = int(m.group(1))
            continue
        m = re.match(r"X([+-]?[\d.]+)Y([+-]?[\d.]+)", line)
        if m and tool in tools:
            hx = _number(m.group(1), fmt, zeros, scale)
            hy = _number(m.group(2), fmt, zeros, scale)
            holes.append((hx, hy, tools[tool]))
    return holes
