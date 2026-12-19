"""Two-pad (or more) registration: solve board placement AND both arm zeros from touches.

The operator jogs each probe onto each reference pad. Every touch records the
motor steps since the session started. Unknowns (7):
    per arm: theta0 (swing angle at session start), r0 (tip radius at session start)
    board:   tx, ty, phi (board-to-machine translation and rotation)
Each touch gives 2 equations (tip x, y). Use THREE reference pads in a triangle,
each touched by both arms (12 equations, 7 unknowns): two pads can be nearly
degenerate (pads in a line along X cannot separate board shift from arm zeros).
accuracy() predicts the worst tip miss on any pad from the operator's aim error.
No paper template and no physical zero are needed.
"""
import math

try:
    from . import machine
except ImportError:
    import machine


def _arm_consts(cfg, side):
    arm = cfg[side]
    ks = math.radians(1.0 / (arm["swing_sign"] * cfg["swing_steps_per_deg"]))   # rad per step
    kr = 1.0 / (arm["rack_sign"] * cfg["rack_steps_per_mm"])                     # mm per step
    return arm["pivot"], ks, kr


def tip(cfg, side, theta0, r0, swing_steps, rack_steps):
    (px, py), ks, kr = _arm_consts(cfg, side)
    th, r = theta0 + swing_steps * ks, r0 + rack_steps * kr
    return px + r * math.cos(th), py + r * math.sin(th)


def board_point(tx, ty, phi, bx, by):
    c, s = math.cos(phi), math.sin(phi)
    return tx + c * bx - s * by, ty + s * bx + c * by


def _residuals(cfg, p, touches):
    out = []
    for side, (bx, by), sw, rk in touches:
        th0, r0 = (p[0], p[1]) if side == "left" else (p[2], p[3])
        x, y = tip(cfg, side, th0, r0, sw, rk)
        gx, gy = board_point(p[4], p[5], p[6], bx, by)
        out += [x - gx, y - gy]
    return out


def _solve_linear(A, b):
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[piv][c]) < 1e-12:
            raise ValueError("singular")
        M[c], M[piv] = M[piv], M[c]
        for r in range(n):
            if r != c:
                f = M[r][c] / M[c][c]
                M[r] = [a - f * bb for a, bb in zip(M[r], M[c])]
    return [M[i][n] / M[i][i] for i in range(n)]


class RegistrationError(ValueError):
    pass


def solve(cfg, touches, iterations=60):
    """touches: [(side, (board_x, board_y), swing_steps, rack_steps)].

    Returns dict(theta0_deg/r0 per arm, tx, ty, phi_deg, rms, max). Raises
    RegistrationError when the touches cannot determine the solution.
    """
    sides = {t[0] for t in touches}
    if sides != {"left", "right"}:
        raise RegistrationError("Both arms must touch the reference pads")
    for side in sides:
        pts = {t[1] for t in touches if t[0] == side}
        if len(pts) < 2:
            raise RegistrationError(f"The {side} arm must touch at least two different pads")
    refs = {t[1] for t in touches}
    span = max(math.dist(a, b) for a in refs for b in refs)
    if span < 8.0:
        raise RegistrationError(f"Reference pads only {span:.1f} mm apart: pick pads further apart")

    # Initial guess: board centred, unrotated; each arm's start pose averaged from its touches.
    p = [0.0] * 7
    for i, side in enumerate(("left", "right")):
        (px, py), ks, kr = _arm_consts(cfg, side)
        ths, rs = [], []
        for s, (bx, by), sw, rk in touches:
            if s != side:
                continue
            ths.append(math.atan2(by - py, bx - px) - sw * ks)
            rs.append(math.hypot(bx - px, by - py) - rk * kr)
        p[2 * i] = math.atan2(sum(map(math.sin, ths)), sum(map(math.cos, ths)))
        p[2 * i + 1] = sum(rs) / len(rs)

    lam = 1e-3
    err = _residuals(cfg, p, touches)
    cost = sum(e * e for e in err)
    for _ in range(iterations):
        J = []
        for j in range(7):
            h = 1e-6 if j in (0, 2, 6) else 1e-4
            q = p[:]
            q[j] += h
            J.append([(a - b) / h for a, b in zip(_residuals(cfg, q, touches), err)])
        A = [[sum(J[a][k] * J[b][k] for k in range(len(err))) for b in range(7)] for a in range(7)]
        g = [-sum(J[a][k] * err[k] for k in range(len(err))) for a in range(7)]
        for a in range(7):
            A[a][a] *= 1 + lam
            A[a][a] += 1e-12
        try:
            step = _solve_linear(A, g)
        except ValueError:
            raise RegistrationError("Touches do not determine the board placement")
        q = [a + b for a, b in zip(p, step)]
        e2 = _residuals(cfg, q, touches)
        c2 = sum(e * e for e in e2)
        if c2 < cost:
            p, err, cost, lam = q, e2, c2, lam / 3
            if max(abs(s) for s in step) < 1e-9:
                break
        else:
            lam *= 10
    pairs = [math.hypot(err[i], err[i + 1]) for i in range(0, len(err), 2)]
    return {
        "left": {"theta0_deg": math.degrees(p[0]), "r0": p[1]},
        "right": {"theta0_deg": math.degrees(p[2]), "r0": p[3]},
        "tx": p[4], "ty": p[5], "phi_deg": math.degrees(p[6]),
        "rms": math.sqrt(sum(d * d for d in pairs) / len(pairs)),
        "max": max(pairs),
        "touches": len(touches),
    }


def solve_arms(cfg, board, touches):
    """Quick re-registration: board pose known (tx, ty, phi_deg), arm start poses lost.
    One touch per arm determines that arm exactly (2 equations, 2 unknowns); more touches
    are averaged and their spread is the fit error."""
    phi = math.radians(board["phi_deg"])
    out = {"tx": board["tx"], "ty": board["ty"], "phi_deg": board["phi_deg"]}
    errs = []
    for side in ("left", "right"):
        mine = [t for t in touches if t[0] == side]
        if not mine:
            raise RegistrationError(f"Touch a reference pad with the {side} arm")
        (px, py), ks, kr = _arm_consts(cfg, side)
        ths, rs = [], []
        for _, (bx, by), sw, rk in mine:
            gx, gy = board_point(board["tx"], board["ty"], phi, bx, by)
            ths.append(math.atan2(gy - py, gx - px) - sw * ks)
            rs.append(math.hypot(gx - px, gy - py) - rk * kr)
        th = math.atan2(sum(map(math.sin, ths)), sum(map(math.cos, ths)))
        out[side] = {"theta0_deg": math.degrees(th), "r0": sum(rs) / len(rs)}
    errs = [math.hypot(*[a - b for a, b in zip(
        tip(cfg, s, math.radians(out[s]["theta0_deg"]), out[s]["r0"], sw, rk),
        board_point(board["tx"], board["ty"], phi, bx, by))]) for s, (bx, by), sw, rk in touches]
    out.update(rms=math.sqrt(sum(e * e for e in errs) / len(errs)), max=max(errs),
               touches=len(touches), quick=True)
    return out


def apply(cfg, solution):
    """Return a config whose zero pose = the arm poses at session start, and whose
    board registration = the solved placement. Steps then count from session start."""
    out = machine.load(None)
    out.update({k: v for k, v in cfg.items()})
    out = machine._merge(out, {})
    for side in ("left", "right"):
        out[side] = dict(cfg[side])
        out[side]["zero_angle_deg"] = solution[side]["theta0_deg"]
        out[side]["r_zero"] = solution[side]["r0"]
    out["board"] = {"origin": [solution["tx"], solution["ty"]],
                    "rotation_deg": solution["phi_deg"], "mirror_x": False}
    return out


def _exact_steps(cfg, side, theta0, r0, target):
    (px, py), ks, kr = _arm_consts(cfg, side)
    th = math.atan2(target[1] - py, target[0] - px)
    r = math.hypot(target[0] - px, target[1] - py)
    return ((th - theta0 + math.pi) % (2 * math.pi) - math.pi) / ks, (r - r0) / kr


def accuracy(cfg, solution, refs, pads, aim=0.2, trials=30, seed=1):
    """Worst predicted tip miss (mm) over all pads if every touch was off by up to
    +/-aim mm and rounded to whole steps. Uses the solution as the true machine."""
    import random
    rng = random.Random(seed)
    th = {s: math.radians(solution[s]["theta0_deg"]) for s in ("left", "right")}
    r0 = {s: solution[s]["r0"] for s in ("left", "right")}
    phi = math.radians(solution["phi_deg"])
    worst = 0.0
    for _ in range(trials):
        touches = []
        for side in ("left", "right"):
            for b in refs:
                g = board_point(solution["tx"], solution["ty"], phi, *b)
                g = (g[0] + rng.uniform(-aim, aim), g[1] + rng.uniform(-aim, aim))
                sw, rk = _exact_steps(cfg, side, th[side], r0[side], g)
                touches.append((side, b, round(sw), round(rk)))
        try:
            est = solve(cfg, touches)
        except RegistrationError:
            return float("inf")
        ephi = math.radians(est["phi_deg"])
        for p in pads:
            g = board_point(solution["tx"], solution["ty"], phi, p[0], p[1])
            gb = board_point(est["tx"], est["ty"], ephi, p[0], p[1])
            for side in ("left", "right"):
                sw, rk = _exact_steps(cfg, side, math.radians(est[side]["theta0_deg"]),
                                      est[side]["r0"], gb)
                x, y = tip(cfg, side, th[side], r0[side], sw, rk)
                worst = max(worst, math.hypot(x - g[0], y - g[1]))
    return worst


def suggest_refs(pads, cfg, count=3):
    """Pick `count` pads both arms can reach (nominal geometry, board roughly centred)
    that span the largest triangle (or distance for 2), preferring pads >= 1 mm."""
    from itertools import combinations
    kin = machine.Kinematics(cfg)

    def both(p):
        for side in ("left", "right"):
            try:
                kin.ik(side, p.x, p.y)
            except machine.Unreachable:
                return False
        return True
    good = [p for p in pads if both(p) and min(p.w, p.h) >= 1.0] or [p for p in pads if both(p)]
    if len(good) < count:
        return []

    def score(group):
        if count == 2:
            a, b = group
            return math.hypot(a.x - b.x, a.y - b.y)
        a, b, c = group[:3]
        return abs((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)) / 2
    return list(max(combinations(good, count), key=score))
