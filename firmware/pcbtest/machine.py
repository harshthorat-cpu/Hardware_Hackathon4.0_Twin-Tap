"""Machine geometry, calibration and inverse kinematics for TwinTap.

Machine coordinates (mm, viewed from above): +X right, +Y away from the operator.
Each arm is a pivot (swing motor) carrying a rack (feed motor) with the probe tip.
Zero position of an arm = the operator's zero marks: swing at its zero angle,
rack at its zero mark, where the tip sits r_zero mm from the pivot.

Geometry comes from the CAD assembly; motor signs and step scales were measured.
"""
import json
import math
from pathlib import Path

# Geometry from the Onshape assembly "TwinTap_D_Joints parts.step" (19 Dec 2026),
# deck-centre origin, mm. The ZERO POSE is the CAD pose: each probe hole (the 1.15 mm
# rack hole where the probe mounts) over its template crosshair, at (-10,-10) / (10,10).
DEFAULTS = {
    "_source": "CAD: TwinTap_D_Joints parts.step; motor signs and steps measured on the machine",
    "left": {
        "pivot": [-76.0, 0.0],              # A_Yaw_axle centre
        "zero_angle_deg": -8.615,           # CAD pose: pivot -> probe hole (-10,-10)
        "center_angle_deg": 0.0,            # swing limits are measured from straight ahead
        "r_zero": 66.753,                   # CAD pose: probe hole 66.753 mm from the pivot
        "r_min": 28.7,                      # rack teeth stay >= 5 mm engaged (teeth -57.5..+43.0)
        "r_max": 119.3,
        "swing_axis": 1, "swing_sign": -1,      # M1 + = clockwise from above (measured)
        "rack_axis": 2, "rack_sign": -1,        # M2 + = retract (measured)
    },
    "right": {
        "pivot": [76.0, 0.0],               # B_Yaw_axle centre
        "zero_angle_deg": 171.385,          # CAD pose: pivot -> probe hole (10,10)
        "center_angle_deg": 180.0,
        "r_zero": 66.753,
        "r_min": 28.7,
        "r_max": 119.3,
        "swing_axis": 3, "swing_sign": -1,      # M3 + = clockwise from above (arm observed, 19 Dec)
        "rack_axis": 4, "rack_sign": -1,        # M4 + = retract (measured 19 Dec), same as M2
    },
    "swing_steps_per_deg": 4096 / 360.0,     # yaw axle is the motor shaft (CAD, D-flat)
    "rack_steps_per_mm": 4096 / 56.5487,     # 18 mm pitch pinion (CAD A_Gear); measured 7.0 mm / 512
    "swing_limit_deg": 15.0,                 # design swing +/-15 deg about straight ahead
    "min_tip_gap": 12.0,                     # rack ends 5.5 mm past each probe hole (CAD) + 1 mm
    "backlash_steps": {"1": 48, "2": 24, "3": 48, "4": 24},   # M1 ~4 deg measured; racks estimated
    "cam": {"axis": 5, "rev_steps": 4096, "lift_steps": 2048, "lower": "forward",
            "settle_ms": 200, "lift_mm": 4.0},               # Laser V2 DXF cam: 26 mm disc, 2.0 mm eccentric
    "probe": {"short_max_raw": 800, "open_min_raw": 3300, "retries_on_open": 1},
    "jog_caps": {"1": 64, "2": 512, "3": 64, "4": 512, "5": 512},
    "board": {"origin": [0.0, 0.0], "rotation_deg": 0.0, "mirror_x": False},
    "envelope": {"x": [-36.0, 36.0], "y": [-23.0, 23.0]},    # Bed 74 x 48 (operator, 19 Dec) less 1 mm
}


class Unreachable(Exception):
    pass


def _merge(base, extra):
    out = dict(base)
    for k, v in extra.items():
        out[k] = _merge(base[k], v) if isinstance(v, dict) and isinstance(base.get(k), dict) else v
    return out


def load(path=None):
    if path and Path(path).exists():
        return _merge(DEFAULTS, json.loads(Path(path).read_text(encoding="utf-8")))
    return json.loads(json.dumps(DEFAULTS))


def save_defaults(path):
    Path(path).write_text(json.dumps(DEFAULTS, indent=2), encoding="utf-8")


class Kinematics:
    def __init__(self, cfg):
        self.cfg = cfg

    def board_to_machine(self, x, y):
        b = self.cfg["board"]
        if b.get("mirror_x"):
            x = -x
        a = math.radians(b["rotation_deg"])
        mx = b["origin"][0] + x * math.cos(a) - y * math.sin(a)
        my = b["origin"][1] + x * math.sin(a) + y * math.cos(a)
        return mx, my

    def ik(self, side, mx, my):
        """Return {axis: steps from zero} for one arm, or raise Unreachable."""
        if not (math.isfinite(mx) and math.isfinite(my)):
            raise Unreachable("non-finite target")
        env = self.cfg["envelope"]
        if not (env["x"][0] <= mx <= env["x"][1] and env["y"][0] <= my <= env["y"][1]):
            raise Unreachable(f"outside board envelope ({mx:.1f}, {my:.1f})")
        arm = self.cfg[side]
        px, py = arm["pivot"]
        r = math.hypot(mx - px, my - py)
        angle = math.degrees(math.atan2(my - py, mx - px))
        delta = (angle - arm["zero_angle_deg"] + 180.0) % 360.0 - 180.0
        swing = (angle - arm.get("center_angle_deg", arm["zero_angle_deg"]) + 180.0) % 360.0 - 180.0
        if abs(swing) > self.cfg["swing_limit_deg"]:
            raise Unreachable(f"{side} swing {swing:.1f} deg beyond limit")
        r_min = arm.get("r_min", arm["r_zero"])
        if not r_min <= r <= arm["r_max"]:
            raise Unreachable(f"{side} radius {r:.1f} mm outside {r_min}-{arm['r_max']}")
        swing = round(arm["swing_sign"] * delta * self.cfg["swing_steps_per_deg"])
        rack = round(arm["rack_sign"] * (r - arm["r_zero"]) * self.cfg["rack_steps_per_mm"])
        return {arm["swing_axis"]: swing, arm["rack_axis"]: rack}

    def plan_pair(self, ax, ay, bx, by):
        """Board coordinates of the left (a) and right (b) pad -> axis step targets."""
        lx, ly = self.board_to_machine(ax, ay)
        rx, ry = self.board_to_machine(bx, by)
        if rx - lx < self.cfg["min_tip_gap"]:
            raise Unreachable(f"tips only {rx - lx:.1f} mm apart (need {self.cfg['min_tip_gap']})")
        targets = self.ik("left", lx, ly)
        targets.update(self.ik("right", rx, ry))
        return targets
