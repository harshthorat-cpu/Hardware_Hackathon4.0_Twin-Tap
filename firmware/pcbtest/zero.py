"""Interactive zeroing: nudge each arm until its probe hole sits on the template crosshair.

    python zero.py --master COM8

Keys (one bounded jog per key press, view from above):
    1 / 2     select LEFT arm (M1/M2) or RIGHT arm (M3/M4)
    a / d     swing anticlockwise / clockwise
    w / s     rack out (extend) / rack in (retract)
    z / x     bed cam back / forward a little (to line up the cam marks)
    [ / ]     smaller / bigger steps
    !         STOP immediately
    q         finished: all axes are now at zero
The bed must stay DOWN while the arms move (cam marks aligned).
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

# Step sizes: (swing, rack, cam) half-steps. Swing 4 = 0.35 deg, rack 16 = 0.22 mm.
SIZES = [(4, 16, 32), (16, 64, 128), (64, 256, 512)]
ARMS = {"1": ("LEFT", 1, 2), "2": ("RIGHT", 3, 4)}


def action(key, arm, size):
    """Map a key to (axis, signed steps) or None. M1/M3 + = clockwise; M2/M4 + = retract."""
    swing, rack, cam = SIZES[size]
    _, swing_axis, rack_axis = ARMS[arm]
    return {
        "a": (swing_axis, -swing),   # anticlockwise
        "d": (swing_axis, +swing),   # clockwise
        "w": (rack_axis, -rack),     # extend
        "s": (rack_axis, +rack),     # retract
        "z": (5, -cam),
        "x": (5, +cam),
    }.get(key)


def read_key():
    try:
        import msvcrt
        return msvcrt.getwch().lower()
    except ImportError:
        line = input("key> ").strip().lower()
        return line[:1] if line else ""


def run(port, keys=read_key, log=print, jog=None):
    if jog is None:
        from jog_five import jog
    arm, size = "1", 0
    moved = {a: 0 for a in (1, 2, 3, 4, 5)}

    def show():
        name = ARMS[arm][0]
        s = SIZES[size]
        print(f"\r[{name} arm] step: swing {s[0]}, rack {s[1]}, cam {s[2]} | moved since start "
              f"M1 {moved[1]} M2 {moved[2]} M3 {moved[3]} M4 {moved[4]} M5 {moved[5]}      ",
              end="", flush=True)
    show()
    while True:
        key = keys()
        if key == "q":
            print()
            log(f"ZERO CONFIRMED. Net moves this session: {moved}")
            return moved
        if key == "!":
            port.write(b"!")
            print()
            log("STOPPED by operator")
            return None
        if key in ARMS:
            arm = key
        elif key == "[":
            size = max(0, size - 1)
        elif key == "]":
            size = min(len(SIZES) - 1, size + 1)
        else:
            act = action(key, arm, size)
            if act:
                axis, steps = act
                try:
                    jog(port, axis, steps, confirm=lambda a, s: True, log=lambda t: None)
                except BaseException as e:
                    port.write(b"!")
                    print()
                    log(f"STOPPED: {e}")
                    raise
                moved[axis] += steps
        show()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--master", required=True, help="Confirmed combined master COM port")
    a = ap.parse_args(argv)
    print(__doc__)
    print("Template on the bed, bed DOWN, motor supply ON, hand on the cutoff.")
    if input("Type DOWN to start: ").strip() != "DOWN":
        raise SystemExit("Not started.")
    import serial
    with serial.Serial(a.master, 115200, timeout=0.03, write_timeout=0.5) as port, \
            open(Path(__file__).with_name("zero.log"), "a", encoding="utf-8") as f:
        def log(text):
            print(text)
            f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {text}\n")
        moved = run(port, log=log)
    if moved is not None:
        print("Leave everything where it is. Next: python run.py --master COM8 <job>.gcode --dry-run")


if __name__ == "__main__":
    main()
