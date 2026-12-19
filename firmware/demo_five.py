"""To-and-fro demo on the combined pair: one bounded move at a time, back to back.

The operator confirms ONCE that the bed is down and the area is clear. Each
move then uses the normal INDEX/ARM/heartbeat/GO transaction. Arms move first
with the bed down; the cam moves last and returns. Any failure or Ctrl+C sends
a raw STOP and ends the demo. Every move is paired so the machine ends where
it started (within backlash).
"""
import argparse
import time

from jog_five import jog, plan_for

SEQUENCE = [
    (1, +64), (1, +64), (1, -64), (1, -64),          # left arm ~11 deg out and back
    (2, -512), (2, -512), (2, +512), (2, +512),      # left rack out 14 mm and back (- = extend)
    (3, -64), (3, -64), (3, +64), (3, +64),          # right arm (mirror of M1)
    (4, -512), (4, +512),                            # right rack out 7 mm and back (assumed)
    (5, +512), (5, +512),                            # bed cam a quarter turn up (about 2 mm)
    (5, -512), (5, -512),                            # and back down to the cam zero
]


# All five motors at once: out together, then back together, twice.
GROUP = [(6, +1), (6, -1), (6, +1), (6, -1)]


def demo(port, sequence=SEQUENCE, *, confirm, clock=time.monotonic, log=print, pause=0.2):
    for axis, steps in sequence:
        plan_for(axis, steps)  # Validate the whole list before anything moves.
    if not confirm():
        raise RuntimeError("Operator did not confirm the bed is down and the area is clear")
    for n, (axis, steps) in enumerate(sequence, 1):
        log(f"--- move {n}/{len(sequence)}: M{axis} {steps:+d}")
        jog(port, axis, steps, confirm=lambda a, s: True, clock=clock, log=log)
        time.sleep(pause)
    log("DEMO COMPLETE. Position remains UNKNOWN; re-zero by hand before a test cycle.")


def ask():
    print("To-and-fro demo: M1, M2, M3, M4 out and back, then the bed cam up and down.")
    print("Bed must be DOWN (cam marks aligned), nothing above the bed, hands clear.")
    print("Keep a hand on the motor power cutoff. Ctrl+C stops immediately.")
    return input("Type DOWN to confirm and start: ").strip() == "DOWN"


if __name__ == "__main__":
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--master", required=True, help="Confirmed combined master COM port")
    parser.add_argument("--log", help="Append the transcript to this file")
    parser.add_argument("--together", action="store_true",
                        help="Move all five motors simultaneously (firmware group M6)")
    args = parser.parse_args()
    sink = open(args.log, "a", encoding="utf-8") if args.log else None

    def emit(text):
        print(text, flush=True)
        if sink:
            sink.write(text + "\n")
            sink.flush()

    try:
        with serial.Serial(args.master, 115200, timeout=0.03, write_timeout=0.5) as connection:
            demo(connection, GROUP if args.together else SEQUENCE, confirm=ask, log=emit)
    finally:
        if sink:
            sink.close()
