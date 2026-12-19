"""Hand-held continuity check: board A beeps (GPIO18 buzzer) while the probe tips read shorted.

    python cont_five.py --master COM8

Sends BEEP (buzzer test), then CONT ON. Prints OPEN / SHORT as they change.
Ctrl+C sends CONT OFF. No motor moves; board A refuses this mode while busy.
"""
import argparse
import time


def watch(port, *, clock=time.monotonic, log=print, seconds=None):
    buffer, started = b"", False
    end = clock() + 3.0
    while seconds is None or clock() < end:
        buffer += port.read(256)
        while b"\n" in buffer:
            raw, buffer = buffer.split(b"\n", 1)
            line = raw.decode("ascii", "replace").strip()
            if not line:
                continue
            if not started:
                if line.startswith(("FIVE B", "SIM ", "M1 ")):
                    raise RuntimeError(f"Not a combined master: {line}")
                if line.startswith("FIVE A "):
                    started = True
                    port.write(b"BEEP\n")
                    time.sleep(0.4)
                    port.write(b"CONT ON\n")
                    if seconds is not None:
                        end = clock() + seconds
                continue
            if line.startswith(("CONT ", "OK ", "ERR")):
                log(line)
                if line.startswith("ERR"):
                    raise RuntimeError(line)
        if not started and clock() > end:
            raise TimeoutError("No FIVE A status line")


if __name__ == "__main__":
    import serial
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--master", required=True)
    a = ap.parse_args()
    with serial.Serial(a.master, 115200, timeout=0.03, write_timeout=0.5) as port:
        print("Touch the probe tips to pads. SHORT = beep. Ctrl+C to stop.")
        try:
            watch(port)
        except KeyboardInterrupt:
            pass
        finally:
            port.write(b"CONT OFF\n")
            print("Continuity mode off.")
