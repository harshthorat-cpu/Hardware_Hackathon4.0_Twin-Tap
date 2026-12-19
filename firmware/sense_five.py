"""Read-only switch and probe diagnostic on a confirmed TwinTap combined master.

Sends only STATUS-class SENSE queries. Never INDEX, ARM, GO or heartbeats.
"""
import argparse
import time


def watch(port, seconds, *, clock=time.monotonic, log=print, period=0.5):
    """Poll SENSE until the time is up. Returns the SENSE lines seen."""
    buffer, seen, confirmed = b"", [], False
    end = clock() + 3.0
    next_query = 0.0
    while clock() < end:
        if confirmed and clock() >= next_query:
            port.write(b"SENSE\n")
            next_query = clock() + period
        buffer += port.read(256)
        while b"\n" in buffer:
            raw, buffer = buffer.split(b"\n", 1)
            line = raw.decode("ascii", "replace").strip()
            if not line:
                continue
            if line.startswith("SENSE "):
                log(f"{clock() - (end - seconds if confirmed else end - 3.0):6.2f} {line}")
                seen.append(line)
            elif line.startswith("ERR"):
                log(line)
            elif not confirmed:
                if line.startswith("FIVE A "):
                    confirmed = True
                    end = clock() + seconds
                    log(f"Confirmed combined master: {line}")
                elif line.startswith(("FIVE B", "SIM ", "M1 ")):
                    raise RuntimeError(f"Not a combined master: {line}")
    if not confirmed:
        raise TimeoutError("No FIVE A status line")
    return seen


if __name__ == "__main__":
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--master", required=True, help="Confirmed combined master COM port")
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--log", help="Append output to this file")
    args = parser.parse_args()
    sink = open(args.log, "a", encoding="utf-8") if args.log else None

    def emit(text):
        print(text, flush=True)
        if sink:
            sink.write(text + "\n")

    try:
        with serial.Serial(args.master, 115200, timeout=0.03, write_timeout=0.5) as connection:
            watch(connection, args.seconds, log=emit)
    finally:
        if sink:
            sink.close()
