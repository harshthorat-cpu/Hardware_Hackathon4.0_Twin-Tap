"""Operator-invoked Phase 2 simulation on a confirmed TwinTap master."""
import argparse
import time


def exercise(port):
    """Run one virtual move each way, then check stop and watchdog behavior."""
    next_beat = 0.0

    def wait_for(prefix, fields=(), *, heartbeat=True, online=False, timeout=3):
        nonlocal next_beat
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if heartbeat and time.monotonic() >= next_beat:
                port.write(b"~")
                next_beat = time.monotonic() + 0.25
            line = port.readline().decode("ascii", "replace").strip()
            if not line:
                continue
            print(line)
            if line.startswith("ERR "):
                raise RuntimeError(line)
            if online and "session=00000000" in line:
                continue
            if line.startswith(prefix) and all(f in line.split() for f in fields):
                return line
        raise TimeoutError(f"Expected {prefix} {fields}")

    # Require the simulation banner before sending any commands.
    wait_for("SIM A ", heartbeat=False)
    try:
        port.write(b"!")
        wait_for("SIM A FAULT ", ("fault=1", "valid=0"), heartbeat=False, online=True)
        port.write(b"SIM ARM\n")
        wait_for("SIM A READY ", ("valid=1", "pos=0"))
        for direction, position in ((b"+50", 50), (b"-50", 0)):
            port.write(b"SIM " + direction + b"\n")
            wait_for("SIM A RUNNING ")
            wait_for("SIM DONE")
            wait_for("SIM A READY ", (f"pos={position}",))
        # Deliberately withhold host heartbeats, then wait for rediscovery.
        wait_for("SIM A FAULT ", ("fault=3", "valid=0"), heartbeat=False, online=True)
        port.write(b"SIM ARM\n")
        wait_for("SIM A READY ", ("valid=1", "pos=0"))
        port.write(b"SIM +50\n")
        wait_for("SIM A RUNNING ")
        port.write(b"!")
        wait_for("SIM A FAULT ", ("fault=1", "valid=0"), heartbeat=False)
    finally:
        port.write(b"!")


if __name__ == "__main__":
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--master", required=True, help="Confirmed master COM port")
    args = parser.parse_args()
    with serial.Serial(args.master, 115200, timeout=0.08, write_timeout=0.5) as connection:
        exercise(connection)
    print("PASS master observed virtual round trip, host watchdog and STOP")

