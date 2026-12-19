"""Operator-invoked single bounded jog on a confirmed TwinTap combined master.

One run performs at most one move: INDEX DOWN_ZERO, ARM, heartbeat, GO.
It never retries. Any rejection, fault or timeout sends a raw STOP.
"""
import argparse
import time

CAPS = {1: 64, 2: 512, 3: 64, 4: 512, 5: 512, 6: 1}  # 6 = all-axis demo group
GROUP_LONGEST = 2048  # Longest axis in the firmware group table.
STRIDE = 4096
SLOW_S = 0.020  # Firmware worst-case dwell per half-step.
BEAT_S = 0.1  # Firmware drops the lease if two beats are 500 ms apart.
FAULTS = ("NO_ERROR", "ABORTED", "LINK_LOST", "HOST_LOST", "ACK_LOST", "DONE_LOST",
          "BAD_SESSION", "STALE", "BUSY", "NOT_ARMED", "RANGE", "MISMATCH", "IO_ERROR")


def plan_for(axis, steps):
    """Return (ARM command, signed plan value) or raise ValueError."""
    if axis not in CAPS:
        raise ValueError(f"Axis M{axis} does not exist")
    if steps == 0 or abs(steps) > CAPS[axis]:
        raise ValueError(f"M{axis} accepts 1..{CAPS[axis]} half-steps each way, got {steps}")
    plan = axis * STRIDE + abs(steps)
    return f"ARM M{axis} {steps:+d}", (plan if steps > 0 else -plan)


def parse_status(line):
    """Parse 'FIVE A <STATE> key=value ...' into a dict, else None."""
    words = line.split()
    if len(words) < 3 or words[:2] != ["FIVE", "A"]:
        return None
    fields = dict(w.split("=", 1) for w in words[3:] if "=" in w)
    fields["state"] = words[2]
    return fields


def fault_name(fields):
    try:
        return FAULTS[int(fields.get("fault", "-1"))]
    except (ValueError, IndexError):
        return fields.get("fault", "?")


class Session:
    def __init__(self, port, clock, log):
        self.port, self.clock, self.log = port, clock, log
        self.buffer = b""
        self.beating = False
        self.next_beat = 0.0
        self.started = clock()

    def send(self, data):
        self.port.write(data)
        if data != b"~":
            self.log(f"{self.clock() - self.started:7.3f} >> {data.decode().strip()}")

    def beat(self):
        if self.beating and self.clock() >= self.next_beat:
            self.port.write(b"~")
            self.next_beat = self.clock() + BEAT_S

    def lines(self, timeout, what):
        """Yield received lines until timeout, keeping the heartbeat alive."""
        end = self.clock() + timeout
        while self.clock() < end:
            self.beat()
            self.buffer += self.port.read(256)
            while b"\n" in self.buffer:
                raw, self.buffer = self.buffer.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if line:
                    self.log(f"{self.clock() - self.started:7.3f} << {line}")
                    yield line
                self.beat()
        raise TimeoutError(f"Timed out waiting for {what}")


def jog(port, axis, steps, *, confirm, clock=time.monotonic, log=print):
    """Run one jog. Returns normally only after OK DONE STEPS and a latched STOP."""
    arm, plan = plan_for(axis, steps)
    s = Session(port, clock, log)

    # Observe only: require an idle, online, released combined master.
    for line in s.lines(3.0, "an idle FIVE A status line"):
        if line.startswith(("FIVE B", "SIM ", "M1 ")):
            raise RuntimeError(f"Not a combined master: {line}")
        st = parse_status(line)
        if st is None:
            continue
        if st["state"] not in ("SAFE", "FAULT") or \
                st.get("pins") != "00000" or st.get("plan") != "0":
            raise RuntimeError(f"Master not idle: {line}")
        if st.get("online") != "1":
            continue  # Just after a STOP, A rediscovers B within ~100 ms.
        break

    if not confirm(axis, steps):
        raise RuntimeError("Operator did not confirm the bed is physically down")

    try:
        s.send(b"INDEX DOWN_ZERO\n")
        for line in s.lines(1.0, "OK MANUAL DOWN"):
            if line.startswith("ERR"):
                raise RuntimeError(f"INDEX rejected: {line}")
            if line == "OK MANUAL DOWN":
                break

        s.send(arm.encode() + b"\n")
        s.beating = True
        token = None
        for line in s.lines(1.0, "READY with a token"):
            if line.startswith("ERR"):
                raise RuntimeError(f"ARM rejected: {line}")
            st = parse_status(line)
            if st is None:
                continue
            if st["state"] == "FAULT" and st.get("bed") != "MANUAL_DOWN":
                raise RuntimeError(f"Fault while arming ({fault_name(st)}): {line}")
            if st["state"] == "READY" and st.get("plan") == str(plan):
                token = st.get("token", "")
                if len(token) != 8 or token == "00000000":
                    raise RuntimeError(f"READY without a usable token: {line}")
                break

        # A raw ~ after READY is required before the token is accepted.
        s.port.write(b"~")
        s.send(f"GO {token}\n".encode())
        done = False
        longest = GROUP_LONGEST if axis == 6 else abs(steps)
        for line in s.lines((longest + 2) * SLOW_S + 3.0, "OK DONE STEPS"):
            if line.startswith("ERR"):
                raise RuntimeError(f"GO rejected: {line}")
            if line == "OK DONE STEPS":
                done = True
                s.beating = False
                continue
            st = parse_status(line)
            if st is None or st["state"] != "FAULT":
                continue
            if not done:
                raise RuntimeError(f"Fault during jog ({fault_name(st)}): {line}")
            if st.get("fault") != "1" or st.get("pins") != "00000":
                raise RuntimeError(f"Unexpected state after completion: {line}")
            log(f"PASS M{axis} {steps:+d} half-steps commanded. Position remains UNKNOWN.")
            return
    finally:
        s.beating = False
        port.write(b"!")


def ask(axis, steps):
    print(f"\nAbout to jog M{axis} by {steps:+d} half-steps (direction sign unverified).")
    if axis == 6:
        print("M6 is the demo group: ALL FIVE motors move at once, including the bed cam.")
    if axis == 5:
        print("M5 moves the bed cam. The first coil phase may snap up to 4 extra half-steps.")
    print("INDEX DOWN_ZERO asserts that YOU have physically verified the bed is fully down.")
    print("Keep a hand on the physical power cutoff.")
    return input("Type DOWN to assert and proceed, anything else aborts: ").strip() == "DOWN"


if __name__ == "__main__":
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--master", required=True, help="Confirmed combined master COM port")
    parser.add_argument("--axis", required=True, type=int, choices=sorted(CAPS),
                        help="1-5 single motor, 6 = all-motor demo group (steps +1 out, -1 back)")
    parser.add_argument("--steps", required=True, type=int, help="Signed half-steps")
    parser.add_argument("--log", help="Append the transcript to this file")
    args = parser.parse_args()
    plan_for(args.axis, args.steps)  # Validate before touching the port.

    sink = open(args.log, "a", encoding="utf-8") if args.log else None

    def emit(text):
        print(text)
        if sink:
            sink.write(text + "\n")
            sink.flush()

    try:
        with serial.Serial(args.master, 115200, timeout=0.03, write_timeout=0.5) as connection:
            jog(connection, args.axis, args.steps, confirm=ask, log=emit)
    finally:
        if sink:
            sink.close()
