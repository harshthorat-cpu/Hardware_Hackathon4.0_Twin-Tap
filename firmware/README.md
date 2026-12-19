# TwinTap firmware

## Combined five-axis firmware (two ESP32-S3 boards)

This replaces the earlier single-PCB firmware on the `Firmware` branch: there
is no custom PCB any more. Board A (master) and board B (slave) are linked by
UART and together drive five 28BYJ-48 motors on ULN2003 drivers, read the
probe ADC and drive the buzzer. Flashed to both boards and run on the
machine (calibration logs `cal_m*.log`, demos `demo_*.log`). The laptop side
is in `pcbtest/` (IPC-D-356 netlist, planner, registration and the local web
app `pcbtest/app.py`).

The master owns M1 and M2. The Lucid owns M3, M4 and M5. Select an axis
without reflashing. Only one bounded jog can be outstanding. This is a
commissioning controller, with no automated homing, collision planning or
probe cycle. A physical cutoff is still required. Outputs release on STOP,
fault or completion. Do not rely on holding torque to support the bed.

| Axis | Role | IN1 through IN4 | Maximum half-steps per authorization |
| --- | --- | --- | ---: |
| M1 left pivot | A | 4, 5, 6, 7 | 64 |
| M2 left rack | A | 8, 9, 10, 13 | 512 |
| M3 right pivot | B | 4, 5, 6, 7 | 64 |
| M4 right rack | B | 8, 9, 10, 13 | 512 |
| M5 bed cam | B | 14, 15, 18, 2 | 512 |

These are software limits for bench work. They do not establish safe travel
or the sign of a physical direction. The two roles must use matching builds.
From an activated ESP-IDF PowerShell at the repository root, build only with

```powershell
$env:PYTHONUTF8 = '1'
$idf = Join-Path $env:IDF_PATH 'tools/idf.py'
foreach ($role in 'master','slave') {
    Push-Location $role
    try {
        python $idf --no-ccache -B build_five -D TT_FIVE=ON build
        if ($LASTEXITCODE) { throw "Build failed for $role" }
    } finally { Pop-Location }
}
```

Each role's build_five folder contains its image. The default build folder
still selects Phase 2. Keep the shared UART1 wiring at TX43 and RX44.

### Host jog tool (offline-tested only)

jog_five.py performs exactly one bounded jog through A's USB port:
`python jog_five.py --master COMxx --axis 3 --steps +4 --log jog.log`.
It first requires an idle FIVE A line with online=1, plan=0 and
pins=00000, and sends nothing otherwise. It then asks the operator to type
DOWN before sending INDEX DOWN_ZERO, sends ARM, keeps a raw ~ every 100 ms,
sends a fresh ~ and GO with the reported token, and waits for OK DONE STEPS
followed by the latched FAULT fault=1 with released pins. Any ERR, fault or
timeout ends heartbeats and sends raw !. It never retries. Offline tests:
`python -B -m unittest -b test_jog_five`. It has not run against hardware.

### PCB test pipeline (pcbtest/, offline-tested, not yet run on a board)

    cd pcbtest
    python plan.py --top board-F_Cu.gbr --bottom board-B_Cu.gbr --drill board.drl --out job.gcode
    python plan.py --ipc board.d356 --out job.gcode          # preferred: designer's netlist
    python run.py --master COM8 job.gcode --dry-run          # aim only, no lift, no probing
    python run.py --master COM8 job.gcode                    # real test -> results_<time>.csv

plan.py reads Gerber RS-274X copper (+ Excellon drill for vias) or IPC-D-356,
groups pads into nets, chains each net into continuity pairs (M20) and pairs
each pad with its nearest other-net pad for isolation (M21), checks both arms
can reach (machine.json) and writes G-code plus <out>.skipped.csv. run.py
executes it with the operator-zeroed step count: retract, swing, extend with
backlash take-up, cam lift, two probe readings, lower (forward), re-check open.
Results: PASS / OPEN_SUSPECT / SHORT / ISOLATED_UNVERIFIED / RETEST.
machine.json values marked MEASURE are estimates; measure them first.
Tests: cd pcbtest; python -B -m unittest test_pcbtest

### TwinTap app (pcbtest/app.py): board registration without a template

    cd pcbtest
    python app.py        # then open http://127.0.0.1:8765

Load the board's .d356, connect board A, confirm the bed is down, then jog each
probe onto each of three reference pads (gold) and press its touch button. Solve
fits the board placement and both arm start poses and shows the fit error and
predicted worst miss. Then Dry run, then Run test; results colour the layout and
download as CSV. Local only (127.0.0.1), one user. Tests: test_app, test_register.

### Interlocks and command contract

Boot, reset, timeout, STOP and completion leave the bed reference unknown.
STATUS on A reports the interlock and pin readback. INDEX DOWN_ZERO is a
manual assertion of a verified physical condition. It does not move the cam
or read a sensor. Only assert it after verifying the bed is fully down.

The manual index expires after 3 seconds. ARM M<axis> <signed-count> binds
both roles to one plan without energizing any winding. A requires a fresh
raw ~ after READY, continued heartbeats every 250 ms and GO followed by
the exact one-use token within 3 seconds. STOP with raw ! on either USB
port or M112 on A. A consumes the index on GO. No repeat or automatic
resumption is allowed. The first coil phase can move an unindexed rotor.
OK DONE STEPS confirms the commanded sequence only. Each new jog requires
fresh verification of the physical reference and explicit authorization.

[Protocol v1](PROTOCOL.md) framing and CRC are reused. Combined builds use
a signed plan of +/-(32 * axis + count). ARM and its ACK carry 0x54540000
plus that plan. MOVE, ACK and DONE carry the signed plan. B waits for a
matching tagged poll following A's receipt of MOVE ACK before starting.
No phase masks are streamed. A missing host heartbeat trips at 500 ms,
and each active board stops on 250 ms without a matching peer heartbeat.
The application maintains electrical phase per axis. It never infers
absolute position from commanded steps.

### Offline regression

```powershell
cl /nologo /std:c11 /W4 /WX /O2 /GS- /DTT_FIVE=1 test_five.c five.c protocol.c wire.c /Fe:five_test.exe /link /NODEFAULTLIB /ENTRY:main /SUBSYSTEM:CONSOLE
if (!$LASTEXITCODE) { .\five_test.exe; $LASTEXITCODE }
```

The host test exercises all 98 permitted axis, direction and count combinations,
pin ownership, manual indexing, stale and missing ACKs, invalid and duplicate
commands, watchdogs, STOP, commit expiry and rollover. It does not measure
mechanical motion, load, supply capacity, or switch polarity.

## Phase 3 M1 56-step build (installed)

The earlier 11-step test produced sequential driver LEDs. Physical rotation
was too small to confirm. Mark a reference on the stationary base and the box
with motor power disconnected. Keep the bed lowered, allow clearance in both
directions, and keep the physical cutoff accessible. Only M1 may be plugged in.
No encoder detects motion, binding, backlash or backdrive on coil release.

The 56-step profile targets a nominal 4.92 degrees at the geared output using
4096 half-steps per revolution. Actual box travel is unknown. The simulation
takes 6.62 s including alignment. Intervals ramp between 150 and 110 ms.
A fresh token is required for every jog. The command window is 8.2 s within
an 11.2 s arm lease. The 500 ms USB and 250 ms peer timeouts remain active.
The build command below does not flash or move a board.

```powershell
python $idf --no-ccache -C master -B build_m1_56 -D TT_M1=ON -D TT_M1_56=ON -D TT_M1_ELEVEN=OFF -D TT_DIAGNOSTIC=OFF build
```

Run test_m1.c with /DTT_M1_56=1 for MSVC or -DTT_M1_56=1 for GCC.
The simulation tests both directions and interruptions at every phase.
COM34 received the 189328-byte master image. All three flash hashes verified.
Five [idle reports](m1_56_idle.log) showed SAFE, limit=56, online=1, fault=0
and pins=0. The [powered M1 test](m1_56_bench.log) subsequently recorded one forward
56-step sequence in 6.629 s, then pins=0, remaining=0 and deliberate STOP.
The operator observed the box swing clockwise when viewed from above
for M1 +56. The angle was not measured. The [reverse command](m1_56_reverse.log)
ran for 6.63 s at M1 -56. Outputs returned low and STOP latched. The operator observed
anticlockwise rotation from above and an approximate return to the starting
position. Angular travel, backlash and return error were not measured.

## Phase 3 M1 eleven-step build (previous)

COM34 was flashed with the 11-step image. All three flash hashes verified.
Six [idle reports](m1_eleven_idle.log) showed SAFE, limit=11, online=1,
fault=0, mask=0 and pins=0. No motion was requested during the idle check. COM33 was unchanged.
The earlier single-step test produced a brief driver LED flash and no noticeable swing.
The separate 11-step build estimates 0.967 degrees at the motor output
using 4096 half-steps per turn. Actual box travel and direction are unknown.
The first energized phase can itself move the mechanism. The subsequent [powered test](m1_eleven_bench.log) recorded one forward
11-step sequence in 1.309 s, then pins=0, remaining=0 and deliberate STOP.
Actual rotation remains unverified.

Build from the root using the activated PowerShell environment below.

```powershell
python $idf --no-ccache -C master -B build_m1_11 -D TT_M1=ON -D TT_M1_ELEVEN=ON -D TT_DIAGNOSTIC=OFF build
```

This version reports limit=11 and requires its own arm command, M1 ARM ELEVEN.
It accepts only a signed 11-step request and the current token. The host
must continue sending raw ~ every 250 ms through completion. A 100 ms
initial delay, phase alignment and eleven transitions with 100 ms dwell
take about 1.3 seconds. The software deadline is 1.6 seconds. STOP clears
the remaining sequence and releases coils. The same precautions below apply.
The command limit does not guarantee physical travel or prevent backdrive.

Run test_m1.c twice, once with the default flags and once with
/DTT_M1_ELEVEN=1 for MSVC or -DTT_M1_ELEVEN=1 for GCC. Tests cover both
directions, all starting phases, token reuse, time rollover and interruptions
before energizing, after alignment and after every commanded transition.

## Previous Phase 3 M1 single-transition bench firmware

The COM34 master received the 189280-byte single-transition image. The slave
on COM33 retains its Phase 2 simulator. Six consecutive [idle reports](m1_single_idle.log)
showed SAFE, limit=1, fault=0, online=1, mask=0 and pins=0. These are MCU
pad readings only. After the operator reported 5 V connected, COM34 accepted one forward
M1 command. The [powered test log](m1_bench.log) records sequence end,
pins=0, fault=1 (deliberate STOP) and restored peer communication.
Physical movement and direction remain unconfirmed. No reverse command was sent.

M1 carries the swing box. Keep the shared 5 V supply off during flashing
and idle checks. Only M1 has a motor plugged in. Keep M2 through M5 motors
disconnected. M1 IN1 through IN4 use GPIO4, 5, 6 and 7. The initial phase
can move the rotor before the commanded transition. Coil release can allow
backdrive. There is no encoder, homing or measured travel limit. Do not
rely on holding torque. Before considering powered operation, verify the
box stays put without drive, the bed is down, the path is clear, and the
physical cutoff is accessible. Motion requires separate authorization.

Build from the root in activated ESP-IDF PowerShell. The following commands
only build and test. Use the dedicated build_m1 directory for this variant.

```powershell
$env:PYTHONUTF8='1'
$idf = Join-Path $env:IDF_PATH 'tools/idf.py'
python $idf --no-ccache -C master -B build_m1 -D TT_M1=ON -D TT_DIAGNOSTIC=OFF build
```

Run test_m1.c with the same standalone MSVC flags as test.c below, using
m1_test.exe as the output. The host checks exercise direction, bounds,
phase preservation, heartbeat loss, token reuse and expiry.

The M1 build accepts STATUS and raw ! or M112 for STOP. After separate
operator authorization, M1 ARM SINGLE requests a peer handshake. READY supplies a
single-use token. A fresh raw ~ after READY and continuing heartbeats are
required. A jog accepts only M1 +1 or M1 -1 followed by a space and the
eight-character token. The arm lease lasts 5 s, the host timeout is 500 ms
and the peer timeout is 250 ms. After a 100 ms delay, the firmware applies the
saved electrical phase for 100 ms and one adjacent phase for 100 ms.
The 400 ms software deadline is checked on each service tick. Completion releases the outputs and deliberately latches
STOP (fault 1). A fresh arm is required for every jog. The slave receives
no move command. The Phase 2 bench script is incompatible with this image.

## Phase 2 simulated motion

A is the GD004 master. B is the GD008 Lucid slave. Both run phase2.c in the
FreeRTOS main task. Each main/CMakeLists.txt selects the role. UART1 runs at
115200 8N1 with TX43 and RX44. USB Serial/JTAG carries simulation commands
and status. Keep motor power disconnected. No motor pins, ADC, switches,
indicators or display are initialized. Never flash the single-board reference
firmware on this wiring.

The default build is the Phase 2 simulator. Both boards must use the same
protocol. Both boards were flashed with the Phase 2 simulator on 2026-12-19.

## Build from the repository root

Use an activated ESP-IDF PowerShell. Tested with ESP-IDF v6.1.1 and Xtensa
GCC 15.2.0. Invoke the SDK directly because idf.py.exe may report its own
version. Disable ccache for this invocation when its user cache is unwritable.

```powershell
$env:PYTHONUTF8 = '1'
$idf = Join-Path $env:IDF_PATH 'tools\idf.py'
python $idf --version
foreach ($role in 'master','slave') {
    Push-Location $role
    try {
        if (!(Test-Path sdkconfig)) {
            python $idf --no-ccache set-target esp32s3
            if ($LASTEXITCODE) { throw "Target selection failed for $role" }
        }
        python $idf --no-ccache -D TT_DIAGNOSTIC=OFF build
        if ($LASTEXITCODE) { throw "Build failed for $role" }
    } finally { Pop-Location }
}
```

Keep existing sdkconfig files. Verify CONFIG_IDF_TARGET="esp32s3" and
CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y on each. Application images are
master/build/twintap_master.bin and slave/build/twintap_slave.bin.

To reproduce the original Phase 1 PING/PONG diagnostic, use
`-D TT_DIAGNOSTIC=ON` instead on both build commands. The selection is cached
in each build directory. Switch both back to OFF for Phase 2.

## Host checks

In an x64 Visual Studio developer PowerShell with MSVC, the following
standalone test needs no Windows SDK runtime libraries. These linker flags
apply only to this test executable.

```powershell
cl /nologo /std:c11 /W4 /WX /O2 /GS- test.c /Fe:link_test.exe /link /NODEFAULTLIB /ENTRY:main /SUBSYSTEM:CONSOLE
if (!$LASTEXITCODE) { .\link_test.exe; $LASTEXITCODE }
cl /nologo /std:c11 /W4 /WX /O2 /GS- test_protocol.c protocol.c wire.c /Fe:protocol_test.exe /link /NODEFAULTLIB /ENTRY:main /SUBSYSTEM:CONSOLE
if (!$LASTEXITCODE) { .\protocol_test.exe; $LASTEXITCODE }
```

With native GCC use gcc -std=c11 -Wall -Wextra -Werror test.c -o link_test.exe
and run the same executable. Exit 0 means success. Failure returns the test.c
line number. Tests cover both boards' pin reservations, split and malformed
lines, oversized input, recovery, duplicate and stale replies, 20 simulated
round trips, explicit timeout state, reconnection and sequence rollover.
The tests do not exercise real timing, UART drivers or electrical connections.

The second executable tests the actual Phase 2 state machines and wire codec.
It checks the CRC reference vector, all 232 single-bit mutations before LF,
malformed input, STOP, stale or duplicate requests, session changes, reset,
range limits, one-way link loss, late ACK, missing DONE, host watchdog,
explicit recovery and rollover. GCC users can compile test_protocol.c,
protocol.c and wire.c together with the same flags as the first test.

## Bench test after identifying both USB ports

1. With both boards unpowered, remove any LED or UART0 adapter connections from GPIO43/44. Verify A GPIO43 to B GPIO44, B GPIO43 to A GPIO44
   and GND to GND. Use GPIO numbers. Each board uses its own native USB.
   Keep motor power disconnected and leave power rails separate.
   The [Lucid pinout](https://learn.pcbcupid.com/documentation/modules/glyph/glyph-s3-lucid/pinouts)
   lists GPIO18 as UART1 RX by default. TwinTap explicitly routes RX to
   GPIO44 on both boards. GPIO18 is reserved for the A buzzer and B M5 IN3.
2. Confirm each COM port by board identity. Replace both placeholders.
   Flashing overwrites the selected board's firmware. Run from the root
   after the build above. Stop on any error.

```powershell
python $idf --no-ccache -C slave -p '<COM_B>' flash
python $idf --no-ccache -C master -p '<COM_A>' flash
# Optional B logs in another activated shell with $idf defined
python $idf --no-ccache -C slave -p '<COM_B>' monitor
```

3. For Phase 2, close any master monitor. Only after confirming the master
   port and both simulator images, explicitly run the exercise from the root
   with pyserial installed. It opens the named master, checks its SIM banner,
   sends STOP, arms virtual coordinates, runs +50 and -50, withholds the USB
   heartbeat to trigger a fault, re-arms and interrupts another move. It ends
   with STOP. Watch B separately to confirm that its virtual position is
   invalidated too. It cannot confirm physical motion or a hardware cutoff.

```powershell
python bench_sim.py --master '<COM_A>'
```

## Phase 2 bench result, 2026-12-19

Both flash operations passed hash verification. The [dual USB capture](phase2_bench.log)
shows master COM34 and slave COM33 reporting virtual coordinates 0 to 50 to 0.
Withholding the USB heartbeat tripped A's host watchdog and B received STOP.
After explicit re-arming, priority STOP interrupted a third virtual move.
Both boards remained in FAULT with valid=0 after rediscovery. The slave
invalid-frame count was already 16 at first observation and did not increase.
The master count stayed at zero. No physical motors were exercised. Independent
slave watchdog expiry under UART loss was tested in host simulation only.
See [protocol details](PROTOCOL.md) for the commands, timing and fault codes.

## Phase 1 only

Open the master monitor with `python $idf --no-ccache -C master -p '<COM_A>' monitor`.
Look for MASTER DISARMED and increasing LINK OK PONG numbers through
   streak=20 or higher. UART1 uses 115200 8N1 without flow control. Logs
   use USB. Exit monitor with Ctrl+].
Open only the B43 to A44 signal path using an insulated jumper or
   inline switch. Keep ground and both USB supplies connected. Expect
   TIMEOUT with streak=0. Restore the same signal and check for a fresh
   streak reaching 20 without a reset or arming. Record logs. If timeouts
   persist, check roles, ports, ground and crossed GPIO numbers.

Each PING 00000001 line ends with LF only. B echoes the eight uppercase
hex digits as PONG 00000001, including for repeated requests. A accepts
one matching response within 500 ms and waits 500 ms between attempts.
Invalid lines are discarded through LF. A truncated line can cost one
additional exchange before resynchronization. There is no session ID or
checksum. A reused ID after reset or rollover cannot distinguish a replay.
Never use this diagnostic for motion or electrical test results.

On 2026-12-19, master COM34 and slave COM33 passed the GPIO43/44 bench exchange test. The capture in uart43_bench.log shows 50 consecutive matching replies (00000002 through 00000033) and zero timeouts. The master logged 8 timeouts with the jumper disconnected. After reported reconnection, two captures showed 29 more timeouts and no slave log output. Automatic recovery remains unverified.


## Slave USB diagnostics

The slave logs a DISARMED heartbeat about once a second, including when
UART1 is idle. Counters since boot report received bytes, valid PINGs,
rejected newline-terminated lines, PONG writes accepted by the driver and
read/write API errors. UART1 RX shows up to the first 14 bytes per interval
in hex. A successful write does not verify a signal at the receiving pin.

On 2026-12-19 the COM33 diagnostic build was flashed and verified. During a
16-second check COM34 reported 15 timeouts and COM33 reported zero bytes
received on GPIO44. Check A43 to B44 and common ground first. The cause
and automatic recovery remain unverified. See uart43_bench.log.

The next 16-second capture recorded 32 consecutive matching replies on both
ports (0000011B through 0000013A), zero timeouts and a final master streak
of 79. Both uptime counters advanced consistently with recovery without a
reset between these two heartbeat checks. The exact cause of the earlier
loss remains unknown. See the heartbeat retest in uart43_bench.log.
