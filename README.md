# TwinTap

**A two-probe desktop tester for bare PCBs.**

TwinTap is a desktop tester for bare PCBs. Two motorised probes check whether a pair of pads is connected as the board designer intended. We built it for small batches where pad locations change between revisions and building a new test fixture each time is hard to justify.

**Contents:** [MuJoCo demo](#mujoco-demo) · [Mechanical design](#mechanical-design) · [Controller PCB](#controller-pcb) · [From a netlist to a measurement](#from-a-netlist-to-a-measurement) · [What the readings mean](#what-the-readings-mean) · [Prototype status](#prototype-status) · [Repository map](#repository-map) · [Team](#team)

## MuJoCo demo

[![TwinTap simulation showing the two probe arms moving between pads and a close-up of the tips](images/mujoco-preview.gif)](media/twintap_demo.mp4)

[Watch the full simulation (MP4, 1:11)](media/twintap_demo.mp4)

We ran our control code through 25 pad-pair tests in MuJoCo. The close-up shows when the tips meet the board. Each test lists the pads and whether they should be connected. The voltage readings in the video are simulated.

## Mechanical design

![TwinTap CAD assembly with the motors, red and black probes, and PCB bed fitted](images/twintap-motors.png)

*CAD assembly with the probe arms extended over the board.*

### Why the board moves

Each probe needs to reach a different pad, but both tips need to make contact at the same time. That observation shaped the machine. We gave each arm a pivot and a sliding rack, then put a single lift under the PCB.

Four 28BYJ-48 stepper motors aim the probes. Two rotate the arms and two drive the rack-and-pinion mechanisms. A fifth motor turns a 26 mm cam beneath the bed. The shaft sits 2 mm off centre, giving the bed 4 mm of theoretical travel over half a turn.

![Underside CAD view showing the eccentric cam beneath the PCB bed](images/twintap-lift.webp)

The bed stays down while the arms retract, swing and extend. Once both tips are in position, the bed rises for the measurement and drops before the next move. Sharing the lift saves one motor and driver compared with giving each arm its own vertical axis. It also means the probe tips have to sit at the same height.

We built the frame from interlocking 3 mm laser-cut panels, printed brackets and M3 screws. The top plate measures 210 × 116 mm. The racks extend beyond its edges, so the machine needs clearance on both sides.

## Controller PCB

| KiCad routing | Board render |
| :---: | :---: |
| ![TwinTap two-layer PCB layout](images/controller-layout.webp) | ![Controller board with the Glyph sockets and five driver headers](images/controller-3d.webp) |

The 100 × 80 mm controller board carries a Glyph ESP32-S3 and connects to five external ULN2003 driver modules. We needed 20 motor-control signals. Six BSS138 inverters generate complementary signals for three of the drivers, bringing the GPIO count down to 14. Those three motors run in full steps, and firmware alone cannot switch off all their coils.

The board also has two endstop inputs, probe terminals, status LEDs and buzzer outputs. One probe connects to ground. The ESP32-S3 reads the other through a voltage divider and compares it with calibrated open and short readings.

**Only test bare boards that are unpowered, discharged and disconnected from other equipment.**

## From a netlist to a measurement

1. The laptop reads pad coordinates and net names from a reviewed CSV or a supported KiCad IPC-D-356 export. The planner needs expected connectivity, so Gerber artwork alone is insufficient.
2. The Python planner maps the pads into machine coordinates, checks arm travel and tip spacing, and records unreachable pairs separately.
3. The laptop sends one pair at a time over USB. The ESP32-S3 calculates the arm positions, runs the lift cycle and returns the reading.
4. The laptop writes the result to a CSV with both pad IDs and net names.

### Example from the four-pad test board

Run the planner from the firmware project directory. This step needs no hardware.

```sh
python host/plan.py host/pads.csv --center 0 0 --out job.csv
```

| Pad pairs | What the planner does |
| --- | --- |
| A1–A2 and B1–B2 | Checks continuity within each net. |
| A1–B2 and B1–A2 | Checks for shorts between the two nets. |
| A1–B1 and A2–B2 | Writes both pairs to `job.skipped.csv`. Each pair shares an X coordinate, so the tips would violate the 12 mm horizontal spacing limit. |

The current planner assumes a 50 × 40 mm test area. Review the skipped pairs before interpreting the results. A completed job can still leave connections untested.

## What the readings mean

A broken trace and a missed pad can produce the same reading. The firmware retries contact when it sees an open circuit and keeps uncertain results visible in the report.

| Expected connection | Conducting | Still open after retry |
| --- | --- | --- |
| Same net | `PASS` | `OPEN_SUSPECT` |
| Different nets | `SHORT` | `ISOLATED_UNVERIFIED` |

## Prototype status

We assembled the mechanism and ran our motion code in MuJoCo. Separately, the firmware passed 38 simulated controller checks covering motion limits, homing faults, ADC errors and test results. The host tests used a mock serial device.

The next bench measurements are probe landing repeatability, backlash after direction changes and contact reliability on boards with known opens and shorts.

## Repository map

The design files live on separate branches, so each part of the project stays self-contained. This `main` branch holds the project overview, demo images and simulation video.

| Branch | Contents |
| --- | --- |
| [`main`](https://github.com/harshthorat-cpu/H-H-4.0/tree/main) | This README, demo images and the MuJoCo simulation video. |
| [`CAD`](https://github.com/harshthorat-cpu/H-H-4.0/tree/CAD) | Mechanical design: STEP files for the probe arms, rack-and-pinion drives, cam lift and frame. |
| [`PCB`](https://github.com/harshthorat-cpu/H-H-4.0/tree/PCB) | KiCad project for the controller board: schematic, layout and renders. |
| [`Firmware`](https://github.com/harshthorat-cpu/H-H-4.0/tree/Firmware) | ESP-IDF firmware for the ESP32-S3, the laptop program that runs a board test, and PC tests. |

```text
.
├── README.md
├── images/   # README figures: CAD, PCB layout and render, simulation preview
└── media/    # twintap_demo.mp4, the full MuJoCo simulation
```

## Team

**Gerber Gang** · PCB Cupid Hardware Hackathon 4.0

Shwet Kinge · Mohd Aasim · Harsh Thorat · Siddhant Deshpande
