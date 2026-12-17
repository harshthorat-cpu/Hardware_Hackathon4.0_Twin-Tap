# TwinTap | Firmware

ESP-IDF firmware (C) for the Glyph ESP32-S3, plus the laptop program that runs a board test.
The laptop knows the board design and picks pad pairs. The firmware moves the two probes, raises the bed, measures, and reports.

**Status: version 1, waiting for tests on the assembled machine.**

| Part | On real hardware | In PC tests |
|---|---|---|
| USB commands, stop (`!`) | Yes | Yes |
| Stepper motor | Yes, one motor (M1) | Yes, all five |
| Home switch inputs, voltage reading | Yes, with jumper wires | Yes |
| Homing, bed, tip moves, pad test | Not yet | Yes |
| Full board run | Not yet | Yes |

## Folders
- `main/`: the firmware. Every pin, size, limit and speed is in `main/config.h`
- `laptop/`: `twintap.py` plans and runs the tests. `board.json` is the demo board
- `test/`: PC tests that run the real firmware code on a pretend machine

## Build and flash
Needs ESP-IDF v6.1.1. Keep the project in a path without spaces.

    idf.py build
    idf.py -p COM4 flash monitor

## Try it without hardware
Needs gcc (MSYS2 UCRT64). The paths to gcc and Python are at the top of `test/run.ps1`.

    powershell -ExecutionPolicy Bypass -File test\run.ps1
    python laptop\twintap.py demo laptop\board.json
    python laptop\twintap.py demo laptop\board.json short=N1,N2 open=P8

## Setup after every power-up
Run `python laptop\twintap.py console COM4`, then:
1. Jog the cam to its lowest point (`J5 20`, `J5 -20`), then `M702`
2. Line up both swing marks (`J1`, `J3`), then `M701`
3. `G28` homes both racks
4. `run laptop\board.json`

`!` or Ctrl+C stops all motion. `M999` clears the stop. The motors stay powered after a stop, so cut the 5 V supply in an emergency.

## Commands
| Command | Action |
|---|---|
| `J<1-5> <steps>` | Jog one motor, 2100 steps at most |
| `M702` / `M701` | Cam is at its lowest / swing marks are aligned |
| `G28` | Home both racks |
| `G0 X-10 Y-10 U10 V10` | Move both tips (mm from the deck centre) |
| `M700 P1 I12` | Test this pair as test 12. `P1` expects connected, `P0` separate |
| `M710 P1` / `P0` | Raise / lower the bed |
| `M703` | Probe voltage |
| `M114` / `M119` | Positions / home switches |
| `M18` | Release the swing motors |
| `M30` | End of job, bed down |
| `!`, `M112` / `M999` | Stop / clear the stop |

## To do on the assembled machine
- Set each motor's direction (`DIR_...`)
- Measure `HOME_R_A_MM` and `HOME_R_B_MM` (50 mm is a placeholder)
- Confirm the probe handle width (`MIN_TIP_DX_MM`, 16 mm for now)
- Test the probe circuit, tip accuracy and a full board
