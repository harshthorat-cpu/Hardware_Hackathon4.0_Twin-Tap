// TwinTap settings: every pin, size, limit and speed lives here.
// Pins checked against the KiCad schematic "H-H 4.0" netlist (17 Dec 2026).
#pragma once

// ---------- pins ----------
#define PIN_SWING_A_IN1   2     // J3, M1 left swing
#define PIN_SWING_A_IN2   4
#define PIN_SWING_A_IN3   5
#define PIN_SWING_A_IN4   6
#define PIN_RACK_A_A      7     // J4, M2 left rack (IN3 = NOT A, IN4 = NOT B in hardware)
#define PIN_RACK_A_B      8
#define PIN_SWING_B_IN1   9     // J5, M3 right swing
#define PIN_SWING_B_IN2   10
#define PIN_SWING_B_IN3   13
#define PIN_SWING_B_IN4   14
#define PIN_RACK_B_A      15    // J6, M4 right rack
#define PIN_RACK_B_B      16
#define PIN_CAM_A         17    // J7, M5 bed cam
#define PIN_CAM_B         18
#define PIN_HOME_A        35    // HIGH = pressed (also HIGH when VM is off)
#define PIN_HOME_B        36
#define PIN_PROBE         1     // ADC1 channel 0
#define PIN_LED_GREEN     43
#define PIN_LED_RED       44
#define PIN_BUZZER        37
#define BUZZER_FITTED     0     // type unconfirmed, keep 0

// ---------- direction: +1, or -1 if that motor runs backwards ----------
#define DIR_SWING_A       1
#define DIR_RACK_A        1
#define DIR_SWING_B       1
#define DIR_RACK_B        1
#define DIR_CAM           1

// ---------- MEASURE on the real machine ----------
#define HOME_R_A_MM       50.0f // PLACEHOLDER: pivot to tip when the switch clicks
#define HOME_R_B_MM       50.0f // PLACEHOLDER

// ---------- mechanics ----------
#define PIVOT_X_MM        76.0f
#define HALF_STEPS_PER_TURN 4075.77f
#define SWING_STEPS_PER_DEG (HALF_STEPS_PER_TURN / 360.0f)                       // half-steps
#define RACK_STEPS_PER_MM   ((HALF_STEPS_PER_TURN / 2.0f) / (18.0f * 3.14159265f)) // full steps
#define CAM_STEPS_UP      1019  // full steps, lowest to highest

// ---------- limits ----------
#define R_MIN_MM          56.0f
#define R_MAX_MM          96.0f
#define R_SAFE_MM         54.0f // racks pull back to here before swinging
#define SWING_MAX_DEG     15.0f
#define SWING_APPROACH_DEG 4.0f // always arrive from the same side
#define MIN_TIP_DX_MM     16.0f // probe handle width. Keep MIN_DX in the laptop program the same
#define JOG_MAX_STEPS     2100
#define HOME_RELEASE_MAX_MM 6.0f
#define HOME_TRAVEL_MAX_MM  65.0f
#define HOME_BACKOFF_MM     1.5f
#define HOME_TOUCH_MAX_MM   10.0f

// ---------- speed (microseconds per step) ----------
#define SWING_US          1600
#define RACK_US           3000
#define CAM_US            3000
#define HOME_RELEASE_US   5000
#define HOME_SEEK_US      4000
#define HOME_SLOW_US      6000
#define SWITCH_CONFIRM_US 1000  // a switch must read the same 3 times, this far apart
#define SWITCH_CONFIRM_COUNT 3
#define START_US          5000
#define RAMP_US           50

// ---------- measurement ----------
#define LINK_MAX_MV       300
#define OPEN_MIN_MV       2000
#define CONTACT_SETTLE_MS 150
#define ADC_SETTLE_MS     20
#define ADC_SAMPLES       9
#define ADC_SAMPLE_GAP_MS 2
#define RETRIES           1

// ---------- console ----------
#define LINE_MAX_CHARS    64
#define USB_BUFFER_BYTES  512
#define COMMAND_QUEUE_LENGTH 8  // the last place is kept for a stop
