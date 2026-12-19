#pragma once
#include "protocol.h"
#include "board_pins.h"

// Signed magnitude is axis * 4096 + count. Keep count below 4096.
// Axis 6 is the fixed demo group: count 1 only, + = "out", - = "back".
// Every board runs its own axes of a group at the same time.
// Steps ramp from SLOW_MS to FAST_MS over RAMP_STEPS at each end.
enum { AXIS_STRIDE = 4096, ARM_TAG = 0x54540000, ARM_WINDOW = 3000,
       FRESH_MS = 250, SLOW_MS = 20, FAST_MS = 10, CAM_FAST_MS = 12, RAMP_STEPS = 8,
       TIMEOUT_MARGIN = 1000, GROUP_AXIS = 6, GROUP_COUNT = 1 };
// mask holds the combined coil levels, 4 bits per axis at 4 * (axis - 1),
// the same layout as the GPIO readback. remaining is the sum over axes.
typedef struct {
    unsigned phase[6], left[6], total[6], coil[6], last_step[6];
    bool busy[6], reverse[6];
    unsigned axis, remaining, mask, started, limit;
    int plan;
    bool running, used;
} MotorBank;

typedef struct {
    Master link;
    MotorBank bank;
    unsigned challenge, indexed_at, armed_at;
    bool down, beat;
} Controller;

typedef struct {
    Slave link;
    MotorBank bank;
} Remote;

bool plan_valid(int plan);
unsigned plan_count(int plan);
// Signed half-steps per axis (index 1..5) for a valid plan.
void plan_steps(int plan, int steps[6]);
unsigned jog_timeout(unsigned count);
// The cam lifts the bed: it runs slower for torque. Never below FAST_MS.
unsigned axis_fast(unsigned axis);
unsigned step_dwell(unsigned axis, unsigned done, unsigned remaining);
unsigned plan_axis(int plan);
bool axis_local(unsigned axis, bool master);
const unsigned *axis_pins(unsigned axis);
bool index_down(Controller *a, unsigned now);
Packet request_arm(Controller *a, int plan, unsigned now);
Packet request_jog(Controller *a, unsigned challenge, unsigned now);
Packet controller_receive(Controller *a, Packet p, unsigned now);
Packet controller_tick(Controller *a, unsigned now);
Packet controller_stop(Controller *a, Fault why);
Packet remote_receive(Remote *b, Packet p, unsigned now);
Packet remote_tick(Remote *b, unsigned now);
void remote_stop(Remote *b, Fault why);
int parse_arm(const char *line);

// Read-only diagnostics. A pin read once with a weak pull-up and once with a
// weak pull-down reveals whether something external drives it.
typedef enum { SENSE_LOW, SENSE_HIGH, SENSE_FLOAT, SENSE_CONFLICT } SenseLevel;
enum { SENSE_SAMPLES = 33 };
SenseLevel classify_pin(int with_pullup, int with_pulldown);
const char *sense_name(SenseLevel level);
// Sorts samples in place. Returns the median and sets *spread to the
// difference between the 5th-highest and 5th-lowest of 33 samples.
int median_spread(int *samples, unsigned count, int *spread);
