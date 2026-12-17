// What has been set up since power-on, and the rules about when things may move.
// Positions live in motor.c, the stop state in stop.c.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include "motor.h"

typedef struct {
    bool cam_zero, swing_zero, homed;
    bool tips_placed;          // the last G0 finished and nothing has moved the arms since
    float x, y, u, v;          // where it put them
} machine_t;

extern machine_t g_machine;

const char *machine_bed_error(void);   // NULL if the bed is known to be at its lowest point
const char *machine_move_error(move_result_t result);  // NULL for MOVE_DONE
const char *machine_bed_to(bool up);   // raises or lowers the bed. NULL if it worked
