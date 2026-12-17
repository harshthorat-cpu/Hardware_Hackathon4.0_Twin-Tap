#pragma once

// G28: finds the home position of both racks, one at a time.
// Returns NULL if it worked, otherwise the reason it didn't.
const char *homing_run(void);
