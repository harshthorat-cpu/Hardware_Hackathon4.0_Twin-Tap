// The two rack home switches.
#pragma once
#include <stdbool.h>

typedef enum { HOME_SWITCH_A, HOME_SWITCH_B } home_switch_t;

void switches_init(void);
bool switch_pressed(home_switch_t sw);  // one reading. Both also read pressed when VM is off
