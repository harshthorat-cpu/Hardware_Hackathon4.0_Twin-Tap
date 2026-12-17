// The voltage on probe tip A. Near 0 mV = connected to tip B, about 2700 mV = open.
#pragma once

void probe_init(void);
int probe_read_mv(void);  // lets the filter settle, then takes the median. -1 if the ADC failed
