// Text lines over the native USB port.
#pragma once
#include <stddef.h>

void console_init(void);

// Waits for one non-empty line and stores it without its line ending.
// "!" is returned at once, without waiting for the end of the line.
// Returns the length, or -1 if the line was too long (it is discarded whole).
int console_read_line(char *out, size_t size);
