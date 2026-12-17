// Sends the firmware's printf output to the test instead of the screen.
#pragma once
#include <stdio.h>
int test_printf(const char *fmt, ...);
#define printf test_printf
