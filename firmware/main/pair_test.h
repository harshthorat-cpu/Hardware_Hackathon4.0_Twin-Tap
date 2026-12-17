#pragma once
#include <stdbool.h>
#include <stdint.h>

// M700: tests the two pads under the tips and prints the RESULT line.
// expect_link is true if they should be connected. Returns NULL, or why the test couldn't be done.
const char *pair_test(bool expect_link, int32_t id);
