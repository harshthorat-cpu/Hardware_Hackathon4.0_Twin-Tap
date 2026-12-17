#pragma once

// G0: moves tip A to (x, y) and tip B to (u, v), in mm from the deck centre.
// Returns NULL if it worked, otherwise the reason it didn't.
const char *tips_move(float x, float y, float u, float v);
