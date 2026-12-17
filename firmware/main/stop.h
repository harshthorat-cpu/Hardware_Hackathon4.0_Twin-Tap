// The stop state, shared by the reader task and the machine task.
//
// Every stop gets a number. M999 clears only the stops that came before it was typed,
// so an old M999 still waiting in the queue can never cancel a newer stop.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define ERR_STOPPED "stopped, send M999"

void stop_request(void);          // reader task only
uint32_t stop_count(void);
void stop_clear(uint32_t count);  // machine task only
bool stop_active(void);
