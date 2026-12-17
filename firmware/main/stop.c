#include "stop.h"
#include <stdatomic.h>

static atomic_uint_fast32_t s_requested; // stops so far
static atomic_uint_fast32_t s_cleared;   // stops cleared so far

void stop_request(void) { atomic_fetch_add(&s_requested, 1); }
uint32_t stop_count(void) { return (uint32_t)atomic_load(&s_requested); }
void stop_clear(uint32_t count) { atomic_store(&s_cleared, count); }
bool stop_active(void) { return atomic_load(&s_requested) != atomic_load(&s_cleared); }
