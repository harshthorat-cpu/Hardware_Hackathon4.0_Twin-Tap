#pragma once
#include <assert.h>
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) assert((*(m))++ == 0)
#define portEXIT_CRITICAL(m) assert(--(*(m)) == 0)
#define portMAX_DELAY 0xffffffffu
#define configASSERT(x) assert(x)
