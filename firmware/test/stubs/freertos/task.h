#pragma once
#include <stdint.h>
#define pdMS_TO_TICKS(ms) (ms)
void vTaskDelay(uint32_t ticks);
