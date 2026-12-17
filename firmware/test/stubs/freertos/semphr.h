#pragma once
#include <stdint.h>
typedef int *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateBinary(void);
int xSemaphoreGive(SemaphoreHandle_t s);
int xSemaphoreTake(SemaphoreHandle_t s, uint32_t ticks);
