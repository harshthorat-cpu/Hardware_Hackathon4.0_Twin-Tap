#pragma once
#include <stdint.h>
#include "esp_err.h"
typedef struct { void (*callback)(void *); void *arg; const char *name; } esp_timer_create_args_t;
typedef int esp_timer_handle_t;
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t us);
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, uint64_t us);
