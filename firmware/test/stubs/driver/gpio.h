#pragma once
#include <stdint.h>
#include "esp_err.h"
enum { GPIO_MODE_INPUT = 1, GPIO_MODE_OUTPUT = 2 };
enum { GPIO_PULLUP_DISABLE, GPIO_PULLUP_ENABLE };
enum { GPIO_PULLDOWN_DISABLE, GPIO_PULLDOWN_ENABLE };
enum { GPIO_INTR_DISABLE };
typedef struct { uint64_t pin_bit_mask; int mode, pull_up_en, pull_down_en, intr_type; } gpio_config_t;
esp_err_t gpio_config(const gpio_config_t *cfg);
int gpio_get_level(int pin);
esp_err_t gpio_set_level(int pin, uint32_t level);
