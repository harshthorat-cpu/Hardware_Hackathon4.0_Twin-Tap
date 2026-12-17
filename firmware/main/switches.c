#include "switches.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_err.h"

void switches_init(void)
{
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_HOME_A | 1ULL << PIN_HOME_B,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,   // the PCB has its own 10k pull-ups
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
}

bool switch_pressed(home_switch_t sw)
{
    return gpio_get_level(sw == HOME_SWITCH_A ? PIN_HOME_A : PIN_HOME_B) == 1;
}
