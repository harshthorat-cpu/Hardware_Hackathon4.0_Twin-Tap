#pragma once
#include "m1.h"
#include "driver/gpio.h"

#if !MASTER
#error "M1 is wired only to the master"
#endif

static Jog jog;
static const gpio_num_t pins[] = {TT_M1_IN1, TT_M1_IN2, TT_M1_IN3, TT_M1_IN4};

static unsigned m1_read(void)
{
    unsigned levels = 0;
    for (unsigned i = 0; i < 4; ++i)
        levels |= (unsigned)gpio_get_level(pins[i]) << i;
    return levels;
}

static bool m1_write(unsigned mask)
{
    bool ok = true;
    for (unsigned i = 0; i < 4; ++i)
        if (gpio_set_level(pins[i], (mask >> i) & 1u) != ESP_OK) ok = false;
    return ok;
}

static void m1_release(void)
{
    jog_clear(&jog);
    m1_write(0);
}

static void m1_init(void)
{
    // Load a low output latch before enabling any of the four pins.
    ESP_ERROR_CHECK(m1_write(0) ? ESP_OK : ESP_FAIL);
    gpio_config_t cfg = {.mode = GPIO_MODE_INPUT_OUTPUT, .intr_type = GPIO_INTR_DISABLE};
    for (unsigned i = 0; i < 4; ++i) cfg.pin_bit_mask |= 1ULL << pins[i];
    ESP_ERROR_CHECK(gpio_config(&cfg));
    ESP_ERROR_CHECK(m1_write(0) ? ESP_OK : ESP_FAIL);
}

// Require the token from this arm cycle. Neither sign can change the step count.
static bool m1_parse(const char *line, unsigned now)
{
    if (!jog.token) return false;
    char expected[24];
    for (unsigned reverse = 0; reverse < 2; ++reverse) {
        snprintf(expected, sizeof expected, "M1 %c%d %08X",
                 reverse ? '-' : '+', M1_COUNT, jog.token);
        if (!strcmp(line, expected))
            return jog_begin(&jog, jog.token, reverse != 0, now);
    }
    return false;
}
