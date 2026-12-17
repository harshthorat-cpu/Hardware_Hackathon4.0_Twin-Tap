#include "indicator.h"
#include <stdint.h>
#include "config.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#define TICK_MS 20

typedef struct { int pin, count, on_ms, off_ms; } pattern_t;

static const struct { pattern_t led, buzzer; } PATTERNS[] = {
    [SHOW_NOTHING]   = {{PIN_LED_GREEN, 0, 0, 0},     {PIN_BUZZER, 0, 0, 0}},
    [SHOW_PASS]      = {{PIN_LED_GREEN, 1, 500, 0},   {PIN_BUZZER, 1, 80, 0}},
    [SHOW_SHORT]     = {{PIN_LED_RED, 8, 80, 80},     {PIN_BUZZER, 3, 80, 100}},
    [SHOW_OPEN]      = {{PIN_LED_RED, 3, 500, 300},   {PIN_BUZZER, 1, 800, 0}},
    [SHOW_UNCERTAIN] = {{PIN_LED_RED, 1, 1000, 0},    {PIN_BUZZER, 0, 0, 0}},
};

// Shared by the machine task and the timer, so only touched inside the lock
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static show_t s_showing;
static int s_elapsed_ms;

static int level(const pattern_t *p, int ms)
{
    int period = p->on_ms + p->off_ms;
    return period > 0 && ms < p->count * period && ms % period < p->on_ms;
}

static void write_pins(void)
{
    const pattern_t *led = &PATTERNS[s_showing].led;
    int on = level(led, s_elapsed_ms);
    gpio_set_level(PIN_LED_GREEN, on && led->pin == PIN_LED_GREEN);
    gpio_set_level(PIN_LED_RED, on && led->pin == PIN_LED_RED);
    gpio_set_level(PIN_BUZZER, BUZZER_FITTED && level(&PATTERNS[s_showing].buzzer, s_elapsed_ms));
}

static void on_tick(void *arg)
{
    portENTER_CRITICAL(&s_lock);
    if (s_showing != SHOW_NOTHING) {
        s_elapsed_ms += TICK_MS;
        write_pins();
        if (s_elapsed_ms > 5000) {   // longer than any pattern
            s_showing = SHOW_NOTHING;
        }
    }
    portEXIT_CRITICAL(&s_lock);
}

void indicator_show(show_t what)
{
    portENTER_CRITICAL(&s_lock);
    s_showing = what;
    s_elapsed_ms = 0;
    write_pins();
    portEXIT_CRITICAL(&s_lock);
}

void indicator_init(void)
{
    indicator_show(SHOW_NOTHING);    // sets the pins low before they become outputs
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_LED_GREEN | 1ULL << PIN_LED_RED | 1ULL << PIN_BUZZER,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    esp_timer_handle_t timer;
    const esp_timer_create_args_t args = {.callback = on_tick, .name = "indicator"};
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TICK_MS * 1000));
}
