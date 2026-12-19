#include "controller.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#if CONFIG_SPIRAM_MODE_OCT || CONFIG_ESPTOOLPY_OCT_FLASH
#error "Check GPIO35-37 availability on this module before use"
#endif
static const int pins[5][4] = {
    {2, 4, 5, 6}, {7, 8, -1, -1}, {9, 10, 13, 14}, {15, 16, -1, -1}, {17, 18, -1, -1}};
static adc_oneshot_unit_handle_t unit;
static nvs_handle_t nv;
static bool enabled;
static int64_t heartbeat;
static bool discard;
void reply(const char *fmt, ...) {
    char buf[192];
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buf, sizeof(buf) - 1, fmt, args);
    va_end(args);
    if (n < 0 || n >= (int)sizeof(buf) - 1)
        return;
    buf[n++] = '\n';
    usb_serial_jtag_write_bytes(buf, n, pdMS_TO_TICKS(100));
}
void drive(int axis, int mask) {
    for (int j = 0; j < 4 && pins[axis][j] >= 0; j++)
        gpio_set_level(pins[axis][j], (mask >> j) & 1);
}
void indicate(bool g, bool r, bool b) {
    if (!enabled)
        return;
    gpio_set_level(43, g);
    gpio_set_level(44, r);
    gpio_set_level(37, b);
}
int limit_pin(int i) { return gpio_get_level(i ? 36 : 35); }
int adc_raw(void) {
    int result = 0;
    return adc_oneshot_read(unit, ADC_CHANNEL_0, &result) == ESP_OK ? result : -1;
}
bool storage(Calibration *c, bool save) {
    size_t len = sizeof(*c);
    if (save)
        return nvs_set_blob(nv, "probe", c, len) == ESP_OK && nvs_commit(nv) == ESP_OK;
    return nvs_get_blob(nv, "probe", c, &len) == ESP_OK && len == sizeof(*c);
}
/* No pipelining. A stop byte, unexpected command or lost host stops stepping. */
bool wait_ms(int ms) {
    vTaskDelay(pdMS_TO_TICKS(ms) + 1);
    char c;
    for (int i = 0; i < 64 && usb_serial_jtag_read_bytes(&c, 1, 0) == 1; i++) {
        if (c == '~')
            heartbeat = esp_timer_get_time();
        else if (c != '\n' && c != '\r') {
            discard = c != '!';
            return false;
        }
    }
    return esp_timer_get_time() - heartbeat < 2000000;
}
static void output(int pin) {
    ESP_ERROR_CHECK(gpio_reset_pin(pin));
    ESP_ERROR_CHECK(gpio_set_level(pin, 0));
    ESP_ERROR_CHECK(gpio_set_direction(pin, GPIO_MODE_OUTPUT));
}
static void enable_io(void) {
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 4 && pins[i][j] >= 0; j++)
            output(pins[i][j]);
    output(43);
    output(44);
    output(37);
    for (int pin = 35; pin <= 36; pin++) {
        ESP_ERROR_CHECK(gpio_reset_pin(pin));
        ESP_ERROR_CHECK(gpio_set_pull_mode(pin, GPIO_FLOATING));
        ESP_ERROR_CHECK(gpio_set_direction(pin, GPIO_MODE_INPUT));
    }
    enabled = true;
    /* Establish the phase used as index zero before manual alignment. */
    for (int i = 0; i < 5; i++)
        drive(i, (i == 0 || i == 2) ? 1 : 3);
    start_controller();
}
void app_main(void) {
    usb_serial_jtag_driver_config_t usb = {.rx_buffer_size = 512, .tx_buffer_size = 512};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nvs_open("twintap", NVS_READWRITE, &nv));
    adc_oneshot_unit_init_cfg_t cfg = {.unit_id = ADC_UNIT_1};
    adc_oneshot_chan_cfg_t ch = {.bitwidth = ADC_BITWIDTH_12, .atten = ADC_ATTEN_DB_12};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&cfg, &unit));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(unit, ADC_CHANNEL_0, &ch));
    char line[LINE], c;
    size_t used = 0;
    while (1) {
        if (usb_serial_jtag_read_bytes(&c, 1, pdMS_TO_TICKS(50)) != 1) {
            if (used && esp_timer_get_time() - heartbeat > 2000000) {
                used = 0;
                discard = true;
            }
            continue;
        }
        if (c == '!') {
            used = 0;
            discard = false;
            trip("ABORT");
            reply("OK ABORT");
            continue;
        }
        if (c == '~' || c == '\r')
            continue;
        if (c == '\n') {
            if (discard) {
                discard = false;
                used = 0;
                reply("ERR FRAME");
                continue;
            }
            if (!used)
                continue;
            line[used] = 0;
            used = 0;
            heartbeat = esp_timer_get_time();
            if (!strcmp(line, "PING"))
                reply("OK TWINTAP 1 IO=%d", enabled);
            else if (!enabled) {
                if (!strcmp(line, "ENABLE PINS_VERIFIED")) {
                    enable_io();
                    reply("OK ENABLED");
                } else
                    reply("ERR VERIFY_MODULE_PINS");
            } else
                execute(line);
            continue;
        }
        if (!used)
            heartbeat = esp_timer_get_time();
        if (c < 32 || c > 126 || used >= sizeof(line) - 1)
            discard = true;
        if (!discard)
            line[used++] = c;
    }
}
