#include "board_pins.h"
#include "link.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#if !defined(MASTER) || (MASTER != 0 && MASTER != 1)
#error "Select MASTER=1 or MASTER=0 in the project component"
#endif
#ifndef CONFIG_IDF_TARGET_ESP32S3
#error "TwinTap requires esp32s3"
#endif

#define PORT UART_NUM_1
enum { REPLY_US = 500000, INTERVAL_MS = 500 };

static bool transmit(Frame frame)
{
    char bytes[FRAME_SIZE];
    encode_frame(bytes, frame);
    return uart_write_bytes(PORT, bytes, sizeof bytes) == FRAME_SIZE;
}

#if MASTER
static bool exchange(Link *link)
{
    Reader reader = {0};
    ESP_ERROR_CHECK(uart_flush_input(PORT));
    if (!transmit(begin_ping(link))) {
        ESP_LOGE("MASTER", "UART write failed");
        return false;
    }

    const int64_t deadline = esp_timer_get_time() + REPLY_US;
    while (esp_timer_get_time() < deadline) {
        uint8_t byte;
        Frame reply;
        int n = uart_read_bytes(PORT, &byte, 1, 1);
        if (n < 0) {
            ESP_LOGE("MASTER", "UART read failed");
            return false;
        }
        if (n == 1 && feed(&reader, byte, &reply) &&
            esp_timer_get_time() < deadline && accept_reply(link, reply))
            return true;
    }
    return false;
}
#else
static void run_slave(void)
{
    Reader reader = {0};
    unsigned rx = 0, pings = 0, rejected = 0, sent = 0, errors = 0;
    uint8_t sample[FRAME_SIZE];
    unsigned used = 0;
    int64_t next_report = esp_timer_get_time() + 1000000;

    for (;;) {
        // Bound the wait so a disconnected RX still produces USB diagnostics.
        uint8_t byte;
        int n = uart_read_bytes(PORT, &byte, 1, pdMS_TO_TICKS(50));
        if (n < 0) {
            ++errors;
            vTaskDelay(pdMS_TO_TICKS(50));
        } else if (n == 1) {
            ++rx;
            if (used < sizeof sample) sample[used++] = byte;
            Frame request;
            if (feed(&reader, byte, &request) && !request.pong) {
                ++pings;
                if (transmit((Frame){request.sequence, true})) {
                    ++sent;
                    ESP_LOGI("LUCID", "Reply PONG %08X", request.sequence);
                } else {
                    ++errors;
                }
            } else if (byte == '\n') {
                ++rejected;
            }
        }

        int64_t now = esp_timer_get_time();
        if (now >= next_report) {
            ESP_LOGI("LUCID", "HEARTBEAT DISARMED TX%d RX%d bytes=%u ping=%u rejected=%u tx=%u errors=%u",
                     TT_UART_TX, TT_UART_RX, rx, pings, rejected, sent, errors);
            if (used) ESP_LOG_BUFFER_HEX("UART1 RX", sample, used);
            used = 0;
            next_report += 1000000;
            if (next_report <= now) next_report = now + 1000000;
        }
    }
}
#endif

void app_main(void)
{
    const uart_config_t cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(PORT, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(PORT, TT_UART_TX, TT_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI("TwinTap", "%s DISARMED UART1 TX%d RX%d", MASTER ? "MASTER" : "LUCID",
             TT_UART_TX, TT_UART_RX);
#if MASTER
    Link link = {0};
    for (;;) {
        if (exchange(&link)) {
            ESP_LOGI("MASTER", "LINK OK PONG %08X streak=%u", link.sequence, link.streak);
        } else {
            expire_ping(&link);
            ESP_LOGW("MASTER", "TIMEOUT %08X streak=0", link.sequence);
        }
        vTaskDelay(pdMS_TO_TICKS(INTERVAL_MS));
    }
#else
    run_slave();
#endif
}
