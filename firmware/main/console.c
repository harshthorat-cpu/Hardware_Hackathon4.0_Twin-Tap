#include "console.h"
#include <stdbool.h>
#include "config.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

void console_init(void)
{
    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = USB_BUFFER_BYTES,
        .rx_buffer_size = USB_BUFFER_BYTES,
    };
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    usb_serial_jtag_vfs_use_driver();                            // printf now goes through the driver
    usb_serial_jtag_vfs_set_tx_line_endings(ESP_LINE_ENDINGS_LF); // send "\n" exactly as written
}

int console_read_line(char *out, size_t size)
{
    size_t len = 0;
    bool too_long = false;

    while (true) {
        char c;
        // Sleeps until a byte arrives, so other tasks get the CPU.
        if (usb_serial_jtag_read_bytes(&c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (c == '!') {                 // stop: drop anything half-typed and act now
            out[0] = '!';
            out[1] = '\0';
            return 1;
        }
        if (c == '\n' || c == '\r') {   // accept either; the second one of "\r\n" is an empty line
            if (too_long) {
                return -1;
            }
            if (len > 0) {
                out[len] = '\0';
                return (int)len;
            }
        } else if (len < size - 1) {
            out[len++] = c;
        } else {
            too_long = true;
        }
    }
}
