#include "board_pins.h"
#include "protocol.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

#if !defined(MASTER) || (MASTER != 0 && MASTER != 1) || !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select a TwinTap ESP32-S3 role"
#endif
#ifndef CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#error "GPIO43/44 require the USB console"
#endif

#ifdef TT_M1
#include "m1_io.h"
#endif

#define PORT UART_NUM_1
static Decoder decoder;
static unsigned invalid;

static unsigned millis(void)
{
    return (unsigned)(esp_timer_get_time() / 1000);
}

// USB diagnostics are best effort. An unplugged console must not block the watchdog.
static void report(const char *text)
{
    usb_serial_jtag_write_bytes(text, strlen(text), 0);
}

#if MASTER
static Master master;
#define LOCAL master.node
#else
static Slave slave;
#define LOCAL slave.node
#endif

static void send_packet(Packet p)
{
#ifdef TT_M1
    if (p.kind == STOP) m1_release();
#endif
    if (!p.kind) return;
    unsigned char bytes[WIRE_SIZE];
    unsigned size = encode(p, bytes);
    if (uart_write_bytes(PORT, bytes, size) == (int)size) return;
#if MASTER
#ifdef TT_M1
    m1_release();
#endif
    master_stop(&master, IO_ERROR);
#else
    slave_stop(&slave, IO_ERROR);
#endif
    // A truncated frame is abandoned. Never retry the command.
    uart_write_bytes(PORT, "!", 1);
}

static void stop_local(Fault fault)
{
    decoder.length = 0;
#if MASTER
    send_packet(master_stop(&master, fault));
#else
    slave_stop(&slave, fault);
    send_packet((Packet){STOP, 0, 0, 0});
#endif
}

static void service_uart(void)
{
    unsigned char bytes[96];
    int n = uart_read_bytes(PORT, bytes, sizeof bytes, 0);
    if (n < 0) {
        stop_local(IO_ERROR);
        return;
    }
    // STOP preempts even a valid move queued in the same receive batch.
    if (n && memchr(bytes, '!', (size_t)n)) {
        decoder.length = 0;
#if MASTER
        send_packet(master_stop(&master, ABORTED));
#else
        slave_stop(&slave, ABORTED);
#endif
        return;
    }
    for (int i = 0; i < n; ++i) {
        Packet p;
        Decode result = decode(&decoder, bytes[i], &p);
        if (result == INVALID) ++invalid;
        if (result != RECEIVED) continue;
#if MASTER
        send_packet(master_receive(&master, p, millis()));
#else
        send_packet(slave_receive(&slave, p, millis()));
#endif
    }
}

static void show_status(void)
{
    static const char *const names[] = {"SAFE", "ARMING", "READY", "WAIT_ACK", "RUNNING", "FAULT"};
    char text[160];
#ifdef TT_M1
    snprintf(text, sizeof text,
             "M1 %s limit=%d fault=%u online=%d token=%08X remaining=%u mask=%X pins=%X pos=UNKNOWN\r\n",
             jog.remaining || jog.mask ? "JOG" : names[LOCAL.state], M1_COUNT, (unsigned)LOCAL.fault,
             master.online, jog.token, jog.remaining, jog.mask, m1_read());
#else
    bool valid = LOCAL.state == READY || LOCAL.state == WAIT_ACK || LOCAL.state == RUNNING;
    snprintf(text, sizeof text,
             "SIM %c %s fault=%u session=%08X seq=%u valid=%d pos=%d invalid=%u\r\n",
             MASTER ? 'A' : 'B', names[LOCAL.state], (unsigned)LOCAL.fault, LOCAL.session,
             LOCAL.serial, valid, LOCAL.position, invalid);
#endif
    report(text);
}

#if MASTER
static void command(const char *line)
{
    Packet p = {0};
#ifdef TT_M1
    if (!strcmp(line, M1_ARM_COMMAND) && !m1_read() && !jog.mask &&
        millis() - LOCAL.last_link < M1_LINK_MS) {
        p = master_arm(&master, millis());
    } else if (LOCAL.state == READY && m1_parse(line, millis())) {
        report("M1 ACCEPTED\r\n");
        return;
#else
    if (!strcmp(line, "SIM ARM")) {
        p = master_arm(&master, millis());
    } else if (!strcmp(line, "SIM +50") || !strcmp(line, "SIM -50")) {
        p = master_move(&master, line[4] == '+' ? 50 : -50, millis());
#endif
    } else if (!strcmp(line, "STATUS")) {
        show_status();
        return;
    } else if (!strcmp(line, "M112")) {
        stop_local(ABORTED);
        return;
    }
    if (!p.kind) report("ERR REJECTED\r\n");
    else send_packet(p);
}
#endif

static void service_usb(void)
{
    unsigned char input[64];
    int n = usb_serial_jtag_read_bytes(input, sizeof input, 0);
    if (n <= 0) return;
#if MASTER
    static char line[24];
    static unsigned length;
#endif
    if (memchr(input, '!', (size_t)n)) {
#if MASTER
        length = 0;
#endif
        stop_local(ABORTED);
        return;
    }
#if MASTER
    for (int i = 0; i < n; ++i) {
        unsigned char c = input[i];
        if (c == '~') {
            unsigned now = millis();
#ifdef TT_M1
            if (LOCAL.state == READY && now - master.host_time < M1_HOST_MS) {
                jog.heartbeat = true;
                master.host_time = now;
            }
#else
            if (now - master.host_time < HOST_MS) master.host_time = now;
#endif
        } else if (c == '\n' || c == '\r') {
            if (length && length < sizeof line) {
                line[length] = 0;
                command(line);
            }
            length = 0;
        } else if (length < sizeof line - 1 && c >= ' ' && c <= '~') {
            line[length++] = (char)c;
        } else {
            length = sizeof line; // Reject through end of line.
        }
    }
#endif
}

#ifdef TT_M1
static void service_m1(State previous, unsigned now)
{
    if (m1_read() != jog.mask) {
        m1_release();
        if (LOCAL.fault != IO_ERROR) stop_local(IO_ERROR);
        return;
    }
    if (LOCAL.state != READY) {
        if (jog.mask || jog.token || jog.remaining) m1_release();
        return;
    }
    if (previous == ARMING) {
        jog_prepare(&jog, esp_random() | 1u, now);
        master.host_time = now;
    }
    unsigned host_age = now - master.host_time;
    unsigned link_age = now - LOCAL.last_link;
    JogEvent event = jog_tick(&jog, now, master.online, host_age, link_age);
    if (event == JOG_DRIVE) {
        if (!m1_write(jog.mask)) stop_local(IO_ERROR);
    } else if (event == JOG_FINISHED) {
        m1_release();
        stop_local(ABORTED);
        if (m1_read() == 0) report("M1 SEQUENCE ENDED PINS LOW\r\n");
        else stop_local(IO_ERROR);
    } else if (event == JOG_EXPIRED) {
        stop_local(link_age >= M1_LINK_MS ? LINK_LOST : HOST_LOST);
    }
}
#endif

void app_main(void)
{
#ifdef TT_M1
    m1_init();
#endif
    usb_serial_jtag_driver_config_t usb = {.rx_buffer_size = 512, .tx_buffer_size = 1024};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    const uart_config_t cfg = {
        .baud_rate = 115200, .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(PORT, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(PORT, TT_UART_TX, TT_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
#if MASTER
    send_packet(master_start(&master, millis()));
#else
    slave_start(&slave, esp_random());
#endif
    unsigned last_report = millis();
    show_status();
    for (;;) {
        State previous = LOCAL.state;
        service_usb();
        service_uart();
        unsigned now = millis();
#if MASTER
        send_packet(master_tick(&master, now));
#ifdef TT_M1
        service_m1(previous, now);
#endif
#else
        send_packet(slave_tick(&slave, now));
#endif
        if (previous != LOCAL.state || now - last_report >= 1000) {
            if (previous == RUNNING && LOCAL.state == READY) report("SIM DONE\r\n");
            show_status();
            last_report = now;
        }
        vTaskDelay(1);
    }
}
