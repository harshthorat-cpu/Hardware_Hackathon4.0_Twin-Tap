#include "five.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_err.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <string.h>

#if !defined(TT_FIVE) || !defined(MASTER) || (MASTER != 0 && MASTER != 1)
#error "Select exactly one TwinTap role"
#endif
#if !defined(CONFIG_IDF_TARGET_ESP32S3) || !defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
#error "Use ESP32-S3 and USB Serial/JTAG"
#endif

#if MASTER
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_rom_sys.h"
#endif

#define PORT UART_NUM_1
#if MASTER
static Controller board;
static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t adc_cali;
static adc_channel_t adc_channel;
static bool adc_ok;
// Continuity buzzer (active buzzer on GPIO18). Off at boot, during any
// transaction and after any STOP; only sounds while A is idle.
enum { CONT_SHORT_RAW = 800, CONT_PERIOD_MS = 10, BEEP_MS = 200 };
static bool cont_mode, buzzing;
static int cont_state = -1;
static unsigned cont_last, beep_until;
#else
static Remote board;
#endif
static Decoder decoder;
static unsigned driven, levels;
static TaskHandle_t service_task;

// Wakes the service loop every millisecond without a faster FreeRTOS tick.
static void wake(void *arg)
{
    (void)arg;
    xTaskNotifyGive(service_task);
}

static unsigned millis(void)
{
    return (unsigned)(esp_timer_get_time() / 1000);
}

static void report(const char *line)
{
    usb_serial_jtag_write_bytes(line, strlen(line), 0);
}

static bool write_axis(unsigned axis, unsigned mask)
{
    if (!axis_local(axis, MASTER)) return false;
    const unsigned *pins = axis_pins(axis);
    bool ok = true;
    for (unsigned i = 0; i < 4; ++i)
        if (gpio_set_level(pins[i], (mask >> i) & 1u) != ESP_OK) ok = false;
    return ok;
}

static bool release_all(void)
{
    bool ok = true;
    for (unsigned axis = 1; axis <= 5; ++axis)
        if (axis_local(axis, MASTER) && !write_axis(axis, 0)) ok = false;
    driven = levels = 0;
    return ok;
}

static unsigned read_pins(void)
{
    unsigned result = 0;
    for (unsigned axis = 1; axis <= 5; ++axis) {
        if (!axis_local(axis, MASTER)) continue;
        const unsigned *pins = axis_pins(axis);
        for (unsigned i = 0; i < 4; ++i)
            result |= (unsigned)gpio_get_level(pins[i]) << (4 * (axis - 1) + i);
    }
    return result;
}

static void init_outputs(void)
{
    gpio_config_t cfg = {.mode = GPIO_MODE_INPUT_OUTPUT, .intr_type = GPIO_INTR_DISABLE};
    for (unsigned axis = 1; axis <= 5; ++axis) {
        if (!axis_local(axis, MASTER)) continue;
        for (unsigned i = 0; i < 4; ++i) cfg.pin_bit_mask |= 1ULL << axis_pins(axis)[i];
    }
    ESP_ERROR_CHECK(release_all() ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(gpio_config(&cfg));
    ESP_ERROR_CHECK(release_all() ? ESP_OK : ESP_FAIL);
}

// Check the last commanded GPIO levels before advancing the next phase.
static bool apply(void)
{
    MotorBank *m = &board.bank;
    if (read_pins() != levels) return false;
    if (!m->mask) return !driven || release_all();
    if (!m->running || board.link.node.state != RUNNING) return false;
    for (unsigned axis = 1; axis <= 5; ++axis) {
        unsigned shift = 4 * (axis - 1);
        unsigned next = (m->mask >> shift) & 15u, now = (levels >> shift) & 15u;
        if (next && !axis_local(axis, MASTER)) return false;
        if (next != now && !write_axis(axis, next)) return false;
    }
    levels = m->mask;
    driven = 1;
    return true;
}

#if MASTER
static void buzzer(bool on)
{
    buzzing = on;
    gpio_set_level(TT_BUZZER, on);
}

static void quiet(void)
{
    cont_mode = false;
    cont_state = -1;
    beep_until = 0;
    buzzer(false);
}
#endif

static void trip(Fault why)
{
#if MASTER
    quiet();
#endif
    release_all();
    decoder.length = 0;
#if MASTER
    controller_stop(&board, why);
#else
    remote_stop(&board, why);
#endif
    uart_write_bytes(PORT, "!", 1);
}

static void dispatch(Packet p)
{
    if (!apply()) {
        trip(IO_ERROR);
        return;
    }
    if (!p.kind) return;
    unsigned char frame[WIRE_SIZE];
    unsigned len = encode(p, frame);
    if (uart_write_bytes(PORT, frame, len) != (int)len) trip(IO_ERROR);
}

static void status(void)
{
    static const char *const states[] = {"SAFE","ARMING","READY","WAIT_ACK","RUNNING","FAULT"};
    Node *n = &board.link.node;
    char line[180];
#if MASTER
    snprintf(line, sizeof line,
             "FIVE A %s fault=%d online=%d bed=%s token=%08X plan=%d left=%u pins=%05X pos=UNKNOWN\r\n",
             states[n->state], (int)n->fault, board.link.online,
             board.down ? "MANUAL_DOWN" : "UNKNOWN", board.challenge,
             board.bank.plan, board.bank.remaining, read_pins());
#else
    snprintf(line, sizeof line, "FIVE B %s fault=%d plan=%d left=%u pins=%05X pos=UNKNOWN\r\n",
             states[n->state], (int)n->fault, board.bank.plan, board.bank.remaining, read_pins());
#endif
    report(line);
}

static void service_uart(void)
{
    unsigned char data[96];
    int size = uart_read_bytes(PORT, data, sizeof data, 0);
    if (size < 0) { trip(IO_ERROR); return; }
    if (size && memchr(data, '!', (size_t)size)) {
        decoder.length = 0;
#if MASTER
        trip(ABORTED);
#else
        release_all();
        remote_stop(&board, ABORTED);
#endif
        return;
    }
    for (int i = 0; i < size; ++i) {
        Packet p;
        Decode result = decode(&decoder, data[i], &p);
        if (result == INVALID && board.bank.plan) { trip(MISMATCH); return; }
        if (result != RECEIVED) continue;
#if MASTER
        State before = board.link.node.state;
        dispatch(controller_receive(&board, p, millis()));
        if (before == ARMING && board.link.node.state == READY)
            board.challenge = esp_random() | 1u;
#else
        dispatch(remote_receive(&board, p, millis()));
#endif
    }
}

#if MASTER
// Inputs only. Failure leaves the ADC unavailable instead of rebooting.
static void init_sense(void)
{
    gpio_config_t in = {
        .pin_bit_mask = (1ULL << TT_LEFT_STOP) | (1ULL << TT_RIGHT_STOP),
        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&in));
    gpio_config_t out = {
        .pin_bit_mask = 1ULL << TT_BUZZER, .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_set_level(TT_BUZZER, 0));
    ESP_ERROR_CHECK(gpio_config(&out));
    ESP_ERROR_CHECK(gpio_set_level(TT_BUZZER, 0));
    adc_unit_t unit;
    adc_oneshot_unit_init_cfg_t unit_cfg = {.unit_id = ADC_UNIT_1, .ulp_mode = ADC_ULP_MODE_DISABLE};
    adc_oneshot_chan_cfg_t chan_cfg = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    adc_ok = adc_oneshot_io_to_channel(TT_ADC1_CH1, &unit, &adc_channel) == ESP_OK &&
             unit == ADC_UNIT_1 && adc_oneshot_new_unit(&unit_cfg, &adc) == ESP_OK &&
             adc_oneshot_config_channel(adc, adc_channel, &chan_cfg) == ESP_OK;
    adc_cali_curve_fitting_config_t cali = {
        .unit_id = ADC_UNIT_1, .chan = adc_channel, .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12
    };
    if (adc_ok && adc_cali_create_scheme_curve_fitting(&cali, &adc_cali) != ESP_OK) adc_cali = NULL;
}

static SenseLevel sense_pin(unsigned pin)
{
    gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY);
    esp_rom_delay_us(2000);
    int up = gpio_get_level(pin);
    gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
    esp_rom_delay_us(2000);
    int down = gpio_get_level(pin);
    gpio_set_pull_mode(pin, GPIO_FLOATING);
    return classify_pin(up, down);
}

static bool idle(void)
{
    State s = board.link.node.state;
    return (s == SAFE || s == FAULT) && !board.bank.plan && !read_pins();
}

// Median of 5 quick samples; -1 on ADC failure.
static int probe_raw(void)
{
    int v[5];
    for (unsigned i = 0; i < 5; ++i) {
        if (!adc_ok || adc_oneshot_read(adc, adc_channel, &v[i]) != ESP_OK) return -1;
    }
    int spread;
    return median_spread(v, 5, &spread);
}

static void cont_service(unsigned now)
{
    if ((cont_mode || buzzing) && !idle()) { quiet(); return; }
    if (beep_until && now - beep_until < 0x80000000u) { beep_until = 0; buzzer(false); }
    if (!cont_mode || now - cont_last < CONT_PERIOD_MS) return;
    cont_last = now;
    int raw = probe_raw();
    if (raw < 0) {
        quiet();
        report("ERR ADC\r\n");
        return;
    }
    int state = raw <= CONT_SHORT_RAW;
    if (state != cont_state) {
        cont_state = state;
        buzzer(state);
        char line[40];
        snprintf(line, sizeof line, "CONT %s RAW=%d\r\n", state ? "SHORT" : "OPEN", raw);
        report(line);
    }
}

// Observational only. Refused while any transaction or coil is active.
static void sense(void)
{
    if (!idle()) {
        report("ERR BUSY\r\n");
        return;
    }
    SenseLevel left = sense_pin(TT_LEFT_STOP), right = sense_pin(TT_RIGHT_STOP);
    int samples[SENSE_SAMPLES], raw = -1, spread = -1, mv = -1;
    bool ok = adc_ok;
    for (unsigned i = 0; ok && i < SENSE_SAMPLES; ++i) {
        esp_rom_delay_us(300);
        ok = adc_oneshot_read(adc, adc_channel, &samples[i]) == ESP_OK &&
             samples[i] >= 0 && samples[i] <= 4095;
    }
    if (ok) {
        raw = median_spread(samples, SENSE_SAMPLES, &spread);
        if (adc_cali && adc_cali_raw_to_voltage(adc_cali, raw, &mv) != ESP_OK) mv = -1;
    }
    char line[100];
    snprintf(line, sizeof line, "SENSE L=%s R=%s RAW=%d MV=%d SPREAD=%d%s\r\n",
             sense_name(left), sense_name(right), raw, mv, spread, ok ? "" : " ADC=ERR");
    report(line);
}

static void command(const char *line)
{
    if (!strcmp(line, "STATUS")) { status(); return; }
    if (!strcmp(line, "SENSE")) { sense(); return; }
    if (!strcmp(line, "BEEP")) {
        if (!idle()) { report("ERR BUSY\r\n"); return; }
        buzzer(true);
        beep_until = millis() + BEEP_MS;
        report("OK BEEP\r\n");
        return;
    }
    if (!strcmp(line, "CONT ON")) {
        if (!idle() || !adc_ok) { report("ERR BUSY\r\n"); return; }
        cont_mode = true;
        cont_state = -1;
        report("OK CONT ON\r\n");
        return;
    }
    if (!strcmp(line, "CONT OFF")) { quiet(); report("OK CONT OFF\r\n"); return; }
    quiet();  // Any other command (INDEX, ARM, GO, ...) silences continuity mode first.
    if (!strcmp(line, "M112")) { trip(ABORTED); return; }
    if (!strcmp(line, "INDEX DOWN_ZERO") && !read_pins() && index_down(&board, millis())) {
        report("OK MANUAL DOWN\r\n");
        return;
    }
    Packet p = {0};
    int plan = parse_arm(line);
    if (plan && !read_pins()) {
        p = request_arm(&board, plan, millis());
    } else if (board.challenge) {
        char expected[20];
        snprintf(expected, sizeof expected, "GO %08X", board.challenge);
        if (!strcmp(expected, line)) p = request_jog(&board, board.challenge, millis());
    }
    if (p.kind) dispatch(p);
    else report("ERR REJECTED\r\n");
}
#endif

static void service_usb(void)
{
    unsigned char data[64];
    int size = usb_serial_jtag_read_bytes(data, sizeof data, 0);
    if (size <= 0) return;
#if MASTER
    static char line[32];
    static unsigned length;
#endif
    if (memchr(data, '!', (size_t)size)) {
#if MASTER
        length = 0;
#endif
        trip(ABORTED);
        return;
    }
#if MASTER
    for (int i = 0; i < size; ++i) {
        unsigned char c = data[i];
        if (c == '~') {
            unsigned now = millis();
            if (board.bank.plan && now - board.link.host_time < 500) {
                board.link.host_time = now;
                if (board.link.node.state == READY) board.beat = true;
            }
        } else if (c == '\r' || c == '\n') {
            if (length && length < sizeof line) {
                line[length] = 0;
                command(line);
            }
            length = 0;
        } else if (length < sizeof line - 1 && c >= ' ' && c <= '~') {
            line[length++] = (char)c;
        } else length = sizeof line;
    }
#endif
}

void app_main(void)
{
    init_outputs();
#if MASTER
    init_sense();
#endif
    usb_serial_jtag_driver_config_t usb = {.rx_buffer_size=512, .tx_buffer_size=1024};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    const uart_config_t cfg = {
        .baud_rate=115200, .data_bits=UART_DATA_8_BITS, .parity=UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1, .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,
        .source_clk=UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(PORT, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(PORT, TT_UART_TX, TT_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
#if MASTER
    dispatch(master_start(&board.link, millis()));
#else
    slave_start(&board.link, esp_random());
#endif
    service_task = xTaskGetCurrentTaskHandle();
    esp_timer_handle_t timer;
    const esp_timer_create_args_t timer_args = {.callback = wake, .name = "service"};
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000));
    unsigned last = millis();
    status();
    for (;;) {
        State previous = board.link.node.state;
        service_usb();
        service_uart();
        unsigned now = millis();
#if MASTER
        dispatch(controller_tick(&board, now));
        cont_service(now);
        if (board.link.node.state == READY && board.bank.used && board.link.completed) {
            trip(ABORTED);
            if (read_pins() == 0) report("OK DONE STEPS\r\n");
            else trip(IO_ERROR);
        }
#else
        dispatch(remote_tick(&board, now));
#endif
        if (previous != board.link.node.state || now - last >= 1000) {
            status();
            last = now;
        }
        // Blocks, so the idle task and its watchdog still run.
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    }
}
