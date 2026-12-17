// Runs the real firmware files on a PC with pretend pins, timer, queue and USB.
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "commands.h"
#include "config.h"
#include "console.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "indicator.h"
#include "machine.h"
#include "motor.h"
#include "probe.h"
#include "stop.h"
#undef printf

static int s_checks, s_failures;
#define CHECK(x) do { s_checks++; if (!(x)) { s_failures++; printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

// ---------- what each motor should look like, written out from the spec ----------
#define SWING_TABLE {"1000", "1100", "0100", "0110", "0010", "0011", "0001", "1001"}
#define RACK_TABLE  {"11", "01", "00", "10"}
static const struct { int n, pins[4], phases; const char *table[8]; int dir; uint32_t us; } SPEC[5] = {
    {4, {2, 4, 5, 6}, 8, SWING_TABLE, DIR_SWING_A, 1600},
    {2, {7, 8}, 4, RACK_TABLE, DIR_RACK_A, 3000},
    {4, {9, 10, 13, 14}, 8, SWING_TABLE, DIR_SWING_B, 1600},
    {2, {15, 16}, 4, RACK_TABLE, DIR_RACK_B, 3000},
    {2, {17, 18}, 4, RACK_TABLE, DIR_CAM, 3000},
};

// ---------- pretend pins ----------
static int s_level[49];
static bool s_level_set[49], s_output[49];

esp_err_t gpio_set_level(int pin, uint32_t level)
{
    s_level[pin] = (int)level;
    s_level_set[pin] = true;
    return ESP_OK;
}
esp_err_t gpio_config(const gpio_config_t *c)
{
    for (int pin = 0; pin < 49; pin++) {
        if (c->pin_bit_mask >> pin & 1) {
            CHECK(c->pull_up_en == GPIO_PULLUP_DISABLE && c->pull_down_en == GPIO_PULLDOWN_DISABLE);
            if (c->mode == GPIO_MODE_INPUT) { CHECK(pin == 35 || pin == 36); continue; }
            CHECK(s_level_set[pin] && s_level[pin] == 0); // must be low before it becomes an output
            CHECK(c->mode == GPIO_MODE_OUTPUT);
            s_output[pin] = true;
        }
    }
    return ESP_OK;
}

// ---------- pretend racks and home switches ----------
#define RELEASE_STEPS 20           // the switch lets go a little later than it clicks
static int s_rack[2] = {500, 700}; // real rack positions in steps. 0 is where the switch clicks
static bool s_held[2];
static int s_stuck[2] = {-1, -1};  // -1 works, 0 unplugged, 1 always pressed (VM off)
static int s_glitch_at = -1, s_steps;
static int s_cam;                  // real cam position, 0 = bed at its lowest point

int gpio_get_level(int pin)
{
    CHECK(pin == 35 || pin == 36);
    int i = pin - 35;
    if (s_steps == s_glitch_at) { s_glitch_at = -1; return 1; } // a single false reading
    if (s_stuck[i] >= 0) return s_stuck[i];
    if (s_rack[i] <= 0) s_held[i] = true;
    else if (s_rack[i] >= RELEASE_STEPS) s_held[i] = false;
    return s_held[i];
}
static const char *coils(int m)
{
    static char s[5];
    for (int i = 0; i < SPEC[m].n; i++) s[i] = s_level[SPEC[m].pins[i]] ? '1' : '0';
    s[SPEC[m].n] = '\0';
    return s;
}
static int phase_of(int m)
{
    for (int i = 0; i < SPEC[m].phases; i++) if (!strcmp(SPEC[m].table[i], coils(m))) return i;
    return -1;
}

// ---------- pretend timers: time jumps straight to the next step ----------
static struct { void (*callback)(void *); void *arg; bool pending; uint64_t due, us, last_us; } s_timer[8];
static int s_timers;
static bool s_given;
static uint32_t s_waited;          // ms since the last motor move
static int s_raises, s_up_reads;   // times the bed reached the top, readings since then
static uint64_t s_now, s_fastest_us;
static int s_dir[5], s_moved[5], s_swing[2];  // direction in this move, steps taken, real swing positions
static bool s_in_g0;
static struct { int at_step; const char *line; int stick; } s_inject[8]; // things that happen during a move

esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *out)
{
    s_timer[s_timers].callback = a->callback;
    s_timer[s_timers].arg = a->arg;
    *out = s_timers++;
    return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t us)
{
    CHECK(!s_timer[t].pending);
    s_timer[t].pending = true;
    s_timer[t].us = us;
    s_timer[t].due = s_now + us;
    return ESP_OK;
}
static int s_tick_timer = -1;
static uint64_t s_tick_us;
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t us) { s_tick_timer = t; s_tick_us = us; return ESP_OK; }

// Lets 6 seconds pass and describes what the lights did, such as "red 3x500"
static const char *lights(void)
{
    static char s[64];
    static const struct { int pin; const char *name; } L[] = {{43, "green"}, {44, "red"}, {37, "buzzer"}};
    int pulses[3] = {0}, on_ms[3] = {0}, was[3] = {0};
    for (int ms = 0; ms < 6000; ms += (int)(s_tick_us / 1000)) {
        for (int i = 0; i < 3; i++) {
            int now = s_level[L[i].pin];
            pulses[i] += now && !was[i];
            on_ms[i] += now ? (int)(s_tick_us / 1000) : 0;
            was[i] = now;
        }
        s_timer[s_tick_timer].callback(s_timer[s_tick_timer].arg);
    }
    s[0] = '\0';
    for (int i = 0; i < 3; i++)
        if (pulses[i]) sprintf(s + strlen(s), "%s%s %dx%d", s[0] ? ", " : "", L[i].name, pulses[i], on_ms[i] / pulses[i]);
    return s;
}

SemaphoreHandle_t xSemaphoreCreateBinary(void) { static int s; return &s; }
int xSemaphoreGive(SemaphoreHandle_t s) { (void)s; s_given = true; return 1; }
int xSemaphoreTake(SemaphoreHandle_t s, uint32_t ticks)
{
    (void)s; (void)ticks;
    memset(s_dir, 0, sizeof(s_dir));
    for (int i = 0; i < s_timers; i++) s_timer[i].last_us = s_timer[i].us;
    while (!s_given) {
        int t = -1;
        for (int i = 0; i < s_timers; i++)
            if (s_timer[i].pending && (t < 0 || s_timer[i].due < s_timer[t].due)) t = i;
        if (t < 0) { printf("FAIL: waiting forever, no step scheduled\n"); exit(1); }
        s_timer[t].pending = false;
        s_now = s_timer[t].due;
        for (int i = 0; i < 8; i++)
            if (s_inject[i].line && s_inject[i].at_step == s_steps) {
                if (s_inject[i].line[0] == '#') s_stuck[s_inject[i].stick] = 1; // a switch closes
                else commands_receive(s_inject[i].line);
                s_inject[i].line = NULL;
            }
        bool stopped = stop_active();
        int before[5], mover = -1;
        for (int m = 0; m < 5; m++) before[m] = phase_of(m);
        s_timer[t].callback(s_timer[t].arg);
        for (int m = 0; m < 5; m++) {
            if (phase_of(m) == before[m]) continue;
            CHECK(mover == -1);                                // one callback moves one motor
            mover = m;
        }
        if (stopped) CHECK(mover == -1 && !s_timer[t].pending); // not one more step after a stop
        if (mover == -1) continue;

        int n = SPEC[mover].phases, moved = (phase_of(mover) - before[mover] + n) % n;
        CHECK(before[mover] >= 0 && phase_of(mover) >= 0 && (moved == 1 || moved == n - 1)); // one table entry
        int dir = moved == 1 ? 1 : -1;
        CHECK(s_dir[mover] == 0 || s_dir[mover] == dir);       // never reverses mid-move
        s_dir[mover] = dir;
        s_steps++;
        s_moved[mover]++;
        if (mover == MOTOR_CAM) {
            s_cam += dir * DIR_CAM;
            if (s_cam == CAM_STEPS_UP) { s_raises++; s_up_reads = 0; }
        }
        else CHECK(s_cam == 0);                                // RULE 1: arms move only with the bed down
        if (mover == MOTOR_RACK_A) s_rack[0] += dir * DIR_RACK_A;
        if (mover == MOTOR_RACK_B) s_rack[1] += dir * DIR_RACK_B;
        if (mover == MOTOR_SWING_A) s_swing[0] += dir * DIR_SWING_A;
        if (mover == MOTOR_SWING_B) s_swing[1] += dir * DIR_SWING_B;
        if (s_in_g0 && (mover == MOTOR_SWING_A || mover == MOTOR_SWING_B))
            CHECK(s_rack[0] <= 144 && s_rack[1] <= 144);       // RULE 2: swing only with both racks at 54 mm
        if (s_timer[t].pending) {
            CHECK(s_timer[t].us <= s_timer[t].last_us && s_timer[t].last_us - s_timer[t].us <= RAMP_US); // speeds up gently
            CHECK(s_timer[t].us >= SPEC[mover].us);            // never faster than the limit
            if (s_timer[t].us < s_fastest_us) s_fastest_us = s_timer[t].us;
            s_timer[t].last_us = s_timer[t].us;
        }
    }
    for (int i = 0; i < s_timers; i++) CHECK(!s_timer[i].pending); // nothing left running
    s_given = false;
    s_waited = 0;
    return 1;
}

// ---------- pretend probe voltage ----------
static int s_mv[9], s_reads, s_fail_read = -1;
static bool s_no_calibration;
// The pretend board: what the probe reads with the bed down, and up on each try (two readings per try)
static bool s_board;
static int s_down_mv = 2700, s_after_mv = 2700, s_up_mv[2][2];
static bool s_fail_up;
void vTaskDelay(uint32_t ticks) { s_waited += ticks; }
esp_err_t adc_oneshot_io_to_channel(int io, adc_unit_t *unit, adc_channel_t *channel)
{
    CHECK(io >= 1 && io <= 10);                                // only these pins are on ADC1
    *unit = ADC_UNIT_1;
    *channel = io - 1;
    return ESP_OK;
}
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *cfg, adc_oneshot_unit_handle_t *out)
{
    static int h;
    CHECK(cfg->unit_id == ADC_UNIT_1);
    *out = &h;
    return ESP_OK;
}
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t h, adc_channel_t c, const adc_oneshot_chan_cfg_t *cfg)
{
    CHECK(h && c == 0 && cfg->atten == ADC_ATTEN_DB_12);       // GPIO1 is channel 0
    return ESP_OK;
}
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *cfg, adc_cali_handle_t *out)
{
    static int h;
    CHECK(cfg->chan == 0 && cfg->atten == ADC_ATTEN_DB_12);
    *out = &h;
    return s_no_calibration ? -1 : ESP_OK;
}
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t h, adc_channel_t c, int *raw)
{
    CHECK(h && c == 0 && s_waited >= 20);                      // the filter has had time to settle
    if (s_board) {
        if (s_cam == 0) { *raw = (s_raises ? s_after_mv : s_down_mv) + 10000; return ESP_OK; }
        CHECK(s_cam == CAM_STEPS_UP && s_waited >= 170);       // at the top, and settled
        if (s_fail_up) return -1;
        *raw = s_up_mv[s_raises - 1][s_up_reads++ / 9] + 10000;
        return ESP_OK;
    }
    if (s_reads == s_fail_read) return -1;
    *raw = s_mv[s_reads++ % 9] + 10000;                        // raw counts are not mV
    return ESP_OK;
}
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t h, int raw, int *mv) { CHECK(h); *mv = raw - 10000; return ESP_OK; }
static void set_mv(const int *mv)
{
    for (int i = 0; i < 9; i++) s_mv[i] = mv[i];
    s_reads = 0;
    s_waited = 0;
}

// ---------- pretend queue ----------
struct fake_queue { unsigned length, size, count; char data[16][128]; };
QueueHandle_t xQueueCreate(unsigned length, unsigned size)
{
    static struct fake_queue q;
    q.length = length;
    q.size = size;
    return &q;
}
int xQueueSend(QueueHandle_t q, const void *item, uint32_t ticks)
{
    CHECK(ticks == 0);                                         // the reader must never wait
    if (q->count == q->length) return 0;
    memcpy(q->data[q->count++], item, q->size);
    return 1;
}
int xQueueReceive(QueueHandle_t q, void *item, uint32_t ticks)
{
    (void)ticks;
    if (!q->count) { printf("FAIL: waiting for a command that never arrives\n"); exit(1); }
    memcpy(item, q->data[0], q->size);
    q->count--;
    memmove(q->data[0], q->data[1], sizeof(q->data[0]) * q->count);
    return 1;
}
unsigned uxQueueSpacesAvailable(QueueHandle_t q) { return q->length - q->count; }

// ---------- pretend USB ----------
static const char *s_input = "";
esp_err_t usb_serial_jtag_driver_install(usb_serial_jtag_driver_config_t *c) { (void)c; return ESP_OK; }
void usb_serial_jtag_vfs_use_driver(void) {}
void usb_serial_jtag_vfs_set_tx_line_endings(esp_line_endings_t m) { (void)m; }
int usb_serial_jtag_read_bytes(void *buf, uint32_t n, uint32_t ticks)
{
    (void)n; (void)ticks;
    if (!*s_input) { printf("FAIL: firmware wanted more input than the test sent\n"); exit(1); }
    *(char *)buf = *s_input++;
    return 1;
}

static char s_out[1024];
int test_printf(const char *fmt, ...)
{
    size_t used = strlen(s_out);
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(s_out + used, sizeof(s_out) - used, fmt, ap);
    va_end(ap);
    return n;
}

// Runs the next queued command and compares the complete reply.
static void expect_next(const char *cmd, const char *reply, int line)
{
    s_out[0] = '\0';
    s_steps = 0;
    s_fastest_us = START_US;
    s_in_g0 = !strncmp(cmd, "G0 ", 3);
    memset(s_moved, 0, sizeof(s_moved));
    commands_run_next();
    s_checks++;
    if (strcmp(s_out, reply) != 0) {
        s_failures++;
        printf("FAIL line %d, %s\n  expected: %s  got:      %s", line, cmd, reply, s_out);
    }
}
#define NEXT(cmd, reply) expect_next(cmd, reply, __LINE__)
#define EXPECT(cmd, reply) do { commands_receive(cmd); NEXT(cmd, reply); } while (0)
// Where the pretend machine's tips really are, compared with what was asked for
static void check_tips(double x, double y, double u, double v, int line)
{
    double ra = 50 + s_rack[0] / 36.0376, rb = 50 + s_rack[1] / 36.0376;
    double a = s_swing[0] / 4075.77 * 2 * 3.14159265, b = s_swing[1] / 4075.77 * 2 * 3.14159265;
    double ea = hypot(-76 + ra * cos(a) - x, ra * sin(a) - y);
    double eb = hypot(76 - rb * cos(b) - u, -rb * sin(b) - v);
    s_checks++;
    if (ea > 0.06 || eb > 0.06) {
        s_failures++;
        printf("FAIL line %d: tips are off by %.3f and %.3f mm\n", line, ea, eb);
    }
}
#define STOPPED "error: stopped, send M999\n"

int main(void)
{
    motor_init();
    indicator_init();
    switches_init();
    probe_init();
    commands_init();
    int outputs = 0;
    for (int pin = 0; pin < 49; pin++) outputs += s_output[pin];
    CHECK(outputs == 17);                   // 14 motor pins, 2 LEDs, buzzer
    CHECK(!s_level[43] && !s_level[44] && !s_level[37]);
    for (int m = 0; m < 5; m++) {
        for (int i = 0; i < SPEC[m].n; i++) CHECK(s_output[SPEC[m].pins[i]]);
        CHECK(!strcmp(coils(m), SPEC[m].n == 4 ? "0000" : "00"));
    }
    EXPECT("M114", "POS swingA=0.00 rA=0.00 swingB=0.00 rB=0.00 cam=0 camZero=0 swingZero=0 homed=0 stopped=0\nok\n");

    // Before M702 the bed could be anywhere: only the cam may move
    #define UNKNOWN "error: bed position unknown, send M702 at its lowest point\n"
    #define BED_UP "error: bed is not down, send M710 P0\n"
    static const char *ARM_MOVES[] = {"J1 10", "J2 10", "J3 -10", "J4 -10", "G28"};
    for (int i = 0; i < 5; i++) { EXPECT(ARM_MOVES[i], UNKNOWN); CHECK(s_steps == 0); }
    EXPECT("M710 P1", UNKNOWN); EXPECT("M710 P0", UNKNOWN); EXPECT("M30", UNKNOWN);
    CHECK(s_steps == 0);
    s_cam = -32;                                               // the bed starts a little off
    EXPECT("J5 32", "ok\n");
    EXPECT("M702", "ok\n");

    // Every motor: right pins, right table, right speed, right direction, and back again
    for (int m = 0; m < 5; m++) {
        char fwd[24], back[24], at_start[5];
        snprintf(fwd, sizeof(fwd), "J%d 400", m + 1);
        snprintf(back, sizeof(back), "J%d -400", m + 1);
        strcpy(at_start, SPEC[m].n == 4 ? "1000" : "00");
        EXPECT(fwd, "ok\n");
        CHECK(s_steps == 400 && s_dir[m] == SPEC[m].dir && s_fastest_us == SPEC[m].us);
        CHECK(motor_position((motor_id_t)m) == 400);
        EXPECT(back, "ok\n");
        CHECK(s_steps == 400 && s_dir[m] == -SPEC[m].dir);
        CHECK(motor_position((motor_id_t)m) == 0 && !strcmp(coils(m), at_start));
    }
    EXPECT("J1 400", "ok\n"); EXPECT("J2 360", "ok\n"); EXPECT("J3 -400", "ok\n");
    EXPECT("J4 -360", "ok\n"); EXPECT("J5 1019", "ok\n");
    EXPECT("M114", "POS swingA=35.33 rA=9.99 swingB=-35.33 rB=-9.99 cam=1019 camZero=1 swingZero=0 homed=0 stopped=0\nok\n");
    for (int i = 0; i < 5; i++) { EXPECT(ARM_MOVES[i], BED_UP); CHECK(s_steps == 0); }
    CHECK(motor_move(MOTOR_RACK_A, 5) == MOVE_BLOCKED && s_rack[0] == 500 + 360); // blocked in the motor code too
    EXPECT("J5 -1019", "ok\n");
    EXPECT("J1 -400", "ok\n"); EXPECT("J3 400", "ok\n");

    // Release turns off both swings only, and the next move carries on from the same phase
    EXPECT("J1 3", "ok\n");
    char cam[5];
    strcpy(cam, coils(4));
    EXPECT("M18", "ok\n");
    CHECK(!strcmp(coils(0), "0000") && !strcmp(coils(2), "0000") && !strcmp(coils(4), cam));
    EXPECT("J1 -3", "ok\n");
    CHECK(!strcmp(coils(0), "1000"));

    // Stop in the middle of a move, with "!" and with M112, on every motor
    for (int m = 0; m < 5; m++) {
        char go[24];
        snprintf(go, sizeof(go), "J%d 2100", m + 1);
        int32_t start = motor_position((motor_id_t)m);
        s_inject[0].at_step = 100; s_inject[0].line = m % 2 ? "M112" : "!";
        EXPECT(go, STOPPED);
        CHECK(s_steps == 100 && motor_position((motor_id_t)m) == start + 100); // position is still known
        NEXT("!", "ok\n");
        EXPECT(go, STOPPED);                                    // refused until M999
        CHECK(s_steps == 0);
        EXPECT("M999", "ok\n");
        snprintf(go, sizeof(go), "J%d -100", m + 1);
        EXPECT(go, "ok\n");
        CHECK(s_steps == 100);
    }

    // An M999 typed before the stop must not cancel it
    s_inject[0].at_step = 50; s_inject[0].line = "M999";
    s_inject[1].at_step = 60; s_inject[1].line = "J1 500";
    s_inject[2].at_step = 100; s_inject[2].line = "!";
    EXPECT("J1 2100", STOPPED);
    CHECK(s_steps == 100);
    NEXT("M999", STOPPED);
    NEXT("J1 500", STOPPED);
    CHECK(s_steps == 0);
    NEXT("!", "ok\n");
    EXPECT("M999", "ok\n");

    // Stop while idle, twice, and the things that still work while stopped
    EXPECT("!", "ok\n"); EXPECT("M112", "ok\n");
    EXPECT("J1 0", STOPPED);
    EXPECT("M18", "ok\n");
    EXPECT("M114", "POS swingA=8.83 rA=9.99 swingB=0.00 rB=-9.99 cam=0 camZero=1 swingZero=0 homed=0 stopped=1\nok\n");
    EXPECT("M999", "ok\n"); EXPECT("M999", "ok\n");
    EXPECT("J1 -100", "ok\n");

    // Switch states
    s_rack[0] = 500; s_rack[1] = 700;
    EXPECT("M119", "SWITCH A=0 B=0\nok\n");
    s_stuck[0] = 1;
    EXPECT("M119", "SWITCH A=1 B=0\nok\n");
    s_stuck[1] = 1;
    EXPECT("M119", "SWITCH A=1 B=1 (both pressed: is VM, the 5 V motor supply, on?)\nok\n");
    s_stuck[0] = s_stuck[1] = -1;

    // Probe voltage: the middle of nine readings, so up to four wild ones don't matter
    set_mv((int[]){2700, 2701, 2699, 2702, 2698, 2703, 2697, 2704, 2696});
    EXPECT("M703", "ADC mv=2700\nok\n");
    CHECK(s_reads == 9 && s_steps == 0);
    set_mv((int[]){3100, 9, 3100, 8, 10, 3100, 7, 3100, 11});
    EXPECT("M703", "ADC mv=11\nok\n");
    set_mv((int[]){0, 0, 0, 0, 0, 0, 0, 0, 0});
    EXPECT("M703", "ADC mv=0\nok\n");
    set_mv(s_mv);
    s_fail_read = 4;
    EXPECT("M703", "error: ADC read failed\n");
    s_fail_read = -1;
    s_no_calibration = true;
    probe_init();
    EXPECT("M703", "error: ADC read failed\n");
    s_no_calibration = false;
    probe_init();

    // Homing is refused until the bed is known to be down
    EXPECT("M702", "ok\n"); EXPECT("M701", "ok\n");
    EXPECT("J5 10", "ok\n");
    EXPECT("G28", BED_UP); CHECK(s_steps == 0);
    EXPECT("J5 -10", "ok\n");

    // Bed up and down
    EXPECT("M710 P1", "ok\n"); CHECK(s_steps == 1019 && s_cam == 1019 && s_moved[4] == 1019);
    EXPECT("M710 P1", "ok\n"); CHECK(s_steps == 0);            // already there
    for (int i = 0; i < 5; i++) { EXPECT(ARM_MOVES[i], BED_UP); CHECK(s_steps == 0); }
    EXPECT("M710 P0", "ok\n"); CHECK(s_steps == 1019 && s_cam == 0);
    EXPECT("M710 P0", "ok\n"); CHECK(s_steps == 0);
    EXPECT("J5 20", "ok\n");
    EXPECT("M710 P1", "ok\n"); CHECK(s_steps == 999 && s_cam == 1019);
    EXPECT("M30", "ok\n"); CHECK(s_steps == 1019 && s_cam == 0);

    // Stop halfway up: arms stay blocked, even after M999, until the bed is lowered
    s_inject[0].at_step = 300; s_inject[0].line = "!";
    EXPECT("M710 P1", STOPPED); CHECK(s_steps == 300 && s_cam == 300);
    NEXT("!", "ok\n");
    EXPECT("M710 P0", STOPPED); CHECK(s_steps == 0);
    EXPECT("M999", "ok\n");
    for (int i = 0; i < 5; i++) { EXPECT(ARM_MOVES[i], BED_UP); CHECK(s_steps == 0); }
    EXPECT("M710 P0", "ok\n"); CHECK(s_steps == 300 && s_cam == 0);
    EXPECT("J1 10", "ok\n"); EXPECT("J1 -10", "ok\n");

    static const char *BAD_BED[] = {"M710", "M710 ", "M710 P", "M710 P2", "M710 P-1", "M710 P0.5", "M710 1",
                                    "M710 P1x", "M710 Pnan", "M710P1"};
    for (size_t i = 0; i < sizeof(BAD_BED) / sizeof(BAD_BED[0]); i++) {
        EXPECT(BAD_BED[i], "error: use M710 P1 or M710 P0\n");
        CHECK(s_steps == 0);
    }

    // Homing works from anywhere, including already on the switch, and always ends 4 mm (144 steps) out
    static const int FROM[][2] = {{500, 700}, {2300, 2300}, {-5, -5}, {10, 144}, {1, 0}};
    for (size_t i = 0; i < sizeof(FROM) / sizeof(FROM[0]); i++) {
        s_rack[0] = FROM[i][0]; s_rack[1] = FROM[i][1];
        s_held[0] = s_held[1] = false;
        EXPECT("G28", "ok\n");
        CHECK(s_rack[0] == 144 && s_rack[1] == 144);
        CHECK(!s_moved[0] && !s_moved[2] && !s_moved[4]);
        EXPECT("M114", "POS swingA=0.00 rA=54.00 swingB=0.00 rB=54.00 cam=0 camZero=1 swingZero=1 homed=1 stopped=0\nok\n");
    }
    // One false reading far from the switch must not count as the switch
    s_rack[0] = 2000;
    s_glitch_at = 50;
    EXPECT("G28", "ok\n");
    CHECK(s_glitch_at == -1 && s_rack[0] == 144 && s_rack[1] == 144);

    // VM off: both switches look pressed. Gives up after 6 mm and never touches rack B
    s_stuck[0] = s_stuck[1] = 1;
    EXPECT("G28", "error: rack A switch stays pressed, check VM (5 V motor supply) and wiring\n");
    CHECK(s_steps == 216 && s_moved[3] == 0 && !g_machine.homed);
    // Switch B unplugged: gives up after 65 mm
    s_stuck[0] = -1; s_stuck[1] = 0;
    EXPECT("G28", "error: rack B switch not found, check motor direction and switch wiring\n");
    CHECK(s_moved[3] == 2342 && !g_machine.homed);
    s_stuck[1] = -1;

    // Stop during homing: homing is lost and must be done again
    s_rack[0] = 500; s_rack[1] = 500;
    EXPECT("G28", "ok\n");
    s_rack[0] = 500;
    s_inject[0].at_step = 300; s_inject[0].line = "!";
    EXPECT("G28", STOPPED);
    CHECK(s_steps == 300 && s_moved[3] == 0 && !g_machine.homed);
    NEXT("!", "ok\n");
    EXPECT("G28", STOPPED); EXPECT("M701", STOPPED); EXPECT("M702", STOPPED);
    EXPECT("M119", "SWITCH A=0 B=0\nok\n");
    EXPECT("M999", "ok\n");
    EXPECT("G28", "ok\n");
    CHECK(g_machine.homed);

    // ---------- G0 ----------
    #define LIMIT_HIT "error: home switch pressed away from home, check VM (5 V motor supply), then send G28\n"
    s_swing[0] = s_swing[1] = 0;
    EXPECT("M701", "ok\n");
    static const float GOOD[][4] = {
        {-10, -10, 10, 10}, {-10, 10, 10, -10}, {-20, 0, 20, 0}, {-20, -10, 0, -10}, {0, 10, 20, 10},
        {4, 0, 20, 0}, {-20, 0, -4, 0}, {0, 20, 16, 16}, {-8, -18, 8, 18}, {-20, 15, 20, -15}, {-10, -10, 10, 10},
    };
    uint64_t slowest = 0;
    for (size_t i = 0; i < sizeof(GOOD) / sizeof(GOOD[0]); i++) {
        const float *g = GOOD[i];
        char cmd[64];
        snprintf(cmd, sizeof(cmd), "G0 X%.2f Y%.2f U%.2f V%.2f", g[0], g[1], g[2], g[3]);
        uint64_t t0 = s_now;
        EXPECT(cmd, "ok\n");
        if (s_now - t0 > slowest) slowest = s_now - t0;
        check_tips(g[0], g[1], g[2], g[3], __LINE__);
        CHECK(s_dir[MOTOR_RACK_A] * DIR_RACK_A == 1 && s_dir[MOTOR_RACK_B] * DIR_RACK_B == 1); // RULE 3: ends extending
        CHECK(s_moved[MOTOR_SWING_A] >= 45 && s_moved[MOTOR_SWING_B] >= 45);                     // and after an overshoot
        CHECK(!s_moved[MOTOR_CAM] && g_machine.tips_placed);
        EXPECT(cmd, "ok\n"); CHECK(s_steps == 0);               // already there
    }
    printf("Slowest G0 in these tests: %.1f s\n", slowest / 1e6);

    // Refused: nothing may move
    static const char *BAD_G0[][2] = {
        {"G0 X5 Y0 U20 V0", "error: tips too close\n"},         {"G0 X10 Y0 U-10 V0", "error: tips too close\n"},
        {"G0 X-21 Y0 U10 V0", "error: tip A out of reach\n"},   {"G0 X-10 Y0 U21 V0", "error: tip B out of reach\n"},
        {"G0 X-10 Y25 U10 V0", "error: tip A out of reach\n"},  {"G0 X-10 Y0 U10 V-25", "error: tip B out of reach\n"},
        {"G0 X-200 Y0 U10 V0", "error: tip A out of reach\n"},
        {"G0", "error: use G0 X-10 Y-10 U10 V10\n"},            {"G0 X-10 Y-10 U10", "error: use G0 X-10 Y-10 U10 V10\n"},
        {"G0 X-10 Y- U10 V10", "error: use G0 X-10 Y-10 U10 V10\n"}, {"G0 Xnan Y0 U10 V10", "error: use G0 X-10 Y-10 U10 V10\n"},
    };
    for (size_t i = 0; i < sizeof(BAD_G0) / sizeof(BAD_G0[0]); i++) { EXPECT(BAD_G0[i][0], BAD_G0[i][1]); CHECK(s_steps == 0); }

    // Bed up: refused
    EXPECT("M710 P1", "ok\n");
    EXPECT("G0 X-10 Y0 U10 V0", BED_UP); CHECK(s_steps == 0);
    EXPECT("M710 P0", "ok\n");

    // Each zero is needed
    for (int i = 0; i < 3; i++) {
        bool *flag = i == 0 ? &g_machine.cam_zero : i == 1 ? &g_machine.swing_zero : &g_machine.homed;
        *flag = false;
        EXPECT("G0 X-10 Y0 U10 V0", "error: not ready, need M702, M701 and G28\n"); CHECK(s_steps == 0);
        *flag = true;
    }

    // Stop at many points, then carry on. Both motors stop and the position is still right
    EXPECT("G0 X0 Y-10 U20 V10", "ok\n");
    EXPECT("G0 X-20 Y14 U20 V-14", "ok\n");
    int total = s_steps;
    CHECK(total > 1000);
    EXPECT("G0 X0 Y-10 U20 V10", "ok\n");
    for (int at = 0; at < total; at += 100) {
        s_inject[0].at_step = at; s_inject[0].line = "!";
        EXPECT("G0 X-20 Y14 U20 V-14", STOPPED); CHECK(s_steps == at && !g_machine.tips_placed);
        NEXT("!", "ok\n");
        EXPECT("M999", "ok\n");
        EXPECT("G0 X0 Y-10 U20 V10", "ok\n");
        check_tips(0, -10, 20, 10, __LINE__);
    }

    // A home switch closing during a move, or the motor supply failing, stops everything and needs homing
    for (int sw = 0; sw < 2; sw++) {
        EXPECT("G0 X0 Y-10 U20 V10", "ok\n");
        s_inject[0].at_step = 500; s_inject[0].stick = sw; s_inject[0].line = "#";
        EXPECT("G0 X-10 Y-10 U10 V10", LIMIT_HIT);
        CHECK(s_steps <= 503 && !g_machine.homed && !g_machine.tips_placed);
        EXPECT("G0 X-10 Y-10 U10 V10", "error: not ready, need M702, M701 and G28\n");
        s_stuck[sw] = -1;
        EXPECT("G28", "ok\n");
        EXPECT("G0 X-10 Y-10 U10 V10", "ok\n");
        check_tips(-10, -10, 10, 10, __LINE__);
    }
    s_stuck[0] = s_stuck[1] = 1;                               // same while raising the bed
    EXPECT("M710 P1", LIMIT_HIT); CHECK(s_steps <= 3);
    s_stuck[0] = s_stuck[1] = -1;
    EXPECT("M710 P0", "ok\n"); EXPECT("G28", "ok\n");
    s_glitch_at = 300;                                         // one false reading is ignored
    EXPECT("G0 X0 Y-10 U20 V10", "ok\n"); CHECK(s_glitch_at == -1);

    // Anything that moves an arm means G0 is needed again
    EXPECT("J1 8", "ok\n"); CHECK(!g_machine.tips_placed);
    EXPECT("G0 X0 Y-10 U20 V10", "ok\n"); check_tips(0, -10, 20, 10, __LINE__);
    EXPECT("M18", "ok\n"); CHECK(!g_machine.tips_placed);

    // ---------- M700 ----------
    #define POS_TEXT "x=-10.00 y=-10.00 u=10.00 v=10.00"
    EXPECT("M700 P1 I1", "error: send G0 first\n"); CHECK(s_steps == 0);
    EXPECT("G0 X-10 Y-10 U10 V10", "ok\n");
    s_board = true;
    static const struct { int up[2][2], after; const char *cmd, *reply; int raises; const char *lights; } M700[] = {
        {{{9, 9}}, 2700, "M700 P1 I12", "RESULT id=12 " POS_TEXT " expect=LINK mv=9 verdict=PASS tries=1 bed=DOWN\nok\n", 1, "green 1x500"},
        {{{9, 9}}, 2700, "M700 P0 I13", "RESULT id=13 " POS_TEXT " expect=ISO mv=9 verdict=SHORT tries=1 bed=DOWN\nok\n", 1, "red 8x80"},
        {{{2700, 2700}}, 2700, "M700 P0 I14", "RESULT id=14 " POS_TEXT " expect=ISO mv=2700 verdict=PASS tries=1 bed=DOWN\nok\n", 1, ""},
        {{{2700, 2700}, {2690, 2690}}, 2700, "M700 P1 I15", "RESULT id=15 " POS_TEXT " expect=LINK mv=2690 verdict=OPEN tries=2 bed=DOWN\nok\n", 2, "red 3x500"},
        {{{2700, 2700}, {5, 5}}, 2700, "M700 P1 I16", "RESULT id=16 " POS_TEXT " expect=LINK mv=5 verdict=PASS tries=2 bed=DOWN\nok\n", 2, "green 1x500"},
        {{{1000, 1000}, {1200, 1200}}, 2700, "M700 P0", "RESULT id=0 " POS_TEXT " expect=ISO mv=1200 verdict=UNCERTAIN tries=2 bed=DOWN\nok\n", 2, "red 1x1000"},
        // the exact limits from the table
        {{{299, 299}}, 2700, "M700 P1", "RESULT id=0 " POS_TEXT " expect=LINK mv=299 verdict=PASS tries=1 bed=DOWN\nok\n", 1, "green 1x500"},
        {{{300, 300}, {300, 300}}, 2700, "M700 P1", "RESULT id=0 " POS_TEXT " expect=LINK mv=300 verdict=UNCERTAIN tries=2 bed=DOWN\nok\n", 2, "red 1x1000"},
        {{{2000, 2000}, {2000, 2000}}, 2700, "M700 P0", "RESULT id=0 " POS_TEXT " expect=ISO mv=2000 verdict=UNCERTAIN tries=2 bed=DOWN\nok\n", 2, "red 1x1000"},
        {{{2001, 2001}}, 2700, "M700 P0", "RESULT id=0 " POS_TEXT " expect=ISO mv=2001 verdict=PASS tries=1 bed=DOWN\nok\n", 1, ""},
        // a flickering contact, and tips still connected after the bed went down
        {{{10, 2700}, {10, 2700}}, 2700, "M700 P0", "RESULT id=0 " POS_TEXT " expect=ISO mv=1355 verdict=UNCERTAIN tries=2 bed=DOWN\nok\n", 2, "red 1x1000"},
        {{{10, 10}, {10, 10}}, 10, "M700 P1", "RESULT id=0 " POS_TEXT " expect=LINK mv=10 verdict=UNCERTAIN tries=2 bed=DOWN\nok\n", 2, "red 1x1000"},
    };
    for (size_t i = 0; i < sizeof(M700) / sizeof(M700[0]); i++) {
        memcpy(s_up_mv, M700[i].up, sizeof(s_up_mv));
        s_after_mv = M700[i].after;
        s_raises = 0;
        uint64_t t0 = s_now;
        EXPECT(M700[i].cmd, M700[i].reply);
        if (i == 0) printf("M700 bed movement takes %.1f s per try\n", (s_now - t0) / 1e6);
        CHECK(s_raises == M700[i].raises && s_cam == 0);
        CHECK(s_steps == 2 * 1019 * M700[i].raises && s_moved[MOTOR_CAM] == s_steps);
        const char *seen = lights();
        s_checks++;
        if (strcmp(seen, M700[i].lights)) { s_failures++; printf("FAIL %s: lights were '%s'\n", M700[i].cmd, seen); }
    }
    s_after_mv = 2700;
    s_up_mv[0][0] = s_up_mv[0][1] = 9;

    // Probe already connected with the bed down: refuse, don't lift
    s_raises = 0; s_down_mv = 10;
    EXPECT("M700 P1 I1", "error: probe doesn't read open with the bed down, check the tips and wiring\n"); CHECK(s_steps == 0);
    s_down_mv = 2700;
    // ADC fails while the bed is up: the bed still comes down
    s_fail_up = true;
    EXPECT("M700 P1 I1", "error: ADC read failed\n"); CHECK(s_cam == 0 && s_raises == 1);
    s_fail_up = false;
    // Stop on the way up: no result, and it can carry on after the bed is lowered
    s_raises = 0;
    s_inject[0].at_step = 400; s_inject[0].line = "!";
    EXPECT("M700 P1 I1", STOPPED); CHECK(s_steps == 400 && s_cam == 400);
    NEXT("!", "ok\n"); EXPECT("M999", "ok\n");
    EXPECT("M700 P1 I1", BED_UP); CHECK(s_steps == 0);
    EXPECT("M710 P0", "ok\n");
    // Stop on the way down
    s_raises = 0;
    s_inject[0].at_step = 1500; s_inject[0].line = "M112";
    EXPECT("M700 P1 I1", STOPPED); CHECK(s_steps == 1500);
    NEXT("M112", "ok\n"); EXPECT("M999", "ok\n"); EXPECT("M30", "ok\n");
    s_raises = 0;
    EXPECT("M700 P1 I7", "RESULT id=7 " POS_TEXT " expect=LINK mv=9 verdict=PASS tries=1 bed=DOWN\nok\n");
    // Motor supply fails while lifting: no result, homing and G0 are needed again
    s_raises = 0;
    s_inject[0].at_step = 200; s_inject[0].stick = 0; s_inject[0].line = "#";
    EXPECT("M700 P1 I1", LIMIT_HIT); CHECK(!g_machine.homed && !g_machine.tips_placed);
    s_stuck[0] = -1;
    EXPECT("M710 P0", "ok\n"); EXPECT("G28", "ok\n");
    EXPECT("M700 P1 I1", "error: send G0 first\n");
    EXPECT("G0 X-10 Y-10 U10 V10", "ok\n");

    static const char *BAD_700[] = {"M700", "M700 P2", "M700 I3", "M700 P1 I", "M700 P1 I-1", "M700 P1 I1.5", "M700 P1 Ix"};
    for (size_t i = 0; i < sizeof(BAD_700) / sizeof(BAD_700[0]); i++) {
        EXPECT(BAD_700[i], "error: use M700 P1 I12 or M700 P0 I12\n"); CHECK(s_steps == 0);
    }
    s_raises = 0;
    EXPECT("G0 X-20 Y-0 U20 V-0", "ok\n");
    EXPECT("M700 P1", "RESULT id=0 x=-20.00 y=0.00 u=20.00 v=0.00 expect=LINK mv=9 verdict=PASS tries=1 bed=DOWN\nok\n");
    s_board = false;

    // Too many waiting commands: refused, but a stop still gets in
    s_out[0] = '\0';
    for (int i = 0; i < COMMAND_QUEUE_LENGTH - 1; i++) commands_receive("J1 10");
    CHECK(!strcmp(s_out, ""));
    commands_receive("J1 10");
    CHECK(!strcmp(s_out, "error: busy\n"));
    commands_receive("!");
    commands_receive("!");
    CHECK(stop_active());
    for (int i = 0; i < COMMAND_QUEUE_LENGTH - 1; i++) { NEXT("J1 10", STOPPED); CHECK(s_steps == 0); }
    NEXT("!", "ok\n");
    EXPECT("M999", "ok\n");

    // Refused commands must not move anything
    static const char *BAD[][2] = {
        {"J1 2101", "error: jog too long\n"},   {"J5 -2101", "error: jog too long\n"},
        {"J1 99999999999", "error: jog too long\n"},
        {"J1", "error: use J1 100\n"},          {"J1 ", "error: use J1 100\n"},
        {"J1 abc", "error: use J1 100\n"},      {"J1 10x", "error: use J1 100\n"},
        {"J0 10", "error: use J1 100\n"},       {"J6 10", "error: use J1 100\n"},
        {"hello", "error: unknown command\n"},  {"M1145", "error: unknown command\n"},
        {"M11", "error: unknown command\n"},    {"M1120", "error: unknown command\n"},
    };
    for (size_t i = 0; i < sizeof(BAD) / sizeof(BAD[0]); i++) {
        EXPECT(BAD[i][0], BAD[i][1]);
        CHECK(s_steps == 0);
    }
    commands_receive(NULL);
    NEXT("(long line)", "error: line too long\n");
    CHECK(!stop_active());

    // Line reader: any line ending, blank lines, a line that is too long, and "!" without Enter
    char line[LINE_MAX_CHARS];
    s_input = "M114\r\n\n\nJ1 5\rM18\n"
              "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx\nJ1 2!\nM114\n";
    CHECK(console_read_line(line, sizeof(line)) == 4 && !strcmp(line, "M114"));
    CHECK(console_read_line(line, sizeof(line)) == 4 && !strcmp(line, "J1 5"));
    CHECK(console_read_line(line, sizeof(line)) == 3 && !strcmp(line, "M18"));
    CHECK(console_read_line(line, sizeof(line)) == -1);
    CHECK(console_read_line(line, sizeof(line)) == 1 && !strcmp(line, "!"));
    CHECK(*s_input == '\n');                                   // returned before the end of the line
    CHECK(console_read_line(line, sizeof(line)) == 4 && !strcmp(line, "M114"));

    printf("%s: %d checks, %d failed\n", s_failures ? "FAILED" : "PASSED", s_checks, s_failures);
    return s_failures != 0;
}
