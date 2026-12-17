// The real firmware running on a pretend machine, for trying the laptop program without hardware.
//   twintap_sim.exe pads.txt      pads.txt has one "x y group" per line. Same group = really connected
// Commands come in on stdin and replies go out on stdout, like the USB port.
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "commands.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "indicator.h"
#include "motor.h"
#include "probe.h"
#include "switches.h"

#define CONTACT_RADIUS_MM 0.75     // how far a tip may be from the pad centre and still touch it
#define SWITCH_CLICK_MM 50.0       // must match HOME_R_A_MM and HOME_R_B_MM for the pretend racks

static struct { double x, y; int group; } s_pads[1000];
static int s_pad_count;

static void crash(const char *why) { printf("error: PRETEND MACHINE BROKE: %s\n", why); fflush(stdout); exit(2); }

// ---------- motors: follow the coil pins like a real stepper ----------
static int s_level[49];
static const struct { int n, pins[4]; } PINS[5] = {{4, {2, 4, 5, 6}}, {2, {7, 8}}, {4, {9, 10, 13, 14}}, {2, {15, 16}}, {2, {17, 18}}};
static const int DIR[5] = {DIR_SWING_A, DIR_RACK_A, DIR_SWING_B, DIR_RACK_B, DIR_CAM};
static int s_last[5] = {0, 2, 0, 2, 2};        // electrical phase the rotor is sitting at
static double s_at[5];                         // real position in steps

static int phase(int m)
{
    static const char *SWING[] = {"1000", "1100", "0100", "0110", "0010", "0011", "0001", "1001"}, *RACK[] = {"11", "01", "00", "10"};
    char c[5] = "";
    for (int i = 0; i < PINS[m].n; i++) c[i] = s_level[PINS[m].pins[i]] ? '1' : '0';
    for (int i = 0; i < (PINS[m].n == 4 ? 8 : 4); i++) if (!strcmp(c, (PINS[m].n == 4 ? SWING : RACK)[i])) return i;
    return -1;                                 // released
}
static void follow_coils(void)
{
    for (int m = 0; m < 5; m++) {
        int p = phase(m), n = PINS[m].n == 4 ? 8 : 4, d = (p - s_last[m] + n) % n;
        if (p < 0 || d == 0) continue;
        if (d != 1 && d != n - 1) crash("a motor skipped a step");
        if (m != 4 && s_at[4] > 0.5) crash("an arm moved with the bed up");
        s_at[m] += (d == 1 ? 1 : -1) * DIR[m];
        s_last[m] = p;
    }
}
static double radius(int rack) { return s_at[rack] / RACK_STEPS_PER_MM; }

esp_err_t gpio_set_level(int pin, uint32_t level) { s_level[pin] = (int)level; return ESP_OK; }
esp_err_t gpio_config(const gpio_config_t *c) { (void)c; return ESP_OK; }
int gpio_get_level(int pin)
{
    static bool held[2];
    int i = pin == PIN_HOME_B;
    double r = radius(i ? MOTOR_RACK_B : MOTOR_RACK_A);
    if (r <= SWITCH_CLICK_MM) held[i] = true;
    else if (r > SWITCH_CLICK_MM + 0.5) held[i] = false;
    return held[i];
}

// ---------- probe ----------
static int group_at(double x, double y)
{
    for (int i = 0; i < s_pad_count; i++) if (hypot(s_pads[i].x - x, s_pads[i].y - y) <= CONTACT_RADIUS_MM) return s_pads[i].group;
    return -1;
}
static bool tips_connected(void)
{
    if (s_at[4] < CAM_STEPS_UP) return false;
    double a = s_at[0] / SWING_STEPS_PER_DEG * 3.14159265 / 180, b = s_at[2] / SWING_STEPS_PER_DEG * 3.14159265 / 180;
    double ra = radius(MOTOR_RACK_A), rb = radius(MOTOR_RACK_B);
    int ga = group_at(-PIVOT_X_MM + ra * cos(a), ra * sin(a)), gb = group_at(PIVOT_X_MM - rb * cos(b), -rb * sin(b));
    return ga >= 0 && ga == gb;
}
esp_err_t adc_oneshot_io_to_channel(int io, adc_unit_t *u, adc_channel_t *c) { *u = ADC_UNIT_1; *c = io - 1; return ESP_OK; }
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *c, adc_oneshot_unit_handle_t *o) { static int h; (void)c; *o = &h; return ESP_OK; }
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t h, adc_channel_t c, const adc_oneshot_chan_cfg_t *f) { (void)h; (void)c; (void)f; return ESP_OK; }
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *c, adc_cali_handle_t *o) { static int h; (void)c; *o = &h; return ESP_OK; }
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t h, int raw, int *mv) { (void)h; *mv = raw; return ESP_OK; }
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t h, adc_channel_t c, int *raw)
{
    (void)h; (void)c;
    *raw = (tips_connected() ? 8 : 2700) + rand() % 5;
    return ESP_OK;
}

// ---------- time, queue ----------
static struct { void (*cb)(void *); void *arg; bool pending; uint64_t due; } s_timer[8];
static int s_timers;
static uint64_t s_now;
static bool s_given;
esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *o) { s_timer[s_timers].cb = a->callback; s_timer[s_timers].arg = a->arg; *o = s_timers++; return ESP_OK; }
esp_err_t esp_timer_start_once(esp_timer_handle_t t, uint64_t us) { s_timer[t].pending = true; s_timer[t].due = s_now + us; return ESP_OK; }
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t us) { (void)t; (void)us; return ESP_OK; }
SemaphoreHandle_t xSemaphoreCreateBinary(void) { static int s; return &s; }
int xSemaphoreGive(SemaphoreHandle_t s) { (void)s; s_given = true; return 1; }
int xSemaphoreTake(SemaphoreHandle_t s, uint32_t ticks)
{
    (void)s; (void)ticks;
    follow_coils();
    while (!s_given) {
        int t = -1;
        for (int i = 0; i < s_timers; i++) if (s_timer[i].pending && (t < 0 || s_timer[i].due < s_timer[t].due)) t = i;
        if (t < 0) crash("a move never finished");
        s_timer[t].pending = false;
        s_now = s_timer[t].due;
        s_timer[t].cb(s_timer[t].arg);
        follow_coils();
    }
    s_given = false;
    return 1;
}
void vTaskDelay(uint32_t ms) { s_now += ms * 1000ULL; }

struct fake_queue { unsigned size, count; char data[8][128]; };
QueueHandle_t xQueueCreate(unsigned length, unsigned size) { static struct fake_queue q; (void)length; q.size = size; return &q; }
int xQueueSend(QueueHandle_t q, const void *item, uint32_t t) { (void)t; memcpy(q->data[q->count++], item, q->size); return 1; }
int xQueueReceive(QueueHandle_t q, void *item, uint32_t t) { (void)t; memcpy(item, q->data[0], q->size); q->count = 0; return 1; }
unsigned uxQueueSpacesAvailable(QueueHandle_t q) { return 8 - q->count; }

int main(int argc, char **argv)
{
    FILE *f = argc == 2 ? fopen(argv[1], "r") : NULL;
    if (!f) { fprintf(stderr, "usage: twintap_sim pads.txt\n"); return 1; }
    while (s_pad_count < 1000 && fscanf(f, "%lf %lf %d", &s_pads[s_pad_count].x, &s_pads[s_pad_count].y, &s_pads[s_pad_count].group) == 3) s_pad_count++;
    fclose(f);
    s_at[MOTOR_RACK_A] = lround(60 * RACK_STEPS_PER_MM);   // racks start somewhere in the middle
    s_at[MOTOR_RACK_B] = lround(63 * RACK_STEPS_PER_MM);

    motor_init();
    indicator_init();
    switches_init();
    probe_init();
    commands_init();
    char line[256];
    while (fgets(line, sizeof(line), stdin)) {
        line[strcspn(line, "\r\n")] = '\0';
        if (!line[0]) continue;
        commands_receive(strlen(line) < LINE_MAX_CHARS ? line : NULL);
        commands_run_next();
    }
    fprintf(stderr, "machine time %.0f s\n", s_now / 1e6);
    return 0;
}
