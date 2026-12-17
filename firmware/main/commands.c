#include "commands.h"
#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "homing.h"
#include "machine.h"
#include "motor.h"
#include "pair_test.h"
#include "probe.h"
#include "stop.h"
#include "switches.h"
#include "tips.h"

typedef struct {
    char text[LINE_MAX_CHARS];  // empty if the line was too long
    uint32_t stop_count;        // how many stops had happened when it arrived
} command_t;

static QueueHandle_t s_queue;

// True if the line starts with cmd and the number ends there, so "M11" doesn't match "M114".
static bool is_cmd(const char *line, const char *cmd)
{
    size_t n = strlen(cmd);
    return strncmp(line, cmd, n) == 0 && !isdigit((unsigned char)line[n]);
}

static bool is_stop(const char *line) { return line[0] == '!' || is_cmd(line, "M112"); }

void commands_init(void)
{
    s_queue = xQueueCreate(COMMAND_QUEUE_LENGTH, sizeof(command_t));
    configASSERT(s_queue);
}

void commands_receive(const char *line)
{
    bool stop = line && is_stop(line);
    if (stop) {
        stop_request();         // takes effect now. Its "ok" is printed later, in order
    }
    command_t c = {.stop_count = stop_count()};
    if (line) {
        snprintf(c.text, sizeof(c.text), "%s", line);
    }
    // The last place in the queue is kept for a stop. Never wait here: the reader must keep reading.
    if (!stop && uxQueueSpacesAvailable(s_queue) <= 1) {
        printf("error: busy\n");
        fflush(stdout);
        return;
    }
    xQueueSend(s_queue, &c, 0);
}

// Finds a value such as P1 or X-10.5 after the command word. False if missing or malformed.
static bool arg(const char *line, char letter, float *value)
{
    const char *p = strchr(line, ' ');
    while (p) {
        p += strspn(p, " ");
        if (*p == letter) {
            char *end;
            float v = strtof(p + 1, &end);
            if (end == p + 1 || (*end != ' ' && *end != '\0') || !isfinite(v)) {
                return false;
            }
            *value = v + 0.0f;   // turns -0 into 0, so it never prints as -0.00
            return true;
        }
        p = strchr(p, ' ');
    }
    return false;
}

static void print_position(void)
{
    const machine_t *m = &g_machine;
    printf("POS swingA=%.2f rA=%.2f swingB=%.2f rB=%.2f cam=%" PRId32
           " camZero=%d swingZero=%d homed=%d stopped=%d\n",
           motor_position(MOTOR_SWING_A) / SWING_STEPS_PER_DEG,
           motor_position(MOTOR_RACK_A) / RACK_STEPS_PER_MM,
           motor_position(MOTOR_SWING_B) / SWING_STEPS_PER_DEG,
           motor_position(MOTOR_RACK_B) / RACK_STEPS_PER_MM,
           motor_position(MOTOR_CAM),
           m->cam_zero, m->swing_zero, m->homed, stop_active());
}

static void print_switches(void)
{
    bool a = switch_pressed(HOME_SWITCH_A), b = switch_pressed(HOME_SWITCH_B);
    printf("SWITCH A=%d B=%d%s\n", a, b, a && b ? " (both pressed: is VM, the 5 V motor supply, on?)" : "");
}

// J<1-5> <steps>. Returns NULL if it worked, otherwise the reason it didn't.
static const char *jog(const char *line)
{
    if (line[1] < '1' || line[1] > '5' || line[2] != ' ') {
        return "use J1 100";
    }
    char *end;
    long steps = strtol(line + 3, &end, 10);
    if (end == line + 3 || *end != '\0') {
        return "use J1 100";
    }
    if (steps > JOG_MAX_STEPS || steps < -JOG_MAX_STEPS) {
        return "jog too long";
    }
    motor_id_t id = (motor_id_t)(line[1] - '1');
    if (id != MOTOR_CAM && machine_bed_error()) {
        return machine_bed_error();
    }
    if (id != MOTOR_CAM) {
        g_machine.tips_placed = false;
    }
    return machine_move_error(motor_move(id, (int32_t)steps));
}

// Returns NULL for "ok", otherwise the error.
static const char *run(const command_t *c)
{
    const char *line = c->text;
    if (line[0] == '\0') {
        return "line too long";
    }
    if (is_stop(line)) {
        return NULL;            // already handled in commands_receive
    }
    if (is_cmd(line, "M999")) {
        stop_clear(c->stop_count);
        return stop_active() ? ERR_STOPPED : NULL;  // still active if a newer stop arrived
    }
    if (is_cmd(line, "M114")) {
        print_position();
        return NULL;
    }
    if (is_cmd(line, "M18")) {
        motor_release_swings(); // allowed while stopped, so the motors can cool
        g_machine.tips_placed = false;   // a released arm can drift
        return NULL;
    }
    if (is_cmd(line, "M119")) {
        print_switches();
        return NULL;
    }
    if (is_cmd(line, "M703")) {
        int mv = probe_read_mv();
        if (mv < 0) {
            return "ADC read failed";
        }
        printf("ADC mv=%d\n", mv);
        return NULL;
    }

    // Everything below moves something or changes a zero point
    if (stop_active()) {
        return ERR_STOPPED;
    }
    if (line[0] == 'J') {
        return jog(line);
    }
    if (is_cmd(line, "M702")) {          // the bed is at its lowest point now
        motor_set_position(MOTOR_CAM, 0);
        g_machine.cam_zero = true;
        return NULL;
    }
    if (is_cmd(line, "M701")) {          // both swing marks are aligned now
        motor_set_position(MOTOR_SWING_A, 0);
        motor_set_position(MOTOR_SWING_B, 0);
        g_machine.swing_zero = true;
        g_machine.tips_placed = false;
        return NULL;
    }
    if (is_cmd(line, "M700")) {
        float p, id = 0;
        bool bad_id = strchr(line, 'I') && (!arg(line, 'I', &id) || id < 0 || id > 999999 || id != floorf(id));
        if (!arg(line, 'P', &p) || (p != 0 && p != 1) || bad_id) {
            return "use M700 P1 I12 or M700 P0 I12";
        }
        return pair_test(p == 1, (int32_t)id);
    }
    if (is_cmd(line, "M710")) {
        float p;
        if (!arg(line, 'P', &p) || (p != 0 && p != 1)) {
            return "use M710 P1 or M710 P0";
        }
        return machine_bed_to(p == 1);
    }
    if (is_cmd(line, "M30")) {           // end of job
        return machine_bed_to(false);
    }
    if (is_cmd(line, "G0")) {
        float x, y, u, v;
        if (!arg(line, 'X', &x) || !arg(line, 'Y', &y) || !arg(line, 'U', &u) || !arg(line, 'V', &v)) {
            return "use G0 X-10 Y-10 U10 V10";
        }
        return tips_move(x, y, u, v);
    }
    if (is_cmd(line, "G28")) {
        return homing_run();
    }
    return "unknown command";
}

void commands_run_next(void)
{
    command_t c;
    xQueueReceive(s_queue, &c, portMAX_DELAY);
    const char *error = run(&c);
    if (error) {
        printf("error: %s\n", error);
    } else {
        printf("ok\n");
    }
    fflush(stdout);
}
