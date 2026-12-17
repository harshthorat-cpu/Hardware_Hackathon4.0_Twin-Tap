#include "motor.h"
#include "config.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "machine.h"
#include "stop.h"

// A coil table lists the pin levels for each phase. Bit 0 is the first pin.
typedef struct {
    int pins;
    int phases;
    uint8_t levels[8];
} coil_table_t;

// Swings. IN1 IN2 IN3 IN4: 1000, 1100, 0100, 0110, 0010, 0011, 0001, 1001
static const coil_table_t HALF_STEP = {4, 8, {0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9}};
// Racks and cam. A B: 11, 01, 00, 10. The PCB makes NOT A and NOT B
static const coil_table_t FULL_STEP = {2, 4, {0x3, 0x2, 0x0, 0x1}};
#define FULL_STEP_BOOT_PHASE 2   // AB = 00, which is what the pull-downs hold during boot

typedef struct {
    const coil_table_t *table;
    int pins[4];
    int dir;               // +1 or -1, from config.h
    uint32_t full_speed_us;
    int phase;             // place in the coil table. Separate from position on purpose
    volatile int32_t position;

    // The move in progress. Only the timer callback touches it while the timer runs.
    esp_timer_handle_t timer;
    int32_t remaining;
    int step;              // +1 or -1
    uint32_t interval_us;
    uint32_t min_us;
    bool seeking;          // watch a switch during this move
    home_switch_t sw;
    bool want_pressed;
    int agreed;            // readings in a row that were as wanted
    move_result_t result;
} motor_t;

static motor_t s_motors[MOTOR_COUNT] = {
    [MOTOR_SWING_A] = {&HALF_STEP, {PIN_SWING_A_IN1, PIN_SWING_A_IN2, PIN_SWING_A_IN3, PIN_SWING_A_IN4},
                       DIR_SWING_A, SWING_US},
    [MOTOR_RACK_A]  = {&FULL_STEP, {PIN_RACK_A_A, PIN_RACK_A_B}, DIR_RACK_A, RACK_US, FULL_STEP_BOOT_PHASE},
    [MOTOR_SWING_B] = {&HALF_STEP, {PIN_SWING_B_IN1, PIN_SWING_B_IN2, PIN_SWING_B_IN3, PIN_SWING_B_IN4},
                       DIR_SWING_B, SWING_US},
    [MOTOR_RACK_B]  = {&FULL_STEP, {PIN_RACK_B_A, PIN_RACK_B_B}, DIR_RACK_B, RACK_US, FULL_STEP_BOOT_PHASE},
    [MOTOR_CAM]     = {&FULL_STEP, {PIN_CAM_A, PIN_CAM_B}, DIR_CAM, CAM_US, FULL_STEP_BOOT_PHASE},
};

static SemaphoreHandle_t s_done;
static int s_active;       // motors still moving
static bool s_guarded;     // racks are homed, so neither home switch should be pressed
static int s_guard_hits;

static void write_pins(const motor_t *m, uint8_t levels)
{
    for (int i = 0; i < m->table->pins; i++) {
        gpio_set_level(m->pins[i], (levels >> i) & 1);
    }
}

static void write_phase(const motor_t *m) { write_pins(m, m->table->levels[m->phase]); }

static void next_in(motor_t *m, uint32_t us) { ESP_ERROR_CHECK(esp_timer_start_once(m->timer, us)); }

static void finish(motor_t *m, move_result_t result)
{
    m->result = result;
    if (--s_active == 0) {
        xSemaphoreGive(s_done);
    }
}

// True once a home switch has read pressed several times in a row. Then every motor stops.
static bool limit_hit(void)
{
    if (s_guard_hits < SWITCH_CONFIRM_COUNT) {
        bool pressed = switch_pressed(HOME_SWITCH_A) || switch_pressed(HOME_SWITCH_B);
        s_guard_hits = pressed ? s_guard_hits + 1 : 0;
    }
    return s_guard_hits >= SWITCH_CONFIRM_COUNT;
}

// Runs once per step of each motor. All of them run in the one high-priority esp_timer task,
// so two callbacks never run at the same time.
static void on_step(void *arg)
{
    motor_t *m = arg;
    if (stop_active()) {                 // checked before every step, so a stop takes effect at once
        finish(m, MOVE_STOPPED);
        return;
    }
    if (s_guarded && limit_hit()) {
        finish(m, MOVE_LIMIT);
        return;
    }
    if (m->seeking) {
        if (switch_pressed(m->sw) == m->want_pressed) {
            if (++m->agreed == SWITCH_CONFIRM_COUNT) {
                finish(m, MOVE_FOUND);
            } else {
                next_in(m, SWITCH_CONFIRM_US); // stand still and look again, in case it was noise
            }
            return;
        }
        m->agreed = 0;
        if (m->remaining == 0) {
            finish(m, MOVE_DONE);
            return;
        }
    }

    int phases = m->table->phases;
    m->phase = (m->phase + m->step * m->dir + phases) % phases;
    write_phase(m);
    m->position += m->step;

    if (--m->remaining == 0 && !m->seeking) { // a seek looks at the switch once more
        finish(m, MOVE_DONE);
        return;
    }
    if (m->interval_us > m->min_us + RAMP_US) {
        m->interval_us -= RAMP_US;       // speed up a little each step
    } else {
        m->interval_us = m->min_us;
    }
    next_in(m, m->interval_us);
}

void motor_init(void)
{
    for (int id = 0; id < MOTOR_COUNT; id++) {
        motor_t *m = &s_motors[id];
        gpio_config_t io = {
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        for (int i = 0; i < m->table->pins; i++) {
            io.pin_bit_mask |= 1ULL << m->pins[i];
        }
        write_pins(m, 0);                // set low first, then turn the outputs on
        ESP_ERROR_CHECK(gpio_config(&io));

        const esp_timer_create_args_t args = {.callback = on_step, .arg = m, .name = "step"};
        ESP_ERROR_CHECK(esp_timer_create(&args, &m->timer));
    }

    s_done = xSemaphoreCreateBinary();
    configASSERT(s_done);
}

int32_t motor_position(motor_id_t id) { return s_motors[id].position; }

void motor_set_position(motor_id_t id, int32_t steps) { s_motors[id].position = steps; }

// Checks the rules that apply to every move.
static move_result_t allowed(motor_id_t id)
{
    if (stop_active()) {
        return MOVE_STOPPED;
    }
    return id != MOTOR_CAM && machine_bed_error() ? MOVE_BLOCKED : MOVE_DONE;
}

static void prepare(motor_t *m, int32_t steps, uint32_t min_us, bool seeking)
{
    m->remaining = steps > 0 ? steps : -steps;
    m->step = steps > 0 ? 1 : -1;
    m->min_us = min_us;
    m->interval_us = min_us > START_US ? min_us : START_US;
    m->seeking = seeking;
    m->agreed = 0;
    m->result = MOVE_DONE;
}

// Starts up to two prepared motors together and waits for both to end.
static void run(motor_t *first, motor_t *second)
{
    motor_t *const motors[] = {first, second};
    s_guarded = g_machine.homed;
    s_guard_hits = 0;
    s_active = (first != NULL) + (second != NULL);
    if (s_active == 0) {
        return;
    }
    for (int i = 0; i < 2; i++) {
        if (motors[i]) {
            write_phase(motors[i]);      // hold the current phase for one interval before stepping
        }
    }
    for (int i = 0; i < 2; i++) {
        if (motors[i]) {
            next_in(motors[i], motors[i]->interval_us);
        }
    }
    xSemaphoreTake(s_done, portMAX_DELAY);
}

// Moves one or two motors at full speed.
static move_result_t move(motor_id_t id1, int32_t steps1, const motor_id_t *id2, int32_t steps2)
{
    motor_t *m1 = &s_motors[id1], *m2 = id2 ? &s_motors[*id2] : NULL;
    move_result_t result = allowed(id1);
    if (result == MOVE_DONE && m2) {
        result = allowed(*id2);
    }
    if (result != MOVE_DONE) {
        return result;
    }
    prepare(m1, steps1, m1->full_speed_us, false);
    if (m2) {
        prepare(m2, steps2, m2->full_speed_us, false);
    }
    run(steps1 ? m1 : NULL, steps2 ? m2 : NULL);

    result = m1->result == MOVE_DONE && m2 ? m2->result : m1->result;
    if (result == MOVE_LIMIT) {
        g_machine.homed = g_machine.tips_placed = false;
    }
    return result;
}

move_result_t motor_move(motor_id_t id, int32_t steps) { return move(id, steps, NULL, 0); }

move_result_t motor_move_pair(motor_id_t id1, int32_t steps1, motor_id_t id2, int32_t steps2)
{
    return move(id1, steps1, &id2, steps2);
}

move_result_t motor_move_until(motor_id_t id, int32_t max_steps, uint32_t min_us,
                               home_switch_t sw, bool pressed)
{
    move_result_t result = allowed(id);
    if (result != MOVE_DONE) {
        return result;
    }
    motor_t *m = &s_motors[id];
    prepare(m, max_steps, min_us, true);
    m->sw = sw;
    m->want_pressed = pressed;
    run(m, NULL);
    return m->result;
}

void motor_release_swings(void)
{
    write_pins(&s_motors[MOTOR_SWING_A], 0);
    write_pins(&s_motors[MOTOR_SWING_B], 0);
}
