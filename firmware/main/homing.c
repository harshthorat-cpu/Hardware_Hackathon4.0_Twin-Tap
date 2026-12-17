#include "homing.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include "config.h"
#include "machine.h"
#include "motor.h"
#include "stop.h"
#include "switches.h"

typedef struct {
    char name;
    motor_id_t motor;
    home_switch_t sw;
    float home_r_mm;       // radius at the moment the switch is pressed
} rack_t;

static const rack_t RACKS[] = {
    {'A', MOTOR_RACK_A, HOME_SWITCH_A, HOME_R_A_MM},
    {'B', MOTOR_RACK_B, HOME_SWITCH_B, HOME_R_B_MM},
};

static int32_t steps(float mm) { return (int32_t)lroundf(mm * RACK_STEPS_PER_MM); }

// Positive mm extends, negative retracts.
static bool seek(const rack_t *r, float mm, uint32_t us, bool pressed)
{
    return motor_move_until(r->motor, steps(mm), us, r->sw, pressed) == MOVE_FOUND;
}

static const char *home_rack(const rack_t *r)
{
    const char *why = NULL;

    // 1. If already pressed, back off the switch. If it isn't pressed this returns at once.
    if (!seek(r, HOME_RELEASE_MAX_MM, HOME_RELEASE_US, false)) {
        why = "switch stays pressed, check VM (5 V motor supply) and wiring";
    // 2. Retract until pressed.
    } else if (!seek(r, -HOME_TRAVEL_MAX_MM, HOME_SEEK_US, true)) {
        why = "switch not found, check motor direction and switch wiring";
    // 3. Extend until released, and a little more.
    } else if (!seek(r, HOME_RELEASE_MAX_MM, HOME_RELEASE_US, false)) {
        why = "switch did not release";
    } else if (motor_move(r->motor, steps(HOME_BACKOFF_MM)) != MOVE_DONE) {
        return ERR_STOPPED;
    // 4. Touch it again slowly. This is the touch that counts.
    } else if (!seek(r, -HOME_TOUCH_MAX_MM, HOME_SLOW_US, true)) {
        why = "second touch failed";
    }

    if (!why) {
        motor_set_position(r->motor, steps(r->home_r_mm));
        // 5. Extend to the safe radius.
        if (motor_move(r->motor, steps(R_SAFE_MM) - motor_position(r->motor)) != MOVE_DONE) {
            return ERR_STOPPED;
        }
        if (!switch_pressed(r->sw)) {
            return NULL;
        }
        why = "switch pressed after homing, check VM and wiring";
    }
    if (stop_active()) {
        return ERR_STOPPED;
    }
    static char message[96];
    snprintf(message, sizeof(message), "rack %c %s", r->name, why);
    return message;
}

const char *homing_run(void)
{
    const char *bed = machine_bed_error();
    if (bed) {
        return bed;
    }
    g_machine.homed = g_machine.tips_placed = false;
    for (int i = 0; i < 2; i++) {
        const char *error = home_rack(&RACKS[i]);
        if (error) {
            return error;
        }
    }
    g_machine.homed = true;
    return NULL;
}
