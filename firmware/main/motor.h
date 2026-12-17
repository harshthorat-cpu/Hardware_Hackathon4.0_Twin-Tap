// The five stepper motors.
// The four arm motors never move unless the bed is at its lowest point.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "switches.h"

typedef enum { MOTOR_SWING_A, MOTOR_RACK_A, MOTOR_SWING_B, MOTOR_RACK_B, MOTOR_CAM, MOTOR_COUNT } motor_id_t;

typedef enum {
    MOVE_DONE,      // all steps taken
    MOVE_FOUND,     // motor_move_until only: the switch got there
    MOVE_STOPPED,   // "!" or M112
    MOVE_BLOCKED,   // an arm move while the bed isn't down. Nothing moved
    MOVE_LIMIT,     // a home switch was pressed while the racks should be extended. Homing is lost
} move_result_t;

void motor_init(void);
int32_t motor_position(motor_id_t id);                 // in steps
void motor_set_position(motor_id_t id, int32_t steps); // renames where it is now. Nothing moves

// These wait until the move has ended.
move_result_t motor_move(motor_id_t id, int32_t steps);
move_result_t motor_move_pair(motor_id_t id1, int32_t steps1, motor_id_t id2, int32_t steps2);

// Moves until the switch reads as wanted, for at most this many steps.
// MOVE_FOUND: the switch got there. MOVE_DONE: it never did.
move_result_t motor_move_until(motor_id_t id, int32_t max_steps, uint32_t min_us,
                               home_switch_t sw, bool pressed);

void motor_release_swings(void);                       // coils off, motors turn freely
