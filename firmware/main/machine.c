#include "machine.h"
#include "config.h"
#include "motor.h"
#include "stop.h"

#define ERR_NO_CAM_ZERO "bed position unknown, send M702 at its lowest point"

machine_t g_machine; // all false at boot: nothing is zeroed or homed yet

const char *machine_bed_error(void)
{
    if (!g_machine.cam_zero) {
        return ERR_NO_CAM_ZERO;
    }
    return motor_position(MOTOR_CAM) == 0 ? NULL : "bed is not down, send M710 P0";
}

const char *machine_move_error(move_result_t result)
{
    switch (result) {
    case MOVE_DONE:
        return NULL;
    case MOVE_STOPPED:
        return ERR_STOPPED;
    case MOVE_BLOCKED:
        return machine_bed_error();
    case MOVE_LIMIT:
        return "home switch pressed away from home, check VM (5 V motor supply), then send G28";
    default:
        return "move did not finish";
    }
}

const char *machine_bed_to(bool up)
{
    if (!g_machine.cam_zero) {
        return ERR_NO_CAM_ZERO;
    }
    // The position stays correct after a stop, so this also works from halfway
    int32_t target = up ? CAM_STEPS_UP : 0;
    return machine_move_error(motor_move(MOTOR_CAM, target - motor_position(MOTOR_CAM)));
}
