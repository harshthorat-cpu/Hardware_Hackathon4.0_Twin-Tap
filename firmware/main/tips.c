#include "tips.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "config.h"
#include "machine.h"
#include "motor.h"

#define RAD_TO_DEG (180.0f / 3.14159265f)
#define R_ROUNDING_MM 0.05f   // lets a target sit exactly on a limit

typedef struct { float r, deg; } polar_t;

// dx points from the pivot inward, dy is sideways. False if the arm can't reach it.
static bool to_polar(float dx, float dy, polar_t *p)
{
    p->r = hypotf(dx, dy);
    p->deg = atan2f(dy, dx) * RAD_TO_DEG;
    return p->r >= R_MIN_MM - R_ROUNDING_MM && p->r <= R_MAX_MM + R_ROUNDING_MM &&
           fabsf(p->deg) <= SWING_MAX_DEG;
}

static int32_t rack_steps(float mm) { return (int32_t)lroundf(mm * RACK_STEPS_PER_MM); }
static int32_t swing_steps(float deg) { return (int32_t)lroundf(deg * SWING_STEPS_PER_DEG); }

static move_result_t racks_to(int32_t a, int32_t b)
{
    return motor_move_pair(MOTOR_RACK_A, a - motor_position(MOTOR_RACK_A),
                           MOTOR_RACK_B, b - motor_position(MOTOR_RACK_B));
}

static move_result_t swings_to(int32_t a, int32_t b)
{
    return motor_move_pair(MOTOR_SWING_A, a - motor_position(MOTOR_SWING_A),
                           MOTOR_SWING_B, b - motor_position(MOTOR_SWING_B));
}

const char *tips_move(float x, float y, float u, float v)
{
    machine_t *g = &g_machine;
    if (!g->cam_zero || !g->swing_zero || !g->homed) {
        return "not ready, need M702, M701 and G28";
    }
    if (machine_bed_error()) {
        return machine_bed_error();
    }
    polar_t a, b;
    if (!to_polar(PIVOT_X_MM + x, y, &a)) {
        return "tip A out of reach";
    }
    if (!to_polar(PIVOT_X_MM - u, -v, &b)) {
        return "tip B out of reach";
    }
    if (u - x < MIN_TIP_DX_MM) {
        return "tips too close";
    }
    if (g->tips_placed && x == g->x && y == g->y && u == g->u && v == g->v) {
        return NULL;                                  // already there
    }
    g->tips_placed = false;

    int32_t safe = rack_steps(R_SAFE_MM), back = swing_steps(SWING_APPROACH_DEG);
    int32_t swing_a = swing_steps(a.deg), swing_b = swing_steps(b.deg);

    // Each line runs only if the one before it finished
    move_result_t r = racks_to(safe, safe);           // pull both arms in before swinging
    if (r == MOVE_DONE) r = swings_to(swing_a - back, swing_b - back); // go a little past...
    if (r == MOVE_DONE) r = swings_to(swing_a, swing_b);               // ...so it always arrives from one side
    if (r == MOVE_DONE) r = racks_to(rack_steps(a.r), rack_steps(b.r)); // always arrives while extending
    if (r != MOVE_DONE) {
        return machine_move_error(r);
    }
    g->x = x;
    g->y = y;
    g->u = u;
    g->v = v;
    g->tips_placed = true;
    return NULL;
}
