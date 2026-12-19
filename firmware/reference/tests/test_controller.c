#include <assert.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include "controller.h"
#include "config.h"
static char msg[256];
static int rack[2], cam, mode, raw, countdown, steps, last[5], stuck, checks;
static Calibration nv;
void reply(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof msg, fmt, ap);
    va_end(ap);
}
bool wait_ms(int ms) {
    assert(ms > 0);
    return countdown <= 0 || --countdown != 0;
}
int limit_pin(int i) { return stuck ? stuck == 1 : rack[i] <= 0; }
void drive(int axis, int mask) {
    steps++;
    if (axis != 4)
        assert(cam == 0);
    if (axis == 0 || axis == 2) {
        assert(rack[0] <= 74 && rack[1] <= 74);
        assert(mask >= 1 && mask <= 12);
        return;
    }
    int seq[] = {3, 2, 0, 1}, p = last[axis];
    int d = mask == seq[(p + 1) % 4] ? 1 : -1;
    last[axis] = (p + 4 + d) % 4;
    assert(seq[last[axis]] == mask);
    if (axis == 4) {
        cam += d;
        assert(cam >= 0 && cam <= CAM_HALF_TURN);
    } else
        rack[axis / 2] += d;
}
int adc_raw(void) { return cam == CAM_HALF_TURN ? mode : raw; }
void indicate(bool green, bool red, bool beep) {
    (void)green;
    (void)red;
    (void)beep;
}
bool storage(Calibration *c, bool save) {
    if (save)
        nv = *c;
    else
        *c = nv;
    return true;
}
static void cmd(const char *str, const char *want) {
    char buf[LINE];
    snprintf(buf, sizeof buf, "%s", str);
    msg[0] = 0;
    execute(buf);
    printf("%s -> %s\n", str, msg);
    fflush(stdout);
    assert(strstr(msg, want));
    checks++;
}
static void reset(void) {
    memset(last, 0, sizeof last);
    cam = 0;
    rack[0] = 40;
    rack[1] = 50;
    raw = 3500;
    stuck = 0;
    countdown = 0;
    start_controller();
}
int main(void) {
    reset();
    int a[4];
    assert(!plan(NAN, 0, 20, 0, a));
    assert(plan(-10, -10, 10, 10, a));
    assert(a[0] < 0 && a[2] < 0 && a[1] == a[3]);
    cmd("G28", "NEED_INDEX");
    cmd("JOG 5 21", "ERR");
    cmd("JOG 2 3", "OK");
    cmd("CAL OPEN", "CAL_SPAN");
    raw = 40;
    cmd("CAL SHORT", "OK");
    raw = 80;
    cmd("CAL OPEN", "CAL_SPAN");
    raw = 3500;
    cmd("CAL OPEN", "OK");
    reset();
    cmd("STATUS", "CAL=1");
    cmd("INDEX DOWN_ZERO", "OK");
    cmd("G0 -10 0 10 0", "NEED_HOME");
    cmd("G28", "HOMED");
    cmd("G28", "REINDEX");
    cmd("INDEX DOWN_ZERO", "ALREADY_INDEXED");
    cmd("CYCLE EMPTY", "OK CYCLED");
    assert(cam == 0);
    int old = steps;
    cmd("G0 -1 0 1 0", "GAP");
    cmd("G0 -10 nan 20 0", "COORD");
    cmd("M20 1 -5 0 2 0", "GAP");
    cmd("G0 -10 0 10 0 3", "COMMAND");
    cmd("G0 -25 0 25 0", "RANGE");
    assert(steps == old);
    cmd("G0 -10 -10 10 10", "MOVED");
    cmd("CYCLE EMPTY", "PARK_FIRST");
    mode = 50;
    cmd("M20 1 -10 0 10 0", "PASS");
    cmd("M21 2 -10 0 10 0", "SHORT");
    mode = 3500;
    cmd("M21 3 -10 0 10 0", "ISOLATED_UNVERIFIED");
    cmd("M20 4 -10 0 10 0", "OPEN_SUSPECT");
    mode = 1500;
    cmd("M20 5 -10 0 10 0", "RETEST");
    raw = 60;
    cmd("M20 6 -10 0 10 0", "CHECK_OPEN");
    raw = 3500;
    cmd("M30", "PARK");
    countdown = 10;
    cmd("G0 -10 0 10 0", "ABORT_OR_LINK");
    cmd("M30", "NEED_INDEX");
    cmd("M112", "ABORT");
    reset();
    stuck = 1;
    cmd("INDEX DOWN_ZERO", "OK");
    cmd("G28", "STUCK_SWITCH");
    reset();
    stuck = 2;
    cmd("INDEX DOWN_ZERO", "OK");
    cmd("G28", "HOME_TIMEOUT");
    reset();
    cmd("INDEX DOWN_ZERO", "OK");
    cmd("G28", "OK");
    mode = -1;
    cmd("M20 7 -10 0 10 0", "ERR ADC");
    assert(cam == 0);
    printf("PASS %d command checks and motion invariants\n", checks);
}
