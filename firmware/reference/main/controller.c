#include "controller.h"
#include "config.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#define SAME(a, b) (strcmp((a), (b)) == 0)
#define REQUIRE(x, msg)                                                                            \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            reply("ERR " msg);                                                                     \
            return;                                                                                \
        }                                                                                          \
    } while (0)
#define RUN(x)                                                                                     \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            reply("ERR %s", fault ? fault : "STOP");                                               \
            return;                                                                                \
        }                                                                                          \
    } while (0)
static const int sign[5] = MOTOR_SIGNS, active[2] = HOME_LEVELS;
static int phase[5], pos[5], pending = -1;
static const char *fault;
static bool referenced, ready;
static Calibration cal;
static int feed(double radius) { return lround((radius - SWITCH_RADIUS) * FEED_STEPS_MM); }
static bool calibrated(void) {
    return cal.low >= 0 && cal.high <= 4095 && cal.high - cal.low >= 1000;
}
static int hit(int side) { return limit_pin(side) == active[side]; }
void trip(const char *reason) {
    fault = reason;
    ready = false;
    referenced = false;
    indicate(false, true, false);
}
void start_controller(void) {
    memset(phase, 0, sizeof phase);
    memset(pos, 0, sizeof pos);
    pending = -1;
    cal = (Calibration){0};
    if (!storage(&cal, false) || !calibrated())
        cal = (Calibration){0};
    trip("REFERENCE_REQUIRED");
}
bool plan(double x, double y, double u, double v, int out[4]) {
    if (!isfinite(x) || !isfinite(y) || !isfinite(u) || !isfinite(v) || fabs(x) > 25 ||
        fabs(u) > 25 || fabs(y) > 20 || fabs(v) > 20 || u - x < MIN_GAP)
        return false;
    for (int i = 0; i < 2; i++) {
        double d = PIVOT_MM + (i ? -u : x), h = i ? -v : y;
        double r = hypot(d, h), deg = atan2(h, d) * 57.29577951308232;
        if (r < PARK_RADIUS || r > MAX_RADIUS || fabs(deg) > MAX_ANGLE)
            return false;
        out[2 * i] = lround(deg * YAW_STEPS_TURN / 360.);
        out[2 * i + 1] = feed(r);
    }
    return true;
}
static bool pause_ms(int ms) {
    if (!wait_ms(ms)) {
        trip("ABORT_OR_LINK");
        return false;
    }
    return true;
}
static bool step(int axis, int dir, int period) {
    static const int half[] = {1, 3, 2, 6, 4, 12, 8, 9}, full[] = {3, 2, 0, 1};
    if (!pause_ms(period))
        return false;
    bool yaw = axis == 0 || axis == 2;
    phase[axis] = (phase[axis] + 8 + dir * sign[axis]) % (yaw ? 8 : 4);
    drive(axis, yaw ? half[phase[axis]] : full[phase[axis]]);
    pos[axis] += dir;
    return true;
}
static bool fail(const char *s) {
    trip(s);
    return false;
}
static bool seek(int side, bool pressed, int limit, int ms) {
    for (int i = 0; i <= limit; i++) {
        if (hit(side) == pressed) {
            if (!pause_ms(15))
                return false;
            if (hit(side) == pressed)
                return true;
        }
        if (i == limit)
            break;
        if (!step(2 * side + 1, pressed ? -1 : 1, ms))
            return false;
    }
    return fail(pressed ? "HOME_TIMEOUT" : "STUCK_SWITCH");
}
static bool home(void) {
    ready = false;
    for (int i = 0; i < 2; i++) {
        if (hit(i) && !seek(i, false, RELEASE_MAX, 9))
            return false;
        if (!seek(i, true, HOME_MAX, 7) || !seek(i, false, RELEASE_MAX, 9))
            return false;
        for (int j = 0; j < 8; j++)
            if (!step(2 * i + 1, 1, 9))
                return false;
        if (!seek(i, true, RELEASE_MAX, 12))
            return false;
        pos[2 * i + 1] = 0;
        for (int j = 0; j < feed(PARK_RADIUS); j++)
            if (!step(2 * i + 1, 1, 8))
                return false;
        if (hit(i))
            return fail("NO_RELEASE");
    }
    ready = true;
    return true;
}
static bool move_one(int axis, int dest) {
    if (axis != 4 && pos[4] != 0)
        return fail("BED_UP");
    int total = abs(dest - pos[axis]);
    for (int i = 0; i < total; i++) {
        if (hit(0) || hit(1))
            return fail("LIMIT");
        int ramp = i < total - 1 - i ? i : total - 1 - i;
        if (!step(axis, dest > pos[axis] ? 1 : -1,
                  MOTION_PERIOD_MS + (ramp < 32 ? (32 - ramp) / 6 : 0)))
            return false;
    }
    if (hit(0) || hit(1))
        return fail("LIMIT");
    return true;
}
/* Retract both tips before swinging. Extend with the PCB down. */
static bool move_to(int *t) {
    return move_one(1, feed(PARK_RADIUS)) && move_one(3, feed(PARK_RADIUS)) && move_one(0, t[0]) &&
           move_one(2, t[2]) && move_one(1, t[1]) && move_one(3, t[3]);
}
static int sample(void) {
    int a[33];
    for (int i = 0; i < 33; i++) {
        if (!pause_ms(1))
            return -1;
        int n = adc_raw();
        if (n < 0 || n > 4095) {
            trip("ADC");
            return -1;
        }
        int j = i;
        while (j > 0 && a[j - 1] > n) {
            a[j] = a[j - 1];
            j--;
        }
        a[j] = n;
    }
    return a[28] - a[4] > 200 ? -2 : a[16];
}
static int state(int raw) {
    if (raw < 0 || !calibrated())
        return -1;
    int range = cal.high - cal.low;
    return raw <= cal.low + range / 12 ? 1 : raw >= cal.high - range / 8 ? 0 : -1;
}
static bool signal_result(int count) {
    for (int i = 0; i < count; i++) {
        indicate(count == 1, count > 1, true);
        if (!pause_ms(BUZZ_MS))
            return false;
        indicate(count == 1, count > 1, false);
        if (!pause_ms(80))
            return false;
    }
    return true;
}
static void test_pair(int id, bool continuity, int *t) {
    int baseline = sample();
    RUN(baseline != -1);
    REQUIRE(state(baseline) == 0, "CHECK_OPEN_BEFORE_LIFT");
    RUN(move_to(t));
    int raw = -2, s = -1, last = -1, tries = 0;
    for (int i = 0; i < 2; i++) {
        RUN(move_one(4, CAM_HALF_TURN));
        RUN(pause_ms(SETTLE_MS));
        raw = sample();
        if (raw == -1) {
            if (fault && SAME(fault, "ADC")) {
                (void)move_one(4, 0);
            }
            reply("ERR %s", fault);
            return;
        }
        int first = state(raw);
        int again = sample();
        if (again == -1) {
            if (fault && SAME(fault, "ADC")) {
                (void)move_one(4, 0);
            }
            reply("ERR %s", fault);
            return;
        }
        RUN(move_one(4, 0));
        RUN(pause_ms(80));
        tries++;
        s = first == state(again) ? first : -1;
        if (s == 1 && i == 0)
            break;
        if (i == 1 && last != s)
            s = -1;
        last = s;
    }
    int after = sample();
    RUN(after != -1);
    if (state(after) != 0)
        s = -1;
    const char *result = s < 0 ? "RETEST"
                         : s   ? (continuity ? "PASS" : "SHORT")
                               : (continuity ? "OPEN_SUSPECT" : "ISOLATED_UNVERIFIED");
    RUN(signal_result(s < 0 ? 4 : s ? (continuity ? 1 : 3) : continuity ? 2 : 0));
    reply("OK TEST %d %s RAW=%d TRIES=%d", id, result, raw, tries);
}
static bool number(const char *p, double *x) {
    char *end;
    errno = 0;
    *x = strtod(p, &end);
    return end != p && !*end && !errno && isfinite(*x) && fabs(*x) <= 1000000;
}
void execute(char *line) {
    char *v[9], *ctx = NULL;
    int n = 0;
    for (char *t = strtok_r(line, " \t", &ctx); t; t = strtok_r(NULL, " \t", &ctx)) {
        REQUIRE(n < 9, "ARGS");
        v[n++] = t;
    }
    REQUIRE(n > 0, "EMPTY");
    char *op = v[0];
    if (SAME(op, "M112")) {
        trip("ABORT");
        reply("OK ABORT");
        return;
    }
    if (SAME(op, "M114") || SAME(op, "STATUS")) {
        reply("OK %s L=%d R=%d CAL=%d POS=%d,%d,%d,%d,%d",
              fault   ? fault
              : ready ? "READY"
                      : "INDEXED",
              hit(0), hit(1), calibrated(), pos[0], pos[1], pos[2], pos[3], pos[4]);
        return;
    }
    if (SAME(op, "ADC") || SAME(op, "CAL")) {
        bool save = SAME(op, "CAL");
        REQUIRE(!save || (n == 2 && (SAME(v[1], "SHORT") || SAME(v[1], "OPEN"))), "CAL_ARGS");
        int x = sample();
        RUN(x != -1);
        REQUIRE(x >= 0, "UNSTABLE");
        if (!save) {
            reply("OK RAW=%d LOW=%d HIGH=%d", x, cal.low, cal.high);
            return;
        }
        if (SAME(v[1], "SHORT")) {
            pending = x;
            reply("OK SHORT=%d", x);
            return;
        }
        REQUIRE(pending >= 0 && x - pending >= 1000, "CAL_SPAN");
        Calibration next = {pending, x};
        REQUIRE(storage(&next, true), "NVS");
        cal = next;
        pending = -1;
        reply("OK CAL=%d,%d", cal.low, cal.high);
        return;
    }
    if (SAME(op, "INDICATE") && n == 1) {
        RUN(signal_result(1));
        RUN(signal_result(2));
        reply("OK");
        return;
    }
    if (SAME(op, "INDEX") && n == 2 && SAME(v[1], "DOWN_ZERO")) {
        REQUIRE(!referenced, "ALREADY_INDEXED");
        memset(pos, 0, sizeof pos);
        fault = NULL;
        referenced = true;
        ready = false;
        indicate(false, false, false);
        reply("OK INDEXED");
        return;
    }
    if (SAME(op, "JOG") && n == 3) {
        double a, d;
        REQUIRE(!referenced && number(v[1], &a) && number(v[2], &d) && a >= 1 && a <= 5 &&
                    a == floor(a) && d == floor(d) && d != 0 && fabs(d) <= 20,
                "JOG_ARGS_OR_INDEXED");
        REQUIRE(fault && SAME(fault, "REFERENCE_REQUIRED"), "RESET_FOR_JOG");
        int axis = (int)a - 1;
        for (int i = 0; i < abs((int)d); i++) {
            if ((axis == 1 || axis == 3) && d < 0 && hit(axis / 2)) {
                reply("ERR LIMIT");
                return;
            }
            RUN(step(axis, d > 0 ? 1 : -1, 12));
        }
        reply("OK JOG");
        return;
    }
    REQUIRE(referenced && !fault, "NEED_INDEX");
    if (SAME(op, "G28") && n == 1) {
        REQUIRE(!ready, "REINDEX_FIRST");
        RUN(home());
        reply("OK HOMED");
        return;
    }
    REQUIRE(ready, "NEED_HOME");
    if (SAME(op, "CYCLE") && n == 2 && SAME(v[1], "EMPTY")) {
        REQUIRE(pos[0] == 0 && pos[2] == 0 && pos[1] == feed(PARK_RADIUS) &&
                    pos[3] == feed(PARK_RADIUS),
                "PARK_FIRST");
        RUN(move_one(4, CAM_HALF_TURN));
        RUN(pause_ms(SETTLE_MS));
        RUN(move_one(4, 0));
        reply("OK CYCLED");
        return;
    }
    if (SAME(op, "M30") && n == 1) {
        int park[] = {0, feed(PARK_RADIUS), 0, feed(PARK_RADIUS)};
        RUN(move_to(park));
        indicate(false, false, false);
        reply("OK PARK");
        return;
    }
    bool test = SAME(op, "M20") || SAME(op, "M21");
    REQUIRE((test && n == 6) || (SAME(op, "G0") && n == 5), "COMMAND");
    double id = 0, a[4];
    int t[4];
    if (test)
        REQUIRE(number(v[1], &id) && id >= 0 && id == floor(id), "ID");
    for (int i = 0; i < 4; i++)
        REQUIRE(number(v[n - 4 + i], a + i), "COORD");
    REQUIRE(plan(a[0], a[1], a[2], a[3], t), "RANGE_OR_GAP");
    indicate(false, false, false);
    if (test) {
        REQUIRE(calibrated() && pending < 0, "CAL_REQUIRED");
        test_pair((int)id, SAME(op, "M20"), t);
    } else {
        RUN(move_to(t));
        reply("OK MOVED");
    }
}
