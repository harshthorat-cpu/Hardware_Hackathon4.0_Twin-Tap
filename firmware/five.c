#include "five.h"

#ifndef TT_FIVE
#error "Compile the combined driver and protocol with TT_FIVE"
#endif

static const Packet none = {0};

const unsigned *axis_pins(unsigned axis)
{
    static const unsigned pins[][4] = {
        {0},
        {TT_M1_IN1, TT_M1_IN2, TT_M1_IN3, TT_M1_IN4},
        {TT_M2_IN1, TT_M2_IN2, TT_M2_IN3, TT_M2_IN4},
        {TT_M3_IN1, TT_M3_IN2, TT_M3_IN3, TT_M3_IN4},
        {TT_M4_IN1, TT_M4_IN2, TT_M4_IN3, TT_M4_IN4},
        {TT_M5_IN1, TT_M5_IN2, TT_M5_IN3, TT_M5_IN4}
    };
    return axis >= 1 && axis <= 5 ? pins[axis] : 0;
}

bool axis_local(unsigned axis, bool master)
{
    return axis >= 1 && axis <= 5 && (master == (axis <= 2));
}

static unsigned magnitude(int value)
{
    return value < 0 ? 0u - (unsigned)value : (unsigned)value;
}

unsigned plan_axis(int plan)
{
    return magnitude(plan) / AXIS_STRIDE;
}

unsigned plan_count(int plan)
{
    return magnitude(plan) % AXIS_STRIDE;
}

// Generous upper bound: every step at the slowest dwell, plus margin.
unsigned jog_timeout(unsigned count)
{
    return (count + 2) * SLOW_MS + TIMEOUT_MARGIN;
}

unsigned axis_fast(unsigned axis)
{
    return axis == 5 ? CAM_FAST_MS : FAST_MS;
}

unsigned step_dwell(unsigned axis, unsigned done, unsigned remaining)
{
    unsigned edge = done < remaining ? done : remaining, fast = axis_fast(axis);
    if (edge >= RAMP_STEPS) return fast;
    return SLOW_MS - (SLOW_MS - fast) * edge / RAMP_STEPS;
}

// The demo group: all five axes at once. "Back" is the exact negation.
// M2/M4 - = extend 21 mm; arms 14 deg (limit 15 = 171); cam half turn = full lift.
static const int group_out[6] = {0, +160, -1536, -160, -1536, +2048};

bool plan_valid(int plan)
{
    static const unsigned maximum[] = {0, 64, 512, 64, 512, 512};
    unsigned axis = plan_axis(plan);
    unsigned count = magnitude(plan) % AXIS_STRIDE;
    if (axis == GROUP_AXIS) return count == GROUP_COUNT;
    return axis >= 1 && axis <= 5 && count && count <= maximum[axis];
}

void plan_steps(int plan, int steps[6])
{
    int sign = plan < 0 ? -1 : 1;
    unsigned axis = plan_axis(plan);
    for (unsigned i = 0; i < 6; ++i) steps[i] = 0;
    if (!plan_valid(plan)) return;
    if (axis == GROUP_AXIS) {
        for (unsigned i = 1; i <= 5; ++i) steps[i] = sign * group_out[i];
    } else {
        steps[axis] = sign * (int)plan_count(plan);
    }
}

static void clear_bank(MotorBank *bank)
{
    // Preserve each electrical phase independently. No absolute position is inferred.
    bank->running = bank->used = false;
    bank->mask = bank->axis = bank->remaining = 0;
    bank->plan = 0;
    for (unsigned i = 0; i < 6; ++i) {
        bank->left[i] = bank->total[i] = bank->coil[i] = 0;
        bank->busy[i] = bank->reverse[i] = false;
    }
}

static void begin(MotorBank *bank, bool master, Node *n, unsigned now)
{
    int steps[6];
    unsigned longest = 0, sum = 0;
    plan_steps(bank->plan, steps);
    bank->used = true;
    bank->axis = plan_axis(bank->plan);
    for (unsigned i = 1; i <= 5; ++i) {
        if (!axis_local(i, master) || !steps[i]) continue;
        bank->total[i] = bank->left[i] = magnitude(steps[i]);
        bank->reverse[i] = steps[i] < 0;
        bank->busy[i] = true;
        bank->coil[i] = 0;
        bank->last_step[i] = now;
        if (bank->total[i] > longest) longest = bank->total[i];
        sum += bank->total[i];
    }
    if (!sum) {
        n->position = n->target; // This side owns no steps in this transaction.
        return;
    }
    bank->running = true;
    bank->started = now;
    bank->remaining = sum;
    bank->limit = jog_timeout(longest);
}

// Each axis advances at most one phase per service call, even if the task ran
// late. Axes of one board run concurrently, each with its own ramp.
static bool drive(MotorBank *bank, Node *n, unsigned now)
{
    static const unsigned masks[] = {1, 3, 2, 6, 4, 12, 8, 9};
    if (!bank->running) return true;
    if (now - bank->started >= bank->limit) return false;
    unsigned levels = 0, sum = 0;
    bool active = false;
    for (unsigned i = 1; i <= 5; ++i) {
        if (!bank->busy[i]) continue;
        unsigned dwell = step_dwell(i, bank->total[i] - bank->left[i], bank->left[i]);
        if (now - bank->last_step[i] >= dwell) {
            bank->last_step[i] = now;
            unsigned *phase = &bank->phase[i];
            if (!bank->coil[i]) {
                bank->coil[i] = masks[*phase];
            } else if (bank->left[i]) {
                *phase = (*phase + (bank->reverse[i] ? 7u : 1u)) & 7u;
                bank->coil[i] = masks[*phase];
                --bank->left[i];
            } else {
                bank->coil[i] = 0;
                bank->busy[i] = false;
            }
        }
        if (bank->busy[i]) active = true;
        levels |= bank->coil[i] << (4 * (i - 1));
        sum += bank->left[i];
    }
    bank->mask = levels;
    bank->remaining = sum;
    if (!active) {
        bank->running = false;
        n->position = n->target;
    }
    return true;
}

Packet controller_stop(Controller *a, Fault why)
{
    clear_bank(&a->bank);
    a->down = a->beat = false;
    a->challenge = 0;
    return master_stop(&a->link, why);
}

static Packet check_master(Controller *a, Packet p)
{
    if (p.kind == STOP) {
        clear_bank(&a->bank);
        a->down = a->beat = false;
        a->challenge = 0;
    }
    return p;
}

bool index_down(Controller *a, unsigned now)
{
    Node *n = &a->link.node;
    if (!a->link.online || now - n->last_link >= FRESH_MS ||
        (n->state != SAFE && n->state != FAULT)) return false;
    a->down = true;
    a->indexed_at = now;
    return true;
}

Packet request_arm(Controller *a, int plan, unsigned now)
{
    if (!a->down || now - a->indexed_at >= ARM_WINDOW || !plan_valid(plan) ||
        now - a->link.node.last_link >= FRESH_MS) return none;
    Packet p = master_arm(&a->link, now);
    if (p.kind == ARM) {
        a->bank.plan = plan;
        a->armed_at = now;
        a->beat = false;
        // A legacy simulator rejects this nonzero ARM. Require an exact echo.
        p.value = ARM_TAG + plan;
    }
    return check_master(a, p);
}

Packet request_jog(Controller *a, unsigned challenge, unsigned now)
{
    if (!challenge || challenge != a->challenge || !a->down || !a->beat ||
        !plan_valid(a->bank.plan) || a->bank.used || a->link.node.state != READY)
        return none;
    if (now - a->armed_at >= ARM_WINDOW || now - a->link.host_time >= 500)
        return controller_stop(a, HOST_LOST);
    if (now - a->link.node.last_link >= FRESH_MS) return controller_stop(a, LINK_LOST);
    a->challenge = 0;
    a->down = false; // Consume the operator's confirmation exactly once.
    return check_master(a, master_move(&a->link, a->bank.plan, now));
}

Packet controller_receive(Controller *a, Packet p, unsigned now)
{
    Node *n = &a->link.node;
    State before = n->state;
    if (a->bank.plan && now - n->last_link >= FRESH_MS)
        return controller_stop(a, LINK_LOST);
    if (before == ARMING && p.kind == ACK && p.seq == a->link.command &&
        p.session == n->session) {
        if (p.value != ARM_TAG + a->bank.plan) return controller_stop(a, MISMATCH);
        p.value = 0;
    }
    Packet out = master_receive(&a->link, p, now);
    if (before == WAIT_ACK && n->state == RUNNING) begin(&a->bank, true, n, now);
    return check_master(a, out);
}

Packet controller_tick(Controller *a, unsigned now)
{
    Node *n = &a->link.node;
    if (a->down && !a->bank.plan && now - a->indexed_at >= ARM_WINDOW) a->down = false;
    if (a->bank.plan) {
        if (now - n->last_link >= FRESH_MS) return controller_stop(a, LINK_LOST);
        if (now - a->link.host_time >= 500 ||
            (n->state == READY && !a->bank.used && now - a->armed_at >= ARM_WINDOW))
            return controller_stop(a, HOST_LOST);
    }
    Packet p = check_master(a, master_tick(&a->link, now));
    // The first poll after MOVE ACK commits B's jog. A missing ACK therefore
    // cannot start the remote motor. Further polls never restart the sequence.
    if (p.kind == HEART && n->state == RUNNING && a->bank.used)
        p.value = ARM_TAG + a->bank.plan;
    if (!drive(&a->bank, n, now)) return controller_stop(a, DONE_LOST);
    return p;
}

void remote_stop(Remote *b, Fault why)
{
    clear_bank(&b->bank);
    slave_stop(&b->link, why);
}

static Packet reject_remote(Remote *b, Packet p, Fault why)
{
    remote_stop(b, why);
    return (Packet){ERR, p.session, p.seq, (int)why};
}

static bool remote_expired(const Remote *b, unsigned now)
{
    return b->bank.plan && (now - b->link.node.last_link >= FRESH_MS ||
        (!b->bank.used && now - b->bank.started >= ARM_WINDOW) ||
        (b->bank.used && !b->bank.axis && now - b->bank.started >= LINK_MS));
}

Packet remote_receive(Remote *b, Packet p, unsigned now)
{
    if (p.kind != STOP && remote_expired(b, now)) {
        remote_stop(b, LINK_LOST);
        return (Packet){STOP, 0, 0, 0};
    }
    int plan = 0;
    bool commit = p.kind == HEART && p.value != 0;
    if (commit) {
        if (!b->bank.used || p.value != ARM_TAG + b->bank.plan)
            return reject_remote(b, p, MISMATCH);
        p.value = 0;
    }
    if (p.kind == ARM) {
        if (p.value < ARM_TAG - MAX_STEPS || p.value > ARM_TAG + MAX_STEPS ||
            !plan_valid(p.value - ARM_TAG)) return reject_remote(b, p, RANGE);
        plan = p.value - ARM_TAG;
        p.value = 0;
    }
    if (p.kind == MOVE && (b->bank.used || p.value != b->bank.plan || !plan_valid(p.value)))
        return reject_remote(b, p, MISMATCH);
    Packet out = slave_receive(&b->link, p, now);
    if (b->link.node.state == FAULT) clear_bank(&b->bank);
    if (out.kind == ACK && p.kind == ARM) {
        b->bank.plan = plan;
        b->bank.started = now;
        out.value = ARM_TAG + plan;
    }
    if (out.kind == ACK && p.kind == MOVE) {
        b->bank.used = true;
        b->bank.started = now;
    }
    if (commit && out.kind == STATUS && b->link.node.state == RUNNING && !b->bank.axis)
        begin(&b->bank, false, &b->link.node, now);
    return out;
}

Packet remote_tick(Remote *b, unsigned now)
{
    Node *n = &b->link.node;
    if (remote_expired(b, now)) {
        remote_stop(b, LINK_LOST);
        return (Packet){STOP, 0, 0, 0};
    }
    Packet p = slave_tick(&b->link, now);
    if (n->state == FAULT) clear_bank(&b->bank);
    if (!drive(&b->bank, n, now)) {
        remote_stop(b, DONE_LOST);
        return (Packet){STOP, 0, 0, 0};
    }
    return p;
}

// Only canonical ARM M1 +1 through ARM M5 -1 style requests, no trailing data.
int parse_arm(const char *line)
{
    const char *prefix = "ARM M";
    while (*prefix) if (*line++ != *prefix++) return 0;
    if (*line < '1' || *line > '6') return 0;
    int axis = *line++ - '0';
    if (*line++ != ' ' || (*line != '+' && *line != '-')) return 0;
    bool negative = *line++ == '-';
    if (*line < '1' || *line > '9') return 0;
    int count = *line++ - '0';
    for (int digits = 1; *line >= '0' && *line <= '9'; ++digits) {
        if (digits == 4) return 0;
        count = count * 10 + (*line++ - '0');
    }
    if (*line || count >= AXIS_STRIDE) return 0;
    int plan = axis * AXIS_STRIDE + count;
    if (!plan_valid(plan)) return 0;
    return negative ? -plan : plan;
}

SenseLevel classify_pin(int with_pullup, int with_pulldown)
{
    if (with_pullup && with_pulldown) return SENSE_HIGH;
    if (!with_pullup && !with_pulldown) return SENSE_LOW;
    return with_pullup ? SENSE_FLOAT : SENSE_CONFLICT;
}

const char *sense_name(SenseLevel level)
{
    static const char *const names[] = {"LOW", "HIGH", "FLOAT", "CONFLICT"};
    return (unsigned)level < 4 ? names[level] : "CONFLICT";
}

int median_spread(int *samples, unsigned count, int *spread)
{
    for (unsigned i = 1; i < count; ++i) {
        int v = samples[i];
        unsigned j = i;
        while (j && samples[j - 1] > v) { samples[j] = samples[j - 1]; --j; }
        samples[j] = v;
    }
    unsigned trim = count >= 10 ? 4 : 0;
    *spread = count ? samples[count - 1 - trim] - samples[trim] : 0;
    return count ? samples[count / 2] : 0;
}
