#include "five.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
#define TOKEN 0x12345678u
#define P(axis, count) ((axis) * AXIS_STRIDE + (count))

static Controller a;
static Remote b;

static Packet wire(Packet packet)
{
    Decoder d = {0};
    Packet result = {0};
    unsigned char buf[WIRE_SIZE];
    unsigned length = encode(packet, buf);
    for (unsigned i = 0; i < length; ++i) decode(&d, buf[i], &result);
    return result;
}

static void route(Packet p, unsigned now)
{
    if (!p.kind) return;
    Packet r = remote_receive(&b, wire(p), now);
    if (r.kind) {
        Packet stop = controller_receive(&a, wire(r), now);
        if (stop.kind == STOP) remote_receive(&b, stop, now);
    }
}

static void boot(unsigned now)
{
    a = (Controller){0};
    b = (Remote){0};
    slave_start(&b.link, 456);
    route(master_start(&a.link, now), now);
    route(controller_tick(&a, now), now);
}

static void tick(unsigned now)
{
    route(controller_tick(&a, now), now);
    Packet r = remote_tick(&b, now);
    if (r.kind) route(controller_receive(&a, wire(r), now), now);
}

static void prepare(int plan, unsigned now)
{
    index_down(&a, now);
    route(request_arm(&a, plan, now), now);
    a.challenge = TOKEN;
    a.beat = true;
}

static int test_move(int plan)
{
    unsigned start = UINT_MAX - 300;
    boot(start);
    CHECK(a.link.online && !a.down && !request_arm(&a, plan, start).kind);
    prepare(plan, start);
    CHECK(a.link.node.state == READY && b.link.node.state == READY);
    CHECK(!a.bank.mask && !b.bank.mask);
    CHECK(!request_jog(&a, TOKEN + 1, start).kind);
    a.beat = false;
    CHECK(!request_jog(&a, TOKEN, start).kind);
    a.beat = true;
    route(request_jog(&a, TOKEN, start), start);
    CHECK(!a.down && !request_jog(&a, TOKEN, start).kind);
    CHECK(!index_down(&a, start));
    CHECK(!request_arm(&a, plan, start).kind);
    unsigned axis = plan_axis(plan);
    unsigned count = plan_count(plan);
    const unsigned masks[] = {1,3,2,6,4,12,8,9};
    unsigned changes = 0, last = 0;
    unsigned horizon = jog_timeout(count) + 2000;
    for (unsigned i = 10; i < horizon; i += 10) {
        unsigned now = start + i;
        if (!(i % 200)) a.link.host_time = now;
        tick(now);
        CHECK(a.link.node.state != FAULT && b.link.node.state != FAULT);
        CHECK(!(a.bank.mask && b.bank.mask));
        if (axis <= 2) CHECK(!b.bank.mask);
        else CHECK(!a.bank.mask);
        MotorBank *active = axis <= 2 ? &a.bank : &b.bank;
        CHECK(!(active->mask & ~(15u << (4 * (axis - 1)))));  // Only this axis.
        unsigned nibble = (active->mask >> (4 * (axis - 1))) & 15u;
        if (nibble != last) {
            last = nibble;
            if (last) {
                CHECK(active->axis == axis);
                CHECK(last == masks[(plan < 0 ? 8u - (changes % 8u) : changes) % 8u]);
                ++changes;
            }
        }
        if (a.link.node.state == READY) break;
    }
    CHECK(changes == count + 1 && !last);
    CHECK(a.link.completed && a.link.node.state == READY && b.link.node.state == READY);
    CHECK(!a.bank.mask && !b.bank.mask && !a.down);
    route(controller_stop(&a, ABORTED), start + horizon);
    CHECK(!a.down && !a.challenge && !a.bank.plan && !b.bank.plan);
    return 0;
}

// The demo group runs every axis at once: A owns M1/M2, B owns M3/M4/M5.
static int test_group(int plan)
{
    const unsigned masks[] = {1,3,2,6,4,12,8,9};
    int steps[6];
    plan_steps(plan, steps);
    unsigned start = 1000, changes[6] = {0}, last[6] = {0}, longest = 0;
    for (unsigned i = 1; i <= 5; ++i) {
        CHECK(steps[i]);
        unsigned n = (unsigned)(steps[i] < 0 ? -steps[i] : steps[i]);
        if (n > longest) longest = n;
    }
    boot(start);
    prepare(plan, start);
    CHECK(a.link.node.state == READY && b.link.node.state == READY);
    route(request_jog(&a, TOKEN, start), start);
    bool overlap = false;
    unsigned horizon = jog_timeout(longest) + 2000, i;
    for (i = 10; i < horizon; i += 10) {
        unsigned now = start + i;
        if (!(i % 200)) a.link.host_time = now;
        tick(now);
        CHECK(a.link.node.state != FAULT && b.link.node.state != FAULT);
        CHECK(!(a.bank.mask & ~0xFFu) && !(b.bank.mask & 0xFFu));  // Pin ownership.
        if ((a.bank.mask & 0x0Fu) && (a.bank.mask & 0xF0u) && (b.bank.mask & 0xF00u) &&
            (b.bank.mask & 0xF000u) && (b.bank.mask & 0xF0000u))
            overlap = true;
        for (unsigned ax = 1; ax <= 5; ++ax) {
            unsigned levels = (ax <= 2 ? a.bank.mask : b.bank.mask) >> (4 * (ax - 1)) & 15u;
            if (levels != last[ax]) {
                last[ax] = levels;
                if (levels) {
                    unsigned k = changes[ax] % 8u;
                    // Each board started from coil phase 0 for every axis here.
                    CHECK(levels == masks[steps[ax] < 0 ? (8u - k) % 8u : k]);
                    ++changes[ax];
                }
            }
        }
        if (a.link.node.state == READY) break;
    }
    CHECK(i < horizon && overlap);
    for (unsigned ax = 1; ax <= 5; ++ax) {
        unsigned n = (unsigned)(steps[ax] < 0 ? -steps[ax] : steps[ax]);
        CHECK(changes[ax] == n + 1 && !last[ax]);
    }
    CHECK(a.link.completed && !a.bank.mask && !b.bank.mask && !a.bank.running && !b.bank.running);
    route(controller_stop(&a, ABORTED), start + horizon);
    CHECK(!a.bank.plan && !b.bank.plan);
    return 0;
}

int main(void)
{
    const unsigned pins[][4] = {{4,5,6,7},{8,9,10,13},{4,5,6,7},{8,9,10,13},{14,15,18,2}};
    const int max[] = {64,512,64,512,512};
    const int counts[] = {1,2,3,7,8,9,15,16,17,31,63,64,100,255,511,512};
    CHECK(!axis_pins(0) && !axis_pins(6) && !plan_valid(INT_MIN) && !plan_valid(INT_MAX));
    for (int axis = 1; axis <= 5; ++axis) {
        for (int k = 0; k < 4; ++k) CHECK(axis_pins(axis)[k] == pins[axis-1][k]);
        CHECK(!plan_valid(axis * AXIS_STRIDE + max[axis-1] + 1));
        for (unsigned c = 0; c < sizeof counts / sizeof *counts; ++c) {
            int steps = counts[c];
            if (steps > max[axis-1]) continue;
            int plan = P(axis, steps);
            int rc = test_move(plan);
            if (rc) return rc;
            rc = test_move(-plan);
            if (rc) return rc;
        }
    }
    CHECK(parse_arm("ARM M1 +16") == P(1,16) && parse_arm("ARM M5 -1") == -P(5,1));
    CHECK(parse_arm("ARM M2 +512") == P(2,512) && parse_arm("ARM M3 -64") == -P(3,64));
    CHECK(!parse_arm("ARM M1 +65") && !parse_arm("ARM M5 -513") && !parse_arm("ARM M4 +1000"));
    CHECK(!parse_arm("ARM M2 +0") && !parse_arm("ARM M3 -1x") && !parse_arm("ARM M4 +09"));
    CHECK(!parse_arm("ARM M2 +04096") && !parse_arm("ARM M2 +99999"));
    // Group plan: exactly M6 +1 / M6 -1, every axis, back = exact negation.
    CHECK(parse_arm("ARM M6 +1") == P(6,1) && parse_arm("ARM M6 -1") == -P(6,1));
    CHECK(!parse_arm("ARM M6 +2") && !parse_arm("ARM M7 +1") && !plan_valid(P(6,0)));
    {
        int out[6], back[6];
        plan_steps(P(6,1), out);
        plan_steps(-P(6,1), back);
        for (int ax = 1; ax <= 5; ++ax) CHECK(out[ax] && out[ax] == -back[ax]);
        CHECK(out[1] > 0 && out[3] < 0);              // Arms mirror each other.
        CHECK(out[1] <= 171 && out[1] >= -171);        // Within +/-15 degrees.
        CHECK(out[2] >= -2048 && out[4] >= -2048 && out[5] <= 2048);
        plan_steps(P(3,7), out);
        CHECK(out[3] == 7 && !out[1] && !out[2] && !out[4] && !out[5]);
        plan_steps(P(6,2), out);
        for (int ax = 0; ax < 6; ++ax) CHECK(!out[ax]); // Invalid plans move nothing.
    }
    {
        int rc = test_group(P(6,1));
        if (rc) return rc;
        rc = test_group(-P(6,1));
        if (rc) return rc;
    }
    // Ramp: slow at both ends, fast in the middle, never faster than FAST_MS.
    for (unsigned ax = 1; ax <= 5; ++ax) {
        unsigned fast = axis_fast(ax);
        CHECK(fast == (ax == 5 ? CAM_FAST_MS : FAST_MS) && fast >= FAST_MS && fast <= SLOW_MS);
        CHECK(step_dwell(ax, 0, 100) == SLOW_MS && step_dwell(ax, 100, 0) == SLOW_MS);
        CHECK(step_dwell(ax, 50, 50) == fast);
        CHECK(step_dwell(ax, 4, 96) <= SLOW_MS && step_dwell(ax, 4, 96) >= fast);
        for (unsigned d = 0; d < 40; ++d)
            CHECK(step_dwell(ax, d, 40 - d) >= fast && step_dwell(ax, d, 40 - d) <= SLOW_MS);
    }
    CHECK(jog_timeout(512) > 512 * SLOW_MS);
    CHECK(!parse_arm("ARM M7 +1") && !parse_arm("ARM M0 +1") && !parse_arm("") && !parse_arm("SIM ARM"));
    boot(0);
    CHECK(index_down(&a, 0) && !request_arm(&a, P(1,1), ARM_WINDOW).kind);
    boot(0);
    Packet p = request_arm(&a, P(5,1), 0);
    CHECK(!p.kind); // Partial lift: no down index, no cam motion.
    CHECK(index_down(&a, 0));
    p = request_arm(&a, P(5,1), 0);
    CHECK(p.kind == ARM);
    Packet legacy = {ACK,p.session,p.seq,0};
    CHECK(controller_receive(&a,legacy,0).kind == STOP && !a.down);
    boot(0);
    p = (Packet){ARM,b.link.node.session,2,0};
    CHECK(remote_receive(&b,p,0).kind == ERR && !b.bank.plan);
    boot(0);
    prepare(P(3,16),0);
    p = request_jog(&a,TOKEN,0);
    p.value = P(5,1);
    CHECK(remote_receive(&b,p,0).kind == ERR && !b.bank.running);
    boot(0);
    prepare(P(3,16),0);
    p = request_jog(&a,TOKEN,0);
    CHECK(remote_receive(&b,p,0).kind == ACK); // Drop ACK.
    for (unsigned t = 10; t <= ACK_MS; t += 10) {
        tick(t);
        CHECK(!a.bank.mask && !b.bank.mask);
    }
    CHECK(a.link.node.fault == ACK_LOST && b.link.node.state == FAULT);
    boot(0);
    prepare(P(3,16),0);
    p = request_jog(&a,TOKEN,0);
    route(p,0);
    tick(100);
    tick(200);
    CHECK(b.bank.mask);
    CHECK(remote_receive(&b,p,210).kind == ERR && !b.bank.mask);
    boot(0);
    prepare(P(3,16),0);
    route(request_jog(&a,TOKEN,0),0);
    tick(100);
    tick(200);
    CHECK(b.bank.mask && remote_tick(&b,450).kind == STOP && !b.bank.mask);
    CHECK(controller_tick(&a,450).kind == STOP && !a.down);
    boot(0);
    prepare(P(1,16),0);
    route(request_jog(&a,TOKEN,0),0);
    for (unsigned t = 10; t <= 500; t += 10) tick(t);
    CHECK(a.link.node.fault == HOST_LOST && !a.bank.mask && !b.bank.mask);
    boot(0);
    prepare(P(4,8),0);
    route(request_jog(&a,TOKEN,0),0);
    tick(100);
    tick(200);
    CHECK(b.bank.mask);
    route(controller_stop(&a, ABORTED),210);
    CHECK(!a.bank.mask && !b.bank.mask && !a.down && !a.challenge);

    // Plain keepalives cannot authorize an uncommitted MOVE indefinitely.
    boot(0);
    prepare(P(5,1),0);
    route(request_jog(&a,TOKEN,0),0);
    for (unsigned t = 100; t < LINK_MS; t += 100) {
        Packet poll = {HEART,b.link.node.session,b.link.node.serial + 1,0};
        CHECK(remote_receive(&b,poll,t).kind == STATUS);
        CHECK(!remote_tick(&b,t).kind && !b.bank.mask);
    }
    CHECK(remote_tick(&b,LINK_MS).kind == STOP && !b.bank.mask);

    // A late poll reply cannot rescue an expired lease.
    boot(0);
    prepare(P(1,16),0);
    p = controller_tick(&a,200);
    Packet late = remote_receive(&b,p,200);
    CHECK(controller_receive(&a,late,250).kind == STOP && !a.down);
    CHECK(!request_arm(&a,P(1,16),260).kind);

    // Read-only diagnostics.
    CHECK(classify_pin(1, 1) == SENSE_HIGH && classify_pin(0, 0) == SENSE_LOW);
    CHECK(classify_pin(1, 0) == SENSE_FLOAT && classify_pin(0, 1) == SENSE_CONFLICT);
    CHECK(sense_name(SENSE_FLOAT)[0] == 'F' && sense_name(SENSE_HIGH)[0] == 'H');
    CHECK(sense_name((SenseLevel)9) == sense_name(SENSE_CONFLICT));
    int s[SENSE_SAMPLES], spread = -1;
    for (int i = 0; i < SENSE_SAMPLES; ++i) s[i] = 3000 - i * 7 % 50;
    s[0] = 0;           // Outliers must not move the median or the spread.
    s[1] = 4095;
    int med = median_spread(s, SENSE_SAMPLES, &spread);
    for (int i = 1; i < SENSE_SAMPLES; ++i) CHECK(s[i - 1] <= s[i]);
    CHECK(med == s[16] && med > 2950 && med <= 3000 && spread >= 0 && spread < 50);
    return 0;
}
