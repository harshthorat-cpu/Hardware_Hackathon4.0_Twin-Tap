#include "protocol.h"

// Standalone host executable. The exit code is the failing source line.
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)

static int check_wire(void)
{
    CHECK(crc16((const unsigned char *)"123456789", 9) == 0x29b1);
    unsigned char bytes[WIRE_SIZE];
    Decoder d = {0};
    Packet in = {MOVE, 0x1234ABCDu, UINT_MAX, -50}, out;
    CHECK(encode(in, bytes) == WIRE_SIZE);
    for (unsigned i = 0; i < WIRE_SIZE - 1; ++i)
        CHECK(decode(&d, bytes[i], &out) == MORE);
    CHECK(decode(&d, '\n', &out) == RECEIVED);
    CHECK(out.kind == MOVE && out.session == in.session && out.seq == in.seq && out.value == -50);
    for (unsigned bit = 0; bit < 29 * 8; ++bit) {
        bytes[bit / 8] ^= (unsigned char)(1u << (bit % 8));
        for (unsigned i = 0; i < WIRE_SIZE; ++i)
            CHECK(decode(&d, bytes[i], &out) != RECEIVED || out.kind == STOP);
        bytes[bit / 8] ^= (unsigned char)(1u << (bit % 8));
    }
    for (int i = 0; i < 4096; ++i) CHECK(decode(&d, 'A', &out) == MORE);
    CHECK(decode(&d, '\n', &out) == INVALID);
    CHECK(decode(&d, 'M', &out) == MORE);
    CHECK(decode(&d, '!', &out) == RECEIVED && out.kind == STOP);
    CHECK(encode(out, bytes) == 1 && bytes[0] == '!');
    in.value = INT_MIN;
    encode(in, bytes);
    for (unsigned i = 0; i < WIRE_SIZE; ++i) decode(&d, bytes[i], &out);
    CHECK(out.value == INT_MIN && out.kind == MOVE);
    return 0;
}

static Master a;
static Slave b;

// Exercise the wire codec in both directions, including the startup STOP.
static Packet wire(Packet p)
{
    Decoder d = {0};
    Packet result = {0};
    unsigned char bytes[WIRE_SIZE];
    unsigned length = encode(p, bytes);
    for (unsigned i = 0; i < length; ++i) decode(&d, bytes[i], &result);
    return result;
}

static void deliver(Packet p, unsigned now)
{
    if (!p.kind) return;
    Packet reply = slave_receive(&b, wire(p), now);
    if (reply.kind) {
        Packet stop = master_receive(&a, wire(reply), now);
        if (stop.kind) slave_receive(&b, wire(stop), now);
    }
}

static void boot(unsigned now)
{
    slave_start(&b, 123);
    deliver(master_start(&a, now), now);
    deliver(master_tick(&a, now), now);
}

static void arm(unsigned now)
{
    boot(now);
    deliver(master_arm(&a, now), now);
}

static void simulate(unsigned start, unsigned duration, bool drop_done, bool host)
{
    for (unsigned i = 10; i <= duration; i += 10) {
        unsigned now = start + i;
        if (host && i % 300 == 0) a.host_time = now;
        deliver(master_tick(&a, now), now);
        Packet reply = slave_tick(&b, now);
        if (reply.kind && !(drop_done && reply.kind == DONE))
            deliver(master_receive(&a, wire(reply), now), now);
    }
}

int main(void)
{
    int rc = check_wire();
    if (rc) return rc;
    boot(0);
    CHECK(a.online && a.node.state == SAFE && b.node.state != READY);
    CHECK(!master_move(&a, 1, 0).kind);
    Packet forged = {MOVE, b.node.session, 2, 20};
    CHECK(slave_receive(&b, forged, 0).value == NOT_ARMED);

    arm(0);
    CHECK(a.node.state == READY && b.node.state == READY);
    CHECK(!master_move(&a, 0, 0).kind && !master_move(&a, INT_MIN, 0).kind);
    CHECK(!master_move(&a, MAX_STEPS + 1, 0).kind);
    Packet move = master_move(&a, -50, 0);
    CHECK(!master_move(&a, 1, 0).kind);
    Packet ack = slave_receive(&b, move, 0);
    CHECK(ack.kind == ACK && a.node.state == WAIT_ACK && b.node.position == 0);
    Packet stale = ack;
    --stale.seq;
    master_receive(&a, stale, 1);
    CHECK(a.node.state == WAIT_ACK);
    master_receive(&a, ack, 2);
    CHECK(a.node.state == RUNNING && !a.completed);
    simulate(0, 490, false, true);
    CHECK(a.node.state == RUNNING && b.node.position == -49);
    simulate(490, 30, false, true);
    CHECK(a.node.state == READY && b.node.state == READY);
    CHECK(a.node.position == -50 && b.node.position == -50);
    CHECK(slave_receive(&b, move, 530).value == STALE);
    CHECK(b.node.state == FAULT && !slave_tick(&b, 550).kind);

    arm(0);
    move = master_move(&a, 20, 0);
    deliver(move, 0);
    CHECK(slave_receive(&b, move, 1).value == STALE && b.node.state == FAULT);
    arm(0);
    deliver(master_move(&a, 50, 0), 0);
    forged = (Packet){MOVE, b.node.session, b.node.serial + 1, 5};
    CHECK(slave_receive(&b, forged, 10).value == BUSY);
    arm(0);
    forged = (Packet){MOVE, b.node.session, b.node.serial + 1, INT_MAX};
    CHECK(slave_receive(&b, forged, 0).value == RANGE);

    arm(0);
    move = master_move(&a, 200, 0);
    ack = slave_receive(&b, move, 0);
    deliver(master_receive(&a, ack, ACK_MS), ACK_MS);
    CHECK(a.node.fault == ACK_LOST && b.node.state == FAULT);
    CHECK(!master_move(&a, 10, 260).kind);
    simulate(260, 500, false, true);
    CHECK(a.online && a.node.state == FAULT && b.node.state == FAULT);
    deliver(master_arm(&a, 770), 770);
    CHECK(a.node.state == READY && b.node.position == 0);
    CHECK(slave_receive(&b, move, 780).value == BAD_SESSION);

    arm(0);
    deliver(master_move(&a, 100, 0), 0);
    simulate(0, 2600, true, true);
    CHECK(a.node.fault == DONE_LOST && b.node.state == FAULT);
    arm(0);
    deliver(master_move(&a, 200, 0), 0);
    simulate(0, HOST_MS, false, false);
    CHECK(a.node.fault == HOST_LOST && b.node.state == FAULT);
    arm(0);
    deliver(master_move(&a, 200, 0), 0);
    CHECK(slave_tick(&b, LINK_MS).kind == ERR && b.node.fault == LINK_LOST);
    CHECK(master_tick(&a, LINK_MS).kind == STOP && a.node.fault == LINK_LOST);
    CHECK(a.node.position == 0 && b.node.position == 0);

    // B-to-A outage. A cannot infer completion and its priority STOP reaches B.
    arm(0);
    deliver(master_move(&a, 200, 0), 0);
    for (unsigned t = POLL_MS; t < LINK_MS; t += POLL_MS) {
        CHECK(slave_receive(&b, master_tick(&a, t), t).kind == STATUS);
        CHECK(!slave_tick(&b, t).kind);
    }
    deliver(master_tick(&a, LINK_MS), LINK_MS);
    CHECK(a.node.fault == LINK_LOST && b.node.fault == ABORTED);
    simulate(LINK_MS, 300, false, true);
    CHECK(a.online && a.node.state == FAULT && b.node.state == FAULT);

    // A-to-B outage drops STOP too. B must independently time out.
    arm(0);
    deliver(master_move(&a, 200, 0), 0);
    CHECK(master_stop(&a, ABORTED).kind == STOP);
    CHECK(!slave_tick(&b, LINK_MS - 1).kind);
    CHECK(slave_tick(&b, LINK_MS).kind == ERR);
    CHECK(b.node.state == FAULT && b.node.fault == LINK_LOST);

    arm(0);
    move = master_move(&a, 50, 0);
    deliver(move, 0);
    Packet wrong = {DONE, move.session, move.seq, 49};
    deliver(master_receive(&a, wrong, 50), 50);
    CHECK(a.node.fault == MISMATCH && b.node.state == FAULT);

    // A heartbeat replay cannot extend the lease.
    arm(0);
    Packet poll = master_tick(&a, POLL_MS);
    Packet status = slave_receive(&b, poll, POLL_MS);
    master_receive(&a, status, POLL_MS);
    master_receive(&a, status, 450);
    CHECK(master_tick(&a, POLL_MS + LINK_MS).kind == STOP);
    CHECK(a.node.fault == LINK_LOST);

    arm(0);
    deliver(master_move(&a, 50, 0), 0);
    simulate(0, 100, false, true);
    CHECK(b.node.position == 10);
    deliver(master_stop(&a, ABORTED), 100);
    CHECK(a.node.state == FAULT && b.node.state == FAULT);
    CHECK(!slave_tick(&b, 500).kind && !master_move(&a, 1, 501).kind);
    arm(0);
    deliver(master_move(&a, 50, 0), 0);
    slave_start(&b, 987);
    deliver(master_tick(&a, 100), 100);
    CHECK(a.node.fault == BAD_SESSION && b.node.state == FAULT);
    arm(0);
    deliver(master_move(&a, 50, 0), 0);
    deliver(master_start(&a, 50), 50);
    CHECK(a.node.state == SAFE && b.node.state == FAULT);

    arm(UINT_MAX - 100);
    deliver(master_move(&a, 200, UINT_MAX - 100), UINT_MAX - 100);
    simulate(UINT_MAX - 100, 2020, false, true);
    CHECK(a.node.position == 200 && b.node.position == 200 && a.node.state == READY);
    a.node.serial = UINT_MAX;
    CHECK(master_move(&a, 10, 1920).kind == STOP && a.node.fault == STALE);
    return 0;
}
