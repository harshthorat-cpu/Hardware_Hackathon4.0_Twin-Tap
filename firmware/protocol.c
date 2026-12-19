#include "protocol.h"

static const Packet none = {0};

static bool active(State state)
{
    return state != SAFE && state != FAULT;
}

static bool allowed(int position, int delta)
{
    return delta != 0 && delta >= -MAX_STEPS && delta <= MAX_STEPS &&
           position + delta >= -LIMIT && position + delta <= LIMIT;
}

#ifndef TT_FIVE
// Simulated coordinates only. No GPIO or motor driver interface exists here.
static void advance(Node *n, unsigned now)
{
    while (n->position != n->target && now - n->step_time >= STEP_MS) {
        n->position += n->position < n->target ? 1 : -1;
        n->step_time += STEP_MS;
    }
}

#else
// The combined driver signals completion only after the physical step sequence.
// Never advance these transactions with the simulator's elapsed-time model.
static void advance(Node *n, unsigned now)
{
    (void)n;
    (void)now;
}
#endif

void slave_start(Slave *b, unsigned seed)
{
    *b = (Slave){0};
    b->node.session = seed ? seed : 1;
}

void slave_stop(Slave *b, Fault why)
{
    // Retire the entire command history, even if STOP interrupted a frame.
    slave_start(b, b->node.session + 1);
    b->node.state = FAULT;
    b->node.fault = why;
}

static Packet reject(Slave *b, Packet p, Fault why)
{
    if (active(b->node.state)) slave_stop(b, why);
    return (Packet){ERR, p.session, p.seq, (int)why};
}

static bool slave_expired(Slave *b, unsigned now)
{
    if (b->node.serial && now - b->node.last_link >= LINK_MS) {
        slave_stop(b, LINK_LOST);
        return true;
    }
    return false;
}

Packet slave_receive(Slave *b, Packet p, unsigned now)
{
    Node *n = &b->node;
    if (p.kind == STOP) {
        slave_stop(b, ABORTED);
        return none;
    }
    slave_expired(b, now);
    if (p.kind != HEART && p.kind != ARM && p.kind != MOVE) return none;
    if (p.kind == HEART && !p.session && !active(n->state)) {
        // Discovery grants no permission to execute a move.
        return (Packet){STATUS, n->session, p.seq, (int)n->state};
    }
    if (p.session != n->session) return reject(b, p, BAD_SESSION);
    if (!p.seq || p.seq <= n->serial) return reject(b, p, STALE);
    n->serial = p.seq;
    if (p.kind == HEART) {
        if (p.value) return reject(b, p, MISMATCH);
        n->last_link = now;
        return (Packet){STATUS, n->session, p.seq, (int)n->state};
    }
    if (p.kind == ARM) {
        if (active(n->state)) return reject(b, p, BUSY);
        if (p.value) return reject(b, p, RANGE);
        n->last_link = now;
        n->state = READY;
        n->fault = NO_ERROR;
        n->position = n->target = 0;
        return (Packet){ACK, n->session, p.seq, 0};
    }
    if (n->state != READY)
        return reject(b, p, active(n->state) ? BUSY : NOT_ARMED);
    if (!allowed(n->position, p.value)) return reject(b, p, RANGE);
    n->state = RUNNING;
    n->target = n->position + p.value;
    n->step_time = now;
    b->command = p.seq;
    return (Packet){ACK, n->session, p.seq, p.value};
}

Packet slave_tick(Slave *b, unsigned now)
{
    Node *n = &b->node;
    unsigned session = n->session;
    if (slave_expired(b, now))
        return (Packet){ERR, session, b->command, LINK_LOST};
    if (n->state != RUNNING) return none;
    advance(n, now);
    if (n->position != n->target) return none;
    n->state = READY;
    return (Packet){DONE, n->session, b->command, n->position};
}

Packet master_start(Master *a, unsigned now)
{
    *a = (Master){0};
    a->poll_time = now - POLL_MS;
    return (Packet){STOP, 0, 0, 0};
}

Packet master_stop(Master *a, Fault why)
{
    a->node.state = FAULT;
    a->node.fault = why;
    a->node.position = a->node.target = 0;
    a->node.session = 0;
    a->online = a->polling = a->completed = false;
    return (Packet){STOP, 0, 0, 0};
}

static Packet issue(Master *a, Kind kind, int value)
{
    if (a->node.serial == UINT_MAX) {
        a->node.serial = 0;
        return master_stop(a, STALE);
    }
    return (Packet){kind, a->node.session, ++a->node.serial, value};
}

// Check deadlines before processing traffic so late packets cannot revive a lease.
static Fault expired(const Master *a, unsigned now)
{
    State s = a->node.state;
    if (a->online && now - a->node.last_link >= LINK_MS) return LINK_LOST;
    if (active(s) && now - a->host_time >= HOST_MS) return HOST_LOST;
    if ((s == ARMING || s == WAIT_ACK) && now - a->started >= ACK_MS)
        return ACK_LOST;
    if (s == RUNNING && now - a->started >= MAX_STEPS * STEP_MS + LINK_MS)
        return DONE_LOST;
    return NO_ERROR;
}

Packet master_arm(Master *a, unsigned now)
{
    if (!a->online || active(a->node.state) || expired(a, now)) return none;
    a->command = a->node.serial + 1;
    a->started = a->host_time = now;
    a->node.state = ARMING;
    a->delta = 0;
    return issue(a, ARM, 0);
}

Packet master_move(Master *a, int delta, unsigned now)
{
    Fault why = expired(a, now);
    if (why) return master_stop(a, why);
    if (a->node.state != READY || !allowed(a->node.position, delta)) return none;
    a->command = a->node.serial + 1;
    a->started = now;
    a->node.state = WAIT_ACK;
    a->delta = delta;
    a->completed = false;
    return issue(a, MOVE, delta);
}

Packet master_receive(Master *a, Packet p, unsigned now)
{
    Node *n = &a->node;
    if (p.kind == STOP) return master_stop(a, ABORTED);
    Fault why = expired(a, now);
    if (why) return master_stop(a, why);
    if (p.kind == STATUS && a->polling && p.seq == a->poll_id && p.session) {
        a->polling = false;
        if (now - a->poll_time >= POLL_MS) return none;
        if (n->session && n->session != p.session) return master_stop(a, BAD_SESSION);
        bool remote_active = p.value == READY || p.value == RUNNING;
        if (!remote_active && p.value != SAFE && p.value != FAULT)
            return master_stop(a, MISMATCH);
        if (a->node.state != ARMING && active(n->state) != remote_active)
            return master_stop(a, MISMATCH);
        n->session = p.session;
        n->last_link = now;
        a->online = true;
        return none;
    }
    if (!n->session || p.session != n->session) return none;
    if (p.kind == ERR && (p.seq == a->command || p.seq == a->poll_id))
        return master_stop(a, p.value > 0 && p.value <= IO_ERROR ? (Fault)p.value : MISMATCH);
    if (p.seq != a->command) return none;
    if (p.kind == ACK && (n->state == ARMING || n->state == WAIT_ACK)) {
        if (p.value != a->delta) return master_stop(a, MISMATCH);
        if (n->state == ARMING) {
            n->state = READY;
            n->fault = NO_ERROR;
        } else {
            n->target = n->position + a->delta;
            n->step_time = now;
            n->state = RUNNING;
        }
    } else if (p.kind == DONE && n->state == RUNNING) {
        if (p.value != n->target) return master_stop(a, MISMATCH);
        a->completed = true;
    }
    return none;
}

Packet master_tick(Master *a, unsigned now)
{
    Fault why = expired(a, now);
    if (why) return master_stop(a, why);
    Node *n = &a->node;
    if (n->state == RUNNING) {
        advance(n, now);
        if (a->completed && n->position == n->target) n->state = READY;
    }
    if (now - a->poll_time < POLL_MS) return none;
    a->poll_time = now;
    a->polling = true;
    a->poll_id = n->serial + 1;
    return issue(a, HEART, 0);
}
