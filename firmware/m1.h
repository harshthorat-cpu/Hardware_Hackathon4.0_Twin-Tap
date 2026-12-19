#pragma once
#include <stdbool.h>

// Fixed build profiles. The USB command cannot increase the count.
// Electrical transitions do not measure the actual shaft or box angle.
enum {
#if defined(TT_M1_56) && defined(TT_M1_ELEVEN)
#error "Conflicting M1 profiles"
#elif defined(TT_M1_56)
#define M1_ARM_COMMAND "M1 ARM 56"
    M1_COUNT = 56, M1_WINDOW_MS = 8200, M1_LEASE_MS = 11200,
#elif defined(TT_M1_ELEVEN)
#define M1_ARM_COMMAND "M1 ARM ELEVEN"
    M1_COUNT = 11, M1_WINDOW_MS = 1600,
#else
#define M1_ARM_COMMAND "M1 ARM SINGLE"
    M1_COUNT = 1, M1_WINDOW_MS = 400,
#endif
#ifndef TT_M1_56
    M1_LEASE_MS = 5000,
#endif
    M1_DWELL_MS = M1_COUNT == 56 ? 110 : 100, M1_HOST_MS = 500, M1_LINK_MS = 250
};
_Static_assert((M1_COUNT + 2) * M1_DWELL_MS < M1_WINDOW_MS, "Jog window too short");
_Static_assert(M1_WINDOW_MS < M1_LEASE_MS, "Jog exceeds arm lease");

typedef struct {
    unsigned phase, remaining, mask, changed, started, token, armed_at;
    bool reverse, heartbeat;
} Jog;

typedef enum { JOG_IDLE, JOG_DRIVE, JOG_FINISHED, JOG_EXPIRED } JogEvent;

static inline void jog_clear(Jog *j)
{
    unsigned phase = j->phase;
    *j = (Jog){0};
    j->phase = phase;
}

static inline void jog_prepare(Jog *j, unsigned token, unsigned now)
{
    jog_clear(j);
    j->token = token;
    j->armed_at = now;
}

static inline bool jog_begin(Jog *j, unsigned token, bool reverse, unsigned now)
{
    if (!token || token != j->token || !j->heartbeat ||
        now - j->armed_at >= M1_LEASE_MS - M1_WINDOW_MS) return false;
    j->token = 0;
    j->reverse = reverse;
    j->remaining = M1_COUNT;
    j->changed = now;
    j->started = now;
    return true;
}

// Ramp over the first and last four half-steps on the longer bench jog.
static inline unsigned jog_dwell(const Jog *j)
{
    if (M1_COUNT != 56) return M1_DWELL_MS;
    unsigned applied = M1_COUNT - j->remaining;
    unsigned edge = applied < j->remaining ? applied : j->remaining;
    return M1_DWELL_MS + (edge < 4 ? (4 - edge) * 10 : 0);
}

static inline JogEvent jog_tick(Jog *j, unsigned now, bool ready,
                                unsigned host_age, unsigned link_age)
{
    static const unsigned masks[] = {1, 3, 2, 6, 4, 12, 8, 9};
    if (!ready || host_age >= M1_HOST_MS || link_age >= M1_LINK_MS ||
        now - j->armed_at >= M1_LEASE_MS ||
        ((j->remaining || j->mask) && now - j->started >= M1_WINDOW_MS)) {
        jog_clear(j);
        return JOG_EXPIRED;
    }
    if ((!j->remaining && !j->mask) || now - j->changed < jog_dwell(j))
        return JOG_IDLE;
    if (!j->remaining) {
        jog_clear(j);
        return JOG_FINISHED;
    }
    // Establish the previous phase before making one adjacent transition.
    // Initial energization can itself move a rotor whose position is unknown.
    j->changed = now;
    if (!j->mask) {
        j->mask = masks[j->phase];
        return JOG_DRIVE;
    }
    j->phase = (j->phase + (j->reverse ? 7u : 1u)) & 7u;
    j->mask = masks[j->phase];
    --j->remaining;
    return JOG_DRIVE;
}
