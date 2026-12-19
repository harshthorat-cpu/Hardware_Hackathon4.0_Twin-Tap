#pragma once
#include <stdbool.h>
#include <limits.h>

_Static_assert(UINT_MAX == 0xFFFFFFFFu, "Sequence numbers require 32-bit unsigned");
enum { FRAME_SIZE = 14 };

typedef struct {
    unsigned sequence;
    bool pong;
} Frame;

typedef struct {
    unsigned count;
    Frame frame;
    bool drop;
} Reader;

static inline void encode_frame(char out[FRAME_SIZE], Frame frame)
{
    out[0] = 'P';
    out[1] = frame.pong ? 'O' : 'I';
    out[2] = 'N';
    out[3] = 'G';
    out[4] = ' ';
    for (int i = 12; i >= 5; --i) {
        out[i] = "0123456789ABCDEF"[frame.sequence & 15u];
        frame.sequence >>= 4;
    }
    out[13] = '\n';
}

// A bad line stays invalid until LF, even if it ends with a valid frame.
static inline bool feed(Reader *r, unsigned char c, Frame *out)
{
    if (c == '\n') {
        bool valid = !r->drop && r->count == FRAME_SIZE - 1;
        if (valid) *out = r->frame;
        r->count = 0;
        r->drop = false;
        return valid;
    }
    if (r->drop) return false;

    unsigned i = r->count++;
    if (i == 0) r->frame.sequence = 0;
    if (i == 1) {
        r->frame.pong = c == 'O';
        r->drop = !r->frame.pong && c != 'I';
    } else if (i < 5) {
        r->drop = c != "PING "[i];
    } else if (i >= FRAME_SIZE - 1) {
        r->drop = true;
    } else {
        unsigned digit;
        if (c >= '0' && c <= '9') digit = c - '0';
        else if (c >= 'A' && c <= 'F') digit = c - 'A' + 10;
        else {
            r->drop = true;
            return false;
        }
        r->frame.sequence = (r->frame.sequence << 4) | digit;
    }
    return false;
}

typedef struct {
    unsigned sequence;
    unsigned streak;
    bool pending;
} Link;

static inline Frame begin_ping(Link *link)
{
    link->pending = true;
    return (Frame){++link->sequence, false};
}

static inline bool accept_reply(Link *link, Frame reply)
{
    if (!link->pending || !reply.pong || reply.sequence != link->sequence)
        return false;
    link->pending = false;
    if (link->streak < UINT_MAX) ++link->streak;
    return true;
}

static inline void expire_ping(Link *link)
{
    link->pending = false;
    link->streak = 0;
}
