#pragma once
#include <stdbool.h>
#include <limits.h>

_Static_assert(UINT_MAX == 0xffffffffu, "32-bit unsigned required");
enum { WIRE_SIZE = 30, STEP_MS = 10,
       POLL_MS = 100, LINK_MS = 500, HOST_MS = 1000, ACK_MS = 250 };
#ifdef TT_FIVE
// Combined firmware: MOVE carries an encoded plan (axis * 4096 + count), not
// a step count. five.c bounds the real count per axis.
enum { MAX_STEPS = 6 * 4096 + 4095, LIMIT = 30000 };
#else
enum { MAX_STEPS = 200, LIMIT = 10000 };
#endif

typedef enum {
    HEART = 'H', STATUS = 'S', ARM = 'A', MOVE = 'M',
    ACK = 'K', DONE = 'D', ERR = 'E', STOP = '!'
} Kind;

typedef struct {
    Kind kind;
    unsigned session, seq;
    int value;
} Packet;

typedef struct {
    unsigned length;
    unsigned char data[WIRE_SIZE];
} Decoder;

typedef enum { MORE, INVALID, RECEIVED } Decode;
unsigned crc16(const unsigned char *bytes, unsigned length);
unsigned encode(Packet packet, unsigned char *bytes);
Decode decode(Decoder *d, unsigned char byte, Packet *out);

typedef enum { SAFE, ARMING, READY, WAIT_ACK, RUNNING, FAULT } State;
typedef enum {
    NO_ERROR, ABORTED, LINK_LOST, HOST_LOST, ACK_LOST, DONE_LOST,
    BAD_SESSION, STALE, BUSY, NOT_ARMED, RANGE, MISMATCH, IO_ERROR
} Fault;

typedef struct {
    State state;
    Fault fault;
    unsigned session, serial, last_link;
    int position, target;
    unsigned step_time;
} Node;

typedef struct {
    Node node;
    bool online, polling, completed;
    unsigned poll_id, poll_time, command, started, host_time;
    int delta;
} Master;

typedef struct {
    Node node;
    unsigned command;
} Slave;

// Zero kind means no transmission. Time arguments are monotonic milliseconds.
Packet master_start(Master *a, unsigned now);
Packet master_arm(Master *a, unsigned now);
Packet master_move(Master *a, int delta, unsigned now);
Packet master_stop(Master *a, Fault why);
Packet master_receive(Master *a, Packet p, unsigned now);
Packet master_tick(Master *a, unsigned now);
void slave_start(Slave *b, unsigned seed);
void slave_stop(Slave *b, Fault why);
Packet slave_receive(Slave *b, Packet p, unsigned now);
Packet slave_tick(Slave *b, unsigned now);
