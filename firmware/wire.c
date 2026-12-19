#include "protocol.h"

// CRC-16/CCITT-FALSE. The raw stop byte never appears in a normal frame.
unsigned crc16(const unsigned char *bytes, unsigned length)
{
    unsigned crc = 0xffff;
    while (length--) {
        crc ^= (unsigned)*bytes++ << 8;
        for (int bit = 0; bit < 8; ++bit)
            crc = ((crc << 1) ^ ((crc & 0x8000) ? 0x1021u : 0u)) & 0xffff;
    }
    return crc;
}

static void hex(unsigned char *dst, unsigned value, int count)
{
    while (count) {
        dst[--count] = (unsigned char)"0123456789ABCDEF"[value & 15u];
        value >>= 4;
    }
}

unsigned encode(Packet p, unsigned char *bytes)
{
    bytes[0] = (unsigned char)p.kind;
    if (p.kind == STOP) return 1;
    hex(bytes + 1, p.session, 8);
    hex(bytes + 9, p.seq, 8);
    hex(bytes + 17, (unsigned)p.value, 8);
    hex(bytes + 25, crc16(bytes, 25), 4);
    bytes[29] = '\n';
    return WIRE_SIZE;
}

Decode decode(Decoder *d, unsigned char byte, Packet *out)
{
    if (byte == '!') {
        d->length = 0;
        *out = (Packet){STOP, 0, 0, 0};
        return RECEIVED;
    }
    if (byte != '\n') {
        if (d->length < WIRE_SIZE) d->data[d->length++] = byte;
        return MORE;
    }
    unsigned length = d->length;
    d->length = 0;
    if (length != WIRE_SIZE - 1) return INVALID;
    Kind kind = (Kind)d->data[0];
    switch (kind) {
    case HEART: case STATUS: case ARM: case MOVE: case ACK: case DONE: case ERR:
        break;
    default: return INVALID;
    }
    unsigned fields[4] = {0};
    for (unsigned i = 1; i < length; ++i) {
        unsigned c = d->data[i], digit;
        if (c >= '0' && c <= '9') digit = c - '0';
        else if (c >= 'A' && c <= 'F') digit = c - 'A' + 10;
        else return INVALID;
        unsigned *v = &fields[(i - 1) / 8];
        *v = (*v << 4) | digit;
    }
    if (fields[3] != crc16(d->data, 25)) return INVALID;
    int value = fields[2] <= INT_MAX ? (int)fields[2] : -1 - (int)~fields[2];
    *out = (Packet){kind, fields[0], fields[1], value};
    return RECEIVED;
}
