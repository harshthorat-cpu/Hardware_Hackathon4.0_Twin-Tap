#include "board_pins.h"
#include "link.h"

// A nonzero exit code identifies the failing source line.
#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)
#define PIN_VALUE(name, gpio) TT_##name,
static const int master[] = { COMMON_PINS(PIN_VALUE) MASTER_PINS(PIN_VALUE) };
static const int slave[] = { COMMON_PINS(PIN_VALUE) SLAVE_PINS(PIN_VALUE) };
#define COUNT(array) (sizeof(array) / sizeof((array)[0]))

static bool unique(const int *pins, unsigned count)
{
    for (unsigned i = 0; i < count; ++i)
        for (unsigned j = 0; j < i; ++j)
            if (pins[i] == pins[j]) return false;
    return true;
}

static unsigned consume(Reader *reader, const char *bytes, Frame *frame)
{
    unsigned frames = 0;
    while (*bytes)
        if (feed(reader, (unsigned char)*bytes++, frame)) ++frames;
    return frames;
}

int main(void)
{
    const int conflict[] = {43, 44, 43};
    CHECK(!unique(conflict, COUNT(conflict)));
    CHECK(unique(master, COUNT(master)));
    CHECK(unique(slave, COUNT(slave)));
    CHECK(TT_UART_TX == 43 && TT_UART_RX == 44);

    Reader r = {0};
    Frame f = {0};
    CHECK(consume(&r, "PING 0000", &f) == 0);
    CHECK(consume(&r, "0001\n", &f) == 1 && !f.pong && f.sequence == 1);
    CHECK(consume(&r, "PING 00000001\nPING 00000001\n", &f) == 2);
    CHECK(consume(&r, "\nPING 0000000Z\nPING 00\nPING abcdef12\n"
                      "PING 11111111\r\nPING 000000001\nPANG 11111111\n"
                      "PING 000PING 00000001\n", &f) == 0);
    CHECK(consume(&r, "PING 0000", &f) == 0);
    CHECK(!feed(&r, 0, &f));
    CHECK(consume(&r, "0000\n", &f) == 0);
    for (int i = 0; i < 4096; ++i) CHECK(!feed(&r, 'A', &f));
    CHECK(consume(&r, "PING 00000001\nPONG AB123456\n", &f) == 1);
    CHECK(f.pong && f.sequence == 0xAB123456u);

    Link link = {0};
    for (unsigned i = 1; i <= 20; ++i) {
        char bytes[FRAME_SIZE];
        encode_frame(bytes, begin_ping(&link));
        for (int j = 0; j < FRAME_SIZE; ++j)
            CHECK(feed(&r, (unsigned char)bytes[j], &f) == (j == FRAME_SIZE - 1));
        CHECK(!f.pong && f.sequence == i && !accept_reply(&link, f));
        CHECK(!accept_reply(&link, (Frame){i - 1, true}));
        f.pong = true;
        encode_frame(bytes, f);
        for (int j = 0; j < FRAME_SIZE; ++j)
            CHECK(feed(&r, (unsigned char)bytes[j], &f) == (j == FRAME_SIZE - 1));
        CHECK(accept_reply(&link, f));
        CHECK(!accept_reply(&link, f) && link.streak == i);
    }
    begin_ping(&link);
    expire_ping(&link);
    CHECK(!accept_reply(&link, (Frame){21, true}) && link.streak == 0);
    begin_ping(&link);
    CHECK(!accept_reply(&link, (Frame){21, true}));
    CHECK(accept_reply(&link, (Frame){22, true}) && link.streak == 1);
    link.sequence = UINT_MAX;
    CHECK(begin_ping(&link).sequence == 0);
    CHECK(accept_reply(&link, (Frame){0, true}));
    return 0;
}
