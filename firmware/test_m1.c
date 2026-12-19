#include "m1.h"
#include "board_pins.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)

static int test_direction_and_count(void)
{
    Jog j = {0};
    CHECK(!jog_begin(&j, 0, false, 0));
    CHECK(jog_tick(&j, 100, false, 0, 0) == JOG_EXPIRED && !j.mask);
    const unsigned expected[] = {1, 3, 2, 6, 4, 12, 8, 9};
    unsigned phase = 0;
    for (unsigned direction = 0; direction < 2; ++direction) {
        for (unsigned i = 0; i < 8; ++i) {
            unsigned t = ~0u - 100; // Exercise rollover on the first dwell.
            unsigned start = t;
            jog_prepare(&j, 123, t);
            CHECK(!jog_begin(&j, 123, direction != 0, t));
            j.heartbeat = true;
            CHECK(!jog_begin(&j, 122, direction != 0, t));
            CHECK(jog_begin(&j, 123, direction != 0, t));
            CHECK(!jog_begin(&j, 123, direction != 0, t));
            CHECK(!j.mask && j.remaining == M1_COUNT);
            for (unsigned step = 0; step <= M1_COUNT; ++step) {
                unsigned delay = jog_dwell(&j);
                CHECK(delay >= M1_DWELL_MS && delay <= 150);
                t += delay;
                CHECK(jog_tick(&j, t-1, true, 0, 0) == JOG_IDLE);
                CHECK(jog_tick(&j, t, true, 0, 0) == JOG_DRIVE);
                if (step) phase = (phase + (direction ? 7u : 1u)) % 8;
                CHECK(j.mask == expected[phase] && j.remaining == M1_COUNT - step);
                CHECK(jog_tick(&j, t, true, 0, 0) == JOG_IDLE);
            }
            t += jog_dwell(&j);
            CHECK(t - start < M1_WINDOW_MS);
            if (M1_COUNT == 56) CHECK(t - start == 6620);
            CHECK(jog_tick(&j, t-1, true, 0, 0) == JOG_IDLE);
            CHECK(jog_tick(&j, t, true, 0, 0) == JOG_FINISHED);
            CHECK(!j.mask && !j.token && !j.remaining && !j.heartbeat);
            CHECK(jog_tick(&j, t+50, true, 0, 0) == JOG_IDLE && !j.mask);
        }
    }
    return 0;
}

static int test_interruptions(void)
{
    // Interrupt before initial energization, after each output and before release.
    for (unsigned stop = 0; stop <= M1_COUNT + 1; ++stop) {
        for (unsigned fault = 0; fault < 5; ++fault) {
            Jog j = {0};
            jog_prepare(&j, 456, 0);
            j.heartbeat = true;
            CHECK(jog_begin(&j, 456, false, 0));
            unsigned t = 0;
            for (unsigned k = 1; k <= stop; ++k) {
                t += jog_dwell(&j);
                CHECK(jog_tick(&j, t, true, 0, 0) == JOG_DRIVE);
            }
            unsigned phase = j.phase;
            unsigned now = fault == 0 ? M1_WINDOW_MS : t + jog_dwell(&j);
            if (fault == 4) jog_clear(&j);
            else CHECK(jog_tick(&j, now, fault != 1, fault == 2 ? M1_HOST_MS : 0,
                                fault == 3 ? M1_LINK_MS : 0) == JOG_EXPIRED);
            CHECK(j.phase == phase && !j.token && !j.mask && !j.remaining);
            CHECK(jog_tick(&j, now+50, true, 0, 0) == JOG_IDLE && !j.mask);
            CHECK(!jog_begin(&j, 456, false, now+100));
        }
    }
    return 0;
}

int main(void)
{
    CHECK(TT_M1_IN1 == 4 && TT_M1_IN2 == 5 && TT_M1_IN3 == 6 && TT_M1_IN4 == 7);
#ifdef TT_M1_56
    CHECK(M1_COUNT == 56 && M1_WINDOW_MS == 8200);
#elif defined(TT_M1_ELEVEN)
    CHECK(M1_COUNT == 11 && M1_WINDOW_MS == 1600);
#else
    CHECK(M1_COUNT == 1 && M1_WINDOW_MS == 400);
#endif
    CHECK(M1_DWELL_MS == (M1_COUNT == 56 ? 110 : 100));
    int result = test_direction_and_count();
    if (result) return result;
    result = test_interruptions();
    if (result) return result;
    Jog j = {0};
    jog_prepare(&j, 789, 0);
    j.heartbeat = true;
    CHECK(!jog_begin(&j, 789, false, M1_LEASE_MS - M1_WINDOW_MS));
    CHECK(jog_tick(&j, M1_LEASE_MS, true, 0, 0) == JOG_EXPIRED);
    return 0;
}
