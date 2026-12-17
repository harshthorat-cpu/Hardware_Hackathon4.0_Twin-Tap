#include "pair_test.h"
#include <inttypes.h>
#include <stdio.h>
#include "config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "indicator.h"
#include "machine.h"
#include "probe.h"

#define ERR_ADC "ADC read failed"

typedef enum { CONNECTED, SEPARATE, UNCLEAR } contact_t;
typedef enum { PASS, SHORT, OPEN, UNCERTAIN } verdict_t;

static const char *const VERDICT_NAME[] = {"PASS", "SHORT", "OPEN", "UNCERTAIN"};

static contact_t contact(int mv)
{
    return mv < LINK_MAX_MV ? CONNECTED : mv > OPEN_MIN_MV ? SEPARATE : UNCLEAR;
}

static verdict_t judge(contact_t c, bool expect_link)
{
    switch (c) {
    case CONNECTED:
        return expect_link ? PASS : SHORT;
    case SEPARATE:
        return expect_link ? OPEN : PASS;
    default:
        return UNCERTAIN;
    }
}

// Raises the bed, measures twice, and lowers it again.
static const char *touch(contact_t *result, int *mv)
{
    const char *error = machine_bed_to(true);
    if (error) {
        return error;
    }
    vTaskDelay(pdMS_TO_TICKS(CONTACT_SETTLE_MS) + 1);
    int first = probe_read_mv(), second = probe_read_mv();

    error = machine_bed_to(false);       // lower the bed before anything else, even if the ADC failed
    if (error) {
        return error;
    }
    int after = probe_read_mv();
    if (first < 0 || second < 0 || after < 0) {
        return ERR_ADC;
    }
    *mv = (first + second) / 2;
    *result = contact(second);
    // A flickering contact, or tips that still read connected with the bed down, prove nothing
    if (contact(first) != contact(second) || contact(after) != SEPARATE) {
        *result = UNCLEAR;
    }
    return NULL;
}

static void show(verdict_t v, bool expect_link)
{
    switch (v) {
    case PASS:
        indicator_show(expect_link ? SHOW_PASS : SHOW_NOTHING);
        break;
    case SHORT:
        indicator_show(SHOW_SHORT);
        break;
    case OPEN:
        indicator_show(SHOW_OPEN);
        break;
    case UNCERTAIN:
        indicator_show(SHOW_UNCERTAIN);
        break;
    }
}

const char *pair_test(bool expect_link, int32_t id)
{
    const machine_t *m = &g_machine;
    if (!m->tips_placed) {
        return "send G0 first";
    }
    if (machine_bed_error()) {
        return machine_bed_error();
    }
    indicator_show(SHOW_NOTHING);

    int before = probe_read_mv();
    if (before < 0) {
        return ERR_ADC;
    }
    if (contact(before) != SEPARATE) {
        return "probe doesn't read open with the bed down, check the tips and wiring";
    }

    int mv = 0, tries = 0;
    verdict_t v;
    do {
        contact_t c = UNCLEAR;
        const char *error = touch(&c, &mv);
        if (error) {
            return error;
        }
        tries++;
        v = judge(c, expect_link);
    } while ((v == OPEN || v == UNCERTAIN) && tries <= RETRIES);

    show(v, expect_link);
    printf("RESULT id=%" PRId32 " x=%.2f y=%.2f u=%.2f v=%.2f expect=%s mv=%d verdict=%s tries=%d bed=DOWN\n",
           id, m->x, m->y, m->u, m->v, expect_link ? "LINK" : "ISO", mv, VERDICT_NAME[v], tries);
    return NULL;
}
