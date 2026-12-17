// Green and red LEDs, and the buzzer if it is fitted. Patterns play by themselves.
#pragma once

typedef enum {
    SHOW_NOTHING,
    SHOW_PASS,       // green
    SHOW_SHORT,      // fast red
    SHOW_OPEN,       // slow red
    SHOW_UNCERTAIN,  // one long red
} show_t;

void indicator_init(void);
void indicator_show(show_t what);  // replaces whatever is playing. Returns at once
