#pragma once
#include <stdbool.h>
#include <stdint.h>
#define LINE 128
typedef struct {
    int low, high;
} Calibration;
void execute(char *line);
void trip(const char *reason);
void start_controller(void);
bool plan(double x, double y, double u, double v, int out[4]);
/* Hardware binding. wait_ms services stop, heartbeat and serial flow control. */
bool wait_ms(int ms);
void drive(int motor, int mask);
int limit_pin(int side);
int adc_raw(void);
void indicate(bool green, bool red, bool beep);
bool storage(Calibration *cal, bool save);
void reply(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
