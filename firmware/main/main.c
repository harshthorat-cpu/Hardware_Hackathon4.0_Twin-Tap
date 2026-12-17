#include "commands.h"
#include "config.h"
#include "console.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "indicator.h"
#include "motor.h"
#include "probe.h"
#include "sdkconfig.h"
#include "switches.h"

#if CONFIG_SPIRAM_MODE_OCT || CONFIG_ESPTOOLPY_OCT_FLASH
#error "Octal memory uses GPIO35-37, which TwinTap needs for the home switches and buzzer"
#endif

// Only reads USB, so it is always free to notice a stop.
static void reader_task(void *arg)
{
    static char line[LINE_MAX_CHARS];
    while (true) {
        commands_receive(console_read_line(line, sizeof(line)) < 0 ? NULL : line);
    }
}

// Runs the commands. It waits here while a motor moves.
static void machine_task(void *arg)
{
    while (true) {
        commands_run_next();
    }
}

void app_main(void)
{
    motor_init();      // first, so the pins are set as early as possible
    indicator_init();
    switches_init();
    probe_init();
    console_init();
    commands_init();
    BaseType_t ok = xTaskCreate(machine_task, "machine", 4096, NULL, 5, NULL);
    ok &= xTaskCreate(reader_task, "reader", 4096, NULL, 10, NULL); // higher priority than the machine
    configASSERT(ok == pdPASS);
}
