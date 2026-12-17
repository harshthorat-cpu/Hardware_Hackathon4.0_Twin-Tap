idf_component_register(SRCS "main.c" "console.c" "commands.c" "motor.c" "stop.c"
                            "machine.c" "switches.c" "homing.c" "probe.c" "tips.c"
                            "indicator.c" "pair_test.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_usb_serial_jtag esp_driver_gpio esp_timer esp_adc)
