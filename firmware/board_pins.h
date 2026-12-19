#pragma once

// Each entry is a reservation. Only UART1 is configured by the diagnostic.
#define COMMON_PINS(X) \
    X(AVOID, 1) X(UART_TX, 43) X(UART_RX, 44) X(USB_DM, 19) X(USB_DP, 20)

#define MASTER_PINS(X) \
    X(M1_IN1, 4) X(M1_IN2, 5) X(M1_IN3, 6) X(M1_IN4, 7) \
    X(M2_IN1, 8) X(M2_IN2, 9) X(M2_IN3, 10) X(M2_IN4, 13) \
    X(ADC1_CH1, 2) X(LEFT_STOP, 14) X(RIGHT_STOP, 15) \
    X(BUZZER, 18)

#define SLAVE_PINS(X) \
    X(M3_IN1, 4) X(M3_IN2, 5) X(M3_IN3, 6) X(M3_IN4, 7) \
    X(M4_IN1, 8) X(M4_IN2, 9) X(M4_IN3, 10) X(M4_IN4, 13) \
    X(M5_IN1, 14) X(M5_IN2, 15) X(M5_IN3, 18) X(M5_IN4, 2) \
    X(LCD_SCK, 35) X(LCD_MOSI, 36) X(LCD_CS, 21) X(LCD_DC, 12) \
    X(LCD_RESET, 42) X(LCD_BACKLIGHT, 41) X(NEOPIXEL, 33)

#define PIN_ENUM(name, gpio) TT_##name = gpio,
enum { COMMON_PINS(PIN_ENUM) MASTER_PINS(PIN_ENUM) SLAVE_PINS(PIN_ENUM) };
#undef PIN_ENUM
