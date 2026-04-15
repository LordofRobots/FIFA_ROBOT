#ifndef MOTORS_H
#define MOTORS_H

#include <ESP32PWM.h>

#define MOTOR_FRONT_LEFT 4
#define MOTOR_FRONT_RIGHT 5
#define MOTOR_BACK 7
// #define MOTOR_DEBUG 5

#define ESC_FREQ 50 // 50Hz = 20ms period
#define ESC_RES 16  // 16-bit = 65535 ticks per 20ms

extern const uint8_t IO_PINS[];

uint32_t usToTicks(int us);

void writeESC(ESP32PWM &esc, int us);

void motors_setup();

#endif