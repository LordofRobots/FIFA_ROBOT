#ifndef DEBUG_MOTORS_H
#define DEBUG_MOTORS_H

#include <ESP32Servo.h>

#define MIDPOINT 1484
#define MAX_US 1718

void debugUpdateMotors(Servo *servo);

void debugWriteMotors(Servo *servo, int speed);

#endif