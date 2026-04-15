#include "motors.h"
#include "Arduino.h"
#include "ESP32PWM.h"

ESP32PWM esc1, esc2, esc3, esc_d;

uint32_t usToTicks(int us)
{
    return (uint32_t)((us / 20000.0f) * 65535.0f);
}

void writeESC(ESP32PWM &esc, int us)
{
    us = constrain(us, 500, 2500);
    esc.write(usToTicks(us));
}

void motors_setup()
{
    // Attach after other libs have initialized so we can pick free channels
    esc1.attachPin(IO_PINS[MOTOR_BACK], 50, 16);
    esc2.attachPin(IO_PINS[MOTOR_FRONT_LEFT], 50, 16);
    esc3.attachPin(IO_PINS[MOTOR_FRONT_RIGHT], 50, 16);
    // esc_d.attachPin(IO_PINS[MOTOR_DEBUG], 50, 16);

    Serial.printf("ESC1 channel: %d\n", esc1.getChannel());
    Serial.printf("ESC2 channel: %d\n", esc2.getChannel());
    Serial.printf("ESC3 channel: %d\n", esc3.getChannel());
    Serial.printf("ESC_D channel: %d\n", esc_d.getChannel());

    writeESC(esc1, 1800);
    writeESC(esc2, 1485);
    writeESC(esc3, 1485);
    writeESC(esc_d, 1700);
}


void omni_logic()
{
    
}