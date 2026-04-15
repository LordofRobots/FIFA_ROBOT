#include <Bluepad32.h>
#include <ESP32Servo.h>
#include "debug_motors.h"

void debugUpdateMotors(Servo *servo)
{
    static uint32_t lastChange = 0;
    static const uint32_t interval = 500; // 1 second
    static int setting = MIDPOINT;
    static int step = 0;
    uint32_t now = millis();

    if (now - lastChange >= interval)
    {

        lastChange = now;

        // reseting loop
        if (setting >= MAX_US)
        {
            setting = MIDPOINT;
            step = 0;
        }
        else
        {
            setting++;
            step++;
        }

        servo->writeMicroseconds(setting);

        int ticks = servo->readTicks();

        Serial.printf("STEP: %d, MICROSEC: %d, TICKS: %d\n \n", step, setting, ticks);
    }
}

void debugWriteMotors(Servo *servo, int speed)
{
    servo->write(speed);

    int ticks = servo->readTicks();

    int microseconds = servo->readMicroseconds();

    Serial.printf("SPEED: %d, MICROSEC: %d, TICKS: %d\n \n", speed, microseconds, ticks);
}
