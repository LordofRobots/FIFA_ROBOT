
#include <ESP32Servo.h> // Servo PWM Core
#include "servo_motors.h"

////////////////////////////////////////////////////////////////////////////////////////////
//                               Servo/ Motor Config                                      //
////////////////////////////////////////////////////////////////////////////////////////////

//--- Configure motors function --- //
MotorType motorTypeBySlot[MAX_SLOTS] = {NFG};

// 4. CONFIG TABLE
MotorTypeConfig motorTypeConfigs[] = {
    {NFG, 50, 1000, 2000, -100, 100},
    {N20Plus, 50, 1000, 2000, -100, 100},
    {Victor_SPX, 50, 1000, 2000, -100, 100},
    {Talon_SRX, 50, 1000, 2000, -100, 100},
    {SPARK_MAX, 50, 1000, 2000, -100, 100},
    {MG90_CR, 50, 500, 2500, -100, 100},
    {MG90_Degree, 50, 500, 2500, 0, 180},
    {STD_SERVO, 50, 500, 2500, 0, 180},
    {STD_SERVO_CR, 50, 500, 2500, -100, 100},
    {CUSTOM, 50, 1000, 2000, -100, 100},
};

void ConfigureMotorOutput(uint8_t slot, MotorType type, int startupPositionDeg)
{
    if (slot == 0 || slot >= MAX_SLOTS)
        return;

    for (auto &cfg : motorTypeConfigs)
    {
        if (cfg.type == type)
        {
            motorTypeBySlot[slot] = type;

            uint8_t pin = IO_PINS[slot];
            pinMode(pin, OUTPUT);

            MotorOutput[slot].setPeriodHertz(cfg.pwmFreq);
            MotorOutput[slot].attach(pin, cfg.minPulseUs, cfg.maxPulseUs);
            MotorOutput[slot].writeMicroseconds(1500);

            Serial.printf(
                "Motor slot %d configured on pin %d as type %d: freq=%.1f Hz, pulse=%d-%d us, start=%d deg\n",
                slot, pin, type, cfg.pwmFreq, cfg.minPulseUs, cfg.maxPulseUs, startupPositionDeg);
            return;
        }
    }

    Serial.printf("ERROR: No config found for slot %d type %d\n", slot, type);
}

// Control a motor's SPEED on slot # using value between -100 to 100 where -# is inverted direction ti +#
void MotorSpeed_Set(uint8_t slot, int Speed_value)
{
    if (slot >= MAX_SLOTS || slot == 0)
        return;
    MotorType t = motorTypeBySlot[slot];
    if (!isSpeedMotor(t))
        return; // skip invalid slot/type

    // int angle = constrain(map(Speed_value, -100, 100, 0, 180), 0, 180);

    float tmp = (Speed_value - (-100.0f)) * (180.0f / 200.0f);
    int angle = (int)roundf(tmp);
    angle = constrain(angle, 0, 180);

    // Serial.printf("WRITING TO MOTOR: %d\n", angle);

    int ticks = MotorOutput[slot].readTicks();

    int microseconds = MotorOutput[slot].readMicroseconds();

    // Serial.printf("SPEED: %d, MICROSEC: %d, TICKS: %d\n \n", Speed_value, microseconds, ticks);

    MotorOutput[slot].write(angle);
}

// Control a servo on POSITIONslot # using value between -100 to 100 where -# is inverted direction ti +#
void MotorPosition_Set(uint8_t slot, int position_value)
{
    if (slot >= MAX_SLOTS || slot == 0)
        return;
    MotorType t = motorTypeBySlot[slot];
    if (!isPositionMotor(t))
        return; // skip invalid slot/type
    MotorOutput[slot].write(constrain(position_value, 0, 180));
}