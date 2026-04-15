#include "imu.h"
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <Arduino.h>
#include <ESP32PWM.h>

BNO08x myIMU;

volatile bool imuInterrupt = false;

void IRAM_ATTR onIMUInterrupt()
{
    imuInterrupt = true;
}

void imu_setup()
{

    Serial.println();
    Serial.println("BNO08x Read Example");

    if (myIMU.beginSPI(BNO08X_CS, BNO08X_INT, BNO08X_RST) == false)
    {
        Serial.println("BNO08x not detected. Check your jumpers and the hookup guide. Freezing...");
        // while (1)
        //     ;
    }
    Serial.println("BNO08x found!");
}

void imu_setReports()
{
    Serial.println("Setting desired reports");
    if (myIMU.enableRotationVector() == true)
    {
        Serial.println(F("Rotation vector enabled"));
        Serial.println(F("Output in form i, j, k, real, accuracy"));
    }
    else
    {
        Serial.println("Could not enable rotation vector");
    }
    delay(100); // This delay allows enough time for the BNO086 to accept the new
                // configuration and clear its reset status
}

void imu_check_reset()
{
    if (myIMU.wasReset())
    {
        printResetReasonName(myIMU.getResetReason());
        Serial.print("sensor was reset ");
        imu_setReports();
    }
}

void imu_start_spi()
{
    // setting
    myIMU.hardwareReset();
}

void printResetReasonName(byte resetReasonNumber)
{
    if (resetReasonNumber == 1)
        Serial.print("POR");
    else if (resetReasonNumber == 2)
        Serial.print("Internal reset");
    else if (resetReasonNumber == 3)
        Serial.print("Watchdog");
    else if (resetReasonNumber == 4)
        Serial.print("External reset");
    else if (resetReasonNumber == 5)
        Serial.print("Other");
}

void imu_print_data()
{
    myIMU.getSensorEvent();

    if (myIMU.getSensorEvent() == true)
    {

        // is it the correct sensor data we want?
        if (myIMU.getSensorEventID() == SENSOR_REPORTID_ROTATION_VECTOR)
        {

            float quatI = myIMU.getQuatI();
            float quatJ = myIMU.getQuatJ();
            float quatK = myIMU.getQuatK();
            float quatReal = myIMU.getQuatReal();
            float quatRadianAccuracy = myIMU.getQuatRadianAccuracy();

            // Serial.print(quatI, 2);
            // Serial.print(F(","));
            // Serial.print(quatJ, 2);
            // Serial.print(F(","));
            // Serial.print(quatK, 2);
            // Serial.print(F(","));
            // Serial.print(quatReal, 2);
            // Serial.print(F(","));
            // Serial.print(quatRadianAccuracy, 2);

            // Serial.println();

            float yaw = atan2(2.0f * (quatReal * quatK + quatI * quatJ),
                              1.0f - 2.0f * (quatJ * quatJ + quatK * quatK));
            yaw = yaw * 180.0f / PI; // convert to degrees

            // Serial.println();

            uint32_t now = millis();

            Serial.printf("TIME: %d, YAW: %f \n", now, yaw);
        }
    }
}