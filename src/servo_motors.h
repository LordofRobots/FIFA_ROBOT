
#include <stdint.h>
#include <ESP32Servo.h>

#define MAX_SLOTS 13
extern const uint8_t IO_PINS[];
extern Servo MotorOutput[13];

////////////////////////////////////////////////////////////////////////////////////////////
//                            Motor Config                                                  //
////////////////////////////////////////////////////////////////////////////////////////////
// 1. ENUM TYPES
enum MotorType
{
    NFG,
    MG90_CR,
    MG90_Degree,
    N20Plus,
    STD_SERVO,
    STD_SERVO_CR,
    Victor_SPX,
    Talon_SRX,
    SPARK_MAX,
    CUSTOM
};

// 2. HELPERS
inline bool isSpeedMotor(MotorType t)
{
    switch (t)
    {
    case MG90_CR:
    case STD_SERVO_CR:
    case N20Plus:
    case Victor_SPX:
    case Talon_SRX:
    case SPARK_MAX:
    case CUSTOM:
        return true;
    default:
        return false;
    }
}

inline bool isPositionMotor(MotorType t)
{
    switch (t)
    {
    case MG90_Degree:
    case STD_SERVO:
        return true;
    default:
        return false;
    }
}

// 3. STRUCT
struct MotorTypeConfig
{
    MotorType type;
    float pwmFreq;
    int minPulseUs;
    int maxPulseUs;
    float inputMin;
    float inputMax;
};



void ConfigureMotorOutput(uint8_t slot, MotorType type, int startupPositionDeg = 90);

void MotorSpeed_Set(uint8_t slot, int Speed_value);

void MotorPosition_Set(uint8_t slot, int position_value);
