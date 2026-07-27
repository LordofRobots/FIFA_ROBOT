// ============================================================================
//  motors.h - Brushless ESC outputs (3 drive wheels + 1 spare)
//
//  The ESCs take a standard 1000-2000 us servo pulse, generated with the ESP32
//  LEDC peripheral at ESC_FREQ. Speeds are handled as a signed percentage and
//  converted to microseconds around each motor's centre point, so a value of 0
//  is always "stopped" regardless of trim.
//
//  Outputs stay dead until arm_motors() has walked the ESCs through their
//  arming sequence.
// ============================================================================

#ifndef MOTORS_H
#define MOTORS_H

#include <stdint.h>

// Minimum pulse offset added to any non-zero command, to get past the ESC
// deadband. Also the default value of `bias`.
#define MOTOR_MIN_SPEED 2.0f

// Nominal update rate; motor_tick() is actually driven by the PID task, which
// runs at the same rate (see PID_LOOP_DELAY_HZ).
#define MOTOR_UPDATE_HZ 200
#define MOTOR_UPDATE_MS (1000 / MOTOR_UPDATE_HZ)

// Each step of the arming sequence waits this long.
#define MOTOR_ARMING_DELAY 1000

// IO_PORT slot numbers, not GPIO numbers - indexed into IO_PINS[].
#define MOTOR_LEFT_PIN 6
#define MOTOR_RIGHT_PIN 5
#define MOTOR_BACK_PIN 4
#define GHOST_MOTOR_PIN 7

// LEDC channels. Also used as the motor identifier everywhere in this module.
#define MOTOR_LEFT_CH 1
#define MOTOR_RIGHT_CH 2
#define MOTOR_BACK_CH 3
#define GHOST_MOTOR_CH 4

// Per-motor neutral pulse, in us. Adjust to trim a motor that creeps.
#define MOTOR_LEFT_CENTER 1500
#define MOTOR_RIGHT_CENTER 1500
#define MOTOR_BACK_CENTER 1500
#define GHOST_MOTOR_CENTER 1500

// ESC pulse limits, in us.
#define MOTOR_MAX 2000
#define MOTOR_MIN 1000

#define ESC_FREQ 400.0f
#define ESC_RES 16 // LEDC duty resolution, bits
#define PWM_MAX_DUTY ((1 << ESC_RES) - 1)
#define PERIOD_IN_US ((1000000.0f / ESC_FREQ)) // calculating period in us
#define PWM_CAL_OFFSET_US 0.47f               // Measured output offset, trimmed out

typedef struct
{
    const char *name;
    int channel;
} MotorMap;

// Neutral pulse per motor, in us.
extern float motor_left_cp;
extern float motor_right_cp;
extern float motor_back_cp;
extern float motor_ghost_cp;

// Commanded wheel speeds as a percentage, -100..100. Written by the PID task.
extern volatile float left_speed_goal;
extern volatile float right_speed_goal;
extern volatile float back_speed_goal;

// Pulse offset at 100% speed; "set motor_max_us" caps top speed.
extern float max_motor_speed_us;

extern const uint8_t IO_PINS[];

// False until the arming sequence completes; write_motor() is a no-op until then.
extern volatile bool armed;

// Deadband compensation added to every non-zero command ("set bias").
extern float bias;

// Looks up a LEDC channel by name ("left", "right", "back", "ghost").
int motor_from_string(const char *s);

uint32_t usToDuty(float us);

// Pushes the current *_speed_goal values to the ESCs.
void motor_tick();

void setup_motors();

// Writes a raw pulse width, in us.
void write_motor(int8_t channel, float us);

// Writes a signed percentage, mapped around the motor's centre point.
void write_motor_centered(int8_t channel, float us);

// Starts the (asynchronous) ESC arming sequence.
void arm_motors();

#endif
