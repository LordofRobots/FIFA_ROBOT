// ============================================================================
//  pid.h - Heading-hold controller
//
//  A yaw PID whose setpoint is moved by the right stick: pushing the stick
//  slews the target heading, releasing it locks the heading in. Because the
//  robot keeps spinning after the stick is released, the lock-in point is
//  extrapolated from the recent yaw rate (see pid_update_setpoint).
//
//  The integral and derivative terms come from sliding windows of recent error
//  rather than a running sum, which keeps them bounded and easy to reset.
// ============================================================================

#ifndef PID_H
#define PID_H

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Default gains, live-tunable with "set pid P|I|D <value>".
#define KP 6.0f
#define KI 0.0f
#define KD 0.25f

#define PID_BUFFER_MAX 128

#define PID_LOOP_DELAY_HZ 200
#define PID_LOOP_DELAY_MS (1000 / PID_LOOP_DELAY_HZ)

// Controller output, -100..100. Feeds the kiwi mixer as the rotation command.
extern float pid_control;

// Target heading in degrees, mirrored from pid.setpoint for telemetry/tuning.
extern float pid_setpoint;

// 1 = closed-loop heading hold, 0 = pass the stick straight through.
extern float pid_on;

// How far ahead of the current heading to aim when the stick is released,
// scaled by the measured yaw rate (degrees per unit of average change).
extern float stop_angle;

// Constant added to that lock-in point, in the direction of travel.
extern float stop_angle_bias;

// Number of yaw samples averaged to estimate the yaw rate.
extern float yaw_change_buf_length;

// Fixed-capacity ring buffer used for the I and D windows.
typedef struct
{
    float data[PID_BUFFER_MAX];
    uint16_t capacity; // Always PID_BUFFER_MAX
    uint16_t length;   // Active window size, <= capacity
    uint16_t head;     // Next write position
    uint16_t count;    // Valid samples, <= length
} CyclicBuffer;

typedef struct
{
    float kp;
    float ki;
    float kd;

    float setpoint;
    float measurement;

    float error;

    float integral;
    float prev_error;

    float output_min;
    float output_max;

    float update_rate_hz; /* Hz — used to compute dt */
} PID;

extern PID pid;
extern CyclicBuffer integral_buffer;
extern CyclicBuffer derivative_buffer;
extern float offset;

// Lead angle in degrees at full stick deflection: while the stick is held the
// target heading is kept this far ahead of the current heading, and that
// standing error is what drives the robot around.
extern float pid_rotation_deg_step;

extern TaskHandle_t pid_task_handle;

void cyclic_buffer_init(CyclicBuffer *buffer, uint16_t length);
void cyclic_buffer_set_length(CyclicBuffer *buffer, uint16_t length);
void cyclic_buffer_add(CyclicBuffer *buffer, float value);

void pid_init(PID *pid,
              float kp, float ki, float kd,
              float output_min, float output_max,
              float update_rate_hz);

void pid_set_error_buffer_length(uint16_t length);
void pid_set_error_buffer_lengths(uint16_t integral_length, uint16_t derivative_length);

// Clears the integrator, derivative history and output.
void pid_reset();

// Moves the target heading from the stick, or locks it in on release.
void pid_update_setpoint(float yaw, float rotation_mag);

float pid_update(PID *pid, float measurement);

// Runs one controller step when enabled, otherwise passes rotation_mag through.
void pid_tick(float yaw, float rotation_mag);

// Control loop task; defined in tasks.cpp.
void pid_task_handler(void *param);

void pid_setup();

#endif
