// ============================================================================
//  pid.cpp - Heading-hold controller and its sliding-window error buffers
// ============================================================================

#include <stdint.h>
#include "pid.h"
#include "math.h"
#include "motors.h"
#include "logging.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

PID pid;
CyclicBuffer integral_buffer;
CyclicBuffer derivative_buffer;

TaskHandle_t pid_task_handle = nullptr;

float pid_on = 0;
float offset = 0.0;
float pid_control = 0.0;
float pid_setpoint = 0.0;
float prev_rotation_mag = 0; // Used to detect the stick being released
float pid_rotation_deg_step = 100.0;
float stop_angle = 15;
float stop_angle_bias = 0;

// Yaw-rate estimate used when locking in a heading.
float yaw_change_buf_length = 5;
float prev_yaw = 0;
CyclicBuffer yaw_change_buf;

// ---------------------------------------------------------------------------
//  Cyclic buffer
//
//  `capacity` is the physical array size; `length` is the active window and can
//  be changed at runtime (which clears the buffer, since old samples would no
//  longer line up with the new modulus).
// ---------------------------------------------------------------------------

void cyclic_buffer_init(CyclicBuffer *buffer, uint16_t length)
{
    uint16_t i;

    buffer->capacity = PID_BUFFER_MAX;
    buffer->length = (length == 0U) ? 1U : ((length > PID_BUFFER_MAX) ? PID_BUFFER_MAX : length);
    buffer->head = 0U;
    buffer->count = 0U;

    for (i = 0U; i < PID_BUFFER_MAX; i++)
        buffer->data[i] = 0.0f;
}

void cyclic_buffer_set_length(CyclicBuffer *buffer, uint16_t length)
{
    uint16_t i;

    buffer->length = (length == 0U) ? 1U : ((length > buffer->capacity) ? buffer->capacity : length);

    for (i = 0U; i < buffer->capacity; i++)
        buffer->data[i] = 0.0f;

    buffer->head = 0U;
    buffer->count = 0U;
}

void cyclic_buffer_add(CyclicBuffer *buffer, float value)
{
    buffer->data[buffer->head] = value;
    buffer->head = (uint16_t)((buffer->head + 1U) % buffer->length);

    if (buffer->count < buffer->length)
        buffer->count++;
}

/* Initialize controller */
void pid_init(PID *pid,
              float kp, float ki, float kd,
              float output_min, float output_max,
              float update_rate_hz)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->setpoint = 0.0f;
    pid->measurement = 0.0f;
    pid->error = 0.0f;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output_min = output_min;
    pid->output_max = output_max;
    pid->update_rate_hz = update_rate_hz;

    // Integral averages over a longer window than the derivative.
    cyclic_buffer_init(&integral_buffer, 16U);
    cyclic_buffer_init(&derivative_buffer, 4U);
}

/* Reset integrator and derivative state (e.g. after setpoint change) */
void pid_reset()
{
    pid_control = 0;
    pid.integral = 0.0f;
    pid.prev_error = 0.0f;
    // set_length with the current length is the cheapest way to zero a buffer.
    cyclic_buffer_set_length(&integral_buffer, integral_buffer.length);
    cyclic_buffer_set_length(&derivative_buffer, derivative_buffer.length);
}

void pid_set_error_buffer_length(uint16_t length)
{
    cyclic_buffer_set_length(&integral_buffer, length);
    cyclic_buffer_set_length(&derivative_buffer, length);
}

void pid_set_error_buffer_lengths(uint16_t integral_length, uint16_t derivative_length)
{
    cyclic_buffer_set_length(&integral_buffer, integral_length);
    cyclic_buffer_set_length(&derivative_buffer, derivative_length);
}

/* Clamp helper */
static float clampf(float v, float lo, float hi)
{
    if (v < lo)
        return lo;
    if (v > hi)
        return hi;
    return v;
}

void pid_setup()
{
    pid_init(&pid, KP, KI, KD, -100.0f, 100.0f, PID_LOOP_DELAY_HZ);

    cyclic_buffer_init(&yaw_change_buf, yaw_change_buf_length);
}

/*
 * Compute one PID step.
 *
 * Output is a percentage in [output_min, output_max] and is consumed as the
 * rotation command by the kiwi mixer.
 */
float pid_update(PID *pid, float measurement)
{
    uint16_t i;
    float dt;

    if (pid == NULL)
        return 0.0f;

    pid->measurement = measurement;
    float error = pid->setpoint - measurement;

    // circle wrap around logic
    // Headings live on -180..180, so an error of +350 is really -10: always
    // take the short way round.
    float abs_error = fabs(error);
    int fix_direction = error < 0 ? 1 : -1;
    if (abs_error > 180)
    {
        error = (360 - abs_error) * fix_direction;
    }

    pid->error = error;

    float integral_sum = 0.0f;
    float derivative_avg = 0.0f;

    if (pid->update_rate_hz <= 0.0f)
        return clampf(0.0f, pid->output_min, pid->output_max);

    // Defensive: the buffers are normally set up by pid_setup().
    if (integral_buffer.length == 0U || integral_buffer.capacity == 0U)
        cyclic_buffer_init(&integral_buffer, 16U);

    if (derivative_buffer.length == 0U || derivative_buffer.capacity == 0U)
        cyclic_buffer_init(&derivative_buffer, 4U);

    // Loop rate is fixed, so dt is constant rather than measured.
    dt = 1.0f / pid->update_rate_hz;

    /* Proportional */
    float p = pid->kp * error;

    cyclic_buffer_add(&integral_buffer, error);
    cyclic_buffer_add(&derivative_buffer, error);

    /* Integral from a windowed sum of recent errors. */
    for (i = 0U; i < integral_buffer.count; i++)
    {
        uint16_t idx = (uint16_t)((integral_buffer.head + integral_buffer.length - 1U - i) % integral_buffer.length);
        integral_sum += integral_buffer.data[idx];
    }

    pid->integral = integral_sum * dt;
    float i_term = pid->ki * pid->integral;
    float i_clamped = clampf(i_term, pid->output_min, pid->output_max);
    // Anti-windup: store back the integral that corresponds to the clamped
    // term, so a saturated I term cannot keep growing.
    if (pid->ki != 0.0f)
        pid->integral = i_clamped / pid->ki;
    float i_term_clamped = i_clamped;

    /* Derivative from oldest/newest values in the derivative window. */
    // Averaging over the window instead of using consecutive samples keeps the
    // D term usable at 200 Hz with a noisy heading.
    if (derivative_buffer.count >= 2U)
    {
        uint16_t newest = (uint16_t)((derivative_buffer.head + derivative_buffer.length - 1U) % derivative_buffer.length);
        uint16_t oldest = (uint16_t)((derivative_buffer.head + derivative_buffer.length - derivative_buffer.count) % derivative_buffer.length);
        derivative_avg = (derivative_buffer.data[newest] - derivative_buffer.data[oldest]) / ((float)(derivative_buffer.count - 1U) * dt);
    }

    float d = pid->kd * derivative_avg;

    pid->prev_error = error;

    return clampf(p + i_term_clamped + d, pid->output_min, pid->output_max);
}

// Turns the rotation stick into a target heading.
//
//   stick held    -> hold the target a fixed angle ahead of the current heading
//                    and record how fast we are actually turning
//   stick released -> lock in a heading extrapolated from that turn rate, so
//                    the robot coasts to a stop facing where the driver aimed
//   stick centred  -> keep the existing target
void pid_update_setpoint(float yaw, float rotation_mag)
{
    if (!pid_on)
    {
        // Controller is off; drop any stale rate history.
        cyclic_buffer_set_length(&yaw_change_buf, yaw_change_buf_length);
        return;
    }

    float new_setpoint;
    if (rotation_mag)
    {
        float delta_deg = (rotation_mag / 100) * pid_rotation_deg_step;

        new_setpoint = yaw + delta_deg;

        // Measured turn rate, in degrees per loop.
        float diff = prev_yaw - yaw;

        if (fabs(diff) > 180)
        {
            float dir = diff < 0 ? 1 : -1;

            diff = (360 - diff) * dir;
        }

        cyclic_buffer_add(&yaw_change_buf, diff);
        log(LOG_PID_DEBUG, "current yaw", yaw);
        log(LOG_PID_DEBUG, "prev yaw", prev_yaw);
        log(LOG_PID_DEBUG, "yaw change:", diff);

        prev_yaw = yaw;
    }
    // stopped moving, locking current yaw as setpoint
    else if (prev_rotation_mag != 0 && rotation_mag == 0)
    {
        log(LOG_PID_DEBUG, "in recieved mag", rotation_mag);
        log(LOG_PID_DEBUG, "in prev mag", prev_rotation_mag);

        // scale stop_angle based on the avarage of N last changes (speed) / cyclic buffer
        float avarage_change = 0;

        for (int i = 0; i < (int)yaw_change_buf_length; i++)
        {
            avarage_change += yaw_change_buf.data[i];
        }
        avarage_change /= (int)yaw_change_buf_length;

        float dir = avarage_change < 0 ? 1 : -1;

        log(LOG_PID_DEBUG, "avarage_change:", avarage_change);

        // Aim past the current heading by an amount proportional to how fast we
        // were turning, plus a fixed bias in the direction of travel.
        new_setpoint = yaw + stop_angle * -avarage_change + stop_angle_bias * dir;

        cyclic_buffer_init(&yaw_change_buf, (int)yaw_change_buf_length);
    }
    else
    {
        new_setpoint = pid.setpoint;
    }

    prev_rotation_mag = rotation_mag;

    // Keep the setpoint on the same -180..180 circle as the measurement.
    if (new_setpoint > 180)
    {
        new_setpoint = new_setpoint - 360;
    }

    if (new_setpoint < -180)
    {
        new_setpoint = new_setpoint + 360;
    }

    pid_setpoint = new_setpoint;
    pid.setpoint = new_setpoint;
}

void pid_tick(float yaw, float rotation_mag)
{
    if (pid_on)
    {
        float control = pid_update(&pid, yaw);

        pid_control = control;
        pid_setpoint = pid.setpoint;

        log(LOG_PID, pid.setpoint, pid.measurement, pid.error, pid_control);
    }
    else
    {
        // Open loop: the stick drives rotation directly.
        pid_reset();
        pid_control = rotation_mag;
    }
}
