// ============================================================================
//  motors.cpp - ESC PWM generation and arming
// ============================================================================

#include "motors.h"
#include <Arduino.h>
#include <esp32-hal-ledc.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "logging.h"

// Names accepted by motor_from_string(), for serial commands.
static const MotorMap motor_map[] = {
    {"left", MOTOR_LEFT_CH},
    {"right", MOTOR_RIGHT_CH},
    {"back", MOTOR_BACK_CH},
    {"ghost", GHOST_MOTOR_CH},
};

volatile float left_speed_goal = 0;
volatile float right_speed_goal = 0;
volatile float back_speed_goal = 0;

float max_motor_speed_us = 400;
float bias = MOTOR_MIN_SPEED;

volatile bool armed = 0;
static TaskHandle_t motor_arm_task_handle = nullptr;
static volatile bool motor_arming_in_progress = false;
static portMUX_TYPE motor_arm_mux = portMUX_INITIALIZER_UNLOCKED;

float motor_left_cp = MOTOR_LEFT_CENTER;
float motor_right_cp = MOTOR_RIGHT_CENTER;
float motor_back_cp = MOTOR_BACK_CENTER;
float motor_ghost_cp = GHOST_MOTOR_CENTER;

int motor_from_string(const char *s)
{
    for (int i = 0; i < sizeof(motor_map) / sizeof(motor_map[0]); i++)
    {
        if (strcmp(s, motor_map[i].name) == 0)
            return motor_map[i].channel;
    }
    return -1;
}

// Pulse width in us -> LEDC duty value.
uint32_t usToDuty(float us)
{
    uint32_t temp = (uint32_t)roundf(((us + PWM_CAL_OFFSET_US) / PERIOD_IN_US) * PWM_MAX_DUTY);

    return temp;
}

void setup_motors()
{
    Serial.printf("Setting up Motors, PWM_FREQ: %f, RESOLUTION: %d \n", ESC_FREQ, ESC_RES);

    ledcSetup(MOTOR_LEFT_CH, ESC_FREQ, ESC_RES);
    ledcSetup(MOTOR_RIGHT_CH, ESC_FREQ, ESC_RES);
    ledcSetup(MOTOR_BACK_CH, ESC_FREQ, ESC_RES);
    ledcSetup(GHOST_MOTOR_CH, ESC_FREQ, ESC_RES);

    ledcAttachPin(IO_PINS[MOTOR_LEFT_PIN], MOTOR_LEFT_CH);
    ledcAttachPin(IO_PINS[MOTOR_RIGHT_PIN], MOTOR_RIGHT_CH);
    ledcAttachPin(IO_PINS[MOTOR_BACK_PIN], MOTOR_BACK_CH);
    ledcAttachPin(IO_PINS[GHOST_MOTOR_PIN], GHOST_MOTOR_CH);

    arm_motors();
}

// ---------------------------------------------------------------------------
//  Arming
//
//  The ESCs need to see no signal, then a steady neutral pulse, before they
//  will accept throttle. That takes seconds, so it runs in its own task and
//  `armed` gates all output until it finishes.
// ---------------------------------------------------------------------------
static void motor_arm_task(void *param)
{
    armed = 0;

    // No signal at all.
    ledcWrite(MOTOR_LEFT_CH, 0);
    ledcWrite(MOTOR_RIGHT_CH, 0);
    ledcWrite(MOTOR_BACK_CH, 0);

    vTaskDelay(pdMS_TO_TICKS(MOTOR_ARMING_DELAY));

    // Neutral, held long enough for the ESCs to latch it as centre.
    ledcWrite(MOTOR_LEFT_CH, usToDuty(1500));
    ledcWrite(MOTOR_RIGHT_CH, usToDuty(1500));
    ledcWrite(MOTOR_BACK_CH, usToDuty(1500));

    vTaskDelay(pdMS_TO_TICKS(MOTOR_ARMING_DELAY));

    ledcWrite(MOTOR_LEFT_CH, usToDuty(1500));
    ledcWrite(MOTOR_RIGHT_CH, usToDuty(1500));
    ledcWrite(MOTOR_BACK_CH, usToDuty(1500));

    vTaskDelay(pdMS_TO_TICKS(MOTOR_ARMING_DELAY));

    armed = 1;

    portENTER_CRITICAL(&motor_arm_mux);
    motor_arming_in_progress = false;
    motor_arm_task_handle = nullptr;
    portEXIT_CRITICAL(&motor_arm_mux);
    vTaskDelete(nullptr);
}

// Spawns the arming task; ignored if already armed or already arming.
void arm_motors()
{
    bool can_start = false;

    portENTER_CRITICAL(&motor_arm_mux);
    if (!armed && !motor_arming_in_progress && motor_arm_task_handle == nullptr)
    {
        motor_arming_in_progress = true;
        can_start = true;
    }
    portEXIT_CRITICAL(&motor_arm_mux);

    if (!can_start)
    {
        return;
    }

    BaseType_t result = xTaskCreatePinnedToCore(
        motor_arm_task,
        "MotorArmTask",
        2048,
        nullptr,
        1,
        &motor_arm_task_handle,
        1);

    if (result != pdPASS)
    {
        portENTER_CRITICAL(&motor_arm_mux);
        motor_arming_in_progress = false;
        motor_arm_task_handle = nullptr;
        portEXIT_CRITICAL(&motor_arm_mux);
    }
}

// ---------------------------------------------------------------------------
//  Output
// ---------------------------------------------------------------------------

void motor_tick()
{
    if (armed)
    {
        write_motor_centered(MOTOR_LEFT_CH, left_speed_goal);
        write_motor_centered(MOTOR_RIGHT_CH, right_speed_goal);
        write_motor_centered(MOTOR_BACK_CH, back_speed_goal);
    }
}

void write_motor(int8_t channel, float us)
{
    if (!armed)
        return;

    if (channel < 0 || channel > GHOST_MOTOR_CH)
    {
        Serial.printf("Wrong motor channel: %d\n", channel);
    }

    log(LOG_MOTOR_US, channel, us);

    ledcWrite(channel, usToDuty(us));
}

// Maps a signed percentage onto a pulse either side of the motor's centre.
void write_motor_centered(int8_t channel, float speed)
{
    float us = max_motor_speed_us * (speed / 100.0f);
    float us_sign = us < 0 ? -1.0 : 1.0;

    // stopping at electrical center
    if (speed == 0)
    {
        write_motor(channel, 1500);
        return;
    }

    // Push past the ESC deadband, keeping the direction.
    us = bias * us_sign + us;

    log(LOG_MOTOR_TEST, channel, us);

    if (channel == MOTOR_LEFT_CH)
    {
        write_motor(MOTOR_LEFT_CH, motor_left_cp + us);
    }
    else if (channel == MOTOR_RIGHT_CH)
    {
        write_motor(MOTOR_RIGHT_CH, motor_right_cp + us);
    }
    else if (channel == MOTOR_BACK_CH)
    {
        write_motor(MOTOR_BACK_CH, motor_back_cp + us);
    }
    else if (channel == GHOST_MOTOR_CH)
    {
        write_motor(GHOST_MOTOR_CH, motor_ghost_cp + us);
    }
}
