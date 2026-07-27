// ============================================================================
//  tasks.cpp - All FreeRTOS tasks and their scheduling
//
//  Core layout:
//    Core 0 : gamepadTask only (Bluepad32 / BT stack lives here)
//    Core 1 : everything else (control loop, LEDs, IMU, buttons, console)
//
//  Every periodic task uses vTaskDelayUntil() so its period is measured from a
//  fixed wake time and does not drift with the work done inside the loop.
// ============================================================================

#include "tasks.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "leds.h"
#include "gamepad.h"
#include "motors.h"
#include "imu.h"
#include "pid.h"
#include "settings.h"
#include "behaviours.h"
#include "kiwi.h"
#include "command_parser.h"
#include "logging.h"
#include "lor_core.h"
#include "solenoid.h"
#include "mohawk.h"

// ---------------------------------------------------------------------------
//  Battery monitor - samples VIN and drives the low-battery LED animation
// ---------------------------------------------------------------------------
void batteryTask(void *param)
{
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(VOLTAGE_POOLLING_MS);

    while (true)
    {
        battery_monitor_tick();

        leds_set_animation_enabled(LED_LOW_BATTERY_ANIMATION, battery_low);

        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------------------------------------------------------------------------
//  LEDs - renders both FastLED strips and pushes them out in one show()
//
//  NOTE: LED_UPDATE_MS here comes from mohawk.h (60 Hz), not leds.h (30 Hz),
//  because mohawk.h is included last and redefines the macro. See mohawk.h.
//
//  FastLED.show() is called once for both strips: animate_leds() fills the
//  status ring buffer and mohawk_tick() fills the mohawk buffer.
// ---------------------------------------------------------------------------
void ledsTask(void *param)
{
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(LED_UPDATE_MS);

    while (true)
    {
        animate_leds();
        mohawk_tick();

        FastLED.show();

        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------------------------------------------------------------------------
//  On-board buttons / team switch
// ---------------------------------------------------------------------------
void buttonsTask(void *param)
{
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(BUTTONS_POLLING_MS);

    while (true)
    {
        read_buttons();
        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------------------------------------------------------------------------
//  Gamepad (core 0) - BT polling, button behaviours, solenoid, connection LEDs
// ---------------------------------------------------------------------------
void gamepadTask(void *param)
{
    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(GAMEPAD_UPDATE_MS);

    while (true)
    {
        bluetooth_tick();  // Refresh Gamepad_Data from Bluepad32
        behaviours_tick(); // Button holds: arm, re-home, pairing reset, ...
        solenoid_tick();   // Kicker pulse + overheat state machine

        // Connection state drives both the mohawk base layer and the ring.
        if (gamepad_connected)
        {
            mohawk_set_base_animation(MOHAWK_BASE_CONNECTED);
            leds_set_animation_enabled(LED_GAMEPAD_CONNECTED_ANIMATION, true);
            leds_set_animation_enabled(LED_CONNECTING_ANIMATION, false);
            leds_set_animation_enabled(LED_PAIRING_ANIMATION, false);
        }
        else
        {
            mohawk_set_base_animation(MOHAWK_BASE_CONNECTING);
            leds_set_animation_enabled(LED_GAMEPAD_CONNECTED_ANIMATION, false);
            leds_set_animation_enabled(LED_CONNECTING_ANIMATION, true);
        }

        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------------------------------------------------------------------------
//  Serial console - drains the RX buffer and dispatches commands
// ---------------------------------------------------------------------------
void command_parser_task(void *param)
{
    (void)param;

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(1000);

    while (true)
    {
        parser.update();
        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------------------------------------------------------------------------
//  Telemetry sender - event driven, never polls
//
//  Producers call log(), which enqueues an entry and notifies this task. One
//  packet is formatted and written per notification so a burst of logs cannot
//  block a producer inside Serial.
// ---------------------------------------------------------------------------
void logging_sender_task(void *param)
{
    (void)param;
    while (true)
    {
        // Sleep until a producer notifies that new data was enqueued.
        ulTaskNotifyTake(pdFALSE, portMAX_DELAY);

        // Send one queued packet, then go back to sleep quickly.
        logging_drain_once();
    }
}

// ---------------------------------------------------------------------------
//  IMU data - woken by the BNO08x INT line (see onIMUInterrupt in imu.cpp)
//
//  Runs at high priority: the INT line must be serviced before the sensor
//  queues the next report, otherwise SHTP reads fall out of sync.
// ---------------------------------------------------------------------------
static void imu_interrupt_task(void *param)
{
    (void)param;

    while (1)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        read_report(); // No-op until the setup handshake has completed

        imu_setup_loop(pid_setpoint); // Advances the handshake state machine
    }
}

// ---------------------------------------------------------------------------
//  IMU watchdog - hard-resets the sensor if interrupts stop arriving
// ---------------------------------------------------------------------------
static void imu_watchdog_task(void *param)
{
    (void)param;

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(IMU_WATCHDOG_DELAY_MS);

    while (1)
    {
        imu_watchdog();
        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------------------------------------------------------------------------
//  Control loop - heading PID -> kiwi mixer -> motor outputs
//
//  This is the only place that writes the motor goals, so the whole chain runs
//  at one fixed rate (PID_LOOP_DELAY_MS) with no intermediate handoff.
// ---------------------------------------------------------------------------
void pid_task_handler(void *param)
{
    (void)param;

    TickType_t lastWake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(PID_LOOP_DELAY_MS);

    while (true)
    {
        log(LOG_TIME, "PID BEFORE", micros());

        // Heading hold only makes sense when we are driving, upright and have
        // a live IMU; otherwise the stick feeds rotation through directly.
        if (gamepad_connected && !upside_down && imu_connected)
        {
            pid_on = 1;
        }
        else
        {
            pid_on = 0;
        }

        pid_update_setpoint(yaw, Gamepad_Data.rotation_mag);

        pid_tick(yaw, Gamepad_Data.rotation_mag);

        // Translation comes straight from the left stick; rotation comes from
        // the controller output (or the raw stick when the PID is off).
        kiwi_heading_mag = Gamepad_Data.movement_mag;
        kiwi_heading_angle = Gamepad_Data.movement_angle;
        kiwi_rotation = pid_control;

        field_orieted_angle = yaw;

        kiwi_tick();

        left_speed_goal = kiwi_w1_goal;
        right_speed_goal = kiwi_w2_goal;
        back_speed_goal = kiwi_w3_goal;

        motor_tick();

        log(LOG_TIME, "PID AFTER", micros());
        vTaskDelayUntil(&lastWake, period);
    }
}

// ---------------------------------------------------------------------------
//  Task table
//
//  Stack sizes are in words; priorities are 1 except the IMU data task, which
//  must pre-empt everything else on core 1.
// ---------------------------------------------------------------------------
void setup_tasks()
{
    // --- Core 1 ---
    xTaskCreatePinnedToCore(
        batteryTask,
        "BatteryTask",
        3048,
        nullptr,
        1,
        nullptr,
        1);

    xTaskCreatePinnedToCore(
        ledsTask,
        "LedsTask",
        4096,
        nullptr,
        1,
        nullptr,
        1);

    xTaskCreatePinnedToCore(
        command_parser_task,
        "CommandParserTask",
        4096,
        nullptr,
        1,
        nullptr,
        1);

    xTaskCreatePinnedToCore(
        logging_sender_task,
        "LoggingTask",
        4096,
        nullptr,
        1,
        &logging_task_handle,
        1);

    xTaskCreatePinnedToCore(
        buttonsTask,
        "ButtonsTask",
        2048,
        nullptr,
        1,
        nullptr,
        1);

    xTaskCreatePinnedToCore(
        imu_interrupt_task,
        "imuDataTask",
        4042,
        nullptr,
        10, // Highest priority: services the IMU INT line
        &imu_interrupt_task_handle,
        1);

    xTaskCreatePinnedToCore(
        imu_watchdog_task,
        "imuWatchDogTask",
        2024,
        nullptr,
        1,
        &imu_watchdog_task_handle,
        1);

    xTaskCreatePinnedToCore(
        pid_task_handler,
        "PidTask",
        4072,
        nullptr,
        1,
        &pid_task_handle,
        1);

    // --- Core 0 (kept free for the Bluetooth stack) ---
    xTaskCreatePinnedToCore(
        gamepadTask,
        "GamepadTask",
        8192,
        nullptr,
        1,
        nullptr,
        0);
}
