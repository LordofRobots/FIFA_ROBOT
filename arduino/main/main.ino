// ============================================================================
//  main.ino - Firmware entry point
//
//  ESP32 + Bluepad32 combat/soccer robot:
//    - 3-wheel omni ("kiwi") drive with field-oriented control
//    - BNO08x IMU over SPI for heading, closed-loop heading hold via PID
//    - Addressable LED status ring + "mohawk" LED strip
//    - Solenoid kicker with a spam/overheat limiter
//    - Serial command console for live tuning and telemetry
//
//  setup() only initialises subsystems and spawns the FreeRTOS tasks that do
//  all real work (see tasks.cpp). loop() exists solely to feed the watchdog.
// ============================================================================

#include <Arduino.h>
#include <FastLED.h>
#include "esp_task_wdt.h" // System stability
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "leds.h"
#include "lor_core.h"
#include "gamepad.h"
#include "motors.h"
#include "imu.h"
#include "pid.h"
#include "settings.h"
#include "behaviours.h"
#include "logging.h"
#include "command_parser.h"
#include "solenoid.h"
#include "tasks.h"
#include "mohawk.h"
#include "command_call.h"

#define WDT_TIMEOUT 3 // Watchdog Timeout: 3 seconds

void setup()
{
  // --- Hardware that must exist before anything reads its state ---
  setup_buttons(); // Team switch + A/B/C/D buttons
  setup_leds();    // On-board status ring (FastLED controller #0)
  setup_mohawk();  // Mohawk strip (FastLED controller #1)

  // --- Console / telemetry link ---
  Serial.begin(921600);
  delay(100); // Let the USB-serial bridge settle before the first write
  Serial.printf("\n\n\n");

  // --- Actuators and services ---
  setup_motors();         // ESC PWM channels; also kicks off the arming sequence
  setup_logging();        // Telemetry FIFO
  setup_command_call();   // "call <name>" callback table
  setup_command_parser(); // "log/set/get/call" serial commands
  setup_settings();       // Maps setting names onto live float variables
  setup_solenoid();

  gamepad_setup(); // Bluepad32 + allowlist restore from NVS

  setup_tasks(); // Spawn all periodic/event tasks

  imu_setup(); // SPI + INT wiring, then an async hard reset
  pid_setup(); // Heading controller gains and error buffers

  // Watchdog is fed from loop() below; panic-reboot if that ever stops.
  esp_task_wdt_init(WDT_TIMEOUT, true); // Enable panic so ESP32 restarts
  esp_task_wdt_add(NULL);
}

void loop()
{
  // All work happens in the tasks created by setup_tasks(); this only keeps
  // the watchdog happy and yields the Arduino task's slice back to FreeRTOS.
  esp_task_wdt_reset();
  vTaskDelay(pdMS_TO_TICKS(10));
}
