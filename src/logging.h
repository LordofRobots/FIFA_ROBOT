// ============================================================================
//  logging.h - Non-blocking telemetry
//
//  Real-time tasks must never sit inside Serial, so log() does no formatting:
//  it copies a small typed record into a lock-free-ish FIFO and notifies the
//  logging task, which formats and writes one record at a time at low priority.
//
//  Every log type is off by default and is switched on at runtime with the
//  "log <name> <0/1>" console command, so a build can carry a lot of
//  instrumentation without costing anything until it is asked for.
//
//  log() is variadic, so the argument list per type is a contract the caller
//  must get right - see the table on LogType below. Floats are promoted to
//  double by the varargs rules and are read back as double.
// ============================================================================

#ifndef LOGGING_H
#define LOGGING_H

#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Records buffered before new ones are dropped.
#define LOG_QUEUE_SIZE 1024

// Size of the enable table and the name table. Must be >= the number of
// LogType entries; the extra slots are simply unused.
#define LOG_TYPE_COUNT 24

// Log types, and the arguments log() expects after the type:
//
//   LOG_RAW_GAMEPAD      (int lx, int ly, int rx, int ry, int battery)
//   LOG_MOTOR_US         (int channel, double us)
//   LOG_MOTOR_DUTY       (unused - no payload)
//   LOG_G_STRING         (const char *msg, int value)
//   LOG_YAW              (double yaw, int upside_down)
//   LOG_PID              (double setpoint, double measurement,
//                         double error, double control)
//   LOG_TIME             (const char *name, int microseconds)
//   LOG_BATTERY          (double volts)
//   LOG_GAMEPAD_SCALED   (double mag, double angle, double rotation)
//   LOG_KIWI             (double w1, double w2, double w3)
//   LOG_MOTOR_TEST       (int channel, double us)
//   LOG_IMU_STRING       (const char *msg, int value)
//   LOG_SOLENOID_STRING  (const char *msg, int value)
//   LOG_FIELD_ORIENTED   (const char *msg, double value)
//   LOG_G_STRING_FLOAT   (const char *msg, double value)
//   LOG_PID_DEBUG        (const char *msg, double value)
//   LOG_IMU_DEBUG        (const char *msg, double a, double b,
//                         double c, double d)
//   LOG_LEDS             (const char *msg, double value)
//
// The order here must match kLogNameMap in logging.cpp, which is what the
// console command looks names up in.
typedef enum LogType
{
    LOG_RAW_GAMEPAD = 0,
    LOG_MOTOR_US,
    LOG_MOTOR_DUTY,
    LOG_G_STRING,
    LOG_YAW,
    LOG_PID,
    LOG_TIME,
    LOG_BATTERY,
    LOG_GAMEPAD_SCALED,
    LOG_KIWI,
    LOG_MOTOR_TEST,
    LOG_IMU_STRING,
    LOG_SOLENOID_STRING,
    LOG_FIELD_ORIENTED,
    LOG_G_STRING_FLOAT,
    LOG_PID_DEBUG,
    LOG_IMU_DEBUG,
    LOG_LEDS,
} LogType_t;

typedef struct
{
    const char *name;
    int index;
} LogNameMap;

// --- Per-type payloads -----------------------------------------------------
// Strings are stored as pointers, not copies, so only string literals and
// other permanently-live strings may be logged.

typedef struct Battery_payload
{
    float voltage;
} Battery_payload_t;

typedef struct Time_payload
{
    const char *name;
    uint32_t us;
} Time_payload_t;

typedef struct Kiwi_payload
{
    float m1_goal;
    float m2_goal;
    float m3_goal;
} Kiwi_payload_t;

typedef struct PID_payload
{
    float setpoint;
    float measurement;
    float error;
    float control;
} PID_payload_t;

typedef struct Yaw
{
    float yaw;
    int upside_down;
} YawPayload_t;

typedef struct G_String
{
    const char *string;
    int state;
} G_StringPayload_t;

typedef struct
{
    const char *string;
    float data1;
    float data2;
    float data3;
    float data4;
} Floats_Payload_t;

typedef struct G_String_Float
{
    const char *string;
    float data;
} G_String_Float_t;

typedef struct GamepadLogPayload
{
    int lx;
    int ly;
    int rx;
    int ry;
    uint8_t battery;
} GamepadLogPayload_t;

typedef struct GamepadLogScaledPayload
{
    float movement_mag;
    float movement_angle;
    float rotation_mag;
} GamepadLogScaledPayload_t;

typedef struct MotorCmdLogPayload
{
    int8_t channel;
    float us;
} MotorCmdLogPayload_t;

// One queue slot is as big as the largest payload; several types share a
// payload shape and therefore share a union member.
typedef union TelemetryPayload
{
    GamepadLogPayload_t gamepad;
    MotorCmdLogPayload_t motor_cmd;
    G_StringPayload_t string;
    G_StringPayload_t imu_string;
    G_StringPayload_t solenoid_string;
    G_String_Float_t field_oriented;
    YawPayload_t yaw;
    PID_payload_t pid;
    Time_payload_t time;
    Battery_payload_t battery;
    GamepadLogScaledPayload_t gamepad_scaled;
    Kiwi_payload_t kiwi;
    MotorCmdLogPayload_t motor_test;
    Floats_Payload_t floats;
} TelemetryPayload_t;

typedef struct TelemetryEntry
{
    LogType_t type;
    uint32_t t_ms; // millis() at enqueue time, not at send time
    TelemetryPayload_t payload;
} TelemetryEntry_t;

extern TaskHandle_t logging_task_handle;
extern void logging_sender_task(void *param);

void setup_logging();
void logging_start_task();

// Used by the command parser to keep command replies out of the log stream.
void logging_pause_task();
void logging_resume_task();

// Maps a log name from the console onto a LogType index, or -1.
int log_index_from_string(const char *s);

void logging_set_enabled(LogType_t type, bool enabled);
void set_log_state(int log_index, int state);
bool logging_is_enabled(LogType_t type);

// Enqueues one record. Cheap and safe to call from any task; does nothing if
// the type is disabled.
void log(LogType_t log_type, ...);

// Called from the logging task. Formatting happens here, right before sending.
void logging_drain_once();
void logging_drain_all();

// Small printf subset used for telemetry; see logging.cpp for its limits.
void serial_printf(const char *fmt, ...);

#endif
