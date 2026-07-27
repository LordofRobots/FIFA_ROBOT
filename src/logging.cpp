// ============================================================================
//  logging.cpp - Telemetry FIFO, formatting and the serial writer
// ============================================================================

#include "logging.h"
#include <Arduino.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"

// Per-type enable flags. All off at boot; turned on with "log <name> 1".
static volatile bool log_control[LOG_TYPE_COUNT] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

// Console names, indexed by LogType. Must stay in the same order as the enum.
// Trailing slots are left NULL and treated as "unknown".
static const char *kLogNameMap[LOG_TYPE_COUNT] = {
    "raw_gamepad",
    "motor_us",
    "motor_duty",
    "g_string",
    "yaw",
    "pid",
    "time",
    "battery",
    "gamepad_scaled",
    "kiwi",
    "motor_test",
    "imu_string",
    "solenoid_string",
    "field_oriented",
    "g_string_float",
    "pid_debug",
    "imu_debug",
    "leds"};

int log_index_from_string(const char *s)
{
    size_t i;
    const size_t map_count = sizeof(kLogNameMap) / sizeof(kLogNameMap[0]);

    if (s == NULL)
        return -1;

    for (i = 0; i < map_count; i++)
    {
        if (kLogNameMap[i] && strcmp(s, kLogNameMap[i]) == 0)
            return i;
    }

    return -1;
}

// ---------------------------------------------------------------------------
//  FIFO
//
//  Single ring buffer shared by every producer task. The critical section is
//  only held long enough to copy one record in or out.
// ---------------------------------------------------------------------------

static TelemetryEntry_t log_queue[LOG_QUEUE_SIZE];
static volatile uint16_t log_head = 0;
static volatile uint16_t log_tail = 0;
static volatile uint16_t log_count = 0;

static volatile uint32_t log_dropped = 0;
static portMUX_TYPE log_mux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t logging_task_handle = nullptr;

static bool logging_push_entry(const TelemetryEntry_t *entry)
{
    bool pushed = false;

    portENTER_CRITICAL(&log_mux);
    if (log_count < LOG_QUEUE_SIZE)
    {
        log_queue[log_head] = *entry;
        log_head = (uint16_t)((log_head + 1) % LOG_QUEUE_SIZE);
        log_count++;
        pushed = true;
    }
    else
    {
        // Queue full: drop the newest record rather than block a real-time task.
        log_dropped++;
        Serial.printf("--------------Droped log----------\n");
    }
    portEXIT_CRITICAL(&log_mux);

    // Wake the sender for each record so it drains at its own pace.
    if (pushed && logging_task_handle != nullptr)
    {
        xTaskNotifyGive(logging_task_handle);
    }

    return pushed;
}

static bool logging_pop_entry(TelemetryEntry_t *entry)
{
    bool popped = false;

    portENTER_CRITICAL(&log_mux);
    if (log_count > 0)
    {
        *entry = log_queue[log_tail];
        log_tail = (uint16_t)((log_tail + 1) % LOG_QUEUE_SIZE);
        log_count--;
        popped = true;
    }
    portEXIT_CRITICAL(&log_mux);

    return popped;
}

// ---------------------------------------------------------------------------
//  Formatting
//
//  Runs on the logging task only. Every line starts with [T:<ms>][TAG] so the
//  stream can be filtered by tag downstream.
// ---------------------------------------------------------------------------
static void logging_format_and_send(const TelemetryEntry_t *entry)
{
    switch (entry->type)
    {
    case LOG_RAW_GAMEPAD:
        serial_printf("[T:%u][GAMEPAD] lx=%d ly=%d rx=%d ry=%d b=%u\n",
                      entry->t_ms,
                      entry->payload.gamepad.lx,
                      entry->payload.gamepad.ly,
                      entry->payload.gamepad.rx,
                      entry->payload.gamepad.ry,
                      entry->payload.gamepad.battery);
        break;

    case LOG_GAMEPAD_SCALED:
        serial_printf("[T:%u][GAMEPAD_SCALED] MOVEMENT_MAG=%f MOVEMENT_ANGLE=%f ROTATION_MAG=%f \n",
                      entry->t_ms,
                      entry->payload.gamepad_scaled.movement_mag,
                      entry->payload.gamepad_scaled.movement_angle,
                      entry->payload.gamepad_scaled.rotation_mag);
        break;

    case LOG_MOTOR_US:
        serial_printf("[T:%u][MOTOR] ch=%d us=%f\n",
                      entry->t_ms,
                      entry->payload.motor_cmd.channel,
                      entry->payload.motor_cmd.us);
        break;

    case LOG_MOTOR_TEST:
        serial_printf("[T:%u][MOTOR_TEST] ch=%d us=%f\n",
                      entry->t_ms,
                      entry->payload.motor_test.channel,
                      entry->payload.motor_test.us);
        break;

    case LOG_G_STRING:
        serial_printf("[T:%u][MSG] %s %d \n", entry->t_ms, entry->payload.string.string, entry->payload.string.state);
        break;

    case LOG_IMU_STRING:
        serial_printf("[T:%u][IMU_DEBUG] %s %d \n", entry->t_ms, entry->payload.imu_string.string, entry->payload.imu_string.state);
        break;

    case LOG_SOLENOID_STRING:
        serial_printf("[T:%u][SOLENOID_DEBUG] %s %d \n", entry->t_ms, entry->payload.solenoid_string.string, entry->payload.solenoid_string.state);
        break;

    case LOG_IMU_DEBUG:
        serial_printf("[T:%u][3Floats], %s %f  %f  %f  %f\n", entry->t_ms, entry->payload.floats.string, entry->payload.floats.data1, entry->payload.floats.data2, entry->payload.floats.data3, entry->payload.floats.data4);
        break;

    case LOG_LEDS:
        serial_printf("[T:%u][LEDS], %s %f\n", entry->t_ms, entry->payload.field_oriented.string, entry->payload.field_oriented.data);
        break;

    case LOG_PID_DEBUG:
        serial_printf("[T:%u][PID_DEBUG] %s %f\n", entry->t_ms, entry->payload.field_oriented.string, entry->payload.field_oriented.data);
        break;

    case LOG_FIELD_ORIENTED:
        serial_printf("[T:%u][FIELD_ORIENTED] %s %f \n", entry->t_ms, entry->payload.field_oriented.string, entry->payload.field_oriented.data);
        break;

    case LOG_TIME:
        serial_printf("[T:%u][TIME] %s %d \n", entry->t_ms, entry->payload.time.name, entry->payload.time.us);
        break;

    case LOG_YAW:
        serial_printf("[T:%u][YAW] %f UPSIDE_DOWN:%d\n",
                      entry->t_ms,
                      entry->payload.yaw.yaw,
                      entry->payload.yaw.upside_down);
        break;

    case LOG_PID:
        serial_printf("[T:%u][PID] SET=%f MES=%f ERR=%f CTL=%f \n",
                      entry->t_ms,
                      entry->payload.pid.setpoint,
                      entry->payload.pid.measurement,
                      entry->payload.pid.error,
                      entry->payload.pid.control);
        break;

    case LOG_KIWI:
        serial_printf("[T:%u][KIWI] M1=%f M2=%f M2=%f\n",
                      entry->t_ms,
                      entry->payload.kiwi.m1_goal,
                      entry->payload.kiwi.m2_goal,
                      entry->payload.kiwi.m3_goal);
        break;

    case LOG_BATTERY:
        serial_printf("[T:%u][BATTERY] VOLTAGE=%fV\n",
                      entry->t_ms,
                      entry->payload.battery.voltage);
        break;

    default:
        break;
    }
}

// ---------------------------------------------------------------------------
//  Task control
//
//  The sender task itself is created in setup_tasks(); these helpers only
//  suspend/resume it so console output does not interleave with telemetry.
// ---------------------------------------------------------------------------

void setup_logging()
{
    logging_start_task();
}

void logging_start_task()
{
    if (logging_task_handle != nullptr)
    {
        return;
    }
}

void logging_pause_task()
{
    if (logging_task_handle != nullptr)
    {
        vTaskSuspend(logging_task_handle);
    }
}

void logging_resume_task()
{
    if (logging_task_handle != nullptr)
    {
        vTaskResume(logging_task_handle);
    }
}

// ---------------------------------------------------------------------------
//  Enable flags
// ---------------------------------------------------------------------------

void logging_set_enabled(LogType_t type, bool enabled)
{
    if ((int)type < 0 || type >= LOG_TYPE_COUNT)
    {
        return;
    }

    log_control[(int)type] = enabled;
}

void set_log_state(int log_index, int state)
{
    if (log_index < 0 || log_index >= LOG_TYPE_COUNT)
    {
        return;
    }

    log_control[log_index] = (state != 0);
}

bool logging_is_enabled(LogType_t type)
{
    if ((int)type < 0 || type >= LOG_TYPE_COUNT)
    {
        return false;
    }
    return log_control[(int)type];
}

// ---------------------------------------------------------------------------
//  Enqueue
//
//  The disabled check comes first so a switched-off log costs one array read.
//  Each case must consume exactly the arguments documented in logging.h; note
//  that float arguments arrive as double and char/short as int.
// ---------------------------------------------------------------------------
void log(LogType_t log_type, ...)
{
    if (!logging_is_enabled(log_type))
    {
        return;
    }

    TelemetryEntry_t entry;
    entry.type = log_type;
    entry.t_ms = millis();

    va_list args;
    va_start(args, log_type);

    switch (log_type)
    {
    case LOG_RAW_GAMEPAD:
        entry.payload.gamepad.lx = va_arg(args, int);
        entry.payload.gamepad.ly = va_arg(args, int);
        entry.payload.gamepad.rx = va_arg(args, int);
        entry.payload.gamepad.ry = va_arg(args, int);
        entry.payload.gamepad.battery = (uint8_t)va_arg(args, int);
        break;

    case LOG_GAMEPAD_SCALED:
        entry.payload.gamepad_scaled.movement_mag = (float)va_arg(args, double);
        entry.payload.gamepad_scaled.movement_angle = (float)va_arg(args, double);
        entry.payload.gamepad_scaled.rotation_mag = (float)va_arg(args, double);
        break;

    case LOG_MOTOR_US:
        entry.payload.motor_cmd.channel = (int8_t)va_arg(args, int);
        entry.payload.motor_cmd.us = (float)va_arg(args, double);
        break;

    case LOG_MOTOR_TEST:
        entry.payload.motor_test.channel = (int8_t)va_arg(args, int);
        entry.payload.motor_test.us = (float)va_arg(args, double);
        break;

    case LOG_IMU_DEBUG:
        entry.payload.floats.string = va_arg(args, const char *);
        entry.payload.floats.data1 = (float)va_arg(args, double);
        entry.payload.floats.data2 = (float)va_arg(args, double);
        entry.payload.floats.data3 = (float)va_arg(args, double);
        entry.payload.floats.data4 = (float)va_arg(args, double);
        break;

    // Types that share the (string, float) payload.
    case LOG_LEDS:
    case LOG_G_STRING_FLOAT:
    case LOG_PID_DEBUG:
    case LOG_FIELD_ORIENTED:
        entry.payload.field_oriented.string = va_arg(args, const char *);
        entry.payload.field_oriented.data = (float)va_arg(args, double);
        break;

    // Types that share the (string, int) payload.
    case LOG_SOLENOID_STRING:
    case LOG_IMU_STRING:
    case LOG_G_STRING:
        entry.payload.string.string = va_arg(args, const char *);
        entry.payload.string.state = va_arg(args, int);
        break;

    case LOG_YAW:
        entry.payload.yaw.yaw = (float)va_arg(args, double);
        entry.payload.yaw.upside_down = va_arg(args, int);
        break;

    case LOG_PID:
        entry.payload.pid.setpoint = (float)va_arg(args, double);
        entry.payload.pid.measurement = (float)va_arg(args, double);
        entry.payload.pid.error = (float)va_arg(args, double);
        entry.payload.pid.control = (float)va_arg(args, double);
        break;

    case LOG_TIME:
        entry.payload.time.name = va_arg(args, const char *);
        entry.payload.time.us = (uint32_t)va_arg(args, int);
        break;

    case LOG_KIWI:
        entry.payload.kiwi.m1_goal = (float)va_arg(args, double);
        entry.payload.kiwi.m2_goal = (float)va_arg(args, double);
        entry.payload.kiwi.m3_goal = (float)va_arg(args, double);
        break;

    case LOG_BATTERY:
        entry.payload.battery.voltage = (float)va_arg(args, double);
        break;

    default:
        va_end(args);
        break;
    }

    va_end(args);
    logging_push_entry(&entry);
    return;
}

// ---------------------------------------------------------------------------
//  Draining
// ---------------------------------------------------------------------------

void logging_drain_once()
{
    TelemetryEntry_t entry;
    if (logging_pop_entry(&entry))
    {
        logging_format_and_send(&entry);
    }
}

void logging_drain_all()
{
    TelemetryEntry_t entry;
    while (logging_pop_entry(&entry))
    {
        logging_format_and_send(&entry);
    }
}

// Minimal printf: supports %d, %u, %s, %f and %%, with no width or precision
// specifiers - an unknown specifier is emitted as '?'. Output is truncated at
// 256 bytes.
//
// %f is done with integer maths (2 decimal places) instead of the C library's
// float formatting, which keeps this cheap enough to call at telemetry rates.
// Consequence: values between -1 and 0 lose their sign, since the integer part
// is zero.
void serial_printf(const char *fmt, ...)
{
    char out[256];
    char *pOut = out;

    va_list args;
    va_start(args, fmt);

    while (*fmt && (pOut - out) < (sizeof(out) - 1))
    {
        if (*fmt != '%')
        {
            *pOut++ = *fmt++;
            continue;
        }

        fmt++;

        switch (*fmt)
        {
        case 'd':
        {
            int v = va_arg(args, int);
            pOut += sprintf(pOut, "%d", v);
            break;
        }

        case 'u':
        {
            unsigned int v = va_arg(args, unsigned int);
            pOut += sprintf(pOut, "%u", v);
            break;
        }

        case 's':
        {
            const char *s = va_arg(args, const char *);
            pOut += sprintf(pOut, "%s", s);
            break;
        }

        case 'f':
        {
            float v = (float)va_arg(args, double);

            int whole = (int)v;
            int frac = abs((int)(v * 100.0f)) % 100;

            pOut += sprintf(pOut, "%d.%02d", whole, frac);
            break;
        }

        case '%':
        {
            *pOut++ = '%';
            break;
        }

        default:
        {
            *pOut++ = '?';
            break;
        }
        }

        fmt++;
    }

    *pOut = '\0';

    va_end(args);

    Serial.print(out);
}
