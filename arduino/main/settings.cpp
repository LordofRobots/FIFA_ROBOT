// ============================================================================
//  settings.cpp - Name -> variable binding for the tuning console
// ============================================================================

#include "settings.h"
#include <string.h>
#include "kiwi.h"
#include "pid.h"
#include "gamepad.h"
#include "motors.h"
#include "imu.h"
#include "solenoid.h"
#include "mohawk.h"
#include <Arduino.h>

float *settings_array[SETTINGS_NUM] = {0};

static void emit_response(const char *msg)
{
    if (msg == NULL)
    {
        return;
    }

    Serial.printf("%s", msg);
}

// Console name -> index. Names not listed here cannot be reached from serial,
// even if the enum entry exists.
static const SettingNameMap kSettingNameMap[] = {
    {"deadband", DEADBAND_SETTING_INDX},
    {"exponent", EXPONENT_SETTING_INDX},
    {"slew", SLEW_SETTING_INDX},
    {"pid", PID_SETTING_INDX},
    {"bias", BIAS_SETTING_INDX},
    {"pid_rotation", PID_ROTATION_DEG},
    {"yaw_offset", YAW_OFFSET},
    {"kiwi_speed", KIWI_MAX_SPEED},
    {"kiwi_rotation", KIWI_MAX_ROTATION_SPEED},
    {"yaw_zero", YAW_ZERO},
    {"stop_angle", PID_STOP_ANGLE},
    {"stop_angle_bias", PID_STOP_ANGLE_BIAS},
    {"motor_max_us", MAX_MOTOR_SPEED_US},
    {"stop_buff_len", STOP_BUF_LEGTH},
    {"base_animation", MOHAWK_BASE},
    {"overlay_animation", MOHAWK_OVERLAY},
    {"imu_connected", IMU_CONNECTED},
    {"pid_on", PID_ON},
    {"shots_fired", SHOTS_FIRED},
    {"firing_speed", FIRING_SPEED},
    {"firing_width", FIRING_WIDTH},
    {"low_battery", LOW_BATTERY_ANIMATION}};

void setup_settings()
{
    // --- Driver feel ---
    settings_array[DEADBAND_SETTING_INDX] = &joystick_deadband;
    settings_array[EXPONENT_SETTING_INDX] = &exponent;

    // --- Heading ---
    settings_array[YAW_OFFSET] = &yaw_offset;
    settings_array[YAW_ZERO] = &yaw_zero_offset;

    // --- Drivetrain ---
    settings_array[BIAS_SETTING_INDX] = &bias;
    settings_array[KIWI_MAX_SPEED] = &kiwi_max_speed;
    settings_array[KIWI_MAX_ROTATION_SPEED] = &kiwi_max_rotation_speed;
    settings_array[MAX_MOTOR_SPEED_US] = &max_motor_speed_us;

    // --- Heading controller ---
    settings_array[PID_ROTATION_DEG] = &pid_rotation_deg_step;
    settings_array[PID_STOP_ANGLE] = &stop_angle;
    settings_array[PID_STOP_ANGLE_BIAS] = &stop_angle_bias;
    settings_array[STOP_BUF_LEGTH] = &yaw_change_buf_length;

    // --- Lighting ---
    settings_array[MOHAWK_BASE] = &g_baseAnimation;
    settings_array[MOHAWK_OVERLAY] = &g_overlayAnimation;
    settings_array[FIRING_SPEED] = &firing_speedPerMs;
    settings_array[FIRING_WIDTH] = &firing_width;
    settings_array[LOW_BATTERY_ANIMATION] = &low_battery;

    // --- State, exposed for inspection and forcing during bring-up.
    // The volatile casts are deliberate: these are read/written elsewhere by
    // other tasks, and the console only pokes them by hand.
    settings_array[IMU_CONNECTED] = (float *)&imu_connected;
    settings_array[PID_ON] = &pid_on;
    settings_array[SHOTS_FIRED] = (float *)&g_shots_fired;
}

int setting_index_from_string(const char *s)
{
    size_t i;

    if (s == NULL)
        return -1;

    for (i = 0; i < (sizeof(kSettingNameMap) / sizeof(kSettingNameMap[0])); i++)
    {
        if (strcmp(s, kSettingNameMap[i].name) == 0)
            return kSettingNameMap[i].index;
    }

    return -1;
}

// "set pid P|I|D <value>". Each change resets the controller so the new gain
// does not act on error history accumulated under the old one.
void set_setting_pid(const char *param, const char *value)
{
    char log_buf[64];

    if (strcmp(param, "P") == 0)
    {
        float P = atof(value);

        pid.kp = P;

        pid_reset();

        snprintf(log_buf, sizeof(log_buf), "Set P to %f\n", P);

        emit_response(log_buf);
    }
    else if (strcmp(param, "I") == 0)
    {
        float I = atof(value);

        pid.ki = I;

        pid_reset();

        snprintf(log_buf, sizeof(log_buf), "Set I to %f\n", I);

        emit_response(log_buf);
    }
    else if (strcmp(param, "D") == 0)
    {
        float D = atof(value);

        pid.kd = D;

        pid_reset();

        snprintf(log_buf, sizeof(log_buf), "Set D to %f\n", D);

        emit_response(log_buf);
    }
    else
    {
        snprintf(log_buf, sizeof(log_buf), "Uknown pid setting\n");

        emit_response(log_buf);
    }
}

// "get pid P|I|D"
void get_setting_pid(const char *param)
{
    char log_buf[64];

    if (strcmp(param, "P") == 0)
    {
        float P = pid.kp;

        snprintf(log_buf, sizeof(log_buf), "P is set to %f\n", P);

        emit_response(log_buf);
    }
    else if (strcmp(param, "I") == 0)
    {
        float I = pid.ki;

        snprintf(log_buf, sizeof(log_buf), "I is set to %f\n", I);

        emit_response(log_buf);
    }
    else if (strcmp(param, "D") == 0)
    {
        float D = pid.kd;

        snprintf(log_buf, sizeof(log_buf), "D is set to %f\n", D);

        emit_response(log_buf);
    }
    else
    {
        snprintf(log_buf, sizeof(log_buf), "Uknown pid setting\n");

        emit_response(log_buf);
    }
}
