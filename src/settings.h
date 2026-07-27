// ============================================================================
//  settings.h - Live tuning table
//
//  Every tunable is a plain global float somewhere in the firmware. This module
//  keeps an array of pointers to them, plus a name -> index table, which is
//  what lets the console do "set kiwi_speed 40" / "get kiwi_speed" without any
//  per-setting code.
//
//  Adding a setting means: add an enum entry, add a name to kSettingNameMap and
//  point settings_array at the variable in setup_settings().
//
//  The enum values are array indices, so do not renumber or remove entries -
//  gaps are from settings that no longer exist and are harmless.
// ============================================================================

#ifndef SETTINGS_H
#define SETTINGS_H

// Size of settings_array; must stay above the highest SettingIndex value.
#define SETTINGS_NUM 32

typedef struct
{
    const char *name;
    int index;
} SettingNameMap;

typedef enum
{
    DEADBAND_SETTING_INDX = 0,
    EXPONENT_SETTING_INDX = 1,
    SLEW_RATE_S_SETTING_INDX = 2,
    SLEW_RATE_R_SETTING_INDX = 4,
    SLEW_RATE_N_SETTING_INDX = 5,
    SLEW_SETTING_INDX = 6,
    PID_SETTING_INDX = 7, // Special-cased: takes a P/I/D sub-parameter
    YAW_OFFSET_SETTING_INDX = 8,
    BIAS_SETTING_INDX = 9,
    DEGREES_PER_SECOND,
    YAW_OFFSET,
    KIWI_MAX_SPEED,
    KIWI_MAX_ROTATION_SPEED,
    KIWI_ROTATION_DEG,
    YAW_ZERO,
    PID_ROTATION_DEG,
    PID_STOP_ANGLE,
    MAX_MOTOR_SPEED_US,
    PID_STOP_ANGLE_BIAS,
    STOP_BUF_LEGTH,
    MOHAWK_BASE,
    MOHAWK_OVERLAY,
    IMU_CONNECTED,
    PID_ON,
    SHOTS_FIRED,
    FIRING_SPEED,
    FIRING_WIDTH,
    LOW_BATTERY_ANIMATION
} SettingIndex;

// Pointers to the live variables. NULL means "name exists but not wired up".
extern float *settings_array[SETTINGS_NUM];

void setup_settings();

// Maps a setting name from the console onto a SettingIndex, or -1.
int setting_index_from_string(const char *s);

// PID gains need their own handlers because one name covers three values and
// changing a gain has to reset the controller.
void set_setting_pid(const char *param, const char *value);

void get_setting_pid(const char *param);

#endif
