// ============================================================================
//  gamepad.h - Bluepad32 controller input and controller-side feedback
//
//  Pairing policy: the first controller that connects is written to an NVS
//  allowlist and the radio then refuses anything else, so the robot cannot be
//  hijacked mid-match. Holding button D on the board clears that lock
//  (see reset_gamepad_pairing_mode / behaviours.cpp).
//
//  Controller LED + rumble effects use the same enable/priority scheme as the
//  status ring: set flags freely, the highest priority one plays.
// ============================================================================

#ifndef GAMEPAD_H
#define GAMEPAD_H

#include <stdint.h>

#define GAMEPAD_UPDATE_HZ 60
#define GAMEPAD_UPDATE_MS (1000 / GAMEPAD_UPDATE_HZ)

// Effect timings (ms).
#define GAMEPAD_IDLE_COLOR_ANIMATION_MS 10000
#define GAMEPAD_LOW_BTR_ANIMATION_MS 500
#define GAMPEAD_JUST_CONNECTED_ANIMATION_DELAY 500

typedef enum
{
    GAMEPAD_IDLE_ANIMATION_INDX = 0,
    GAMEPAD_LOW_BTR_ANIMATION_INDX,
    GAMEPAD_JUST_CONNECTED_ANIMATION_INDX,
    GAMEPAD_SHORT_RUMBLE_ANIMATION_INDX,
    GAMEPAD_OVERHEAT_RUMBLE_ANIMATION_INDX
} Gamepad_animations_enum;

#define GAMEPAD_ANIMATIONS_NUM 5

// Snapshot of the controller, refreshed once per bluetooth_tick().
typedef struct Gamepad_Data
{
    int lx_raw; // left stick  -512..512
    int ly_raw;
    int rx_raw; // right stick
    int ry_raw;

    // Derived drive commands (see joystick_to_speed).
    float movement_angle; // degrees, 0 = forward, CW positive
    float movement_mag;   // 0..100
    float rotation_mag;   // -100..100

    bool thumbR; // Both thumbs held 1 s -> re-arm the ESCs
    bool thumbL;

    bool btn_x;
    bool btn_o;
    bool btn_s;
    bool btn_t;

    bool btn_u; // D-pad
    bool btn_r;
    bool btn_d;
    bool btn_l;

    bool l1;
    uint32_t l2; // Analog brake, 0..1023
    bool r1;
    uint32_t r2; // Analog throttle, 0..1023 - fires the solenoid above 800

    int battery;
} Gamepad_Data_t;

extern volatile Gamepad_Data_t Gamepad_Data;

extern volatile int gamepad_animation;

extern int gamepad_connected;

// Stick response shaping, live-tunable via "set exponent" / "set deadband".
extern float exponent;
extern float joystick_deadband;

// Enables one animation and disables all others.
void set_gamepad_animation(int animation_indx);

void gamepad_set_animation_enabled(Gamepad_animations_enum animation, bool enabled);
void gamepad_set_animation_priority(Gamepad_animations_enum animation, uint8_t priority);
int gamepad_resolve_animation();

void gamepad_setup();

// Polls Bluepad32, refreshes Gamepad_Data and plays controller feedback.
void bluetooth_tick();

void print_bluepad32_bonded_macs();

// Drops the current controller and re-opens pairing (clears the NVS allowlist).
void reset_gamepad_pairing_mode();

#endif
