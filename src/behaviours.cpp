// ============================================================================
//  behaviours.cpp - Press-and-hold gestures
//
//  All four gestures share the same shape:
//
//    released            -> reset the timer and the one-shot latch
//    first frame of hold -> start the timer
//    held past the delay -> fire once, latched until released
//
//  The hold requirement is deliberate: every one of these actions is disruptive
//  mid-match, so none of them can be triggered by a stray press.
// ============================================================================

#include "behaviours.h"
#include "gamepad.h"
#include "motors.h"
#include "leds.h"
#include "lor_core.h"
#include "imu.h"
#include "kiwi.h"
#include "pid.h"

// Hold durations, in ms.
#define RESET_PAIRING_HOLD_DELAY_MS 5000
#define RESET_HOMING_HOLD_DELAY_MS 1000
#define ARMING_HOLD_DELAY_MS 1000

void behaviours_tick()
{
    // Warn on the controller's own battery, not the robot's.
    gamepad_set_animation_enabled(GAMEPAD_LOW_BTR_ANIMATION_INDX, Gamepad_Data.battery < 100);

    reset_pairing();
    motors_arming();
    reset_homing();
    set_robot_oriented();
}

// Board button D: drop the controller, clear the stored MAC, show the pairing
// animation. Longest hold of the four, since it ends the match.
void reset_pairing()
{
    static uint32_t hold_time, now;
    static bool first_press = 1;
    static bool trigger_reset = 0;

    static bool held_down;

    now = millis();

    held_down = LOR_CORE_Buttons.btn_d;

    if (!held_down)
    {
        // reset hold time when released
        hold_time = now;
        trigger_reset = 0;
        first_press = 1;
        return;
    }
    else if (held_down && first_press)
    {
        // first press
        hold_time = millis();
        first_press = 0;
        return;
    }
    else if (!first_press && now > hold_time + RESET_PAIRING_HOLD_DELAY_MS && !trigger_reset)
    {
        // set pairing animation
        trigger_reset = 1;
        reset_gamepad_pairing_mode();
        leds_set_animation_enabled(LED_PAIRING_ANIMATION, 1);
    }
}

// Triangle + D-pad up: make the current heading the new zero and clear the
// controller state, so the driver can re-reference "forward" mid-match.
void reset_homing()
{
    static uint32_t hold_time, now;
    static bool first_press = 1;
    static bool trigger_reset = 0;

    static bool held_down;

    now = millis();

    held_down = Gamepad_Data.btn_t && Gamepad_Data.btn_u;

    if (!held_down)
    {
        // reset hold time when released
        hold_time = now;
        trigger_reset = 0;
        first_press = 1;
        return;
    }
    else if (held_down && first_press)
    {
        // first press
        hold_time = millis();
        first_press = 0;
        return;
    }
    else if (!first_press && now > hold_time + RESET_HOMING_HOLD_DELAY_MS && !trigger_reset)
    {
        trigger_reset = 1;
        pid_reset();
        pid.setpoint = 0;
        pid_setpoint = 0;
        kiwi_enable_field_oriented = 1;
        imu_set_zero();
        gamepad_set_animation_enabled(GAMEPAD_SHORT_RUMBLE_ANIMATION_INDX, 1);
    }
}

// Cross + D-pad down: fall back to robot-oriented driving, e.g. if the heading
// reference has drifted. reset_homing() turns field oriented back on.
void set_robot_oriented()
{
    static uint32_t hold_time, now;
    static bool first_press = 1;
    static bool trigger_reset = 0;

    static bool held_down;

    now = millis();

    held_down = Gamepad_Data.btn_x && Gamepad_Data.btn_d;

    if (!held_down)
    {
        // reset hold time when released
        hold_time = now;
        trigger_reset = 0;
        first_press = 1;
        return;
    }
    else if (held_down && first_press)
    {
        // first press
        hold_time = millis();
        first_press = 0;
        return;
    }
    else if (!first_press && now > hold_time + RESET_HOMING_HOLD_DELAY_MS && !trigger_reset)
    {
        trigger_reset = 1;
        kiwi_enable_field_oriented = 0;
        gamepad_set_animation_enabled(GAMEPAD_SHORT_RUMBLE_ANIMATION_INDX, 1);
    }
}

// Both thumb sticks: force a re-arm. Clearing `armed` first also stops the
// motors immediately, which makes this the effective panic stop.
void motors_arming()
{
    static uint32_t hold_time, now;
    static bool first_press = 1;
    static bool trigger_arm = 0;

    static bool held_down;

    now = millis();

    held_down = Gamepad_Data.thumbL && Gamepad_Data.thumbR;

    if (!held_down)
    {
        // reset hold time when released
        hold_time = now;
        trigger_arm = 0;
        first_press = 1;
        return;
    }
    else if (held_down && first_press)
    {
        // first press
        hold_time = millis();
        first_press = 0;
        return;
    }
    else if (!first_press && now > hold_time + ARMING_HOLD_DELAY_MS && !trigger_arm)
    {
        trigger_arm = 1;
        armed = 0;
        arm_motors();
    }
}
