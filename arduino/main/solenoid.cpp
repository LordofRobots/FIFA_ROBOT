// ============================================================================
//  solenoid.cpp - Kicker firing, pulse timing and overheat lockout
// ============================================================================

#include "solenoid.h"
#include "lor_core.h"
#include <Arduino.h>
#include <stdint.h>
#include "gamepad.h"
#include "logging.h"
#include "mohawk.h"

// One heat unit decays per second...
static constexpr uint32_t SOLENOID_SPAM_GAP_MS = 1000;
// ...and this many accumulated units trips the lockout.
static constexpr uint8_t SOLENOID_SPAM_LIMIT = 4;
// Minimum gap between two accepted shots.
static constexpr uint32_t SOLENOID_FIRE_DEBOUNCE_MS = 50;

volatile float g_shots_fired = 0.0f;
volatile bool g_shots_red_cooldown = false;
volatile bool g_solenoid_overheated = false;

void setup_solenoid()
{
    pinMode(IO_PINS[SOLENOID_PIN], OUTPUT);
}

void solenoid_tick()
{
    static uint32_t now, pulse_start = 0;
    static uint32_t heat_decay_prev_ms = 0;
    static int state = SOLENOID_UNLOCKED;
    static bool press_latched = false; // Trigger must be released between shots
    static bool pulse_active = false;
    static bool pending_overheat = false; // Lock out after the current pulse
    static uint32_t debounce_until_ms = 0;
    static uint32_t total_press_count = 0;
    static uint8_t heat = 0;

    now = millis();
    if (heat_decay_prev_ms == 0)
    {
        heat_decay_prev_ms = now;
    }

    log(LOG_SOLENOID_STRING, "Solenoid R2:", Gamepad_Data.r2);

    // Cool down one unit per interval.
    if (now - heat_decay_prev_ms >= SOLENOID_SPAM_GAP_MS)
    {
        heat_decay_prev_ms = now;
        if (heat > 0)
        {
            heat--;
        }
    }

    g_shots_fired = (float)heat;
    g_shots_red_cooldown = (heat >= SOLENOID_SPAM_LIMIT);

    // Lockout only clears once the coil has had time to cool completely.
    if (g_solenoid_overheated && heat == 0)
    {
        g_solenoid_overheated = false;
        state = SOLENOID_UNLOCKED;
    }

    switch (state)
    {
    case SOLENOID_UNLOCKED:
        // Analog trigger past half travel counts as a press.
        if (Gamepad_Data.r2 > 800 && !press_latched && now >= debounce_until_ms)
        {
            press_latched = true;
            pulse_active = true;
            pulse_start = now;
            debounce_until_ms = now + SOLENOID_FIRE_DEBOUNCE_MS;
            heat_decay_prev_ms = now; // Restart the decay window on each shot
            total_press_count++;
            log(LOG_SOLENOID_STRING, "Solenoid presses:", total_press_count);

            if (heat < 255)
            {
                heat++;
            }
            g_shots_fired = (float)heat;
            g_shots_red_cooldown = (heat >= SOLENOID_SPAM_LIMIT);
            // This accepted shot should still fire; overheat applies to following presses.
            gamepad_set_animation_enabled(GAMEPAD_SHORT_RUMBLE_ANIMATION_INDX, 1);
            mohawk_set_overlay_enabled(MOHAWK_OVERLAY_FIRING, 1);
            if (heat >= SOLENOID_SPAM_LIMIT)
            {
                // Let this accepted shot finish its full pulse before locking out.
                pending_overheat = true;
            }
        }

        if (Gamepad_Data.r2 <= 800)
        {
            press_latched = false;
        }

        if (pulse_active)
        {
            if (now - pulse_start < SOLENOID_UPDATE_MS)
            {
                log(LOG_SOLENOID_STRING, "Writing one", Gamepad_Data.r2);
                digitalWrite(IO_PINS[SOLENOID_PIN], 1);
            }
            else
            {
                // Pulse finished: de-energise, then apply a deferred lockout.
                pulse_active = false;
                log(LOG_SOLENOID_STRING, "Writing zero", Gamepad_Data.r2);
                digitalWrite(IO_PINS[SOLENOID_PIN], 0);
                if (pending_overheat)
                {
                    g_solenoid_overheated = true;
                    state = SOLENOID_OVERHEATED;
                    gamepad_set_animation_enabled(GAMEPAD_OVERHEAT_RUMBLE_ANIMATION_INDX, 1);
                    pending_overheat = false;
                }
            }
        }
        else
        {
            // Idle: coil off. Same deferred lockout check, for the case where
            // the pulse already ended on an earlier tick.
            log(LOG_SOLENOID_STRING, "Writing zero", Gamepad_Data.r2);
            digitalWrite(IO_PINS[SOLENOID_PIN], 0);
            if (pending_overheat)
            {
                g_solenoid_overheated = true;
                state = SOLENOID_OVERHEATED;
                gamepad_set_animation_enabled(GAMEPAD_OVERHEAT_RUMBLE_ANIMATION_INDX, 1);
                pending_overheat = false;
            }
        }
        break;

    case SOLENOID_OVERHEATED:
        // Trigger is ignored entirely until the heat decays to zero.
        g_solenoid_overheated = true;
        log(LOG_SOLENOID_STRING, "Writing zero (overheated)", Gamepad_Data.r2);
        digitalWrite(IO_PINS[SOLENOID_PIN], 0);
        break;
    default:
        break;
    }
}

float solenoid_get_shots_fired()
{
    return g_shots_fired;
}
