// ============================================================================
//  solenoid.h - Kicker solenoid with a spam limiter
//
//  The solenoid is fired by the right trigger. A "heat" counter goes up with
//  every shot and decays once per second; at SOLENOID_SPAM_LIMIT the kicker
//  locks out until the heat is fully gone. That protects the coil and the
//  battery from being hammered, and the heat level is mirrored on the mohawk.
// ============================================================================

#ifndef SOLENOID_H
#define SOLENOID_H

// IO_PORT slot number, not a GPIO number.
#define SOLENOID_PIN 10

// How long the coil is energised per shot, in ms.
#define SOLENOID_UPDATE_MS 100

enum Solenoid_states
{
    SOLENOID_UNLOCKED = 0,
    SOLENOID_OVERHEATED
};

// Current heat level, exposed for the mohawk heat bar and telemetry.
extern volatile float g_shots_fired;

// True at the heat limit: the bar turns solid red.
extern volatile bool g_shots_red_cooldown;

// True while the kicker is locked out.
extern volatile bool g_solenoid_overheated;

void setup_solenoid();

// Runs the fire/pulse/lockout state machine. Call every gamepad tick.
void solenoid_tick();

float solenoid_get_shots_fired();

#endif
