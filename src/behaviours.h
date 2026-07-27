// ============================================================================
//  behaviours.h - Button gestures that change robot state
//
//  Every gesture is "hold this combination for N ms, fire once". Called from
//  the gamepad task; each function keeps its own timer and latch.
// ============================================================================

#ifndef BEHAVIOURS_H
#define BEHAVIOURS_H

// Runs every gesture check plus the controller low-battery warning.
void behaviours_tick();

// Both thumb sticks, 1 s -> re-run the ESC arming sequence.
void motors_arming();

// Triangle + D-pad up, 1 s -> zero the heading and re-enable field oriented.
void reset_homing();

// Board button D, 5 s -> forget the paired controller and re-open pairing.
void reset_pairing();

// Cross + D-pad down, 1 s -> switch to robot-oriented driving.
void set_robot_oriented();

#endif
