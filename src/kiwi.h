// ============================================================================
//  kiwi.h - 3-wheel omni ("kiwi") drive mixer
//
//  Takes a polar translation command plus a rotation command and produces one
//  speed per wheel. The wheels sit 120 deg apart at 15/135/255 deg, so each
//  wheel's contribution to a heading is cos(heading - wheel_angle).
//
//  With field-oriented control enabled the stick heading is rotated by the
//  robot's yaw, so "forward" always means the same direction on the field
//  regardless of which way the robot is pointing.
// ============================================================================

#ifndef KIWI_H
#define KIWI_H

// Arduino.h defines this too; keep whichever is already in scope.
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.01745329252f
#endif

// Translation command: magnitude 0..100 and heading in degrees.
extern float kiwi_heading_mag;
extern float kiwi_heading_angle;

// Rotation command, -100..100 (PID output, or the raw stick when PID is off).
extern float kiwi_rotation;

// Informational only - rotation is always mixed in.
extern int kiwi_enable_rotation;

// 1 = field oriented (subtract yaw), 0 = robot oriented.
extern int kiwi_enable_field_oriented;

// Percentage-to-wheel-speed scaling ("set kiwi_speed" / "set kiwi_rotation").
extern float kiwi_max_speed;
extern float kiwi_max_rotation_speed;

// Yaw fed in as the field reference.
extern float field_orieted_angle;

// Mixer output, one per wheel, in the same percentage units as the motors.
extern float kiwi_w1_goal, kiwi_w2_goal, kiwi_w3_goal;

void kiwi_tick();

#endif
