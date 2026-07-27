// ============================================================================
//  kiwi.cpp - Omni-wheel mixing
// ============================================================================

#include "kiwi.h"
#include "math.h"
#include "logging.h"

int kiwi_enable_rotation = 0;
int kiwi_enable_field_oriented = 1;

float kiwi_max_speed = 46.0f;
float kiwi_max_rotation_speed = 32.0f;

float field_orieted_angle = 0;

float kiwi_heading_mag;
float kiwi_heading_angle;
float kiwi_rotation;

float kiwi_w1_goal, kiwi_w2_goal, kiwi_w3_goal;

void kiwi_tick()
{
    float heading = kiwi_heading_angle * DEG_TO_RAD;

    // Rotate the requested heading into the robot frame so that stick
    // directions stay fixed relative to the field.
    if (kiwi_enable_field_oriented)
    {
        heading -= (field_orieted_angle * DEG_TO_RAD);
    }

    log(LOG_FIELD_ORIENTED, "FIELD ANGLE:", field_orieted_angle);

    log(LOG_FIELD_ORIENTED, "HEADING:", heading);

    // Project the translation vector onto each wheel's drive direction.
    float w1 = (kiwi_max_speed / 100) * kiwi_heading_mag * cosf(heading - 15.0f * DEG_TO_RAD);
    float w2 = (kiwi_max_speed / 100) * kiwi_heading_mag * cosf(heading - 135.0f * DEG_TO_RAD);
    float w3 = (kiwi_max_speed / 100) * kiwi_heading_mag * cosf(heading - 255.0f * DEG_TO_RAD);

    // Spinning in place means driving all three wheels the same way, so
    // rotation is a simple offset on top of translation.
    float rotation = (kiwi_rotation * kiwi_max_rotation_speed / 100.0f);

    w1 += rotation;
    w2 += rotation;
    w3 += rotation;

    log(LOG_G_STRING, "KIWI rotation", kiwi_enable_rotation);

    kiwi_w1_goal = w1;
    kiwi_w2_goal = w2;
    kiwi_w3_goal = w3;

    log(LOG_KIWI, kiwi_w1_goal, kiwi_w2_goal, kiwi_w3_goal);
}
