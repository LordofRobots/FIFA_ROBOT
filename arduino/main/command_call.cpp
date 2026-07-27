// ============================================================================
//  command_call.cpp - Callback table for the "call" command
// ============================================================================

#include "command_call.h"
#include "gamepad.h"
#include "mohawk.h"
#include <Bluepad32.h>

// Indexed by the enum in command_call.h; unregistered slots stay NULL.
void (*callback_arr[CALLBACKS_NUM])(void) = {0};

static const CallbackNameMap kCallbackNameMap[] = {
    {"forget_paired", FORGET_PAIRED},
    {"disable_new", DISABLE_NEW},
    {"enable_new", ENABLE_NEW},
    {"reset_pairing", RESET_PAIRING},
    {"firing_animation", FIRING_ANIMATION}};

// ---------------------------------------------------------------------------
//  Callbacks
// ---------------------------------------------------------------------------

// Clears the Bluetooth bonds only. Note this does not clear the NVS allowlist,
// so the robot still only accepts its known controller - use reset_pairing for
// a full reset.
void forget_paired_callback()
{
    Serial.printf("Calling forget paired\n");
    BP32.forgetBluetoothKeys();
}

void fire_animation()
{
    mohawk_set_overlay_enabled(MOHAWK_OVERLAY_FIRING, true);
}

void disable_new_connections()
{
    BP32.enableNewBluetoothConnections(false);
}

void enable_new_connections()
{
    BP32.enableNewBluetoothConnections(true);
}

void reset_pairing_cmd()
{
    reset_gamepad_pairing_mode();
}

void set_firing_color(float r, float g, float b)
{
    firingColor = CRGB(r, g, b);
}

// ---------------------------------------------------------------------------
//  Table
// ---------------------------------------------------------------------------

void setup_command_call()
{
    callback_arr[FORGET_PAIRED] = forget_paired_callback;
    callback_arr[DISABLE_NEW] = disable_new_connections;
    callback_arr[ENABLE_NEW] = enable_new_connections;
    callback_arr[RESET_PAIRING] = reset_pairing_cmd;
    callback_arr[FIRING_ANIMATION] = fire_animation;
}

int callback_index_from_string(const char *s)
{
    size_t i;

    if (s == NULL)
        return -1;

    for (i = 0; i < (sizeof(kCallbackNameMap) / sizeof(kCallbackNameMap[0])); i++)
    {
        if (strcmp(s, kCallbackNameMap[i].name) == 0)
            return kCallbackNameMap[i].index;
    }

    return -1;
}

void call_command(int call_indx)
{
    if (call_indx < 0 || call_indx >= CALLBACKS_NUM)
    {
        Serial.printf("Invalid callback index: %d\n", call_indx);
        return;
    }

    if (callback_arr[call_indx] == nullptr)
    {
        Serial.printf("Callback not registered at index: %d\n", call_indx);
        return;
    }

    callback_arr[call_indx]();
}
