// ============================================================================
//  command_call.h - Named callbacks for the "call <name>" console command
//
//  A small indirection table so one-shot actions (mostly pairing maintenance
//  and animation tests) can be triggered from serial without giving the parser
//  knowledge of every subsystem.
//
//  Adding one: add an enum entry, a name in kCallbackNameMap and the function
//  pointer in setup_command_call().
// ============================================================================

#ifndef COMMAND_CALL_H
#define COMMAND_CALL_H

// Size of callback_arr; must stay above the highest enum value below.
#define CALLBACKS_NUM 12

enum
{
    FORGET_PAIRED,    // Drop Bluetooth link keys
    DISABLE_NEW,      // Refuse new controller connections
    ENABLE_NEW,       // Accept new controller connections
    RESET_PAIRING,    // Full pairing reset (also clears the stored MAC)
    FIRING_ANIMATION, // Trigger the mohawk firing sweep
};

typedef struct
{
    const char *name;
    int index;
} CallbackNameMap;

// Maps a callback name from the console onto its index, or -1.
int callback_index_from_string(const char *s);

// Invokes a registered callback by index; bounds- and NULL-checked.
void call_command(int call_indx);

void setup_command_call();

void fire_animation();

// Takes arguments, so the parser calls it directly instead of via the table.
void set_firing_color(float r, float g, float b);

#endif
