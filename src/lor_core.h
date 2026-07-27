// ============================================================================
//  lor_core.h - LOR Core board support: pin maps, user buttons, battery sense
//
//  The LOR Core carrier board exposes two headers:
//    AUX_PINS[] - 8 general purpose pins (SPI for the IMU lives here)
//    IO_PINS[]  - 12 slots used for motors, solenoid and the IMU reset/INT
//
//  Both arrays are 1-based: index 0 is a placeholder so that the code can use
//  the slot numbers printed on the board directly.
// ============================================================================

#ifndef LOR_CORE_H
#define LOR_CORE_H

#include "stdint.h"
#include <FastLED.h>

// Number of IO_PINS entries, including the unused slot 0.
#define MAX_SLOTS 13

// --- Input Voltage Sensor Input ---
#define VIN_SENSE 34

// --- Voltage scaling (6V = 775, 12V = 1720) ---
// battery_voltage = raw * VOLT_SLOPE + VOLT_OFFSET
#define VOLT_SLOPE 0.0063492
#define VOLT_OFFSET 1.079

// Battery is sampled slowly; it only drives the low-voltage warning.
#define VOLTAGE_POLLING_HZ 0.2
#define VOLTAGE_POOLLING_MS (1000 / VOLTAGE_POLLING_HZ)

// 3S LiPo, warn at 3.3 V/cell.
#define BATTERY_CELL_COUNT 3
#define BATTERY_VOLTAGE_PER_CELL 3.3
#define BATTERY_LOW_VOLTAGE_THR (BATTERY_CELL_COUNT * BATTERY_VOLTAGE_PER_CELL)

// --- Buttons ---
#define BUTTONS_POLLING_HZ 5
#define BUTTONS_POLLING_MS (1000 / BUTTONS_POLLING_HZ)

// All five inputs are active-low except SW_IO, which is read as-is.
#define SW_IO 36 // Team selector slide switch
#define BTN_A 35
#define BTN_B 39
#define BTN_C 38
#define BTN_D 37 // Held 5 s -> reset gamepad pairing (see behaviours.cpp)

// Value of the `team` flag, taken straight from SW_IO.
#define TEAM_BLUE 0
#define TEAM_ORANGE 1

typedef struct LOR_CORE_Buttons
{
    bool sw_state;
    bool btn_a;
    bool btn_b;
    bool btn_c;
    bool btn_d;
} LOR_CORE_Buttons_T;

extern const uint8_t AUX_PINS[9];

extern const uint8_t IO_PINS[MAX_SLOTS];

// Written by buttonsTask, read from other tasks -> volatile.
extern volatile LOR_CORE_Buttons_T LOR_CORE_Buttons;

extern int battery_low;

extern bool team;

void setup_buttons();

void read_buttons();

void battery_monitor_tick();

#endif
