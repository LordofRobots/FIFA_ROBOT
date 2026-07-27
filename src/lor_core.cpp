// ============================================================================
//  lor_core.cpp - Board pin tables, user button polling, battery monitoring
// ============================================================================

#include "lor_core.h"
#include "logging.h"
#include <Arduino.h>

////////////////////////////////////////////////////////////////////////////////////////////
//                            AUX Port Config                                             //
////////////////////////////////////////////////////////////////////////////////////////////
// --- AUX_Port Pins ---
const uint8_t AUX_PINS[9] = {0, 5, 18, 23, 19, 22, 21, 1, 3}; // AUX_PIN[slot_number]note: slot 0 is imaginary

////////////////////////////////////////////////////////////////////////////////////////////
//                            IO Port Config                                              //
////////////////////////////////////////////////////////////////////////////////////////////
// --- IO_Port Pins ---

const uint8_t IO_PINS[MAX_SLOTS] = {0, 32, 25, 26, 27, 14, 12, 13, 15, 2, 4, 22, 21}; // IO_PIN[slot_number]   note: slot 0 is imaginary

float battery_voltage;
int battery_low = 0; // Latches at 1 once a low reading is seen

bool team = TEAM_ORANGE; // 0 blue / 1 orange

volatile LOR_CORE_Buttons_T LOR_CORE_Buttons = {0, 0, 0, 0, 0};

void setup_buttons()
{
    pinMode(SW_IO, INPUT);
    pinMode(BTN_A, INPUT);
    pinMode(BTN_B, INPUT);
    pinMode(BTN_C, INPUT);
    pinMode(BTN_D, INPUT);

    // Seed the team switch so the first LED frame already uses the right colour.
    LOR_CORE_Buttons.sw_state = digitalRead(SW_IO);
}

void read_buttons()
{
    // Buttons are active-low, hence the inversion.
    LOR_CORE_Buttons.btn_a = !digitalRead(BTN_A);
    LOR_CORE_Buttons.btn_b = !digitalRead(BTN_B);
    LOR_CORE_Buttons.btn_c = !digitalRead(BTN_C);
    LOR_CORE_Buttons.btn_d = !digitalRead(BTN_D);

    LOR_CORE_Buttons.sw_state = digitalRead(SW_IO);

    team = LOR_CORE_Buttons.sw_state;
}

////////////////////////////////////////////////////////////////////////////////////////////
//                            Input voltage / Battery monitor                             //
////////////////////////////////////////////////////////////////////////////////////////////
void battery_monitor_tick()
{
    int vin_raw = analogRead(VIN_SENSE);
    battery_voltage = (vin_raw * VOLT_SLOPE) + VOLT_OFFSET;

    log(LOG_BATTERY, battery_voltage);

    // One-way latch: once flagged, the warning stays on until the next boot.
    if (battery_voltage < BATTERY_LOW_VOLTAGE_THR)
    {
        Serial.printf("------------LOW Battery: %.2f V-------------\n", battery_voltage);

        battery_low = 1;
    }
}
