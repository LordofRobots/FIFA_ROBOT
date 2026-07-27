// ============================================================================
//  leds.h - On-board 4-LED status ring
//
//  Only one animation is shown at a time. Any number of animations may be
//  "enabled"; leds_resolve_animation() picks the enabled one with the highest
//  priority, so callers can flip flags independently without coordinating.
// ============================================================================

#ifndef LEDS_H
#define LEDS_H
#include <FastLED.h>

// --- Addressable LED Data Output ---
#define LED_INTERNAl_PIN 33

#define LED_COUNT 4
#define BRIGHTNESS 255
#define COLOR_ORDER GRB
#define CHIPSET WS2812B

#define LED_UPDATE_HZ 60
#define LED_UPDATE_MS (1000 / LED_UPDATE_HZ)

// Per-animation frame intervals (ms).
#define LED_PAIRING_ANIMATION_DELAY 150
#define LED_CONNECTING_ANIMATION_DELAY 250
#define LED_LOW_BATTERY_ANIMATION_DELAY 1000

// Size of the enable/priority tables. Deliberately larger than the number of
// enum entries so animations can be added without resizing anything.
#define LED_ANIMATIONS_NUM 10
enum LED_ANIMATIONS
{
    LED_CONNECTING_ANIMATION,
    LED_GAMEPAD_CONNECTED_ANIMATION,
    LED_PAIRING_ANIMATION,
    LED_LOW_BATTERY_ANIMATION,
    LED_ERROR_ANIMATION
};

extern CRGB leds[LED_COUNT];

// Animation currently being rendered (LED_ANIMATIONS value).
extern volatile int led_animation_indx;

void setup_leds();

// Renders one frame of the winning animation. Does not call FastLED.show();
// ledsTask does that once for both strips.
void animate_leds();

void leds_set_animation_enabled(LED_ANIMATIONS animation, bool enabled);
void leds_set_animation_priority(LED_ANIMATIONS animation, uint8_t priority);
int leds_resolve_animation();

#endif
