// ============================================================================
//  leds.cpp - Status ring animations
//
//  Each animation is a non-blocking function: it keeps its own static timer and
//  only touches the LED buffer when its frame interval has elapsed.
//
//  The enable flags are written from several tasks (gamepad, battery,
//  behaviours), so all access to the flag/priority tables is done inside a
//  critical section.
// ============================================================================

#include "leds.h"
#include <FastLED.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "lor_core.h"

CRGB leds[LED_COUNT];

volatile int led_animation_indx = 0;
volatile int prev_animation_indx = 0; // Used to detect animation changes

static bool animations_arr[LED_ANIMATIONS_NUM] = {0};
static uint8_t animations_priority[LED_ANIMATIONS_NUM] = {0};
static portMUX_TYPE leds_anim_mux = portMUX_INITIALIZER_UNLOCKED;

void setup_leds()
{
    FastLED.addLeds<CHIPSET, LED_INTERNAl_PIN, COLOR_ORDER>(leds, LED_COUNT);
    FastLED.setBrightness(BRIGHTNESS);
    FastLED.clear();
    FastLED.show();

    // Default single-layer priorities (higher value wins).
    animations_priority[LED_CONNECTING_ANIMATION] = 10;
    animations_priority[LED_GAMEPAD_CONNECTED_ANIMATION] = 20;
    animations_priority[LED_LOW_BATTERY_ANIMATION] = 30;
    animations_priority[LED_PAIRING_ANIMATION] = 40;
    animations_priority[LED_ERROR_ANIMATION] = 50;

    // Boot state: waiting for a controller.
    animations_arr[LED_CONNECTING_ANIMATION] = true;
}

void leds_set_animation_enabled(LED_ANIMATIONS animation, bool enabled)
{
    if (animation < 0 || animation >= LED_ANIMATIONS_NUM)
    {
        return;
    }
    portENTER_CRITICAL(&leds_anim_mux);
    animations_arr[animation] = enabled;
    portEXIT_CRITICAL(&leds_anim_mux);
}

void leds_set_animation_priority(LED_ANIMATIONS animation, uint8_t priority)
{
    if (animation < 0 || animation >= LED_ANIMATIONS_NUM)
    {
        return;
    }
    portENTER_CRITICAL(&leds_anim_mux);
    animations_priority[animation] = priority;
    portEXIT_CRITICAL(&leds_anim_mux);
}

// Highest-priority enabled animation, or the pairing animation if none are on.
int leds_resolve_animation()
{
    int selected = LED_PAIRING_ANIMATION;
    uint8_t selected_priority = 0;
    bool found = false;

    portENTER_CRITICAL(&leds_anim_mux);
    for (int i = 0; i < LED_ANIMATIONS_NUM; i++)
    {
        if (!animations_arr[i])
        {
            continue;
        }

        if (!found || animations_priority[i] > selected_priority)
        {
            selected = i;
            selected_priority = animations_priority[i];
            found = true;
        }
    }

    if (!found)
    {
        selected = LED_PAIRING_ANIMATION;
    }
    portEXIT_CRITICAL(&leds_anim_mux);

    led_animation_indx = selected;
    return selected;
}

// ---------------------------------------------------------------------------
//  Animations
// ---------------------------------------------------------------------------

// Solid white. Refreshed once a second; nothing clears it in between.
void error_animation()
{
    static uint32_t now, prev;

    now = millis();

    if (now > prev + 1000)
    {
        prev = now;

        fill_solid(leds, 4, CRGB(255, 255, 255));
    }
}

// Green flash on the transition into this animation, then steady team colour.
void connected_animation()
{
    static uint32_t now, prev;

    now = millis();

    if (prev_animation_indx != led_animation_indx)
    {
        prev = now;
        fill_solid(leds, 4, CRGB(0, 255, 0));
    }

    if (now > prev + 1000)
    {
        prev = now;

        if (team == TEAM_BLUE)
        {
            fill_solid(leds, 4, CRGB(0, 0, 255));
        }
        else
        {
            fill_solid(leds, 4, CRGB(255, 60, 0));
        }
    }
}

// Alternating blue/orange chequer on the two LED pairs.
void pairing_animation()
{
    static uint8_t led_state = 0;
    static uint32_t now, prev;

    now = millis();

    if (now > prev + LED_PAIRING_ANIMATION_DELAY)
    {
        prev = now;

        switch (led_state)
        {
        case 0:
            leds[0] = CRGB(0, 0, 200);
            leds[2] = CRGB(0, 0, 200);
            leds[1] = CRGB(255, 60, 0);
            leds[3] = CRGB(255, 60, 0);
            led_state = 1;

            break;

        case 1:
            leds[1] = CRGB(0, 0, 200);
            leds[3] = CRGB(0, 0, 200);
            leds[0] = CRGB(255, 60, 0);
            leds[2] = CRGB(255, 60, 0);
            // Falls through to default, which sends the state back to 0.

        default:
            led_state = 0;
            break;
        }
    }
}

// Blue ring with a single orange LED chasing around it.
void awaiting_connection_animation()
{
    static uint8_t led_state = 0;
    static uint32_t now, prev;

    now = millis();

    if (now > prev + LED_CONNECTING_ANIMATION_DELAY)
    {
        prev = now;

        fill_solid(leds, 4, CRGB(0, 0, 255));

        leds[led_state] = CRGB(255, 60, 0);

        led_state++;
        led_state %= 4;
    }
}

// 0.5 Hz red blink.
void low_battery_animation()
{
    static uint8_t led_state = 0;
    static uint32_t now, prev;

    now = millis();

    if (now > prev + LED_LOW_BATTERY_ANIMATION_DELAY)
    {
        prev = now;

        switch (led_state)
        {
        case 0:
            fill_solid(leds, 4, CRGB(0, 0, 0));
            break;
        case 1:
            fill_solid(leds, 4, CRGB(255, 0, 0));
            break;

        default:
            break;
        }

        led_state++;
        led_state %= 2;
    }
}

// Renders one frame of whichever animation currently wins.
void animate_leds()
{
    switch (leds_resolve_animation())
    {
    case LED_CONNECTING_ANIMATION:
        awaiting_connection_animation();
        break;

    case LED_GAMEPAD_CONNECTED_ANIMATION:
        connected_animation();
        break;

    case LED_PAIRING_ANIMATION:
        pairing_animation();
        break;

    case LED_LOW_BATTERY_ANIMATION:
        low_battery_animation();
        break;

    case LED_ERROR_ANIMATION:
        error_animation();
        break;

    default:
        error_animation();
        break;
    }

    prev_animation_indx = led_animation_indx;
}
