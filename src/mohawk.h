// ============================================================================
//  mohawk.h - 18-LED "mohawk" strip
//
//  The strip is physically bent, so it is driven through a 2D map instead of by
//  index: a handful of anchor points give the (x, y) of known LEDs and the rest
//  are interpolated. Animations are then written in terms of x/y, which makes
//  sweeps and columns look right on the real geometry.
//
//  Rendering is two layers per frame:
//    base    - persistent state (connecting / connected / low battery)
//    overlay - transient events (firing sweep, IMU drop, shot heat bar), the
//              highest-priority enabled one wins
// ============================================================================

#ifndef MOHAWK_H
#define MOHAWK_H
#include <stdint.h>
#include "FastLED.h"

#define BRIGHTNESS 255
#define COLOR_ORDER GRB
#define CHIPSET WS2812B
#define MOHAWK_PIN 21 // Direct GPIO number, not an IO_PINS slot

#define LED_UPDATE_HZ 60
#define LED_UPDATE_MS (1000 / LED_UPDATE_HZ)

#define MOHAWK_LED_COUNT 18

// A known LED position, used to build the interpolated 2D map.
struct MohawkAnchor
{
    uint16_t led; // LED index at this known point
    float x;
    float y;
};

struct XY
{
    float x;
    float y;
};

enum MohawkBaseAnimation
{
    MOHAWK_BASE_CONNECTING = 0,
    MOHAWK_BASE_CONNECTED,
    MOHAWK_BASE_LOW_BATTERY,
    MOHAWK_BASE_COUNT
};

enum MohawkOverlayAnimation
{
    MOHAWK_OVERLAY_NONE = 0,
    MOHAWK_OVERLAY_SHOTS_FIRED,
    MOHAWK_OVERLAY_FIRING,
    MOHAWK_OVERLAY_PULSE,
    MOHAWK_IMU_DROP,
    MOHAWK_OVERLAY_COUNT,
};

// Currently selected layers. Held as float so they can be poked live through
// the settings system ("set base_animation" / "set overlay_animation").
extern float g_baseAnimation;
extern float g_overlayAnimation;

// Firing sweep tuning: x units per ms and the lit half-width in x units.
extern float firing_speedPerMs;
extern float firing_width;
extern float low_battery;

extern CRGB firingColor;

void setup_mohawk();

void mohawk_set_base_animation(MohawkBaseAnimation animation);
void mohawk_set_overlay_enabled(MohawkOverlayAnimation animation, bool enabled);
void mohawk_set_overlay_priority(MohawkOverlayAnimation animation, uint8_t priority);

// Renders one frame (base then overlay). Does not call FastLED.show().
void mohawk_tick();

#endif
