// ============================================================================
//  mohawk.cpp - Mohawk strip 2D mapping and animations
// ============================================================================

#include "mohawk.h"
#include "lor_core.h"
#include "solenoid.h"
#include <FastLED.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

CRGB mohawk_leds[MOHAWK_LED_COUNT];

// Interpolated (x, y) for every LED; built once in setup_mohawk().
XY xyMap[MOHAWK_LED_COUNT];

// Physical shape of the strip: it runs right-to-left along the top (0..7),
// down the front face (8..9), then left-to-right along the bottom (10..17).
MohawkAnchor anchors[] = {
    {0, 7.5f, 3.0f},
    {7, 0.5f, 3.0f},

    {8, 0.0f, 2.0f},
    {9, 0.0f, 1.0f},

    {10, 0.5f, 0.0f},
    {17, 7.5f, 0.0f}};

float g_baseAnimation = MOHAWK_BASE_CONNECTING;
float g_overlayAnimation = MOHAWK_OVERLAY_NONE;

CRGB firingColor = CRGB(200, 200, 200);
float firing_speedPerMs = 0.1f;
float firing_width = 3.0f;
float low_battery = 0;

struct OverlayState
{
    bool enabled;
    uint8_t priority;
};

// Higher priority wins. SHOTS_FIRED is always enabled so the heat bar shows
// whenever nothing more urgent is running.
static OverlayState g_overlayStates[MOHAWK_OVERLAY_COUNT] = {
    {false, 0},   // NONE
    {true, 70},   // Shots fired (always on, below firing)
    {false, 80},  // FIRING
    {false, 50},  // PULSE
    {false, 100}, // Imu error
};
static portMUX_TYPE mohawk_anim_mux = portMUX_INITIALIZER_UNLOCKED;

static CRGB teamColor()
{
    if (team == TEAM_BLUE)
    {
        return CRGB(0, 0, 255);
    }
    return CRGB(255, 60, 0);
}

// ---------------------------------------------------------------------------
//  Shot heat bar
//
//  Draws the solenoid heat level as columns filling in from the right (x=7)
//  towards the left, coloured green -> yellow -> orange -> red. Once the kicker
//  is locked out the filled columns blink red, faster the closer the coil is to
//  being usable again.
// ---------------------------------------------------------------------------
static void apply_shots_fired_fill_by_x(CRGB fillColor)
{
    static bool blinkOn = true;
    static uint32_t blinkPrevMs = 0;
    static bool prevOverheated = false;
    const float shotsFired = solenoid_get_shots_fired();
    int columnsToFill = (int)shotsFired;
    if (columnsToFill < 0)
    {
        columnsToFill = 0;
    }
    if (columnsToFill > 4)
    {
        columnsToFill = 4;
    }

    if (g_solenoid_overheated)
    {
        const uint32_t now = millis();
        uint16_t blinkIntervalMs = 500; // slowest at 4
        switch (columnsToFill)
        {
        case 1:
            blinkIntervalMs = 120; // fastest
            break;
        case 2:
            blinkIntervalMs = 220;
            break;
        case 3:
            blinkIntervalMs = 350;
            break;
        case 4:
        default:
            blinkIntervalMs = 500;
            break;
        }

        // Restart the blink in the "on" phase when overheat begins.
        if (!prevOverheated)
        {
            blinkOn = true;
            blinkPrevMs = now;
        }
        else if (now - blinkPrevMs >= blinkIntervalMs)
        {
            blinkPrevMs = now;
            blinkOn = !blinkOn;
        }

        for (int led = 0; led < MOHAWK_LED_COUNT; led++)
        {
            int xColumn = (int)floorf(xyMap[led].x);
            if (xColumn < 0)
            {
                xColumn = 0;
            }
            if (xColumn > 7)
            {
                xColumn = 7;
            }
            if (xColumn >= (8 - columnsToFill))
            {

                if (blinkOn)
                {
                    mohawk_leds[led] = CRGB(255, 0, 0);
                }
                else
                {
                    mohawk_leds[led] = teamColor();
                }
            }
        }
        prevOverheated = true;
        return;
    }

    prevOverheated = false;

    (void)fillColor;
    const CRGB heatColors[4] = {
        CRGB(0, 255, 0),   // green
        CRGB(255, 255, 0), // yellow
        CRGB(255, 120, 0), // orange
        CRGB(255, 0, 0)    // red
    };

    // Fill by X column on the 2D map: first x=7, then x=6, ... down to x=0.
    // First filled column is green, then yellow, then orange, then red.
    for (int led = 0; led < MOHAWK_LED_COUNT; led++)
    {
        int xColumn = (int)floorf(xyMap[led].x);
        if (xColumn < 0)
        {
            xColumn = 0;
        }
        if (xColumn > 7)
        {
            xColumn = 7;
        }
        if (xColumn >= (8 - columnsToFill))
        {
            int step = 7 - xColumn; // 0 for first filled column (x=7)
            if (step < 0)
            {
                step = 0;
            }
            if (step > 3)
            {
                step = 3;
            }
            if (g_shots_red_cooldown)
            {
                mohawk_leds[led] = CRGB(255, 0, 0);
            }
            else
            {
                mohawk_leds[led] = heatColors[step];
            }
        }
    }
}

// ---------------------------------------------------------------------------
//  2D map construction
// ---------------------------------------------------------------------------

float lerp(float a, float b, float t)
{
    return a + (b - a) * t;
}

// Linearly interpolates positions for every LED between two anchors.
void mapSegment(XY *xyMap, const MohawkAnchor &a, const MohawkAnchor &b)
{
    uint16_t start = a.led;
    uint16_t end = b.led;

    if (end <= start)
        return;

    for (uint16_t i = start; i <= end; i++)
    {
        float t = (float)(i - start) / (float)(end - start);

        xyMap[i].x = lerp(a.x, b.x, t);
        xyMap[i].y = lerp(a.y, b.y, t);
    }
}

void buildXYMap(XY *xyMap, const MohawkAnchor *anchors, uint8_t anchorCount)
{
    if (anchorCount < 2)
        return;

    for (uint8_t i = 0; i < anchorCount - 1; i++)
    {
        mapSegment(xyMap, anchors[i], anchors[i + 1]);
    }
}

void setup_mohawk()
{
    pinMode(MOHAWK_PIN, OUTPUT);

    FastLED.addLeds<CHIPSET, MOHAWK_PIN, COLOR_ORDER>(mohawk_leds, MOHAWK_LED_COUNT);
    FastLED.setBrightness(BRIGHTNESS);
    FastLED.clear();
    FastLED.show();

    buildXYMap(xyMap, anchors, sizeof(anchors) / sizeof(anchors[0]));
}

// ---------------------------------------------------------------------------
//  Layer selection
// ---------------------------------------------------------------------------

void mohawk_set_base_animation(MohawkBaseAnimation animation)
{
    portENTER_CRITICAL(&mohawk_anim_mux);
    g_baseAnimation = animation;
    portEXIT_CRITICAL(&mohawk_anim_mux);
}

void mohawk_set_overlay_enabled(MohawkOverlayAnimation animation, bool enabled)
{
    if (animation <= MOHAWK_OVERLAY_NONE || animation >= MOHAWK_OVERLAY_COUNT)
    {
        return;
    }
    portENTER_CRITICAL(&mohawk_anim_mux);
    g_overlayStates[animation].enabled = enabled;
    portEXIT_CRITICAL(&mohawk_anim_mux);
}

void mohawk_set_overlay_priority(MohawkOverlayAnimation animation, uint8_t priority)
{
    if (animation <= MOHAWK_OVERLAY_NONE || animation >= MOHAWK_OVERLAY_COUNT)
    {
        return;
    }
    portENTER_CRITICAL(&mohawk_anim_mux);
    g_overlayStates[animation].priority = priority;
    portEXIT_CRITICAL(&mohawk_anim_mux);
}

// ---------------------------------------------------------------------------
//  Base layers
//
//  Each takes a `reset` flag, set on the frame the layer becomes active, so it
//  can restart its phase instead of continuing from wherever it left off.
//  Phase is advanced by elapsed milliseconds, so the look does not change if
//  the frame rate does.
// ---------------------------------------------------------------------------

// Rainbow scrolling along x: "no controller yet".
static void render_base_connecting(bool reset)
{
    static uint32_t prevMs = 0;
    static float phaseOffset = 0.0f;
    const uint32_t now = millis();

    if (reset || prevMs == 0)
    {
        phaseOffset = 0.0f;
        prevMs = now;
    }
    else
    {
        const uint32_t deltaMs = now - prevMs;
        prevMs = now;
        phaseOffset += (float)deltaMs * 0.06f;
    }

    const float spatialScale = 18.0f;
    for (uint16_t i = 0; i < MOHAWK_LED_COUNT; i++)
    {
        const float phase = (xyMap[i].x * spatialScale) + phaseOffset;
        mohawk_leds[i] = CHSV((uint8_t)phase, 255, 255);
    }
}

// Slow diagonal brightness wave in the team colour: "connected".
static void render_base_connected()
{
    static uint32_t prevMs = 0;
    static float phaseOffset = 0.0f;
    const uint32_t now = millis();

    // Slow drift for a subtle connected-state motion.
    if (prevMs == 0)
    {
        prevMs = now;
    }
    else
    {
        const uint32_t deltaMs = now - prevMs;
        prevMs = now;
        phaseOffset += (float)deltaMs * 0.0035f;
    }

    // Diagonal wave: mostly x-driven with a smaller y contribution.
    const float kx = 1.0f;
    const float ky = 0.55f;
    const float spatialScale = 1.7f; // slightly wider spacing between peaks/dips

    for (uint16_t i = 0; i < MOHAWK_LED_COUNT; i++)
    {
        const float diag = (xyMap[i].x * kx) + (xyMap[i].y * ky);
        const float wave = sinf((diag * spatialScale) + phaseOffset); // -1..1
        const float normalized = 0.5f * (wave + 1.0f);                // 0..1
        const uint8_t value = (uint8_t)(80.0f + normalized * 175.0f); // ~80..255
        CRGB c = teamColor();
        c.nscale8_video(value);
        mohawk_leds[i] = c;
    }
}

// Whole strip pulsing red.
static void render_base_low_battery(bool reset)
{
    static uint32_t prevMs = 0;
    static float phaseOffset = 0.0f;
    const uint32_t now = millis();

    if (reset || prevMs == 0)
    {
        phaseOffset = 0.0f;
        prevMs = now;
    }
    else
    {
        const uint32_t deltaMs = now - prevMs;
        prevMs = now;
        phaseOffset += (float)deltaMs * 0.06f;
    }

    uint8_t pulse = (uint8_t)(sin8((uint8_t)phaseOffset));
    uint8_t value = scale8_video(pulse, 230);
    fill_solid(mohawk_leds, MOHAWK_LED_COUNT, CHSV(0, 255, value));
}

// ---------------------------------------------------------------------------
//  Extra indicators
//
//  These paint over the front-face LEDs (8 and 9) only, so they can coexist
//  with whatever base/overlay is running.
// ---------------------------------------------------------------------------

// 1 Hz red blink on the front face while the robot battery is low. Drawn last
// in mohawk_tick() so it is always visible.
void render_low_battery()
{
    static uint32_t prevMs = 0;
    static uint32_t now = 0;
    static int animation_state = 0;
    static CRGB color;

    now = millis();

    if (prevMs == 0)
    {
        animation_state = 0;
        prevMs = now;
    }

    if (now > prevMs + 1000)
    {
        prevMs = now;
        switch (animation_state)
        {
        case 0:
            color = CRGB(255, 0, 0);
            animation_state = 1;
            break;

        case 1:
            color = CRGB(0, 0, 0);
            animation_state = 0;
            break;

        default:
            break;
        }
    }

    mohawk_leds[8] = color;
    mohawk_leds[9] = color;
}

// Three white blinks on the front face when the IMU drops out, then the overlay
// disables itself.
static void render_imu_error(bool reset)
{
    static uint32_t prevMs = 0;
    static uint8_t step = 0;
    static CRGB error_color = CRGB(0, 0, 0);
    const uint32_t now = millis();

    if (reset || prevMs == 0)
    {
        step = 0;
        error_color = CRGB(100, 100, 100); // start visible immediately
        prevMs = now;
    }

    // 3 pulses at 500 ms per phase: ON/OFF/ON/OFF/ON/OFF then disable.
    if (now - prevMs >= 500)
    {
        prevMs = now;
        step++;
        if (step >= 6)
        {
            portENTER_CRITICAL(&mohawk_anim_mux);
            g_overlayStates[MOHAWK_IMU_DROP].enabled = 0;
            portEXIT_CRITICAL(&mohawk_anim_mux);
            error_color = CRGB(0, 0, 0);
            step = 0;
            prevMs = 0;
        }
        else
        {
            error_color = (step % 2 == 0) ? CRGB(100, 100, 100) : CRGB(0, 0, 0);
        }
    }

    mohawk_leds[8] = error_color;
    mohawk_leds[9] = error_color;
}

// ---------------------------------------------------------------------------
//  Overlays
// ---------------------------------------------------------------------------

// A bright band sweeping along x, fired on every shot. Disables itself once the
// band has run off the end of the strip.
static void render_overlay_firing(bool reset)
{
    static uint32_t prevMs = 0;
    static float headX = 0.0f;
    const uint32_t now = millis();
    const float minX = 0.0f;
    const float maxX = 8.0f;
    const float tailRadius = 1.1f;

    if (reset || prevMs == 0)
    {
        headX = minX;
        prevMs = now;
    }
    else
    {
        const uint32_t deltaMs = now - prevMs;
        prevMs = now;
        headX += (float)deltaMs * firing_speedPerMs;
    }

    if (headX > (maxX + tailRadius))
    {
        portENTER_CRITICAL(&mohawk_anim_mux);
        g_overlayStates[MOHAWK_OVERLAY_FIRING].enabled = false;
        portEXIT_CRITICAL(&mohawk_anim_mux);
        headX = minX;
        prevMs = 0;
        return;
    }

    for (uint16_t i = 0; i < MOHAWK_LED_COUNT; i++)
    {
        const float dx = fabsf(xyMap[i].x - headX);
        if (dx < firing_width)
        {
            mohawk_leds[i] = firingColor;
        }
    }
}

// Whole-strip white pulse blended over the base layer.
static void render_overlay_pulse(bool reset)
{
    static uint32_t prevMs = 0;
    static float phaseOffset = 0.0f;
    const uint32_t now = millis();

    if (reset || prevMs == 0)
    {
        phaseOffset = 0.0f;
        prevMs = now;
    }
    else
    {
        const uint32_t deltaMs = now - prevMs;
        prevMs = now;
        phaseOffset += (float)deltaMs * 0.06f;
    }

    const uint8_t pulse = scale8_video(sin8((uint8_t)(phaseOffset * 0.8f)), 200);
    for (uint16_t i = 0; i < MOHAWK_LED_COUNT; i++)
    {
        mohawk_leds[i] = blend(mohawk_leds[i], CRGB(255, 255, 255), pulse);
    }
}

// Default overlay: the solenoid heat bar.
static void render_overlay_shots_fired(bool reset)
{
    (void)reset;

    apply_shots_fired_fill_by_x(CRGB());
}

// Highest-priority enabled overlay, or NONE. Index 0 is skipped because
// MOHAWK_OVERLAY_NONE is the "nothing selected" sentinel.
static MohawkOverlayAnimation select_active_overlay()
{
    MohawkOverlayAnimation selected = MOHAWK_OVERLAY_NONE;
    uint8_t bestPriority = 0;

    portENTER_CRITICAL(&mohawk_anim_mux);
    for (int i = MOHAWK_OVERLAY_SHOTS_FIRED; i < MOHAWK_OVERLAY_COUNT; i++)
    {
        if (!g_overlayStates[i].enabled)
        {
            continue;
        }

        const uint8_t p = g_overlayStates[i].priority;
        if (selected == MOHAWK_OVERLAY_NONE || p > bestPriority)
        {
            selected = (MohawkOverlayAnimation)i;
            bestPriority = p;
        }
    }
    portEXIT_CRITICAL(&mohawk_anim_mux);

    return selected;
}

// ---------------------------------------------------------------------------
//  Frame render
// ---------------------------------------------------------------------------
void mohawk_tick()
{
    // Previous selections, so each renderer can be told when it just started.
    static int prevBaseAnim = -1;
    static int prevOverlayAnim = -1;

    // The layer selections are floats so they can be set from the console;
    // round and range-check them before use.
    float baseAnimSnapshot;
    portENTER_CRITICAL(&mohawk_anim_mux);
    baseAnimSnapshot = g_baseAnimation;
    portEXIT_CRITICAL(&mohawk_anim_mux);
    int baseAnim = (int)lroundf(baseAnimSnapshot);
    if (baseAnim < 0 || baseAnim >= MOHAWK_BASE_COUNT)
    {
        baseAnim = MOHAWK_BASE_CONNECTING;
    }

    g_overlayAnimation = (float)select_active_overlay();
    int overlayAnim = (int)lroundf(g_overlayAnimation);
    if (overlayAnim < 0 || overlayAnim >= MOHAWK_OVERLAY_COUNT)
    {
        overlayAnim = MOHAWK_OVERLAY_NONE;
    }

    // Base layer fills the whole buffer...
    switch (baseAnim)
    {
    case MOHAWK_BASE_LOW_BATTERY:
        render_base_low_battery(prevBaseAnim != MOHAWK_BASE_LOW_BATTERY);
        break;
    case MOHAWK_BASE_CONNECTED:
        render_base_connected();
        break;
    case MOHAWK_BASE_CONNECTING:
    default:
        render_base_connecting(prevBaseAnim != MOHAWK_BASE_CONNECTING);
        break;
    }

    // ...then the overlay paints on top of it.
    switch (overlayAnim)
    {
    case MOHAWK_OVERLAY_FIRING:
        render_overlay_firing(prevOverlayAnim != MOHAWK_OVERLAY_FIRING);
        break;
    case MOHAWK_OVERLAY_PULSE:
        render_overlay_pulse(prevOverlayAnim != MOHAWK_OVERLAY_PULSE);
        break;
    case MOHAWK_IMU_DROP:
        render_imu_error(prevOverlayAnim != MOHAWK_IMU_DROP);
        break;
    case MOHAWK_OVERLAY_SHOTS_FIRED:
        render_overlay_shots_fired(prevOverlayAnim != MOHAWK_OVERLAY_SHOTS_FIRED);
        break;
    case MOHAWK_OVERLAY_NONE:
    default:
        break;
    }

    // Low battery always wins the front-face LEDs.
    if (battery_low)
    {
        render_low_battery();
    }

    prevBaseAnim = baseAnim;
    prevOverlayAnim = overlayAnim;
}
