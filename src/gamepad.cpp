// ============================================================================
//  gamepad.cpp - Bluepad32 glue, stick shaping and controller feedback
// ============================================================================

#include "gamepad.h"
#include <Bluepad32.h>
#include "logging.h"
#include "driver/uart.h"
#include "lor_core.h"
#include "bt/uni_bt_allowlist.h"
#include <Preferences.h>
#include <string.h>

volatile Gamepad_Data_t Gamepad_Data;

// Bluepad32 hands out one slot per controller; only slot 0 is ever driven.
ControllerPtr controllers[BP32_MAX_GAMEPADS];

int gamepad_connected = 0;
volatile int gamepad_animation = 0;
volatile int prev_gamepad_animation = 1;
static bool gamepad_animations_enabled[GAMEPAD_ANIMATIONS_NUM] = {0};
static uint8_t gamepad_animations_priority[GAMEPAD_ANIMATIONS_NUM] = {0};

float exponent = 2.2;
float joystick_deadband = 100.0;

// ---------------------------------------------------------------------------
//  Pairing allowlist
//
//  The MAC of the first controller to connect is persisted in NVS. On every
//  later boot that MAC is loaded and new connections are refused, so the robot
//  re-pairs to the same controller without any user action.
// ---------------------------------------------------------------------------
static bool allowlist_locked = false;
static bool pending_allowlist_lock = false;
static bd_addr_t pending_allowlist_addr = {0};
static Preferences gamepad_prefs;
static const char *GAMEPAD_PREF_NAMESPACE = "gamepad";
static const char *GAMEPAD_PREF_KEY_MAC = "allow_mac";

static bool save_allowlist_addr_to_nvs(const bd_addr_t addr)
{
    if (!gamepad_prefs.begin(GAMEPAD_PREF_NAMESPACE, false))
    {
        Serial.println("NVS open failed while saving allowlist MAC.");
        return false;
    }

    size_t written = gamepad_prefs.putBytes(GAMEPAD_PREF_KEY_MAC, addr, sizeof(bd_addr_t));
    gamepad_prefs.end();

    return (written == sizeof(bd_addr_t));
}

static bool load_allowlist_addr_from_nvs(bd_addr_t out_addr)
{
    if (!out_addr)
    {
        return false;
    }

    if (!gamepad_prefs.begin(GAMEPAD_PREF_NAMESPACE, true))
    {
        return false;
    }

    // Reject anything that is not exactly one MAC.
    size_t len = gamepad_prefs.getBytesLength(GAMEPAD_PREF_KEY_MAC);
    if (len != sizeof(bd_addr_t))
    {
        gamepad_prefs.end();
        return false;
    }

    size_t read = gamepad_prefs.getBytes(GAMEPAD_PREF_KEY_MAC, out_addr, sizeof(bd_addr_t));
    gamepad_prefs.end();

    return (read == sizeof(bd_addr_t));
}

static void clear_allowlist_addr_from_nvs()
{
    if (!gamepad_prefs.begin(GAMEPAD_PREF_NAMESPACE, false))
    {
        Serial.println("NVS open failed while clearing allowlist MAC.");
        return;
    }

    gamepad_prefs.remove(GAMEPAD_PREF_KEY_MAC);
    gamepad_prefs.end();
}

// Formats a BT address as "AA:BB:CC:DD:EE:FF"; needs at least 18 bytes.
static void format_btaddr(const uint8_t btaddr[6], char *out, size_t out_len)
{
    if (!out || out_len < 18)
    {
        return;
    }

    snprintf(out, out_len, "%02X:%02X:%02X:%02X:%02X:%02X", btaddr[0], btaddr[1], btaddr[2], btaddr[3], btaddr[4], btaddr[5]);
}

// ---------------------------------------------------------------------------
//  Stick shaping
// ---------------------------------------------------------------------------

// Maps a raw stick value onto a signed percentage of max_speed.
//
// The deadband is removed *and* the remaining travel is rescaled, so the output
// starts at 0 right at the deadband edge instead of jumping. The exponent then
// bends the curve for finer control near centre (>1 = softer around centre).
float joystick_to_speed(float joystick, float max_speed, float exponent = 1.2, float deadband = joystick_deadband)
{
    int8_t sign;
    float speed;
    float scaled;

    if (abs(joystick) < deadband)
        return 0;

    joystick > 0 ? sign = 1 : sign = -1;

    scaled = (float)(abs(joystick) - deadband) / (512 - deadband);

    speed = sign * (pow(scaled, exponent)) * max_speed;

    return speed;
}

// ---------------------------------------------------------------------------
//  Bluepad32 connection callbacks
// ---------------------------------------------------------------------------

void onConnected(ControllerPtr ctl)
{
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++)
    {
        if (!controllers[i])
        {
            controllers[i] = ctl;
            gamepad_connected = 1;
            gamepad_set_animation_enabled(GAMEPAD_IDLE_ANIMATION_INDX, true);
            gamepad_set_animation_enabled(GAMEPAD_JUST_CONNECTED_ANIMATION_INDX, true);
            ControllerProperties props = ctl->getProperties();
            char mac_str[18] = {0};
            format_btaddr(props.btaddr, mac_str, sizeof(mac_str));
            Serial.printf("Controller connected, index=%d, mac=%s\n", i, mac_str);

            // Do not touch the allowlist from inside the BT callback; just
            // record the address and let bluetooth_tick() apply it.
            if (!allowlist_locked)
            {
                memcpy(pending_allowlist_addr, props.btaddr, sizeof(pending_allowlist_addr));
                pending_allowlist_lock = true;
            }
            return;
        }
    }
}

void onDisconnected(ControllerPtr ctl)
{
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++)
    {
        if (controllers[i] == ctl)
        {
            gamepad_connected = 0;
            controllers[i] = nullptr;
            gamepad_set_animation_enabled(GAMEPAD_JUST_CONNECTED_ANIMATION_INDX, false);
            gamepad_set_animation_enabled(GAMEPAD_IDLE_ANIMATION_INDX, false);
            Serial.printf("Controller disconnected, index=%d\n", i);
            return;
        }
    }
}

// ---------------------------------------------------------------------------
//  Controller LED / rumble effects
// ---------------------------------------------------------------------------

// Steady team colour, refreshed on entry and then every 10 s in case the
// controller drops the setting.
void gamepad_idle_animation()
{
    ControllerPtr ctl = controllers[0];
    if (!ctl || !ctl->isConnected())
    {
        return;
    }

    static uint32_t now, prev = 0;

    if (gamepad_animation != prev_gamepad_animation)
    {
        if (team == TEAM_BLUE)
        {
            ctl->setColorLED(0, 0, 255);
        }
        else
        {
            ctl->setColorLED(255, 80, 0);
        }
        return;
    }

    now = millis();

    if (now > prev + GAMEPAD_IDLE_COLOR_ANIMATION_MS)
    {
        prev = now;
        if (team == TEAM_BLUE)
        {
            ctl->setColorLED(0, 0, 255);
        }
        else
        {
            ctl->setColorLED(255, 80, 0);
        }
    }
}

// White flash + rumble, then blue; disables itself after one cycle.
void gamepad_just_connected_animation()
{
    static uint32_t now, prev = 0;
    static int animation_st = 0;

    now = millis();

    if (now > prev + GAMPEAD_JUST_CONNECTED_ANIMATION_DELAY)
    {
        prev = now;

        ControllerPtr ctl = controllers[0];
        if (!ctl || !ctl->isConnected())
        {
            return;
        }

        switch (animation_st)
        {
        case 0:

            ctl->setColorLED(255, 255, 255);
            ctl->playDualRumble(0xF0, 0xc0, 0xf0, 0xc0);
            animation_st = 1;
            break;

        case 1:
            ctl->setColorLED(0, 0, 255);
            animation_st = 0;
            gamepad_set_animation_enabled(GAMEPAD_JUST_CONNECTED_ANIMATION_INDX, false);
            break;

        default:
            break;
        }
    }
}

// Red/team-colour blink with a rumble pulse, repeats while the flag is set.
void gamepad_battery_low_animation()
{
    static uint32_t now, prev = 0;
    static int animation_st = 0;

    now = millis();

    if (now > prev + GAMEPAD_LOW_BTR_ANIMATION_MS)
    {
        log(LOG_G_STRING, "Playing Gamepad Low Battery", 0);
        prev = now;

        ControllerPtr ctl = controllers[0];
        if (!ctl || !ctl->isConnected())
        {
            return;
        }

        switch (animation_st)
        {
        case 0:

            ctl->setColorLED(255, 0, 0);
            ctl->playDualRumble(0x00, 0xc0, 0xc0, 0xc0);
            animation_st = 1;
            break;

        case 1:
            if (team == TEAM_BLUE)
            {
                ctl->setColorLED(0, 0, 255);
            }
            else
            {
                ctl->setColorLED(255, 60, 0);
            }
            animation_st = 0;
            break;

        default:
            break;
        }
    }
}

// Fire-and-forget confirmation buzz (arming, re-home, each shot).
void gamepad_short_rumble_animation()
{
    ControllerPtr ctl = controllers[0];
    if (!ctl || !ctl->isConnected())
    {
        return;
    }

    // One-shot rumble only; intentionally does not change LED color.
    ctl->playDualRumble(0x19, 0xC0, 0xC0, 0xC0);
    gamepad_set_animation_enabled(GAMEPAD_SHORT_RUMBLE_ANIMATION_INDX, false);
}

// Continuous heavy rumble for 1 s, used when the kicker locks out.
void gamepad_overheat_rumble_animation()
{
    static uint32_t startMs = 0;
    ControllerPtr ctl = controllers[0];
    if (!ctl || !ctl->isConnected())
    {
        return;
    }

    const uint32_t now = millis();
    if (gamepad_animation != prev_gamepad_animation || startMs == 0)
    {
        startMs = now;
    }

    // Keep rumble refreshed every tick while overheat animation is active.
    ctl->playDualRumble(0x19, 100, 0xFF, 0xFF);

    if (now - startMs >= 1000)
    {
        gamepad_set_animation_enabled(GAMEPAD_OVERHEAT_RUMBLE_ANIMATION_INDX, false);
        startMs = 0;
    }
}

void set_gamepad_animation(int animation_indx)
{
    if (animation_indx < 0 || animation_indx >= GAMEPAD_ANIMATIONS_NUM)
    {
        return;
    }
    for (int i = 0; i < GAMEPAD_ANIMATIONS_NUM; i++)
    {
        gamepad_animations_enabled[i] = false;
    }
    gamepad_animations_enabled[animation_indx] = true;
}

void gamepad_set_animation_enabled(Gamepad_animations_enum animation, bool enabled)
{
    if (animation < 0 || animation >= GAMEPAD_ANIMATIONS_NUM)
    {
        return;
    }
    gamepad_animations_enabled[animation] = enabled;
}

void gamepad_set_animation_priority(Gamepad_animations_enum animation, uint8_t priority)
{
    if (animation < 0 || animation >= GAMEPAD_ANIMATIONS_NUM)
    {
        return;
    }
    gamepad_animations_priority[animation] = priority;
}

// Highest-priority enabled effect; also updates prev_gamepad_animation so the
// effects can detect "just became active".
int gamepad_resolve_animation()
{
    int selected = GAMEPAD_IDLE_ANIMATION_INDX;
    uint8_t selected_priority = 0;
    bool found = false;

    for (int i = 0; i < GAMEPAD_ANIMATIONS_NUM; i++)
    {
        if (!gamepad_animations_enabled[i])
        {
            continue;
        }

        if (!found || gamepad_animations_priority[i] > selected_priority)
        {
            selected = i;
            selected_priority = gamepad_animations_priority[i];
            found = true;
        }
    }

    if (!found)
    {
        selected = GAMEPAD_IDLE_ANIMATION_INDX;
    }

    prev_gamepad_animation = gamepad_animation;
    gamepad_animation = selected;
    return selected;
}

void play_gamepad_animation()
{
    ControllerPtr ctl = controllers[0];
    if (!ctl || !ctl->isConnected())
    {
        return;
    }

    switch (gamepad_resolve_animation())
    {
    case GAMEPAD_IDLE_ANIMATION_INDX:
        gamepad_idle_animation();
        break;

    case GAMEPAD_LOW_BTR_ANIMATION_INDX:
        gamepad_battery_low_animation();
        break;

    case GAMEPAD_JUST_CONNECTED_ANIMATION_INDX:
        gamepad_just_connected_animation();
        break;

    case GAMEPAD_SHORT_RUMBLE_ANIMATION_INDX:
        gamepad_short_rumble_animation();
        break;
    case GAMEPAD_OVERHEAT_RUMBLE_ANIMATION_INDX:
        gamepad_overheat_rumble_animation();
        break;
    default:
        gamepad_idle_animation();
        break;
    }
}

// ---------------------------------------------------------------------------
//  Per-frame update
// ---------------------------------------------------------------------------
void bluetooth_tick()
{
    BP32.update(); // fetch latest gamepad state

    // Defer allowlist mutation outside the BT callback context.
    if (pending_allowlist_lock && !allowlist_locked)
    {
        char mac_str[18] = {0};
        format_btaddr(pending_allowlist_addr, mac_str, sizeof(mac_str));

        uni_bt_allowlist_remove_all();
        uni_bt_allowlist_add_addr(pending_allowlist_addr);
        uni_bt_allowlist_set_enabled(true);
        BP32.enableNewBluetoothConnections(false);
        save_allowlist_addr_to_nvs(pending_allowlist_addr);

        allowlist_locked = true;
        pending_allowlist_lock = false;
        Serial.printf("Allowlist locked to first controller: %s\n", mac_str);
    }

    ControllerPtr ctl = controllers[0];
    if (!ctl || !ctl->isConnected())
    {
        // Fail safe: zero the drive commands and release the kicker.
        Gamepad_Data.movement_mag = 0;
        Gamepad_Data.movement_angle = 0;
        Gamepad_Data.rotation_mag = 0;
        Gamepad_Data.r2 = 0;
        return;
    }

    Gamepad_Data.lx_raw = ctl->axisX(); // left stick  -512..512
    Gamepad_Data.ly_raw = ctl->axisY();
    Gamepad_Data.rx_raw = ctl->axisRX(); // right stick
    Gamepad_Data.ry_raw = ctl->axisRY();

    Gamepad_Data.thumbL = ctl->thumbL();
    Gamepad_Data.thumbR = ctl->thumbR();

    Gamepad_Data.btn_x = ctl->a();
    Gamepad_Data.btn_o = ctl->b();
    Gamepad_Data.btn_s = ctl->x();
    Gamepad_Data.btn_t = ctl->y();

    Gamepad_Data.btn_u = ctl->dpad() & DPAD_UP;
    Gamepad_Data.btn_r = ctl->dpad() & DPAD_RIGHT;
    Gamepad_Data.btn_d = ctl->dpad() & DPAD_DOWN;
    Gamepad_Data.btn_l = ctl->dpad() & DPAD_LEFT;

    Gamepad_Data.l1 = ctl->l1();
    Gamepad_Data.l2 = ctl->brake();
    Gamepad_Data.r1 = ctl->r1();
    Gamepad_Data.r2 = ctl->throttle();

    Gamepad_Data.battery = ctl->battery();

    // Left stick -> polar translation command.
    float joysticks_movement_abs = sqrtf((powf(Gamepad_Data.ly_raw, 2.0f) + powf(Gamepad_Data.lx_raw, 2.0f)));
    // atan2f avoids divide-by-zero and preserves full angle quadrant.
    Gamepad_Data.movement_angle = atan2f(Gamepad_Data.lx_raw, -Gamepad_Data.ly_raw) * 180.0f / PI;

    // The diagonal magnitude can exceed 512, so clamp after shaping.
    Gamepad_Data.movement_mag = joystick_to_speed(joysticks_movement_abs, 100.0, exponent, joystick_deadband);
    if (Gamepad_Data.movement_mag > 100)
    {
        Gamepad_Data.movement_mag = 100;
    }

    // Right stick X -> rotation command.
    Gamepad_Data.rotation_mag = joystick_to_speed(Gamepad_Data.rx_raw, 100.0, exponent, joystick_deadband);

    log(LOG_RAW_GAMEPAD, Gamepad_Data.lx_raw, Gamepad_Data.ly_raw, Gamepad_Data.rx_raw, Gamepad_Data.ry_raw, Gamepad_Data.battery);

    log(LOG_GAMEPAD_SCALED, Gamepad_Data.movement_mag, Gamepad_Data.movement_angle, Gamepad_Data.rotation_mag);

    play_gamepad_animation();
}

// ---------------------------------------------------------------------------
//  Setup / pairing control
// ---------------------------------------------------------------------------
void gamepad_setup()
{
    BP32.setup(&onConnected, &onDisconnected);

    // Higher priority wins; rumbles must beat the steady colour effects.
    gamepad_animations_priority[GAMEPAD_IDLE_ANIMATION_INDX] = 10;
    gamepad_animations_priority[GAMEPAD_LOW_BTR_ANIMATION_INDX] = 30;
    gamepad_animations_priority[GAMEPAD_JUST_CONNECTED_ANIMATION_INDX] = 40;
    gamepad_animations_priority[GAMEPAD_SHORT_RUMBLE_ANIMATION_INDX] = 80;
    gamepad_animations_priority[GAMEPAD_OVERHEAT_RUMBLE_ANIMATION_INDX] = 90;

    gamepad_animations_enabled[GAMEPAD_IDLE_ANIMATION_INDX] = false;
    gamepad_animations_enabled[GAMEPAD_LOW_BTR_ANIMATION_INDX] = false;
    gamepad_animations_enabled[GAMEPAD_JUST_CONNECTED_ANIMATION_INDX] = false;
    gamepad_animations_enabled[GAMEPAD_SHORT_RUMBLE_ANIMATION_INDX] = false;
    gamepad_animations_enabled[GAMEPAD_OVERHEAT_RUMBLE_ANIMATION_INDX] = false;

    // Known controller -> lock straight to it. Otherwise open pairing.
    bd_addr_t saved_addr = {0};
    if (load_allowlist_addr_from_nvs(saved_addr))
    {
        char mac_str[18] = {0};
        format_btaddr(saved_addr, mac_str, sizeof(mac_str));

        uni_bt_allowlist_remove_all();
        uni_bt_allowlist_add_addr(saved_addr);
        uni_bt_allowlist_set_enabled(true);
        BP32.enableNewBluetoothConnections(false);
        allowlist_locked = true;
        pending_allowlist_lock = false;
        memcpy(pending_allowlist_addr, saved_addr, sizeof(saved_addr));

        Serial.printf("Loaded allowlist MAC from NVS: %s\n", mac_str);
    }
    else
    {
        uni_bt_allowlist_remove_all();
        uni_bt_allowlist_set_enabled(false);
        BP32.enableNewBluetoothConnections(true);
        allowlist_locked = false;
        pending_allowlist_lock = false;
        memset(pending_allowlist_addr, 0, sizeof(pending_allowlist_addr));
        Serial.println("No saved allowlist MAC in NVS. Pairing mode enabled.");
    }
}

// Debug helper: dumps the current allowlist over serial.
void print_bluepad32_bonded_macs()
{
    const bd_addr_t *addresses = nullptr;
    int total = 0;
    uni_bt_allowlist_get_all(&addresses, &total);

    if (!addresses || total <= 0)
    {
        Serial.println("Bluepad32 allowlist is empty.");
        return;
    }

    Serial.printf("Bluepad32 allowlist entries: %d\n", total);
    for (int i = 0; i < total; i++)
    {
        char mac_str[18] = {0};
        format_btaddr(addresses[i], mac_str, sizeof(mac_str));
        Serial.printf("Allowlist[%d] MAC=%s\n", i, mac_str);
    }
}

// Full pairing reset: drop every controller, wipe the stored MAC and accept
// new connections again.
void reset_gamepad_pairing_mode()
{
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++)
    {
        ControllerPtr controller = controllers[i];
        if (!controller)
        {
            continue;
        }

        if (controller->isConnected())
        {
            controller->disconnect();
        }
        controllers[i] = nullptr;
    }

    gamepad_connected = 0;
    clear_allowlist_addr_from_nvs();
    uni_bt_allowlist_remove_all();
    uni_bt_allowlist_set_enabled(false);
    BP32.enableNewBluetoothConnections(true);

    allowlist_locked = false;
    pending_allowlist_lock = false;
    memset(pending_allowlist_addr, 0, sizeof(pending_allowlist_addr));

    Serial.println("Gamepad pairing reset: controllers disconnected, allowlist disabled, NVS MAC cleared, new connections enabled.");
}
