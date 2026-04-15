// Lord of Robots - LoR Core V3 - APR 2 2026
// Sample MiniBot Control Program with Bluetooth GamePad Interface

///////////////////////////////////////////////////////////////////////////////////////////
//            --- Environment Setup Prerequisites and Important Notes: ---               //
///////////////////////////////////////////////////////////////////////////////////////////
// 1. Add the following custom ULRs to the arduino IDE - File / Preferences / Additional Boards Manager URLs
//  - https://dl.espressif.com/dl/package_esp32_index.json
//  - https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json
// 2. Install the following boards in Board Manager:
//  - "esp32" by Espressif Systems
//  - "esp32_bluepad32" by Ricardo Quesada
// 3. Install the following libraries using the Library Manager:
//  - "FastLED" (Latest version) by Danial Garcia
//  - "ESP32Servo"(VERSION 3.0.7) by Kevin Harrington, John K. Bennett (Version 3.0.8 does not work due to standard ESP32 board update, ledc handling)
// 4. If needed, Install USB Driver: CH340. Check Device manager for connection in COM ports
//  - https://www.wch-ic.com/download/file?id=65
// 5. Select Target Board:
//  - USE "esp32_bluepad32 / ESP32 Dev Module"
//  - DO NOT use "esp32 / ESP32 Dev Module"
// 6. Select COM Port and Upload
//  - Process is automatic, Boot button is not reqired
//  - If auto load fail, Manually enter Boot mode: Press and hold Boot Button, press and release the RST button, then release Boot Button
//  - FIRST COMPILE and UPLOAD WILL TAKE A LONG TIME 3-5 MINUTES
//
// 7. Pair GamePad with LoR Core V3 (FIRST TIME ONLY)
//  - Turn on LoR Core V3
//  - Press and Hold User Button A + D. Press and release RST Button.
//  - When LEDs Flash BLUE and WHITE, Release User Button A + D.
//  - Set GamePad to Bluetooth Pair Mode.
//  - Wait for Pairing to Complete. Indicated with GREEN Flash and automatically returns to Normal mode.
//  - Will automatically connect on next power up or LoR Core V3 and GamePad.
//  - will remeber bluetooth keys between power cycles and uploads.
// 8. LoR Core V3 LED States
//  - ICE BLUE = Waiting for Bluetooth connection to GamePad / Disconnected / Standing by
//  - RED = Error / Disconnection event
//  - GREEN = System ok / Acknowledge
//  - RAINBOW = Recieving GamePad data
//  - Flash BLUE and WHITE = Pair mode

////////////////////////////////////////////////////////////////////////////////////////////
//                            Libraries                                                   //
////////////////////////////////////////////////////////////////////////////////////////////
#include <Bluepad32.h>    // Gamepad Core
#include "esp_task_wdt.h" // System stability
#include <ESP32Servo.h>   // Servo PWM Core
#include <FastLED.h>      // Addressable LED Core
#include "imu.h"
#include "debug_motors.h"
#include "servo_motors.h"

// --- System stability delay ~20 hz (50 loops per second) ---
#define MAIN_LOOP_DELAY 50 // 20 Hz

#define MOTOR_FRONT_LEFT 4
#define MOTOR_FRONT_RIGHT 5
#define MOTOR_BACK 7
// #define MOTOR_DEBUG

#define SPEED_DIV 4.0f
#define KICK 8

uint32_t now, prev;

static const int AXIS_DEADBAND = 50;
static const int LOOP_MS = 50;
static const int NEUTRAL_DEG = 90;

static inline int deadband(int v)
{
  return (v > -AXIS_DEADBAND && v < AXIS_DEADBAND) ? 0 : v;
}

int joystick_to_speed(int joystick, int max_speed = 262144, float exponent = 2.0, int deadband = AXIS_DEADBAND)
{

  int8_t sign;
  int speed;
  float scaled;

  if (abs(joystick) < deadband)
    return 0;

  joystick > 0 ? sign = 1 : sign = -1;

  scaled = (float)(abs(joystick) - deadband) / (512 - deadband);

  speed = sign * (pow(scaled, exponent)) * max_speed;

  Serial.printf("\n --------- \n Joystick: %d, Sign: %d, Scaled: %f, Speed: %d \n \n", joystick, sign, scaled, speed);

  return speed;
}

static inline float clampf(float v, float lo, float hi)
{
  if (v < lo)
    return lo;
  if (v > hi)
    return hi;
  return v;
}

static inline int clampi(int v, int lo, int hi)
{
  if (v < lo)
    return lo;
  if (v > hi)
    return hi;
  return v;
}

static inline int axisToDeg(float cmd)
{
  cmd = clampf(cmd, -512.0f, 512.0f);
  // int deg = map(cmd, -512, 512, -100, 100); // 90 = stop
  float tmp = cmd * (100.0f / 512.0f);
  int deg = (int)roundf(tmp);
  return clampi(deg, -100, 100);
}

////////////////////////////////////////////////////////////////////////////////////////////
//                            AUX Port Config                                             //
////////////////////////////////////////////////////////////////////////////////////////////
// --- AUX_Port Pins ---
const uint8_t AUX_PINS[9] = {0, 5, 18, 23, 19, 22, 21, 1, 3}; // AUX_PIN[slot_number]note: slot 0 is imaginary

////////////////////////////////////////////////////////////////////////////////////////////
//                            IO Port Config                                              //
////////////////////////////////////////////////////////////////////////////////////////////
// --- IO_Port Pins ---
#define MAX_SLOTS 13
const uint8_t IO_PINS[MAX_SLOTS] = {0, 32, 25, 26, 27, 14, 12, 13, 15, 2, 4, 22, 21}; // IO_PIN[slot_number]   note: slot 0 is imaginary

////////////////////////////////////////////////////////////////////////////////////////////
//                         User Button and Switch Config                                  //
////////////////////////////////////////////////////////////////////////////////////////////
// --- User Inputs ---
#define User_BTN_A 35
#define User_BTN_B 39
#define User_BTN_C 38
#define User_BTN_D 37
#define User_SW 36

////////////////////////////////////////////////////////////////////////////////////////////
//                      Input Voltage Monitor Config                                      //
////////////////////////////////////////////////////////////////////////////////////////////
// --- Input Voltage Sensor Input ---
#define VIN_SENSE 34

// --- Voltage scaling (6V = 775, 12V = 1720) ---
#define VOLT_SLOPE 0.0063492
#define VOLT_OFFSET 1.079

////////////////////////////////////////////////////////////////////////////////////////////
//                            LED Config                                                  //
////////////////////////////////////////////////////////////////////////////////////////////
// --- Addressable LED Data Output ---
#define LED_PIN 33

#define LED_COUNT 4
#define BRIGHTNESS 255
#define COLOR_ORDER GRB
#define CHIPSET WS2812B
CRGB leds[LED_COUNT];
uint8_t rainbowHue = 0;

// ////////////////////////////////////////////////////////////////////////////////////////////
// //                            Motor Config                                                  //
// ////////////////////////////////////////////////////////////////////////////////////////////
// // 1. ENUM TYPES
// enum MotorType
// {
//   NFG,
//   MG90_CR,
//   MG90_Degree,
//   N20Plus,
//   STD_SERVO,
//   STD_SERVO_CR,
//   Victor_SPX,
//   Talon_SRX,
//   SPARK_MAX,
//   CUSTOM
// };

// // 2. HELPERS
// inline bool isSpeedMotor(MotorType t)
// {
//   switch (t)
//   {
//   case MG90_CR:
//   case STD_SERVO_CR:
//   case N20Plus:
//   case Victor_SPX:
//   case Talon_SRX:
//   case SPARK_MAX:
//   case CUSTOM:
//     return true;
//   default:
//     return false;
//   }
// }

// inline bool isPositionMotor(MotorType t)
// {
//   switch (t)
//   {
//   case MG90_Degree:
//   case STD_SERVO:
//     return true;
//   default:
//     return false;
//   }
// }

// // 3. STRUCT
// struct MotorTypeConfig
// {
//   MotorType type;
//   float pwmFreq;
//   int minPulseUs;
//   int maxPulseUs;
//   float inputMin;
//   float inputMax;
// };

// // 4. CONFIG TABLE
// MotorTypeConfig motorTypeConfigs[] = {
//     {NFG, 50, 1000, 2000, -100, 100},
//     {N20Plus, 50, 1000, 2000, -100, 100},
//     {Victor_SPX, 50, 1000, 2000, -100, 100},
//     {Talon_SRX, 50, 1000, 2000, -100, 100},
//     {SPARK_MAX, 50, 1000, 2000, -100, 100},
//     {MG90_CR, 50, 500, 2500, -100, 100},
//     {MG90_Degree, 50, 500, 2500, 0, 180},
//     {STD_SERVO, 50, 500, 2500, 0, 180},
//     {STD_SERVO_CR, 50, 500, 2500, -100, 100},
//     {CUSTOM, 50, 1000, 2000, -100, 100},
// };

////////////////////////////////////////////////////////////////////////////////////////////
//                            Initalize Interal features                                  //
////////////////////////////////////////////////////////////////////////////////////////////
#define WDT_TIMEOUT 3  // Watchdog Timeout: 3 seconds
Servo MotorOutput[13]; // example: servos[slot_number].write(90);

void INIT_InternalFeatures()
{
  // Serial communication
  Serial.begin(115200);

  // Setup the watchdog timer
  esp_task_wdt_init(WDT_TIMEOUT, true); // Enable panic so ESP32 restarts
  esp_task_wdt_add(NULL);

  // --- Inputs ---
  pinMode(User_BTN_A, INPUT);
  pinMode(User_BTN_B, INPUT);
  pinMode(User_BTN_C, INPUT);
  pinMode(User_BTN_D, INPUT);
  pinMode(User_SW, INPUT);
  pinMode(VIN_SENSE, INPUT);

  // --- FastLED Setup ---
  FastLED.addLeds<CHIPSET, LED_PIN, COLOR_ORDER>(leds, LED_COUNT);
  FastLED.setBrightness(BRIGHTNESS);
  FastLED.clear();
  FastLED.show();
  delay(100);
}

////////////////////////////////////////////////////////////////////////////////////////////
//                            bluepad 32 Config                                           //
////////////////////////////////////////////////////////////////////////////////////////////
ControllerPtr myController = nullptr; // Define a single controller pointer

/*  ---- Game pad Button and axis Values ----

        myController->index(),        // Controller Index
        myController->dpad(),         // D-pad
        myController->buttons(),      // bitmask of pressed buttons
        myController->axisX(),        // (-511 - 512) left X Axis
        myController->axisY(),        // (-511 - 512) left Y axis
        myController->axisRX(),       // (-511 - 512) right X axis
        myController->axisRY(),       // (-511 - 512) right Y axis
        myController->brake(),        // (0 - 1023): brake button
        myController->throttle(),     // (0 - 1023): throttle (AKA gas) button
        myController->miscButtons(),  // bitmask of pressed "misc" buttons
        myController->gyroX(),        // Gyro X
        myController->gyroY(),        // Gyro Y
        myController->gyroZ(),        // Gyro Z
        myController->accelX(),       // Accelerometer X
        myController->accelY(),       // Accelerometer Y
        myController->accelZ()        // Accelerometer Z
        */

// --- Gamepad Connected ---
void onConnectedController(ControllerPtr ctl)
{
  if (myController == nullptr)
  { // check if not already connected to a GamePad
    Serial.println("! GamePad connected !");
    myController = ctl; // establish pointer

    ctl->playDualRumble(0x00, 0xc0, 0xc0, 0xc0); // give a lil shake
    ctl->setColorLED(0, 255, 0);                 // set GamePad LED colour

    BP32.enableNewBluetoothConnections(false); // Disable Pairing

    fill_solid(leds, LED_COUNT, CRGB(0, 255, 0)); // Green LED Status
    FastLED.show();
    delay(500);
  }
  else
  {
    Serial.println("Another controller tried to connect but is rejected");
  }
}

// --- Gamepad Disconnected ---
void onDisconnectedController(ControllerPtr ctl)
{
  if (myController == ctl)
  {
    Serial.println("! GamePad disconnected !");
    myController = nullptr; // Reset the controller pointer when disconnected

    fill_solid(leds, LED_COUNT, CRGB(255, 0, 0)); // RED LED Status
    FastLED.show();
    delay(1000);
  }
}

// --- Gamepad battery monitor ---
static unsigned long lastBatteryUpdate = 0;
void GamePad_BatteryMonitor()
{
  if (millis() - lastBatteryUpdate > 1000)
  {
    int battery = myController->battery();
    if (battery == 0)
    {
      myController->setColorLED(255, 0, 0); // Unknown Status
    }
    else if (battery <= 64)
    {                                       // ~25% of 255
      myController->setColorLED(255, 0, 0); // set Gamepad LED Red
      Serial.println("! GamePad Low Battery !");

      myController->playDualRumble(0x00, 0xc0, 0xc0, 0xc0); // give a lil shake

      fill_solid(leds, LED_COUNT, CRGB(255, 0, 0)); // RED LED Status
      FastLED.show();
      delay(100);
    }
    else if (battery <= 128)
    {                                         // ~50%
      myController->setColorLED(255, 255, 0); // Yellow
    }
    else
    {
      myController->setColorLED(0, 255, 0); // Green
    }
    lastBatteryUpdate = millis();
  }
}

// --- Initalize and Pair mode --- //
void INIT_BluetoothGamepad_PairMode()
{ // Setup the Bluepad32 callbacks

  // Pair Mode Handling
  if (!digitalRead(User_BTN_A) && !digitalRead(User_BTN_D))
  {
    BP32.forgetBluetoothKeys(); // Forgetting Bluetooth keys resets to "factory" and prevents "paired" gamepads to reconnect automatically.
    Serial.println("Gamepad Unpaird!");
    BP32.enableNewBluetoothConnections(true);                      // Allow Game pads to pair
    BP32.setup(&onConnectedController, &onDisconnectedController); // start bluetooth Gamepage functions

    while (!(myController && myController->isConnected()))
    {                       // WAIT for new GamePad to Pair
      esp_task_wdt_reset(); // Feed the watchdog

      fill_solid(leds, LED_COUNT, CRGB(0, 0, 255)); // BLUE LED Status
      FastLED.show();
      delay(100);
      fill_solid(leds, LED_COUNT, CRGB(255, 255, 255)); // WHITE LED Status
      FastLED.show();
      delay(100);

      BP32.update();
    }
    BP32.enableNewBluetoothConnections(false); // Stop Gamepads from pairing
  }
  else
    BP32.setup(&onConnectedController, &onDisconnectedController); // start bluetooth Gamepage functions

  BP32.enableVirtualDevice(false); // Stop Virtual devices from pairing
}

////////////////////////////////////////////////////////////////////////////////////////////
//                            Input voltage / Battery monitor                             //
////////////////////////////////////////////////////////////////////////////////////////////
unsigned long TriggerTime = 0;
bool Scaler_StepState = 0;
unsigned long Check_Period_TriggerTime = 0;

float LoRcore_BatteryMonitor(uint8_t cellCount, float perCellLowV = 3.0, bool DEBUG = true)
{

  int vin_raw = analogRead(VIN_SENSE);
  float vin_voltage = (vin_raw * VOLT_SLOPE) + VOLT_OFFSET;
  float lowVoltageThreshold = cellCount * perCellLowV;

  if (millis() > Check_Period_TriggerTime && DEBUG)
  {
    Check_Period_TriggerTime = millis() + 10000;
    Serial.printf("VIN: %.2f V, Threshold: %.2f V\n", vin_voltage, lowVoltageThreshold);
  }

  if (vin_voltage < lowVoltageThreshold)
  {
    Serial.printf("LOW Battery: %.2f V\n", vin_voltage);

    if (millis() > TriggerTime)
    {

      if (Scaler_StepState)
      {
      }
      else
      {
        fill_solid(leds, LED_COUNT, CRGB(255, 0, 0));
        FastLED.show();
        delay(100);
      }
      Scaler_StepState = !Scaler_StepState;
      TriggerTime = millis() + 100;
    }
  }
  return vin_voltage;
}

////////////////////////////////////////////////////////////////////////////////////////////
//                            Power up Diagnostics                                        //
////////////////////////////////////////////////////////////////////////////////////////////
void Powerup_Diagnostics_LED()
{ // System check on boot cause and report

  Serial.print("BOOT Condition: ");
  if (esp_reset_reason() == ESP_RST_TASK_WDT)
  {
    Serial.println("Watchdog Reset Detected");
    fill_solid(leds, LED_COUNT, CRGB(255, 255, 255)); // Watch Dog = WHITE
  }
  else if (esp_reset_reason() == ESP_RST_BROWNOUT)
  {
    Serial.println("Brownout Reset Detected");
    fill_solid(leds, LED_COUNT, CRGB(255, 255, 0)); // Brown out = YELLOW
    delay(3000);
  }
  else if (esp_reset_reason() == ESP_RST_POWERON)
  {
    Serial.println("Power-on Reset Detected");
    fill_solid(leds, LED_COUNT, CRGB(0, 255, 0)); // Normal Start = GREEN
  }
  else if (esp_reset_reason() == ESP_RST_SW)
  {
    Serial.println("Software Reset Detected");
    fill_solid(leds, LED_COUNT, CRGB(0, 0, 255)); // Button / Program Reset = BLUE
  }
  else if (esp_reset_reason() == ESP_RST_PANIC)
  {
    Serial.println("Panic Reset Detected");
    fill_solid(leds, LED_COUNT, CRGB(255, 0, 0)); // PANIC = RED
  }
  else
  {
    Serial.println("UNKOWN Reset Detected");
    fill_solid(leds, LED_COUNT, CRGB(255, 0, 255)); // UNKOWN = PURPLE;
  }

  FastLED.show();
  delay(500);
  fill_solid(leds, LED_COUNT, CRGB(0, 0, 0)); // LED OFF;
  FastLED.show();
  delay(100);
}

// ////////////////////////////////////////////////////////////////////////////////////////////
// //                               Servo/ Motor Config                                      //
// ////////////////////////////////////////////////////////////////////////////////////////////

// //--- Configure motors function --- //
// MotorType motorTypeBySlot[MAX_SLOTS] = {NFG};
// void ConfigureMotorOutput(uint8_t slot, MotorType type, int startupPositionDeg = 90)
// {
//   if (slot == 0 || slot >= MAX_SLOTS)
//     return;

//   for (auto &cfg : motorTypeConfigs)
//   {
//     if (cfg.type == type)
//     {
//       motorTypeBySlot[slot] = type;

//       uint8_t pin = IO_PINS[slot];
//       pinMode(pin, OUTPUT);

//       MotorOutput[slot].setPeriodHertz(cfg.pwmFreq);
//       MotorOutput[slot].attach(pin, cfg.minPulseUs, cfg.maxPulseUs);
//       MotorOutput[slot].writeMicroseconds(1500);

//       Serial.printf(
//           "Motor slot %d configured on pin %d as type %d: freq=%.1f Hz, pulse=%d-%d us, start=%d deg\n",
//           slot, pin, type, cfg.pwmFreq, cfg.minPulseUs, cfg.maxPulseUs, startupPositionDeg);
//       return;
//     }
//   }

//   Serial.printf("ERROR: No config found for slot %d type %d\n", slot, type);
// }

// // Control a motor's SPEED on slot # using value between -100 to 100 where -# is inverted direction ti +#
// void MotorSpeed_Set(uint8_t slot, int Speed_value)
// {
//   if (slot >= MAX_SLOTS || slot == 0)
//     return;
//   MotorType t = motorTypeBySlot[slot];
//   if (!isSpeedMotor(t))
//     return; // skip invalid slot/type

//   // int angle = constrain(map(Speed_value, -100, 100, 0, 180), 0, 180);

//   float tmp = (Speed_value - (-100.0f)) * (180.0f / 200.0f);
//   int angle = (int)roundf(tmp);
//   angle = constrain(angle, 0, 180);

//   Serial.printf("WRITING TO MOTOR: %d\n", angle);

//   int ticks = MotorOutput[slot].readTicks();

//   int microseconds = MotorOutput[slot].readMicroseconds();

//   Serial.printf("SPEED: %d, MICROSEC: %d, TICKS: %d\n \n", Speed_value, microseconds, ticks);

//   MotorOutput[slot].write(angle);
// }

// // Control a servo on POSITIONslot # using value between -100 to 100 where -# is inverted direction ti +#
// void MotorPosition_Set(uint8_t slot, int position_value)
// {
//   if (slot >= MAX_SLOTS || slot == 0)
//     return;
//   MotorType t = motorTypeBySlot[slot];
//   if (!isPositionMotor(t))
//     return; // skip invalid slot/type
//   MotorOutput[slot].write(constrain(position_value, 0, 180));
// }
////////////////////////////////////////////////////////////////////////////////////////////
//                            Initialize LoR Core                                         //
////////////////////////////////////////////////////////////////////////////////////////////

// Initalizes core features of the LoRcore
void INIT_LoRcore()
{
  INIT_InternalFeatures();
  Powerup_Diagnostics_LED();
  INIT_BluetoothGamepad_PairMode();
}

////////////////////////////////////////////////////////////////////////////////////////////
//                            Setup LOOP                                                  //
////////////////////////////////////////////////////////////////////////////////////////////
// Set up pins, LED PWM functionalities and begin GamePad, Serial and Serial2 communication

void setup()
{
  INIT_LoRcore();

  imu_setup();

  // --- IO outputs ---
  Serial.println("Motors Startup");

  // ConfigureMotorOutput(3, STD_SERVO_CR);
  ConfigureMotorOutput(MOTOR_FRONT_LEFT, STD_SERVO_CR);
  ConfigureMotorOutput(MOTOR_FRONT_RIGHT, STD_SERVO_CR);
  ConfigureMotorOutput(MOTOR_BACK, STD_SERVO_CR);

  // motors_setup();

  pinMode(IO_PINS[KICK], OUTPUT); // solenoid

  // --- System Start Complete ---
  Serial.println("LoRcore V3 System Ready! ");
}

////////////////////////////////////////////////////////////////////////////////////////////
//                            Main LOOP                                                   //
////////////////////////////////////////////////////////////////////////////////////////////

void loop()
{

  // --- Watch Dog ---
  esp_task_wdt_reset(); // Feed the watchdog

  imu_check_reset();

  imu_print_data();

  // --- Check and Collect Gamepad Data ---
  BP32.update();

  // --- Check LoRcore Battery status ---
  LoRcore_BatteryMonitor(1, 3.0);

  // --- Gamepad Connected ---
  if (myController && myController->isConnected())
  {

    now = millis();

    if (now > prev + MAIN_LOOP_DELAY)
    {
      prev = now;

      // --- Gamepad Battery Monitor ---
      GamePad_BatteryMonitor();

      // --GamePad Inputs Ported

      // Read axes (range assumed -512..512)
      int fwd = myController->axisY();      // push up = forward
      int str = -myController->axisX();     // right positive                                                          // right = positive
      int turn = myController->axisRX();    // rotate
      int flipR = myController->throttle(); // Flip ball
      int flipL = myController->l2();       // Flip ball

      int fwd_isolated = myController->throttle();

      //  joystick_to_speed(fwd);

      // Deadband
      // fwd_isolated = deadband(fwd_isolated);

      // // Serial.printf(" FWD ISOLATED: %d\n", fwd_isolated);

      fwd = deadband(fwd);
      str = deadband(str);
      turn = deadband(turn);

      if (fwd > 500)
      {
        fwd = 500;
      }

      // Kiwi mix
      // Physical wheel positions:
      //   Motor 1 = Back         at 270 deg
      //   Motor 2 = Front Left   at 150 deg
      //   Motor 3 = Front Right  at  30 deg
      //
      // Translation + rotation mix

      float m3 = (1.0f * str) + (0.0f * fwd) + (float)turn;     // Back
      float m1 = (-0.5f * str) + (-0.866f * fwd) + (float)turn; // Front Left
      float m2 = (-0.5f * str) + (0.866f * fwd) + (float)turn;  // Front Right

      // Normalize to keep within [-512..512] while preserving ratios
      float maxMag = fabs(m1);
      if (fabs(m2) > maxMag)
        maxMag = fabs(m2);
      if (fabs(m3) > maxMag)
        maxMag = fabs(m3);

      if (maxMag > 512.0f)
      {
        m1 = (m1 * 512.0f) / maxMag;
        m2 = (m2 * 512.0f) / maxMag;
        m3 = (m3 * 512.0f) / maxMag;
      }

      // final values
      int M1, M2;
      { // testing

        M1 = (int)(m1 / SPEED_DIV);
        M2 = (int)(m2 / SPEED_DIV);
        M1 = clampi(M1, -512, 512);
        M2 = clampi(M2, -512, 512);
        M1 = map(M1, -512, 512, -100, 100); // 90 = stop
        M2 = map(M2, -512, 512, -100, 100); // 90 = stop
        // return clampi(deg, -100, 100);
      }

      // Serial.printf("DIFF AFTER DIVIDE M1: %d,  M2: %d \n", M1, M2);

      int M1Output = axisToDeg((m1 / SPEED_DIV));                            // Front left
      int M2Output = axisToDeg((m2 / SPEED_DIV));                            // Front right
      int M3Output = axisToDeg((m3 / SPEED_DIV));                            // Back
      int FlipROutput = constrain(100 - axisToDeg((int)(flipR)), -100, 100); // Flip R
      int FlipLOutput = constrain(axisToDeg((int)(flipL)), -100, 100);

      // SOLENOID
      if (flipR < 300)
      {
        digitalWrite(IO_PINS[KICK], false);
      }
      else
      {
        Serial.printf("\nKick! \n\n");
        digitalWrite(IO_PINS[KICK], true);
      }
      // writing to motors
      MotorSpeed_Set(MOTOR_FRONT_LEFT, M1Output);
      MotorSpeed_Set(MOTOR_FRONT_RIGHT, M2Output);
      MotorSpeed_Set(MOTOR_BACK, M3Output);

      // debugWriteMotors(&MotorOutput[MOTOR_FRONT_LEFT], M1Output);
      // debugWriteMotors(&MotorOutput[MOTOR_FRONT_RIGHT], M2Output);
      // debugWriteMotors(&MotorOutput[MOTOR_BACK], M3Output);
      // debugUpdateMotors(&MotorOutput[MOTOR_FRONT_RIGHT]);
      // debugUpdateMotors(&MotorOutput[5]);

      // debugUpdateMotors(&MotorOutput[MOTOR_FRONT_LEFT]);
      // debugUpdateMotors(&MotorOutput[MOTOR_FRONT_RIGHT]);

      int ticks = MotorOutput[MOTOR_BACK].readTicks();

      int microseconds = MotorOutput[MOTOR_BACK].readMicroseconds();

      // Serial.printf("Joysick values \n FWD: %d, STR: %d, RT: %d\n Motor floats: M1: %f, M2: %f, M3: %f\n Motor Outputs: M1: %d, M2: %d, M3: %d \n \n", fwd, str, turn, m1, m2, m3, M1Output, M2Output, M3Output);

      // Serial.printf("TICKS M3: %d MICROSEC: %d\n", ticks, microseconds);

      // Example: Control a servo's (slot 12) position with R2 or throttle on gamepad
      //  MotorPosition_Set(12, map(myController->throttle(), 0, 1023, 0, 180));

      // --- Rainbow LED animation  ---
      fill_rainbow(leds, LED_COUNT, rainbowHue++, 20);
      FastLED.show();
    }
  }

  // --- Gamepad Disconnected ---
  else
  {
    for (int i = 1; i <= 12; i++)
    {                           // SETS ALL SLOTS ON LoR CORE
      MotorOutput[i].write(90); // stop motors or centers position servos. THIS AFFECTS ALL SLOTS ON LoR CORE
    }
    fill_solid(leds, LED_COUNT, CRGB(0, 80, 255)); // ICY BLUE Led = Waiting for gamepad bluetooth connection
    FastLED.show();
  }
}