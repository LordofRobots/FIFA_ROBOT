# FIFA Robot

Firmware for a LoR Core-based soccer robot. The system implements a three-wheel omnidirectional (kiwi) drive with field-oriented control, BNO08x IMU-based stabilization, addressable RGB LED control for status indication and animations, and a solenoid-driven kicking mechanism. 

The firmware is developed using the Arduino framework on top of Espressif's ESP-IDF environment, combining the accessibility and extensive library ecosystem of Arduino with the performance and real-time capabilities of ESP-IDF and FreeRTOS. The system uses FreeRTOS for task management, enabling concurrent operation of motor control, sensor processing, communication, and system monitoring tasks. It includes a serial command interface for real-time debugging, telemetry monitoring, and live parameter tuning during development and operation.

## Development

### PlatformIO

The project is configured for PlatformIO. Open the project directory directly in PlatformIO and build or upload the firmware.

### Arduino IDE

To develop using the Arduino IDE:

1. Open the `arduino/main` folder in the Arduino IDE.

2. Open **File → Preferences** and add the following URLs to **Additional Boards Manager URLs**:

   - `https://dl.espressif.com/dl/package_esp32_index.json`
   - `https://raw.githubusercontent.com/ricardoquesada/esp32-arduino-lib-builder/master/bluepad32_files/package_esp32_bluepad32_index.json`

3. Install the following boards through **Boards Manager**:

   - **esp32** by Espressif Systems
   - **esp32_bluepad32** by Ricardo Quesada

4. Select the target board:

   - **esp32_bluepad32 → ESP32 Dev Module**
   - Do not select **esp32 → ESP32 Dev Module**

5. Install the required libraries:

   - **Bluepad32**
   - **FastLED v3.10.3**

6. Connect the ESP32 board and upload the firmware.

## Dependencies

- Bluepad32
- FastLED 3.10.3