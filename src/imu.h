// ============================================================================
//  imu.h - BNO08x (BNO085) driver over raw SPI / SHTP
//
//  This is a minimal hand-rolled SHTP client instead of the vendor library, so
//  that reports can be serviced straight from the sensor's INT line inside a
//  high-priority task.
//
//  Flow:
//    1. imu_setup()      - SPI bus + INT interrupt, then an async hard reset.
//    2. imu_setup_loop() - Driven by each INT; walks a small state machine that
//                          enables the Gravity and Game Rotation Vector reports.
//    3. read_report()    - Once enabled, every INT reads one SHTP packet and
//                          updates `yaw` / `upside_down`.
//    4. imu_watchdog()   - If INTs stop for IMU_WATCHDOG_DELAY_MS, hard reset
//                          and start over from step 2.
// ============================================================================

#ifndef IMU_YES_H
#define IMU_YES_H

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Board pin tables (defined in lor_core.cpp), redeclared so this driver does
// not need the whole board header.
extern const uint8_t AUX_PINS[9];
extern const uint8_t IO_PINS[13];

// No interrupt for this long means the sensor is wedged.
#define IMU_WATCHDOG_DELAY_MS 200

#define BNO08X_CS 5   // AUX_PINS[1]
#define BNO08X_RST 32 // IO_PINS[1]
#define BNO08X_INT 25 // IO_PINS[2]

// --- SHTP transport ---
#define SHTP_HEADER_LEN 4

#define SHTP_CHANNEL_SHTP_COMMNAD 0
#define SHTP_CHANNEL_EXEC 1
#define SHTP_CHANNEL_CONTROL 2
#define SHTP_CHANNEL_REPORTS 3
#define SHTP_CHANNEL_WAKE_REPORTS 4
#define SHTP_CHANNEL_GYRO_RV 5

// --- SH-2 control report IDs ---
#define SH2_REPORT_PRODUCT_ID_REQ 0xF9
#define SH2_REPORT_PRODUCT_ID_RESP 0xF8
#define SH2_REPORT_SET_FEATURE_CMD 0xFD
#define SH2_REPORT_GET_FEATURE_REQ 0xFE
#define SH2_REPORT_GET_FEATURE_RESP 0xFC
#define SH2_REPORT_COMMAND_REQ 0xF2
#define SH2_REPORT_COMMAND_RESP 0xF1

#define SH2_EXEC_RESET_CMD 0x01
#define SH2_EXEC_RESET_COMPLETE 0x01

#define SH2_SENSOR_REPORTID_GAME_RV 0x08

// --- Sensor report IDs seen on the reports channel ---
#define REPORT_ID_BASE_TIMESTAMP 0xFB
#define REPORT_ID_GRAVITY 0x06
#define REPORT_ID_GAME_RV 0x08

// Length used by shtp_one_stage_read(): header + gravity + game RV reports.
#define ONE_PASS_SHTP_READ_LENGTH 23

// Gravity vector, m/s^2 (Q8 fixed point on the wire).
struct GravityData
{
    bool valid;
    uint8_t seq;
    uint8_t status;
    float x;
    float y;
    float z;
};

// Game rotation vector quaternion (Q14 fixed point on the wire).
struct GameRvData
{
    bool valid;
    uint8_t seq;
    uint8_t status;
    float i;
    float j;
    float k;
    float real;
};

struct ParsedReports
{
    GravityData gravity;
    GameRvData gameRv;
};

// 0 while the sensor is resetting / handshaking, 1 once reports are flowing.
extern volatile float imu_connected;

// 1 when gravity Z says the robot is on its back (drive is disabled).
extern volatile int upside_down;

extern TaskHandle_t imu_interrupt_task_handle;
extern TaskHandle_t imu_watchdog_task_handle;

// Heading in degrees, -180..180, after offset and user zero are applied.
extern volatile float yaw;

// Recentres yaw after a reset so the heading survives a sensor drop-out.
extern float yaw_offset;

// User zero point, moved by imu_set_zero() / "set yaw_zero".
extern float yaw_zero_offset;

extern float last_know_yaw;

void imu_setup();

// Advances the report-enable handshake. Called on every INT until done.
void imu_setup_loop(float pid_setpoint);

// Makes the current heading the new zero.
void imu_set_zero();

void imu_watchdog();

// Reads and parses one SHTP packet. Returns 0 on success, -1 otherwise.
int read_report();

#endif
