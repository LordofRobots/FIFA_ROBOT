#ifndef IMU_H
#define IMU_H

#include "stdint.h"
#include <Arduino.h>

extern const uint8_t IO_PINS[];

extern const uint8_t AUX_PINS[];

// AUX_01 GPIO_05, CS
// AUX_02 GPIO_18, SCK
// AUX_03 GPIO_23, MOSI
// AUX_04 GPIO_19, MISO

// IO_1 / GPIO_32, RST
// IO_2 / GPIO_25, INT
// IO_3 / GPIO_26, WAK

#define BNO08X_CS AUX_PINS[1]
#define BNO08X_RST IO_PINS[1]
#define BNO08X_INT IO_PINS[2]
#define BNO08X_WAK IO_PINS[3]

void imu_setup();

void imu_setReports();

void imu_check_reset();

void printResetReasonName(byte resetReasonNumber);

void imu_print_data();

#endif