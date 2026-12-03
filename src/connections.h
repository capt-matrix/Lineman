#ifndef CONNECTIONS_H
#define CONNECTIONS_H

#include <Arduino.h>

// IR Sensor Array (8-channel analog, Index 0..3 = Right side, 4..7 = Left side)
const int SENSOR_N = 8;
const int IR_ARRAY[SENSOR_N] = {35, 34, 33, 32, 4, 15, 36, 39};
const int IR_ENABLE = 5;

// Dual DC Motor Driver (H-Bridge)
const int LM_FWD = 27;
const int LM_RVS = 14;
const int RM_FWD = 26;
const int RM_RVS = 25;
const int LM_PWM = 13;
const int RM_PWM = 12;

// PWM Channels & Config
const int PWM_CHL = 0;
const int PWM_CHR = 1;
const int DRIVE_PWM_FREQ = 1000;
const int DRIVE_PWM_RES = 8;

// Status LEDs
const int LED_L = 16;
const int LED_R = 17;
const int LED_END = 2; // End white-box signal LED (onboard GPIO 2, edit if external)

// Mode Select & Start Button (INPUT_PULLUP, active LOW - edit pins as needed)
// Mode bits = (MODE_PIN_1 << 1) | MODE_PIN_0:
//   00 -> Debug / Sensor Monitor
//   01 -> Auto Calibration (saves to NVS)
//   10 -> Dry Run (maps maze + saves shortest path to NVS)
//   11 -> Race Run (runs shortest path from NVS)
const int MODE_PIN_0 = 18;
const int MODE_PIN_1 = 19;
const int START_BTN = 21;

#endif
