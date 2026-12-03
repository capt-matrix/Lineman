#ifndef CONFIG_H
#define CONFIG_H

#include "connections.h"

// Sensor Polarity & Normalization
// Set true if white vinyl reads higher ADC than black background, false if lower
const bool WHITE_IS_HIGH = true;
const int DEFAULT_IR_MIN = 800;
const int DEFAULT_IR_MAX = 3700;
const int IR_LINE_THRESHOLD = 500; // On 0..1000 normalized scale (0=black, 1000=white)

const float SENSOR_WEIGHTS[SENSOR_N] = {10.0f, 20.0f, 30.0f, 40.0f,
                                        50.0f, 60.0f, 70.0f, 80.0f};
const float SENSOR_CENTER = 45.0f;

// Control Loop & Startup
const unsigned long LOOP_DT_US = 5000UL;   // 200 Hz fixed PID loop
const unsigned long START_DELAY_MS = 1200; // Hands-off delay after START_BTN press
const int MOTOR_GUARD = 1;                 // 0 = dry logic test without spinning wheels

// Speeds & Motor Trim
const int DRY_SPEED = 80;
const int RACE_SPEED = 145;
const int APPROACH_SPEED = 75;
const int MAX_SPEED = 200;

const float L_TRIM = 1.0f;
const float R_TRIM = 1.0f;
const int MOTOR_DEADBAND = 15;

// PID Constants (eSignal scale: -35.0 .. +35.0)
const float Kp_DRY = 15.0f;
const float Kd_DRY = 25.0f;
const float Kp_RACE = 22.0f;
const float Kd_RACE = 38.0f;

// Turning & Braking
const int TURN_SPEED_FAST = 75;
const int TURN_SPEED_SLOW = 50;
const int CALIBRATION_SPEED = 50;

const float ACTIVE_BRAKE_FACTOR = 0.55f;
const int ACTIVE_BRAKE_TIME = 55;

const unsigned long TURN_90_BLIND_MS = 210;
const unsigned long TURN_180_BLIND_MS = 600; // Spin past 90-deg T/X branches before line-lock
const unsigned long TURN_TIMEOUT_MS = 1400;

// Geometry & Time-Based Distance (Calibrate on a 100 cm straight line)
const float SENSOR_TO_AXLE_MM = 55.0f;
const float MM_PER_MS_DRY = 0.25f;          // Distance per ms at DRY_SPEED
const unsigned long ROLL_THROUGH_MS = 220;  // SENSOR_TO_AXLE_MM / MM_PER_MS_DRY
const unsigned long ROLL_THROUGH_RACE_MS = 230;

// Node Detection & Debounce
const unsigned long ARM_DEBOUNCE_MS = 12;
const unsigned long DEAD_END_DEBOUNCE_MS = 25;
const unsigned long END_BOX_CONFIRM_MS = 320; // White box (400mm) vs 30mm strip
const unsigned long END_BOX_PARK_MS = 220;    // Extra roll into 400x400 box so chassis sits inside
const unsigned long MIN_SEG_IGNORE_MS = 35;   // Clear current junction with armsCleared gating

// Maze Mapping & Shortest-Time Solver
const float MATCH_TOL_MM = 60.0f; // Safe for 70mm min gap in arena
const uint32_t TURN_90_PENALTY_MS = 550;
const float DRY_TO_RACE_SPEED_RATIO = 0.60f;
const float RACE_DECEL_FRACTION = 0.70f;

// Dry Run Strategy
// false: stop as soon as END white box is reached
// true : record END, keep exploring unvisited loops/checkpoints, then return to END
const bool EXPLORE_AFTER_END = true;
const unsigned long DRY_MAX_EXPLORE_MS = 145000UL; // Leave ~35s margin in 180s Dry Run

// Direction Constants
const int LEFT = 1;
const int RIGHT = -1;
const int STRAIGHT = 0;

// NVS Namespace
const char *const NVS_NAMESPACE = "lineman";

#endif
