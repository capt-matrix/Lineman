#ifndef CONTROL_H
#define CONTROL_H

#include <Arduino.h>
#include "classes.h"

extern Motor motor;
extern IRBar ir;
extern MazeMap maze;

// Hardware & UI helpers
void lightLed(int lLed, int rLed, int endLed = -1);
void blinkPattern(int count, int onMs, int offMs);
int readModePins();
void waitForStartButton(int mode);

// Drive & PID primitives
void PIDStep(int baseSpeed, float kp, float kd, int &lastL, int &lastR);
void turnLeft(int fastSpeed = TURN_SPEED_FAST, int slowSpeed = TURN_SPEED_SLOW);
void turnRight(int fastSpeed = TURN_SPEED_FAST, int slowSpeed = TURN_SPEED_SLOW);
void turn180(bool insideWhiteBox = false);
void executeTurn(TurnDir turn, bool insideWhiteBox = false);

// Top-level Competition Modes
void runCalibration();
void runDryRun();
void runRaceRun();
void runDebugLoop();

#endif
