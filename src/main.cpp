#include <Arduino.h>
#include "connections.h"
#include "config.h"
#include "classes.h"
#include "control.h"

void setup() {
  Serial.begin(115200);
  delay(500);
  btStop(); // Ensure Bluetooth/WiFi radios stay off per competition rules

  Serial.println("LINEMAN BOOTED");

  pinMode(LED_L, OUTPUT);
  pinMode(LED_R, OUTPUT);
  pinMode(LED_END, OUTPUT);
  lightLed(0, 0, 0);

  pinMode(MODE_PIN_0, INPUT_PULLUP);
  pinMode(MODE_PIN_1, INPUT_PULLUP);
  pinMode(START_BTN, INPUT_PULLUP);

  motor.begin();
  ir.begin();
  ir.loadCal();
}

void loop() {
  int mode = readModePins();

  if (mode == 0) {
    runDebugLoop();
    return;
  }

  waitForStartButton(mode);
  mode = readModePins(); // Re-read in case switch changed before pressing START

  if (mode == 1) {
    runCalibration();
  } else if (mode == 2) {
    runDryRun();
  } else if (mode == 3) {
    runRaceRun();
  }
}
