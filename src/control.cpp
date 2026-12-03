#include "control.h"

Motor motor;
IRBar ir;
MazeMap maze;

// -------------------- UI & LED Helpers --------------------

void lightLed(int lLed, int rLed, int endLed) {
  digitalWrite(LED_L, lLed ? HIGH : LOW);
  digitalWrite(LED_R, rLed ? HIGH : LOW);
  if (endLed >= 0) {
    digitalWrite(LED_END, endLed ? HIGH : LOW);
  }
}

void blinkPattern(int count, int onMs, int offMs) {
  for (int i = 0; i < count; i++) {
    lightLed(1, 1);
    delay(onMs);
    lightLed(0, 0);
    delay(offMs);
  }
}

int readModePins() {
  int b0 = (digitalRead(MODE_PIN_0) == LOW) ? 1 : 0;
  int b1 = (digitalRead(MODE_PIN_1) == LOW) ? 1 : 0;
  return (b1 << 1) | b0;
}

void waitForStartButton(int mode) {
  Serial.printf("Mode %d selected. Waiting for START_BTN...\n", mode);
  unsigned long lastBlink = 0;
  bool ledState = false;

  while (true) {
    int curMode = readModePins();
    unsigned long now = millis();
    unsigned long period = (curMode == 1) ? 150 : (curMode == 2) ? 350 : 700;

    if (now - lastBlink >= period) {
      lastBlink = now;
      ledState = !ledState;
      if (curMode == 1) lightLed(ledState, 0);
      else if (curMode == 2) lightLed(0, ledState);
      else if (curMode == 3) lightLed(ledState, ledState);
      else lightLed(ledState, !ledState);
    }

    if (digitalRead(START_BTN) == LOW) {
      delay(30); // Debounce
      if (digitalRead(START_BTN) == LOW) {
        while (digitalRead(START_BTN) == LOW) delay(10);
        lightLed(1, 1);
        delay(START_DELAY_MS); // Clear hands from arena before moving
        lightLed(0, 0);
        return;
      }
    }
    delay(5);
  }
}

// -------------------- PID & Turning --------------------

void PIDStep(int baseSpeed, float kp, float kd, int &lastL, int &lastR) {
  float pidCorrection = kp * ir.eSignal + kd * ir.dESignal;
  lastL = constrain((int)roundf(baseSpeed + pidCorrection), -MAX_SPEED, MAX_SPEED);
  lastR = constrain((int)roundf(baseSpeed - pidCorrection), -MAX_SPEED, MAX_SPEED);
  motor.drive(lastL, lastR);
}

void turnLeft(int fastSpeed, int slowSpeed) {
  lightLed(1, 0);
  unsigned long t0 = millis();

  motor.drive(-fastSpeed, fastSpeed);
  while (millis() - t0 < TURN_90_BLIND_MS) {
    ir.read();
    delay(2);
  }

  motor.drive(-slowSpeed, slowSpeed);
  while (millis() - t0 < TURN_TIMEOUT_MS) {
    ir.read();
    if (ir.hasCenterLine() && fabsf(ir.eSignal) <= 14.0f) break;
    delay(2);
  }

  motor.activeBrake(-slowSpeed, slowSpeed);
  lightLed(0, 0);
}

void turnRight(int fastSpeed, int slowSpeed) {
  lightLed(0, 1);
  unsigned long t0 = millis();

  motor.drive(fastSpeed, -fastSpeed);
  while (millis() - t0 < TURN_90_BLIND_MS) {
    ir.read();
    delay(2);
  }

  motor.drive(slowSpeed, -slowSpeed);
  while (millis() - t0 < TURN_TIMEOUT_MS) {
    ir.read();
    if (ir.hasCenterLine() && fabsf(ir.eSignal) <= 14.0f) break;
    delay(2);
  }

  motor.activeBrake(slowSpeed, -slowSpeed);
  lightLed(0, 0);
}

void turn180(bool insideWhiteBox) {
  lightLed(1, 1);
  unsigned long t0 = millis();

  // If turning around inside the 400x400 white box, reverse onto the entry line first
  if (insideWhiteBox) {
    unsigned long revT0 = millis();
    motor.drive(-DRY_SPEED, -DRY_SPEED);
    while (millis() - revT0 < 1500) {
      ir.read();
      if (!ir.isAllWhite()) {
        delay(80);
        break;
      }
      delay(2);
    }
    motor.stop();
    delay(40);
  }

  t0 = millis();
  motor.drive(-TURN_SPEED_FAST, TURN_SPEED_FAST);
  while (millis() - t0 < TURN_180_BLIND_MS) {
    ir.read();
    delay(2);
  }

  motor.drive(-TURN_SPEED_SLOW, TURN_SPEED_SLOW);
  while (millis() - t0 < TURN_TIMEOUT_MS + 600) {
    ir.read();
    if (ir.hasCenterLine() && fabsf(ir.eSignal) <= 14.0f) break;
    delay(2);
  }

  motor.activeBrake(-TURN_SPEED_SLOW, TURN_SPEED_SLOW);
  lightLed(0, 0);
}

void executeTurn(TurnDir turn, bool insideWhiteBox) {
  if (turn == TURN_LEFT) {
    turnLeft();
  } else if (turn == TURN_RIGHT) {
    turnRight();
  } else if (turn == TURN_UTURN) {
    turn180(insideWhiteBox);
  }
}

// -------------------- Calibration Mode --------------------

void runCalibration() {
  Serial.println("Starting IR Auto-Calibration...");
  for (int i = 0; i < SENSOR_N; i++) {
    ir.maxCal[i] = 0;
    ir.minCal[i] = 4096;
  }

  const int sweepDirs[4][2] = {{-1, 1}, {1, -1}, {1, -1}, {-1, 1}};
  for (int s = 0; s < 4; s++) {
    motor.drive(CALIBRATION_SPEED * sweepDirs[s][0],
                CALIBRATION_SPEED * sweepDirs[s][1]);
    for (int sample = 0; sample < 450; sample++) {
      digitalWrite(IR_ENABLE, HIGH);
      delayMicroseconds(15);
      for (int i = 0; i < SENSOR_N; i++) {
        int v = analogRead(IR_ARRAY[i]);
        ir.maxCal[i] = max(ir.maxCal[i], v);
        ir.minCal[i] = min(ir.minCal[i], v);
      }
      digitalWrite(IR_ENABLE, LOW);
      delay(1);
    }
    motor.stop();
    delay(150);
  }

  ir.saveCal();
  Serial.println("Calibration saved to NVS:");
  for (int i = 0; i < SENSOR_N; i++) {
    Serial.printf("  S%d: min=%d max=%d\n", i, ir.minCal[i], ir.maxCal[i]);
  }
  blinkPattern(4, 120, 120);
}

// -------------------- Dry Run (Explore & Map) --------------------

static void advanceEstPos(Heading h, float distMm, float &xMm, float &yMm) {
  if (h == DIR_N) yMm += distMm;
  else if (h == DIR_E) xMm += distMm;
  else if (h == DIR_S) yMm -= distMm;
  else if (h == DIR_W) xMm -= distMm;
}

static NodeType inspectAndClassifyDry(bool initialLeft, bool initialRight,
                                      bool initialAllBlack, bool &outLeft,
                                      bool &outRight, bool &outAhead) {
  outLeft = initialLeft;
  outRight = initialRight;
  outAhead = false;

  if (initialAllBlack && !initialLeft && !initialRight) {
    motor.stop();
    return NODE_DEAD_END;
  }

  // Roll wheel axle onto intersection center at constant DRY_SPEED
  unsigned long rollStart = millis();
  unsigned long whiteAccumMs = 0;
  unsigned long lastSampleMs = rollStart;

  motor.drive(DRY_SPEED, DRY_SPEED);
  while (millis() - rollStart < ROLL_THROUGH_MS) {
    ir.read();
    unsigned long now = millis();
    unsigned long dt = now - lastSampleMs;
    lastSampleMs = now;

    // Latch arms in early roll window in case entry was slightly skewed
    if (now - rollStart < ROLL_THROUGH_MS / 2) {
      outLeft = outLeft || ir.hasLeftArm();
      outRight = outRight || ir.hasRightArm();
    }
    if (ir.isAllWhite()) {
      whiteAccumMs += dt;
    } else {
      whiteAccumMs = 0;
    }
    delay(2);
  }

  // If still solid white after rolling past normal 30mm strip, confirm 400x400 END box
  if (ir.isAllWhite()) {
    unsigned long boxCheckStart = millis();
    while (millis() - boxCheckStart < END_BOX_CONFIRM_MS) {
      ir.read();
      unsigned long now = millis();
      unsigned long dt = now - lastSampleMs;
      lastSampleMs = now;
      if (ir.isAllWhite()) {
        whiteAccumMs += dt;
      } else {
        break;
      }
      if (whiteAccumMs >= END_BOX_CONFIRM_MS) {
        motor.drive(DRY_SPEED, DRY_SPEED);
        delay(END_BOX_PARK_MS);
        motor.activeBrake(DRY_SPEED, DRY_SPEED);
        return NODE_END;
      }
      delay(2);
    }
  }

  motor.activeBrake(DRY_SPEED, DRY_SPEED);

  // Sample ahead line after axle sits on intersection center
  int aheadHits = 0;
  for (int k = 0; k < 3; k++) {
    ir.read();
    if (ir.hasCenterLine()) aheadHits++;
    delay(2);
  }
  outAhead = (aheadHits >= 2);

  if (outLeft && outRight && outAhead) return NODE_X;
  if (outLeft && outRight && !outAhead) return NODE_T;
  if ((outLeft || outRight) && outAhead) return NODE_T;
  if (outLeft || outRight) return NODE_TURN;
  return NODE_DEAD_END;
}

void runDryRun() {
  Serial.println("=== DRY RUN STARTED ===");
  digitalWrite(LED_END, LOW);
  maze.clear();

  Heading currHeading = DIR_N;
  float estX = 0.0f;
  float estY = 0.0f;
  int8_t currNodeId = maze.addNode(NODE_START, estX, estY);
  maze.nodes[currNodeId].exits[DIR_N].target = EXIT_UNEXPLORED;

  unsigned long dryStartMs = millis();
  unsigned long segStartMs = millis();
  unsigned long lastLoopUs = micros();

  bool latLeft = false, latRight = false;
  bool armsCleared = false;
  unsigned long armStartMs = 0;
  unsigned long blackStartMs = 0;
  int lastL = DRY_SPEED, lastR = DRY_SPEED;

  while (true) {
    unsigned long nowUs = micros();
    if (nowUs - lastLoopUs < LOOP_DT_US) continue;
    lastLoopUs = nowUs;

    ir.read();
    unsigned long nowMs = millis();
    unsigned long segElapsed = nowMs - segStartMs;

    if (!armsCleared) {
      if (segElapsed >= MIN_SEG_IGNORE_MS && !ir.hasLeftArm() && !ir.hasRightArm() && !ir.isAllWhite()) {
        armsCleared = true;
      }
      PIDStep(DRY_SPEED, Kp_DRY, Kd_DRY, lastL, lastR);
      armStartMs = 0;
      blackStartMs = 0;
      latLeft = false;
      latRight = false;
      continue;
    }

    bool triggerNode = false;
    bool triggerDeadEnd = false;

    if (ir.hasLeftArm() || ir.hasRightArm() || ir.isAllWhite()) {
      latLeft = latLeft || ir.hasLeftArm() || ir.isAllWhite();
      latRight = latRight || ir.hasRightArm() || ir.isAllWhite();
      if (armStartMs == 0) armStartMs = nowMs;
      blackStartMs = 0;
      if (nowMs - armStartMs >= ARM_DEBOUNCE_MS) {
        triggerNode = true;
      }
    } else if (ir.isAllBlack()) {
      if (blackStartMs == 0) blackStartMs = nowMs;
      if (armStartMs > 0 && nowMs - armStartMs >= ARM_DEBOUNCE_MS) {
        triggerNode = true;
      } else if (nowMs - blackStartMs >= DEAD_END_DEBOUNCE_MS) {
        triggerDeadEnd = true;
      }
    } else {
      if (armStartMs > 0 && nowMs - armStartMs >= ARM_DEBOUNCE_MS) {
        triggerNode = true;
      } else {
        armStartMs = 0;
        blackStartMs = 0;
        latLeft = false;
        latRight = false;
      }
    }

    if (!triggerNode && !triggerDeadEnd) {
      PIDStep(DRY_SPEED, Kp_DRY, Kd_DRY, lastL, lastR);
      continue;
    }

    // Node reached
    uint16_t rawSegMs = (uint16_t)min(segElapsed, 65000UL);
    bool seenLeft = false, seenRight = false, seenAhead = false;
    NodeType nType = inspectAndClassifyDry(latLeft, latRight, triggerDeadEnd,
                                           seenLeft, seenRight, seenAhead);

    uint16_t segTimeMs = rawSegMs;
    if (nType != NODE_DEAD_END && nType != NODE_END) {
      segTimeMs = (uint16_t)min((unsigned long)rawSegMs + ROLL_THROUGH_MS, 65000UL);
    } else if (nType == NODE_END) {
      segTimeMs = (uint16_t)min((unsigned long)rawSegMs + ROLL_THROUGH_MS + END_BOX_PARK_MS, 65000UL);
    }
    float distMm = segTimeMs * MM_PER_MS_DRY;
    advanceEstPos(currHeading, distMm, estX, estY);

    // Match or add node in graph
    int8_t nextNodeId = maze.nodes[currNodeId].exits[currHeading].target;
    if (nType == NODE_END && maze.endNodeId >= 0) {
      // Re-entered the 400x400 END box (possibly from another side)
      nextNodeId = maze.endNodeId;
      maze.linkEdge(currNodeId, currHeading, nextNodeId, segTimeMs, distMm);
    } else if (nextNodeId >= 0 && nextNodeId != maze.endNodeId) {
      estX = maze.nodes[nextNodeId].xMm;
      estY = maze.nodes[nextNodeId].yMm;
    } else {
      int8_t matched = maze.findMatchingNode(estX, estY, currHeading, currNodeId);
      if (matched >= 0) {
        nextNodeId = matched;
        maze.linkEdge(currNodeId, currHeading, nextNodeId, segTimeMs, distMm);
        estX = maze.nodes[nextNodeId].xMm;
        estY = maze.nodes[nextNodeId].yMm;
      } else {
        nextNodeId = maze.addNode(nType, estX, estY);
        if (nextNodeId < 0) {
          motor.stop();
          Serial.println("ERROR: MAX_NODES exceeded!");
          break;
        }
        if (nType != NODE_END) {
          if (seenLeft) {
            Heading ld = turnHeading(currHeading, TURN_LEFT);
            maze.nodes[nextNodeId].exits[ld].target = EXIT_UNEXPLORED;
          }
          if (seenRight) {
            Heading rd = turnHeading(currHeading, TURN_RIGHT);
            maze.nodes[nextNodeId].exits[rd].target = EXIT_UNEXPLORED;
          }
          if (seenAhead) {
            maze.nodes[nextNodeId].exits[currHeading].target = EXIT_UNEXPLORED;
          }
        }
        maze.linkEdge(currNodeId, currHeading, nextNodeId, segTimeMs, distMm);
      }
    }

    currNodeId = nextNodeId;

    // Light LED immediately when END white box is sensed (+5 pts)
    if (nType == NODE_END || currNodeId == maze.endNodeId) {
      digitalWrite(LED_END, HIGH);
      if (!EXPLORE_AFTER_END) {
        motor.stop();
        Serial.println("END box reached! Computing shortest path...");
        break;
      }
    }

    // Decide next heading
    bool hasTarget = false;
    Heading nextHeading = currHeading;

    if (EXPLORE_AFTER_END && maze.endNodeId >= 0 &&
        (maze.fullyExplored || (millis() - dryStartMs >= DRY_MAX_EXPLORE_MS))) {
      if (currNodeId == maze.endNodeId) {
        motor.stop();
        break;
      }
      hasTarget = maze.findNextStepToNode(currNodeId, maze.endNodeId, nextHeading);
    } else {
      nextHeading = maze.pickNextExploreDir(currNodeId, currHeading, hasTarget);
      if (!hasTarget) {
        if (maze.endNodeId >= 0) {
          if (currNodeId == maze.endNodeId) {
            motor.stop();
            break;
          }
          hasTarget = maze.findNextStepToNode(currNodeId, maze.endNodeId, nextHeading);
        }
      }
    }

    if (!hasTarget) {
      motor.stop();
      Serial.println("Exploration finished (no further targets).");
      break;
    }

    TurnDir turn = relativeTurn(currHeading, nextHeading);
    executeTurn(turn, nType == NODE_END);
    currHeading = nextHeading;

    // Reset segment state
    segStartMs = millis();
    lastLoopUs = micros();
    armsCleared = false;
    armStartMs = 0;
    blackStartMs = 0;
    latLeft = false;
    latRight = false;
  }

  motor.stop();
  maze.computeShortestPath();
  maze.saveToNVS();
  maze.dumpSerial();
  blinkPattern(3, 150, 150);
}

// -------------------- Race Run (Shortest Time) --------------------

void runRaceRun() {
  Serial.println("=== RACE RUN STARTED ===");
  digitalWrite(LED_END, LOW);

  if (!maze.loadFromNVS() || maze.raceStepCount <= 0) {
    Serial.println("ERROR: No valid path in NVS!");
    blinkPattern(8, 80, 80);
    return;
  }
  maze.dumpSerial();

  for (int i = 0; i < maze.raceStepCount; i++) {
    const RaceStep &step = maze.racePath[i];
    bool isFinalEndStep = (step.toNode == maze.endNodeId);
    bool willTurn = (step.turnAtEnd != TURN_STRAIGHT);

    uint32_t expectedRaceMs = (uint32_t)roundf(step.dryTimeMs * DRY_TO_RACE_SPEED_RATIO);
    uint32_t decelAtMs = (uint32_t)(expectedRaceMs * RACE_DECEL_FRACTION);

    unsigned long segStartMs = millis();
    unsigned long lastLoopUs = micros();
    unsigned long armStartMs = 0;
    bool armsCleared = false;
    int lastL = RACE_SPEED, lastR = RACE_SPEED;

    while (true) {
      unsigned long nowUs = micros();
      if (nowUs - lastLoopUs < LOOP_DT_US) continue;
      lastLoopUs = nowUs;

      ir.read();
      unsigned long nowMs = millis();
      unsigned long segElapsed = nowMs - segStartMs;

      // Speed profile: cruise at RACE_SPEED, decel before a required turn or END box
      int curSpeed = RACE_SPEED;
      if ((willTurn || isFinalEndStep) && segElapsed >= decelAtMs) {
        curSpeed = APPROACH_SPEED;
      }

      if (!armsCleared) {
        if (segElapsed >= (MIN_SEG_IGNORE_MS / 2) &&
            !ir.hasLeftArm() && !ir.hasRightArm() && !ir.isAllWhite()) {
          armsCleared = true;
        }
        armStartMs = 0;
      } else {
        if (isFinalEndStep && ir.isAllWhite()) {
          if (armStartMs == 0) armStartMs = nowMs;
          if (nowMs - armStartMs >= (unsigned long)(END_BOX_CONFIRM_MS * 0.6f)) {
            motor.drive(APPROACH_SPEED, APPROACH_SPEED);
            delay(END_BOX_PARK_MS + 100);
            motor.activeBrake(APPROACH_SPEED, APPROACH_SPEED);
            digitalWrite(LED_END, HIGH);
            Serial.println("RACE COMPLETE! Reached END box.");
            blinkPattern(5, 100, 100);
            return;
          }
        } else if (ir.hasLeftArm() || ir.hasRightArm() || ir.isAllWhite()) {
          if (armStartMs == 0) armStartMs = nowMs;
          if (nowMs - armStartMs >= ARM_DEBOUNCE_MS) {
            break; // Reached node
          }
        } else {
          armStartMs = 0;
        }
      }

      PIDStep(curSpeed, Kp_RACE, Kd_RACE, lastL, lastR);
    }

    if (isFinalEndStep) {
      // Entered END box via line trigger: drive inside and stop
      motor.drive(APPROACH_SPEED, APPROACH_SPEED);
      delay(ROLL_THROUGH_RACE_MS + END_BOX_PARK_MS + 100);
      motor.activeBrake(APPROACH_SPEED, APPROACH_SPEED);
      digitalWrite(LED_END, HIGH);
      Serial.println("RACE COMPLETE! Reached END box.");
      blinkPattern(5, 100, 100);
      return;
    }

    if (willTurn) {
      motor.drive(APPROACH_SPEED, APPROACH_SPEED);
      delay(ROLL_THROUGH_RACE_MS);
      motor.activeBrake(APPROACH_SPEED, APPROACH_SPEED);
      executeTurn(step.turnAtEnd, false);
    } else {
      // Straight pass-through at full speed
      unsigned long passStart = millis();
      while (millis() - passStart < (ROLL_THROUGH_RACE_MS / 2)) {
        motor.drive(RACE_SPEED, RACE_SPEED);
        delay(2);
      }
    }
  }

  motor.stop();
}

// -------------------- Debug Mode --------------------

void runDebugLoop() {
  ir.read();
  ir.logSerial();
  delay(80);
}
