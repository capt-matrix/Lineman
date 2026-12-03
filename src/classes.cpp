#include "classes.h"
#include <Preferences.h>
#include <math.h>

// -------------------- Motor --------------------

void Motor::begin() {
  pinMode(LM_FWD, OUTPUT);
  pinMode(LM_RVS, OUTPUT);
  pinMode(RM_FWD, OUTPUT);
  pinMode(RM_RVS, OUTPUT);

  ledcSetup(PWM_CHL, DRIVE_PWM_FREQ, DRIVE_PWM_RES);
  ledcSetup(PWM_CHR, DRIVE_PWM_FREQ, DRIVE_PWM_RES);
  ledcAttachPin(LM_PWM, PWM_CHL);
  ledcAttachPin(RM_PWM, PWM_CHR);

  stop();
}

void Motor::drive(int leftPwm, int rightPwm) {
  int lVal = (int)roundf(leftPwm * L_TRIM);
  int rVal = (int)roundf(rightPwm * R_TRIM);

  if (lVal < 0) {
    digitalWrite(LM_FWD, LOW);
    digitalWrite(LM_RVS, HIGH);
  } else if (lVal > 0) {
    digitalWrite(LM_FWD, HIGH);
    digitalWrite(LM_RVS, LOW);
  } else {
    digitalWrite(LM_FWD, LOW);
    digitalWrite(LM_RVS, LOW);
  }

  if (rVal < 0) {
    digitalWrite(RM_FWD, LOW);
    digitalWrite(RM_RVS, HIGH);
  } else if (rVal > 0) {
    digitalWrite(RM_FWD, HIGH);
    digitalWrite(RM_RVS, LOW);
  } else {
    digitalWrite(RM_FWD, LOW);
    digitalWrite(RM_RVS, LOW);
  }

  int lOut = abs(lVal);
  int rOut = abs(rVal);
  if (lOut > 0 && lOut < MOTOR_DEADBAND) lOut = MOTOR_DEADBAND;
  if (rOut > 0 && rOut < MOTOR_DEADBAND) rOut = MOTOR_DEADBAND;

  lOut = constrain(lOut, 0, MAX_SPEED);
  rOut = constrain(rOut, 0, MAX_SPEED);

  if (MOTOR_GUARD) {
    ledcWrite(PWM_CHL, lOut);
    ledcWrite(PWM_CHR, rOut);
  }
}

void Motor::stop() {
  digitalWrite(LM_FWD, LOW);
  digitalWrite(LM_RVS, LOW);
  digitalWrite(RM_FWD, LOW);
  digitalWrite(RM_RVS, LOW);
  ledcWrite(PWM_CHL, 0);
  ledcWrite(PWM_CHR, 0);
}

void Motor::activeBrake(int lastLeft, int lastRight) {
  int brakeL = (int)(-lastLeft * ACTIVE_BRAKE_FACTOR);
  int brakeR = (int)(-lastRight * ACTIVE_BRAKE_FACTOR);
  drive(brakeL, brakeR);
  int peak = max(abs(lastLeft), abs(lastRight));
  delay((unsigned long)(ACTIVE_BRAKE_TIME * (peak / 100.0f)));
  stop();
}

// -------------------- IRBar --------------------

void IRBar::begin() {
  pinMode(IR_ENABLE, OUTPUT);
  digitalWrite(IR_ENABLE, LOW);
  analogReadResolution(12);
  resetCalDefaults();
  eSignal = 0.0f;
  prevESignal = 0.0f;
  dESignal = 0.0f;
  weightedReadAvg = SENSOR_CENTER;
  sensorReadb = 0;
  activeSensorCount = 0;
}

void IRBar::resetCalDefaults() {
  for (int i = 0; i < SENSOR_N; i++) {
    minCal[i] = DEFAULT_IR_MIN;
    maxCal[i] = DEFAULT_IR_MAX;
    rawRead[i] = 0;
    normRead[i] = 0;
    sensorRead[i] = 0;
  }
}

void IRBar::read() {
  sensorReadb = 0;
  activeSensorCount = 0;
  weightedReadSum = 0.0f;
  float normTotal = 0.0f;

  digitalWrite(IR_ENABLE, HIGH);
  delayMicroseconds(15);

  for (int i = 0; i < SENSOR_N; i++) {
    int raw = analogRead(IR_ARRAY[i]);
    rawRead[i] = raw;

    int lo = minCal[i];
    int hi = maxCal[i];
    int norm = 0;
    if (hi > lo) {
      if (WHITE_IS_HIGH) {
        norm = map(raw, lo, hi, 0, 1000);
      } else {
        norm = map(raw, hi, lo, 0, 1000);
      }
      norm = constrain(norm, 0, 1000);
    }
    normRead[i] = norm;

    if (norm >= IR_LINE_THRESHOLD) {
      sensorRead[i] = 1;
      activeSensorCount++;
    } else {
      sensorRead[i] = 0;
    }

    weightedReadSum += norm * SENSOR_WEIGHTS[i];
    normTotal += norm;
    sensorReadb = (uint8_t)((sensorReadb << 1) | sensorRead[i]);
  }

  digitalWrite(IR_ENABLE, LOW);

  if (normTotal > 200.0f && activeSensorCount > 0) {
    weightedReadAvg = weightedReadSum / normTotal;
    eSignal = SENSOR_CENTER - weightedReadAvg;
  } else {
    // Line lost: keep sign toward the side where line was last seen
    eSignal = (prevESignal >= 0.0f) ? 35.0f : -35.0f;
  }
  dESignal = eSignal - prevESignal;
  prevESignal = eSignal;
}

void IRBar::logSerial() {
  char bin[9];
  for (int i = 0; i < SENSOR_N; i++) {
    bin[i] = ((sensorReadb >> (7 - i)) & 1) ? '1' : '0';
  }
  bin[8] = '\0';
  Serial.printf("IR %s | act:%d e:%.2f | ", bin, activeSensorCount, eSignal);
  for (int i = 0; i < SENSOR_N; i++) {
    Serial.printf("%04d ", rawRead[i]);
  }
  Serial.println();
}

bool IRBar::hasRightArm() const {
  return (sensorRead[0] == 1 && sensorRead[1] == 1 && sensorRead[2] == 1);
}

bool IRBar::hasLeftArm() const {
  return (sensorRead[5] == 1 && sensorRead[6] == 1 && sensorRead[7] == 1);
}

bool IRBar::hasCenterLine() const {
  return (sensorRead[2] || sensorRead[3] || sensorRead[4] || sensorRead[5]);
}

bool IRBar::isAllWhite() const {
  return activeSensorCount >= 7;
}

bool IRBar::isAllBlack() const {
  return activeSensorCount == 0;
}

bool IRBar::saveCal() {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return false;
  prefs.putBytes("calMin", minCal, sizeof(minCal));
  prefs.putBytes("calMax", maxCal, sizeof(maxCal));
  prefs.end();
  return true;
}

bool IRBar::loadCal() {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, true)) return false;
  size_t len1 = prefs.getBytes("calMin", minCal, sizeof(minCal));
  size_t len2 = prefs.getBytes("calMax", maxCal, sizeof(maxCal));
  prefs.end();
  if (len1 != sizeof(minCal) || len2 != sizeof(maxCal)) {
    resetCalDefaults();
    return false;
  }
  return true;
}

// -------------------- MazeMap --------------------

void MazeMap::clear() {
  nodeCount = 0;
  startNodeId = -1;
  endNodeId = -1;
  fullyExplored = false;
  raceStepCount = 0;
  for (int i = 0; i < MAX_NODES; i++) {
    nodes[i].id = -1;
    nodes[i].type = NODE_TURN;
    nodes[i].xMm = 0.0f;
    nodes[i].yMm = 0.0f;
    for (int d = 0; d < 4; d++) {
      nodes[i].exits[d].target = EXIT_BLOCKED;
      nodes[i].exits[d].dryTimeMs = 0;
      nodes[i].exits[d].distMm = 0.0f;
    }
  }
}

int8_t MazeMap::addNode(NodeType type, float xMm, float yMm) {
  if (nodeCount >= MAX_NODES) return -1;
  int8_t id = (int8_t)nodeCount++;
  nodes[id].id = id;
  nodes[id].type = type;
  nodes[id].xMm = xMm;
  nodes[id].yMm = yMm;
  for (int d = 0; d < 4; d++) {
    nodes[id].exits[d].target = EXIT_BLOCKED;
    nodes[id].exits[d].dryTimeMs = 0;
    nodes[id].exits[d].distMm = 0.0f;
  }
  if (type == NODE_START && startNodeId < 0) startNodeId = id;
  if (type == NODE_END) endNodeId = id;
  return id;
}

int8_t MazeMap::findMatchingNode(float xMm, float yMm, Heading incomingDir, int8_t excludeId) const {
  int8_t bestId = -1;
  float bestDist2 = MATCH_TOL_MM * MATCH_TOL_MM;
  Heading revDir = oppositeHeading(incomingDir);

  for (int i = 0; i < nodeCount; i++) {
    if (i == excludeId) continue;
    if (nodes[i].exits[revDir].target == EXIT_BLOCKED) continue;
    float dx = nodes[i].xMm - xMm;
    float dy = nodes[i].yMm - yMm;
    if (fabsf(dx) > MATCH_TOL_MM || fabsf(dy) > MATCH_TOL_MM) continue;
    float d2 = dx * dx + dy * dy;
    if (d2 < bestDist2) {
      bestDist2 = d2;
      bestId = (int8_t)i;
    }
  }
  return bestId;
}

void MazeMap::linkEdge(int8_t fromId, Heading dir, int8_t toId, uint16_t dryTimeMs, float distMm) {
  if (fromId < 0 || fromId >= nodeCount || toId < 0 || toId >= nodeCount) return;
  nodes[fromId].exits[dir].target = toId;
  nodes[fromId].exits[dir].dryTimeMs = dryTimeMs;
  nodes[fromId].exits[dir].distMm = distMm;

  Heading revDir = oppositeHeading(dir);
  nodes[toId].exits[revDir].target = fromId;
  nodes[toId].exits[revDir].dryTimeMs = dryTimeMs;
  nodes[toId].exits[revDir].distMm = distMm;
}

bool MazeMap::findNextStepToNode(int8_t fromNode, int8_t targetNode, Heading &outDir) const {
  if (fromNode < 0 || targetNode < 0 || fromNode == targetNode) return false;

  int8_t parent[MAX_NODES];
  Heading parentDir[MAX_NODES];
  bool visited[MAX_NODES];
  for (int i = 0; i < MAX_NODES; i++) {
    parent[i] = -1;
    parentDir[i] = DIR_N;
    visited[i] = false;
  }

  int8_t queue[MAX_NODES];
  int qHead = 0, qTail = 0;
  queue[qTail++] = fromNode;
  visited[fromNode] = true;

  bool found = false;
  while (qHead < qTail) {
    int8_t u = queue[qHead++];
    if (u == targetNode) {
      found = true;
      break;
    }
    for (int d = 0; d < 4; d++) {
      int8_t v = nodes[u].exits[d].target;
      if (v >= 0 && v < nodeCount && !visited[v]) {
        if (v == endNodeId && v != targetNode) continue;
        visited[v] = true;
        parent[v] = u;
        parentDir[v] = (Heading)d;
        queue[qTail++] = v;
      }
    }
  }

  if (!found) return false;

  int8_t cur = targetNode;
  while (parent[cur] != fromNode && parent[cur] >= 0) {
    cur = parent[cur];
  }
  outDir = parentDir[cur];
  return true;
}

Heading MazeMap::pickNextExploreDir(int8_t nodeId, Heading currHeading, bool &hasTarget) {
  hasTarget = false;
  if (nodeId < 0 || nodeId >= nodeCount) return currHeading;

  // Priority: Left -> Straight -> Right -> U-turn for unexplored exits
  const TurnDir prefs[4] = {TURN_LEFT, TURN_STRAIGHT, TURN_RIGHT, TURN_UTURN};
  for (int i = 0; i < 4; i++) {
    Heading cand = turnHeading(currHeading, prefs[i]);
    if (nodes[nodeId].exits[cand].target == EXIT_UNEXPLORED) {
      hasTarget = true;
      return cand;
    }
  }

  // No unexplored exit here: BFS to nearest node that still has an EXIT_UNEXPLORED
  int8_t parent[MAX_NODES];
  Heading parentDir[MAX_NODES];
  bool visited[MAX_NODES];
  for (int i = 0; i < MAX_NODES; i++) {
    parent[i] = -1;
    parentDir[i] = DIR_N;
    visited[i] = false;
  }

  int8_t queue[MAX_NODES];
  int qHead = 0, qTail = 0;
  queue[qTail++] = nodeId;
  visited[nodeId] = true;

  int8_t goalNode = -1;
  while (qHead < qTail) {
    int8_t u = queue[qHead++];
    for (int d = 0; d < 4; d++) {
      if (nodes[u].exits[d].target == EXIT_UNEXPLORED) {
        goalNode = u;
        break;
      }
    }
    if (goalNode >= 0) break;

    for (int d = 0; d < 4; d++) {
      int8_t v = nodes[u].exits[d].target;
      if (v >= 0 && v < nodeCount && !visited[v] && v != endNodeId) {
        visited[v] = true;
        parent[v] = u;
        parentDir[v] = (Heading)d;
        queue[qTail++] = v;
      }
    }
  }

  if (goalNode < 0) {
    fullyExplored = true;
    hasTarget = false;
    return currHeading;
  }

  int8_t cur = goalNode;
  while (parent[cur] != nodeId && parent[cur] >= 0) {
    cur = parent[cur];
  }
  hasTarget = true;
  return parentDir[cur];
}

bool MazeMap::computeShortestPath() {
  raceStepCount = 0;
  if (startNodeId < 0 || endNodeId < 0 || nodeCount <= 0) return false;

  const uint32_t INF = 0x3FFFFFFFUL;
  uint32_t dist[MAX_NODES][4];
  int8_t prevNode[MAX_NODES][4];
  int8_t prevDir[MAX_NODES][4];
  bool used[MAX_NODES][4];

  for (int n = 0; n < MAX_NODES; n++) {
    for (int d = 0; d < 4; d++) {
      dist[n][d] = INF;
      prevNode[n][d] = -1;
      prevDir[n][d] = -1;
      used[n][d] = false;
    }
  }

  dist[startNodeId][DIR_N] = 0;

  // Turn-weighted Dijkstra over (node, heading)
  for (int iter = 0; iter < nodeCount * 4; iter++) {
    int bestN = -1, bestD = -1;
    uint32_t bestCost = INF;
    for (int n = 0; n < nodeCount; n++) {
      for (int d = 0; d < 4; d++) {
        if (!used[n][d] && dist[n][d] < bestCost) {
          bestCost = dist[n][d];
          bestN = n;
          bestD = d;
        }
      }
    }
    if (bestN < 0) break;
    used[bestN][bestD] = true;

    for (int nextDir = 0; nextDir < 4; nextDir++) {
      int8_t v = nodes[bestN].exits[nextDir].target;
      if (v < 0 || v >= nodeCount) continue;

      TurnDir t = relativeTurn((Heading)bestD, (Heading)nextDir);
      uint32_t turnCost = 0;
      if (t == TURN_LEFT || t == TURN_RIGHT) turnCost = TURN_90_PENALTY_MS;
      else if (t == TURN_UTURN) turnCost = TURN_90_PENALTY_MS * 2;

      uint32_t segCost = (uint32_t)roundf(nodes[bestN].exits[nextDir].dryTimeMs * DRY_TO_RACE_SPEED_RATIO);
      if (segCost < 1) segCost = 1;
      uint32_t newCost = bestCost + segCost + turnCost;

      if (newCost < dist[v][nextDir]) {
        dist[v][nextDir] = newCost;
        prevNode[v][nextDir] = (int8_t)bestN;
        prevDir[v][nextDir] = (int8_t)bestD;
      }
    }
  }

  int bestEndDir = -1;
  uint32_t bestEndCost = INF;
  for (int d = 0; d < 4; d++) {
    if (dist[endNodeId][d] < bestEndCost) {
      bestEndCost = dist[endNodeId][d];
      bestEndDir = d;
    }
  }
  if (bestEndDir < 0) return false;

  // Backtrack node/heading chain
  int8_t chainNodes[MAX_RACE_STEPS + 1];
  Heading chainDirs[MAX_RACE_STEPS + 1];
  int len = 0;

  int curN = endNodeId;
  int curD = bestEndDir;
  while (!(curN == startNodeId && curD == DIR_N)) {
    if (len >= MAX_RACE_STEPS) return false;
    chainNodes[len] = (int8_t)curN;
    chainDirs[len] = (Heading)curD;
    len++;

    int pn = prevNode[curN][curD];
    int pd = prevDir[curN][curD];
    if (pn < 0 || pd < 0) return false;
    curN = pn;
    curD = pd;
  }

  // Reverse into forward RaceStep sequence
  int8_t prevId = startNodeId;
  for (int i = len - 1; i >= 0; i--) {
    RaceStep &step = racePath[raceStepCount++];
    step.fromNode = prevId;
    step.toNode = chainNodes[i];
    step.dir = chainDirs[i];
    step.dryTimeMs = nodes[prevId].exits[step.dir].dryTimeMs;
    if (i > 0) {
      step.turnAtEnd = relativeTurn(step.dir, chainDirs[i - 1]);
    } else {
      step.turnAtEnd = TURN_STRAIGHT; // Reached END box
    }
    prevId = step.toNode;
  }

  return raceStepCount > 0;
}

bool MazeMap::saveToNVS() {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return false;
  prefs.putInt("nodeCount", nodeCount);
  prefs.putChar("startId", startNodeId);
  prefs.putChar("endId", endNodeId);
  prefs.putInt("raceCount", raceStepCount);
  if (nodeCount > 0) {
    prefs.putBytes("nodes", nodes, sizeof(Node) * nodeCount);
  }
  if (raceStepCount > 0) {
    prefs.putBytes("racePath", racePath, sizeof(RaceStep) * raceStepCount);
  }
  prefs.end();
  return true;
}

bool MazeMap::loadFromNVS() {
  clear();
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, true)) return false;
  nodeCount = prefs.getInt("nodeCount", 0);
  startNodeId = (int8_t)prefs.getChar("startId", -1);
  endNodeId = (int8_t)prefs.getChar("endId", -1);
  raceStepCount = prefs.getInt("raceCount", 0);

  if (nodeCount <= 0 || nodeCount > MAX_NODES) {
    prefs.end();
    clear();
    return false;
  }

  size_t nBytes = prefs.getBytes("nodes", nodes, sizeof(Node) * nodeCount);
  if (raceStepCount > 0 && raceStepCount <= MAX_RACE_STEPS) {
    prefs.getBytes("racePath", racePath, sizeof(RaceStep) * raceStepCount);
  } else {
    raceStepCount = 0;
  }
  prefs.end();

  if (nBytes != sizeof(Node) * nodeCount) {
    clear();
    return false;
  }
  return true;
}

void MazeMap::dumpSerial() const {
  Serial.printf("=== MazeMap: %d nodes (start=%d, end=%d) ===\n",
                nodeCount, startNodeId, endNodeId);
  for (int i = 0; i < nodeCount; i++) {
    const Node &n = nodes[i];
    Serial.printf("N%d type=%d (%.0f, %.0f) | N:%d(%u) E:%d(%u) S:%d(%u) W:%d(%u)\n",
                  n.id, (int)n.type, n.xMm, n.yMm,
                  n.exits[0].target, n.exits[0].dryTimeMs,
                  n.exits[1].target, n.exits[1].dryTimeMs,
                  n.exits[2].target, n.exits[2].dryTimeMs,
                  n.exits[3].target, n.exits[3].dryTimeMs);
  }
  Serial.printf("=== RacePath: %d steps ===\n", raceStepCount);
  for (int i = 0; i < raceStepCount; i++) {
    const RaceStep &s = racePath[i];
    Serial.printf("  #%d: N%d -> N%d dir=%d t=%ums turn=%d\n",
                  i, s.fromNode, s.toNode, (int)s.dir, s.dryTimeMs, (int)s.turnAtEnd);
  }
}
