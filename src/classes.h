#ifndef CLASSES_H
#define CLASSES_H

#include <Arduino.h>
#include "config.h"

// Absolute Compass Heading (90 deg grid)
enum Heading : int8_t {
  DIR_N = 0,
  DIR_E = 1,
  DIR_S = 2,
  DIR_W = 3
};

// Relative Turn Command
enum TurnDir : int8_t {
  TURN_STRAIGHT = 0,
  TURN_RIGHT = 1,
  TURN_UTURN = 2,
  TURN_LEFT = 3
};

// Maze Node Classification
enum NodeType : uint8_t {
  NODE_START = 0,
  NODE_TURN = 1,
  NODE_T = 2,
  NODE_X = 3,
  NODE_DEAD_END = 4,
  NODE_END = 5
};

// Edge Target Special Values (non-negative = target node index)
const int8_t EXIT_BLOCKED = -1;
const int8_t EXIT_UNEXPLORED = -2;

struct Edge {
  int8_t target;
  uint16_t dryTimeMs;
  float distMm;
};

struct Node {
  int8_t id;
  NodeType type;
  float xMm;
  float yMm;
  Edge exits[4]; // Indexed by Heading (DIR_N..DIR_W)
};

struct RaceStep {
  int8_t fromNode;
  int8_t toNode;
  Heading dir;
  TurnDir turnAtEnd;
  uint16_t dryTimeMs;
};

class Motor {
public:
  void begin();
  void drive(int leftPwm, int rightPwm);
  void stop();
  void activeBrake(int lastLeft, int lastRight);
};

class IRBar {
public:
  int rawRead[SENSOR_N];
  int normRead[SENSOR_N];
  int minCal[SENSOR_N];
  int maxCal[SENSOR_N];
  int sensorRead[SENSOR_N];
  uint8_t sensorReadb;
  int activeSensorCount;

  float weightedReadSum;
  float weightedReadAvg;
  float eSignal;
  float prevESignal;
  float dESignal;

  void begin();
  void resetCalDefaults();
  void read();
  void logSerial();

  bool hasRightArm() const;
  bool hasLeftArm() const;
  bool hasCenterLine() const;
  bool isAllWhite() const;
  bool isAllBlack() const;

  bool saveCal();
  bool loadCal();
};

class MazeMap {
public:
  static const int MAX_NODES = 96;
  static const int MAX_RACE_STEPS = 160;

  Node nodes[MAX_NODES];
  int nodeCount;
  int8_t startNodeId;
  int8_t endNodeId;
  bool fullyExplored;

  RaceStep racePath[MAX_RACE_STEPS];
  int raceStepCount;

  void clear();
  int8_t addNode(NodeType type, float xMm, float yMm);
  int8_t findMatchingNode(float xMm, float yMm, Heading incomingDir, int8_t excludeId = -1) const;
  void linkEdge(int8_t fromId, Heading dir, int8_t toId, uint16_t dryTimeMs, float distMm);

  Heading pickNextExploreDir(int8_t nodeId, Heading currHeading, bool &hasTarget);
  bool findNextStepToNode(int8_t fromNode, int8_t targetNode, Heading &outDir) const;
  bool computeShortestPath();

  bool saveToNVS();
  bool loadFromNVS();
  void dumpSerial() const;
};

// Direction math helpers
inline Heading turnHeading(Heading h, TurnDir t) {
  return (Heading)((((int)h + (int)t) % 4 + 4) % 4);
}

inline Heading oppositeHeading(Heading h) {
  return (Heading)(((int)h + 2) % 4);
}

inline TurnDir relativeTurn(Heading from, Heading to) {
  return (TurnDir)((((int)to - (int)from) % 4 + 4) % 4);
}

#endif
