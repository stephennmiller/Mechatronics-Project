// Runs the real MazeRobot.ino on a computer against scripted sensor readings
// and checks what it decides. There is no physics: nothing here says how far
// the robot really drives or turns.
#include "Arduino.h"
#include <algorithm>
#include <string>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

unsigned long irNoiseSeed();  // The Arduino build adds this prototype itself
#include "../MazeRobot/MazeRobot.ino"
#include "../ml/BoardCheck/cases.h"

// --- The scripted world ---------------------------------------------------
const int CLEAR = 999;  // cm, beyond the ultrasonic range: no echo

int wallFront = CLEAR, wallLeft = CLEAR, wallRight = CLEAR;  // cm
bool tape[4] = {true, true, true, true};                     // which IR sensors are over the tape
bool tapeReadsHigh = true;
bool booting = true;             // setup() is still calibrating the IR sensors
bool jammed[2] = {false, false}; // wheels on this side cannot turn
float packVolts = 8.0;
int silentRegister = -1;         // writes to this expander register get no answer
int expanderWrites = 0;
int firstLost = 0, lostWrites = 0;  // this many expander writes get no answer, from number firstLost (1 = the first)
bool expanderWorks = true;       // the motor direction chip answers

unsigned long clockUs = 0;
int adcRef = AR_DEFAULT;
int pwm[2];
uint8_t latch, inputs = 0xFF;    // the expander's OLAT and IODIR (1 = input) registers
uint8_t directionBits;           // what its pins drive
void (*isrOnPin[20])();
double edgeDebt[2];
int rollOn[2];                   // slots each wheel still turns once its motor is off, 33 a second

double spinDps = 300;            // deg/s this robot reaches in a spin turn
double spinLagMs = 80;           // how slowly it gets there, and how long it rolls on afterwards
double turnDps = 0, heading = 0; // deg/s and degrees, positive to the left
bool gyroFitted = false;
int gyroMisses = 0;              // this many calls to the gyro get no answer
double gyroRestDps = 15;         // what it reads standing still
double gyroGain = 1;             // what it reads for each real deg/s: 0 = frozen, -1 = mounted upside down
bool handShakes = false;         // someone is moving the robot
double slewDps = 0;              // deg/s the nose drifts to the left while it drives
bool gyroHangs = false;          // it still answers, but with the same reading every time

unsigned long nowUs() { return clockUs; }

void tick(unsigned long us) {
  clockUs += us;
  static const int encoderPins[2][2] = {{PIN_ENC_LF, PIN_ENC_LR}, {PIN_ENC_RF, PIN_ENC_RR}};
  int spin = 0;  // sides pushing to the left, minus sides pushing to the right
  for (int side = 0; side < 2; side++) {
    int dir = (directionBits >> (side ? 0 : 2)) & 3;  // left motors on OUT3/OUT4, right on OUT1/OUT2: 1 forward, 2 backward, 0 or 3 not driven
    bool turning = pwm[side] >= 60 && (dir == 1 || dir == 2) && !jammed[side];
    if (turning) spin += (dir == 1) == (side == 1) ? 1 : -1;
    if (!turning && !rollOn[side]) continue;
    edgeDebt[side] += us * 1e-6 * (turning ? pwm[side] * 33.0 / BASE_SPEED : 33);  // about 33 slots/s per wheel at BASE_SPEED
    for (; edgeDebt[side] >= 1 && (turning || rollOn[side]); edgeDebt[side] -= 1) {
      if (!turning) rollOn[side]--;
      for (int pin : encoderPins[side]) if (isrOnPin[pin]) isrOnPin[pin]();
    }
    if (!turning && !rollOn[side]) edgeDebt[side] = 0;
  }
  double wanted = spin / 2 * spinDps, behind = turnDps - wanted, ms = us / 1000.0;  // the spin needs both sides
  turnDps = wanted + behind * exp(-ms / spinLagMs);
  heading += (wanted * ms + (behind - (turnDps - wanted)) * spinLagMs) / 1000;
}

bool gyroAnswers() { return gyroFitted && (gyroMisses == 0 || gyroMisses-- == 0); }
double gyroDps() {
  static double reading = 0;
  double noise = 0.2 * sin(clockUs / 700.0);  // a real one never reads quite the same twice
  if (!gyroHangs) reading = gyroRestDps + gyroGain * (turnDps + slewDps) + noise + (handShakes ? 10 * sin(clockUs / 5e4) : 0);
  return reading;
}

int analogRead(int pin) {
  tick(20);
  if (pin == PIN_BATTERY) return adcRef == AR_INTERNAL ? (int)(packVolts / VOLTAGE_SCALE) : 0;
  int i = pin - PIN_IR1;
  bool sweep = booting && clockUs > 1100000;  // calibration phase 2: tape passes under each sensor in turn
  bool onTape = sweep ? (int)(clockUs / 250000 % 4) == i : tape[i];
  return onTape == tapeReadsHigh ? 800 : 60;
}

unsigned long pingCm(int trig, int maxCm) {
  int cm = trig == PIN_TRIG_FRONT ? wallFront : trig == PIN_TRIG_LEFT ? wallLeft : wallRight;
  tick(450 + 57ul * (cm > maxCm ? maxCm : cm));
  return cm > maxCm ? 0 : cm;
}

void analogReference(int ref) { adcRef = ref; }
unsigned long printsAtStop = 0;  // serialPrints when a motor was last switched off
void analogWrite(int pin, int value) {
  int& now = pwm[pin == PIN_ENA];  // ENA is the right side
  if (now && !value) printsAtStop = serialPrints;
  now = value;
}
void attachInterrupt(int pin, void (*isr)(), int) { isrOnPin[pin] = isr; }
bool expanderWrite(uint8_t reg, uint8_t value) {
  expanderWrites++;
  if (!expanderWorks || reg == silentRegister) return false;
  if (expanderWrites >= firstLost && expanderWrites < firstLost + lostWrites) return false;
  if (reg == EXP_REG_OLAT) latch = value;
  if (reg == EXP_REG_IODIR) inputs = value;
  directionBits = latch & ~inputs;
  return true;
}
void expanderRestarts() { latch = 0; inputs = 0xFF; directionBits = 0; }  // its 3.3 V dropped out for a moment

// --- Driving the sketch ---------------------------------------------------
std::vector<RobotState> entries;  // every state the robot has entered, in order

int timesEntered(RobotState s) {
  int n = 0;
  for (RobotState e : entries) n += e == s;
  return n;
}

void step() {
  RobotState before = currentState;
  loop();
  tick(50);
  if (currentState != before) entries.push_back(currentState);
}

void runFor(unsigned long ms) {
  for (unsigned long start = millis(); millis() - start < ms;) step();
}

// Runs until the robot enters state s. Returns the ms it took, or -1 if it did not within limitMs.
long runUntil(RobotState s, unsigned long limitMs) {
  unsigned long start = millis();
  while (currentState != s && millis() - start < limitMs) step();
  return currentState == s ? (long)(millis() - start) : -1;
}

void walls(int front, int left, int right) { wallFront = front; wallLeft = left; wallRight = right; }

// Calibrates, then leaves the robot centered: 19 mm tape under the middle two of four sensors 16 mm apart.
void boot() {
  setup();
  booting = false;
  tape[0] = tape[3] = false;
  tape[1] = tape[2] = true;
}

// Drive off the end of the tape into a corridor, the way the robot really gets into wall mode.
void bootIntoCorridor(int front) {
  boot();
  for (bool& t : tape) t = false;
  walls(front, 25, 25);
  runUntil(STATE_WALL_FOLLOWING, 2000);
  entries.clear();
}

// --- Checks ---------------------------------------------------------------
int failures = 0;
#define CHECK(cond) do { \
  if (!(cond)) { failures++; printf("    line %d: expected %s\n", __LINE__, #cond); } \
} while (0)

// Line maze
void openLineMazeIsNotStuck() {
  boot();
  runFor(12000);
  CHECK(currentState == STATE_LINE_FOLLOWING);
  CHECK(timesEntered(STATE_BACKING_UP) == 0);
}

void lineBesideOneSteadyWallIsNotStuck() {
  walls(CLEAR, 30, CLEAR);
  boot();
  runFor(12000);
  CHECK(timesEntered(STATE_BACKING_UP) == 0);
}

void lostLineWithJammedWheelsIsStuck() {  // creeps at SLOW_SPEED, below what the stall check covers
  boot();
  for (bool& t : tape) t = false;
  jammed[0] = jammed[1] = true;
  long ms = runUntil(STATE_BACKING_UP, 5000);
  CHECK(ms > 2500 && ms < 3500);
}

// The tape slides out from under the sensors: the last one to see it is this one.
void loseLineAt(int sensor) {
  boot();
  runFor(1000);
  for (int i = 0; i < 4; i++) tape[i] = i == sensor;
  step();
  tape[sensor] = false;
  heading = 0;
}
bool drivesStraight() { return pwm[0] == SLOW_SPEED && pwm[1] == SLOW_SPEED && (directionBits & 15) == 5; }

void lineLostOnTheRightIsSearchedThere() {
  loseLineAt(3);
  runFor(200);
  CHECK(heading < -15);
  CHECK(currentState == STATE_LINE_FOLLOWING);
}

void lineLostOnTheLeftIsSearchedThere() {
  loseLineAt(0);
  runFor(200);
  CHECK(heading > 15);
}

void searchEndsWhenTheLineIsBack() {
  loseLineAt(3);
  runFor(200);
  tape[1] = tape[2] = true;
  step();
  CHECK((directionBits & 15) == 5 && lastPidOutput != 0);  // both sides forward, steered by the line
}

void searchInVainEndsFacingTheOldWay() {  // the tape may just have ended there, short of the walls
  loseLineAt(3);
  runFor(2 * LINE_SEARCH_MS + 500);
  CHECK(fabs(heading) < 5);
  CHECK(drivesStraight());
}

void wallComesInSight(unsigned long ms) {  // this long after the loss: a wall maze must not start at the angle of the spin
  loseLineAt(3);
  runFor(ms);
  walls(CLEAR, 25, 25);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 3000) >= 0);
  CHECK(fabs(heading) < 10);
}
void wallAsTheLineIsLostStopsTheSearch() { wallComesInSight(0); }
void wallDuringTheSpinWaits() { wallComesInSight(150); }
void wallDuringTheSpinBackWaits() { wallComesInSight(400); }

void wallGoneAgainDoesNotStartALateSearch() {
  walls(CLEAR, CLEAR, 25);
  loseLineAt(3);
  step();
  walls(CLEAR, CLEAR, CLEAR);
  double turned = 0;
  for (int i = 0; i < 15; i++) { step(); turned = std::max(turned, fabs(heading)); }
  CHECK(currentState == STATE_LINE_FOLLOWING && turned < 1);
}

void falseReadingOnBareFloorIsNotSearched() {  // a seam in the floor, or a loose wire
  boot();
  runFor(1000);
  for (bool& t : tape) t = false;
  for (int i = 0; i < 10; i++) {
    runFor(500);
    tape[3] = true;
    step();
    tape[3] = false;
  }
  runFor(1000);
  CHECK(fabs(heading) < 1 && drivesStraight());
}

void falseReadingDuringASearchDoesNotStartItAgain() {
  loseLineAt(3);
  runFor(250);
  tape[3] = true;
  step();
  tape[3] = false;
  runFor(2 * LINE_SEARCH_MS + 500);
  CHECK(fabs(heading) < 25);  // the loop that followed the false line may cost a step of 20 degrees
  CHECK(drivesStraight());
}

void lineLostInTheMiddleIsNotSearched() {  // a gap in the tape: it goes on ahead
  boot();
  runFor(1000);
  for (bool& t : tape) t = false;
  step();
  CHECK(drivesStraight());
  runFor(1000);
  CHECK(heading == 0 && drivesStraight());
}

void lineLostUnderAllSensorsIsNotSearched() {  // a crossing says nothing about the side
  boot();
  runFor(1000);
  for (bool& t : tape) t = true;
  step();
  for (bool& t : tape) t = false;
  runFor(1000);
  CHECK(heading == 0);
}

void lineEndingBetweenWallsIsNotSearched() {  // or it would start the wall maze at an angle
  walls(CLEAR, 25, 25);
  loseLineAt(3);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 2000) >= 0);
  CHECK(fabs(heading) < 1);
}

void getUnstuckOffTheLine() {  // stuck with only the left sensor on the tape, then backed up and turned away from it
  boot();
  runFor(1000);
  for (int i = 0; i < 4; i++) tape[i] = i == 0;
  jammed[0] = jammed[1] = true;
  CHECK(runUntil(STATE_BACKING_UP, 5000) >= 0);
  jammed[0] = jammed[1] = false;
  tape[0] = false;
  CHECK(runUntil(STATE_LINE_FOLLOWING, 3000) >= 0);
}

void turningAwayForgetsWhereTheLineWas() {  // or a search would undo part of the turn
  getUnstuckOffTheLine();
  step();
  CHECK(drivesStraight());
}

void falseReadingAfterATurnIsNotSearched() {  // the line was in sight before the turn, but that does not make this one sure
  getUnstuckOffTheLine();
  tape[0] = true;
  step();
  tape[0] = false;
  step();
  CHECK(drivesStraight());
}

void wheelsSlippingAgainstAWallIsStuck() {  // the encoders turn, but the wall ahead gets no closer
  walls(18, CLEAR, CLEAR);
  boot();
  long ms = runUntil(STATE_BACKING_UP, 5000);
  CHECK(ms > 2500 && ms < 3500);
}

void stalledWheelOnTheLineIsCaughtFast() {
  boot();
  runFor(1000);
  jammed[1] = true;
  long ms = runUntil(STATE_BACKING_UP, 2000);
  CHECK(ms > 200 && ms < 500);
}

// Wall maze
void longCorridorIsDrivenStraight() {
  bootIntoCorridor(CLEAR);
  runFor(12000);
  CHECK(currentState == STATE_WALL_FOLLOWING);
  CHECK(timesEntered(STATE_TURNING) == 0);
  CHECK(timesEntered(STATE_BACKING_UP) == 0);
}

void jammedInACorridorIsStuck() {  // tight corridors also run at SLOW_SPEED
  bootIntoCorridor(CLEAR);
  runFor(500);
  jammed[0] = jammed[1] = true;
  long ms = runUntil(STATE_BACKING_UP, 5000);
  CHECK(ms > 2500 && ms < 3500);
}

void oneJammedSideInACorridorIsStuck() {
  bootIntoCorridor(CLEAR);
  runFor(500);
  jammed[1] = true;
  long ms = runUntil(STATE_BACKING_UP, 5000);
  CHECK(ms > 2500 && ms < 3500);
}

void openingOnTheRightIsPassed() {  // left-hand rule: straight on comes before right
  bootIntoCorridor(CLEAR);
  wallRight = CLEAR;
  runFor(1000);
  CHECK(junctionCount == 0);
  CHECK(!followRightWall);  // follows the wall that is still there, past the opening
}

void tJunctionTurnsOnce() {  // the far wall of a 40 cm corridor is 40 cm ahead as the side walls end
  bootIntoCorridor(40);
  walls(40, CLEAR, CLEAR);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(pendingTurn == TURN_LEFT);
  walls(CLEAR, CLEAR, 25);  // now facing down the cross corridor, with the stem still open on one side
  runFor(600);
  walls(CLEAR, 25, 25);
  runFor(3000);
  CHECK(junctionCount == 1);
  CHECK(timesEntered(STATE_TURNING) == 1);
}

void fourWayTurnsOnceAndDrivesOut() {
  bootIntoCorridor(80);
  walls(80, 80, 80);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  runFor(900);  // about 30 cm: driving out, with every side still open
  CHECK(currentState == STATE_WALL_FOLLOWING);
  CHECK(pwm[0] == pwm[1] && pwm[0] > 0);
  walls(80, 25, 25);
  runFor(2000);
  CHECK(junctionCount == 1);
}

float drivenMm() { return (odomTicks[0] + odomTicks[1]) * 0.5f * MM_PER_TICK; }

// The side sensors sit ahead of the wheels: when they see the opening, the robot itself is still in the corridor.
void junctionIsEnteredBeforeTurning() {
  bootIntoCorridor(80);
  walls(80, 80, 80);
  float start = drivenMm();
  while (currentState == STATE_WALL_FOLLOWING && drivenMm() - start < 1000) {
    step();
    if (currentState == STATE_WALL_FOLLOWING && drivenMm() - start > 50) CHECK(pwm[0] == pwm[1] && pwm[0] > 0);
  }
  CHECK(currentState == STATE_TURNING);
  CHECK(drivenMm() - start >= 200 && drivenMm() - start <= 320);
}

void tightTJunctionTurnsWithoutBackingUp() {  // 40 cm corridor: 37 cm ahead as the sides open, and closer on the way in
  bootIntoCorridor(37);
  walls(37, CLEAR, CLEAR);
  float start = drivenMm();
  for (int i = 0; i < 200 && currentState == STATE_WALL_FOLLOWING; i++) {
    step();
    wallFront = 37 - (drivenMm() - start) / 10;
  }
  CHECK(currentState == STATE_TURNING);
  CHECK(junctionCount == 1);
  CHECK(timesEntered(STATE_BACKING_UP) == 0);
}

// A T in a 40 cm corridor: the far wall is 32 cm ahead as the sides open, too near to drive JUNCTION_ENTRY_MM in.
// The right side opens a few loops before the left, as it does when the robot is at a slight angle.
void driveIntoATightT() {
  bootIntoCorridor(32);
  float start = drivenMm();
  wallRight = CLEAR;
  for (int i = 0; i < 400 && currentState == STATE_WALL_FOLLOWING; i++) {
    if (i == 6) wallLeft = CLEAR;
    step();
    wallFront = 32 - (drivenMm() - start) / 10;
  }
}

void frontWallInATightTTurnsLeft() {
  driveIntoATightT();
  CHECK(currentState == STATE_BACKING_UP);  // stopped by the wall, not by the drive-in
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(pendingTurn == TURN_LEFT);          // the left-hand rule, whichever wall it last had beside it
}

void tightTIsLeftWithoutASecondTurn() {
  driveIntoATightT();
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  walls(CLEAR, CLEAR, 25);  // facing down the cross corridor, with the stem still open on one side
  runFor(800);              // for about 27 cm, further than the drive-in
  walls(CLEAR, 25, 25);
  runFor(3000);
  CHECK(junctionCount == 1);
  CHECK(timesEntered(STATE_TURNING) == 1);
}

// A corner in an 80 cm corridor: the walls are 35 cm to each side, too far for the robot to note which one it
// is nearer, and the far wall is 66 cm ahead as the side opens. Returns with the robot stopped by that wall.
void driveIntoAWideCorner(int& openSide) {
  walls(CLEAR, 35, 35);
  runFor(500);
  openSide = CLEAR;
  float start = drivenMm();
  for (int i = 0; i < 600 && currentState == STATE_WALL_FOLLOWING; i++) {
    step();
    wallFront = 66 - (drivenMm() - start) / 10;
  }
  CHECK(currentState == STATE_BACKING_UP);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
}

void frontWallAtAWideRightCornerTurnsRight() {
  bootIntoCorridor(CLEAR);
  driveIntoAWideCorner(wallRight);
  CHECK(pendingTurn == TURN_RIGHT);
}

void frontWallAtAWideLeftCornerTurnsLeft() {
  bootIntoCorridor(CLEAR);
  junctionStrategy = STRATEGY_ALTERNATING;  // passes openings on one side, so only the far wall stops it
  wallRight = CLEAR;                         // one on the right, passed: the left wall is now the one it has noted
  runFor(500);
  CHECK(!followRightWall);
  driveIntoAWideCorner(wallLeft);
  CHECK(pendingTurn == TURN_LEFT);
}

// A right corner with the last left echo before the far wall stops the robot missed: for a loop or two both
// sides read open, as they do at a T. The left-hand rule would then turn left, into the wall.
void oneMissedEchoAtACornerIsNotATJunction() {
  bootIntoCorridor(CLEAR);
  runFor(500);
  wallRight = CLEAR;
  float start = drivenMm();
  int missedLoops = 0;
  for (int i = 0; i < 2000 && currentState == STATE_WALL_FOLLOWING; i++) {
    wallFront = 48 - (drivenMm() - start) / 10;
    float next = distFiltered[US_FRONT] + US_ALPHA * (wallFront - distFiltered[US_FRONT]);  // after this loop
    bool lastTwoLoops = next + US_ALPHA * (wallFront - next) < FRONT_OBSTACLE_DIST;         // and after the one that follows
    wallLeft = lastTwoLoops ? CLEAR : 25;
    missedLoops += lastTwoLoops;
    step();
  }
  CHECK(missedLoops <= 2);                 // the sides are read on alternate loops: one left echo at most
  CHECK(dist[US_LEFT] > WALL_FAR_THRESH);  // and it is the reading the robot has as it stops
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(pendingTurn == TURN_RIGHT);
}

// Just after a junction turn the open side is the junction itself: the corridor the robot came along, or the
// arm it did not take. A wall ahead that soon means the turn ended short, and the way on is further round.
void openSideWhileLeavingAJunctionIsNotTurnedInto() {
  bootIntoCorridor(CLEAR);
  runFor(500);
  wallLeft = CLEAR;  // an opening on the left, which the left-hand rule takes
  CHECK(runUntil(STATE_TURNING, 2000) >= 0);
  CHECK(pendingTurn == TURN_LEFT);
  unsigned long turnedAt = millis();
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  walls(40, 40, CLEAR);  // the corridor it left is still open on the right
  for (int i = 0; i < 100 && distFiltered[US_LEFT] > WALL_FAR_THRESH; i++) step();
  wallFront = 10;
  CHECK(runUntil(STATE_BACKING_UP, 1000) >= 0);
  CHECK(millis() - turnedAt < JUNCTION_COOLDOWN_MS);
  CHECK(distFiltered[US_LEFT] < WALL_FAR_THRESH && distFiltered[US_RIGHT] > WALL_FAR_THRESH);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(pendingTurn == TURN_LEFT);
}

void shortGapOnBothSidesIsNotAJunction() {
  bootIntoCorridor(CLEAR);
  walls(80, 80, 80);
  runFor(350);  // about 10 cm
  walls(CLEAR, 25, 25);
  runFor(3000);
  CHECK(junctionCount == 0);
  CHECK(timesEntered(STATE_TURNING) == 0);
}

// The only way out can be an opening on one side.
void openingOnTheLeftIsTaken() {
  bootIntoCorridor(CLEAR);
  runFor(500);
  wallLeft = CLEAR;
  float start = drivenMm();
  CHECK(runUntil(STATE_TURNING, 2000) >= 0);
  CHECK(pendingTurn == TURN_LEFT);
  CHECK(junctionCount == 1);
  CHECK(timesEntered(STATE_BACKING_UP) == 0);
  CHECK(drivenMm() - start >= 200 && drivenMm() - start <= 320);
  walls(80, CLEAR, CLEAR);  // facing into the opening, with the corridor it came along on both sides
  runFor(800);
  walls(CLEAR, 25, 25);
  runFor(3000);
  CHECK(timesEntered(STATE_TURNING) == 1);
  CHECK(currentState == STATE_WALL_FOLLOWING);
}

void rightHandRuleTakesOpeningsOnTheRight() {
  bootIntoCorridor(CLEAR);
  runFor(500);
  junctionStrategy = STRATEGY_RIGHT_WALL;
  wallLeft = CLEAR;
  runFor(2000);
  CHECK(junctionCount == 0);
  wallLeft = 25;
  runFor(500);
  wallRight = CLEAR;
  CHECK(runUntil(STATE_TURNING, 2000) >= 0);
  CHECK(pendingTurn == TURN_RIGHT);
}

void onlyTheHandRulesTakeSideOpenings(JunctionStrategy strategy) {
  bootIntoCorridor(CLEAR);
  runFor(500);
  junctionStrategy = strategy;
  wallLeft = CLEAR;
  runFor(2000);
  walls(CLEAR, 25, 25);
  runFor(500);
  wallRight = CLEAR;
  runFor(2000);
  CHECK(junctionCount == 0);
}
void alternatingPassesSideOpenings() { onlyTheHandRulesTakeSideOpenings(STRATEGY_ALTERNATING); }
void randomPassesSideOpenings() { onlyTheHandRulesTakeSideOpenings(STRATEGY_RANDOM); }

void deadLeftSensorIsNotAnOpening() {  // it hears nothing from the start, as if the left were open for ever
  boot();
  for (bool& t : tape) t = false;
  walls(CLEAR, CLEAR, 25);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 2000) >= 0);
  runFor(5000);
  CHECK(junctionCount == 0);
  CHECK(timesEntered(STATE_TURNING) == 0);
}

void shortGapOnTheLeftIsNotAnOpening() {
  bootIntoCorridor(CLEAR);
  runFor(500);
  wallLeft = CLEAR;
  runFor(350);  // about 10 cm
  wallLeft = 25;
  runFor(3000);
  CHECK(junctionCount == 0);
}

void halfTheLeftEchoesMissedIsNotAnOpening() {
  bootIntoCorridor(CLEAR);
  runFor(500);
  for (int i = 0; i < 100; i++) {
    wallLeft = (i % 4 < 2) ? CLEAR : 25;
    step();
  }
  CHECK(junctionCount == 0);
}

void lineDriveDoesNotCountAsTheDriveIn() {  // the tape ends right at a junction
  boot();
  walls(CLEAR, CLEAR, CLEAR);
  runFor(1500);
  for (bool& t : tape) t = false;
  walls(80, 25, 25);
  CHECK(runUntil(STATE_MODE_SWITCH, 1000) >= 0);
  walls(80, 80, 80);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  float start = drivenMm();
  CHECK(runUntil(STATE_TURNING, 2000) >= 0);
  CHECK(drivenMm() - start >= 190);
}

void halfTheEchoesMissedIsNotAJunction() {  // the smoothed distances say open all along
  bootIntoCorridor(80);
  for (int i = 0; i < 100; i++) {
    wallLeft = wallRight = (i % 4 < 2) ? CLEAR : 25;
    step();
  }
  CHECK(junctionCount == 0);
}

void aTurnStartsTheDriveInAgain() {
  bootIntoCorridor(CLEAR);
  walls(80, 80, 80);
  runFor(500);
  jammed[0] = jammed[1] = true;  // so it backs up and turns before it is far enough in
  CHECK(runUntil(STATE_TURNING, 1500) >= 0);
  CHECK(junctionCount == 0);
  jammed[0] = jammed[1] = false;
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  float start = drivenMm();
  CHECK(runUntil(STATE_TURNING, 2000) >= 0);
  CHECK(drivenMm() - start >= 190);
}

void exitIsFoundWithoutTurning(int extraLoops) {  // left and right are read on alternate loops
  bootIntoCorridor(CLEAR);
  for (int i = 0; i < extraLoops; i++) step();
  walls(CLEAR, CLEAR, CLEAR);
  CHECK(runUntil(STATE_EXIT_FOUND, 4000) >= 0);
  CHECK(timesEntered(STATE_TURNING) == 0);
  CHECK(pwm[0] == 0 && pwm[1] == 0);
}
void exitIsFoundReadingLeftFirst() { exitIsFoundWithoutTurning(0); }
void exitIsFoundReadingRightFirst() { exitIsFoundWithoutTurning(1); }

void exitIsFoundWithThingsBesideIt() {  // tables or people 150 cm away: the filter passes 100 cm slowly
  bootIntoCorridor(CLEAR);
  walls(CLEAR, 150, 150);
  CHECK(runUntil(STATE_EXIT_FOUND, 4000) >= 0);
  CHECK(timesEntered(STATE_TURNING) == 0);
}

void oneShortFrontReadingAtTheExitIsIgnored() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, 150, 150);
  while (distFiltered[US_LEFT] <= WALL_FAR_THRESH || distFiltered[US_RIGHT] <= WALL_FAR_THRESH) step();
  wallFront = 90;
  step();
  wallFront = CLEAR;
  CHECK(runUntil(STATE_EXIT_FOUND, 4000) >= 0);
  CHECK(timesEntered(STATE_TURNING) == 0);
}

void oneShortFrontReadingFurtherOutIsIgnored() {  // by now it has driven far enough in for a junction turn
  bootIntoCorridor(CLEAR);
  walls(CLEAR, CLEAR, CLEAR);
  runFor(1200);
  wallFront = 30;
  step();
  wallFront = CLEAR;
  CHECK(runUntil(STATE_EXIT_FOUND, 4000) >= 0);
  CHECK(timesEntered(STATE_TURNING) == 0);
}

// Nothing within 100 cm on any side looks like the exit. What tells them apart is that a crossing ends.
void longCrossingIsAJunctionNotTheExit() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, CLEAR, CLEAR);
  runFor(1500);  // about 50 cm, across a 60 cm corridor
  CHECK(currentState == STATE_WALL_FOLLOWING);
  walls(CLEAR, 25, 25);  // the far side
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(pendingTurn == TURN_LEFT);
  runFor(3000);
  CHECK(junctionCount == 1);
  CHECK(currentState == STATE_WALL_FOLLOWING);
}

void longCrossingDrivenAtAnAngleIsAJunction() {  // one side's wall comes back well before the other's
  bootIntoCorridor(CLEAR);
  walls(CLEAR, CLEAR, CLEAR);
  runFor(1200);
  walls(CLEAR, 35, CLEAR);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(junctionCount == 1);
}

void oneShortSideReadingAtTheExitIsIgnored() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, CLEAR, CLEAR);
  runFor(1200);
  wallLeft = 30;
  step(); step();
  wallLeft = CLEAR;
  CHECK(runUntil(STATE_EXIT_FOUND, 1500) >= 0);  // about 1000 ms left: what it drove before still counts
  CHECK(timesEntered(STATE_TURNING) == 0);
}

void drivingOutOfALongCrossingIsNotASecondOne() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, 80, 80);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  walls(CLEAR, CLEAR, CLEAR);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  runFor(700);
  walls(CLEAR, 25, 25);  // now in the arm it turned into
  runFor(3000);          // well past the cooldown
  CHECK(junctionCount == 1);
  CHECK(timesEntered(STATE_TURNING) == 1);
}

void exitIsFoundWithAWallFurtherAhead() {  // 130 cm past the exit: more than EXIT_THRESHOLD, less than that plus the drive
  bootIntoCorridor(CLEAR);
  walls(130, CLEAR, CLEAR);
  int32_t start = odomTicks[0];
  for (int i = 0; i < 400 && currentState == STATE_WALL_FOLLOWING; i++) {
    step();
    wallFront = 130 - (odomTicks[0] - start) * MM_PER_TICK / 10;
  }
  CHECK(currentState == STATE_EXIT_FOUND);
  CHECK(wallFront > FRONT_OBSTACLE_DIST);
  CHECK(timesEntered(STATE_TURNING) == 0);
}

void oldReadingsAfterATurnAreNotTheExit() {
  bootIntoCorridor(49);
  walls(49, CLEAR, CLEAR);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  walls(CLEAR, CLEAR, CLEAR);  // facing the walls at an angle, the sensors hear nothing
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  walls(CLEAR, CLEAR, 49);  // the T's far wall is on the right, but the smoothed reading still says open
  runFor(1000);
  CHECK(currentState != STATE_EXIT_FOUND);
}

void drivingBeforeATurnDoesNotCountTowardsTheExit() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, CLEAR, CLEAR);
  runFor(1500);
  jammed[0] = true;  // so it backs up and turns, still hearing nothing on any side
  CHECK(runUntil(STATE_TURNING, 1500) >= 0);
  jammed[0] = false;
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  runFor(1200);
  CHECK(currentState == STATE_WALL_FOLLOWING);
}

void wallEdgesFlickeringAtTheExitAreNotAJunction() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, CLEAR, CLEAR);
  step(); step();
  walls(CLEAR, CLEAR, 25);  // hears the end of the right wall twice more
  step(); step(); step(); step();
  walls(CLEAR, CLEAR, CLEAR);
  CHECK(runUntil(STATE_EXIT_FOUND, 4000) >= 0);
  CHECK(timesEntered(STATE_TURNING) == 0);
}

void missedEchoesInACorridorAreNotACrossing() {
  bootIntoCorridor(CLEAR);
  for (int i = 0; i < 5; i++) {
    walls(CLEAR, CLEAR, CLEAR);
    step(); step();  // one missed echo on each side
    walls(CLEAR, 25, 25);
    runFor(1500);
  }
  CHECK(currentState == STATE_WALL_FOLLOWING);
  CHECK(junctionCount == 0);
}

void deadEndTurnsAround() {
  bootIntoCorridor(10);
  CHECK(runUntil(STATE_BACKING_UP, 1000) >= 0);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  long ms = runUntil(STATE_WALL_FOLLOWING, 2000);
  CHECK(ms >= TURN_180_DURATION && ms < TURN_180_DURATION + 100);
}

void stalledWheelInATurnIsCaught() {
  bootIntoCorridor(10);
  CHECK(runUntil(STATE_TURNING, 2000) >= 0);
  jammed[0] = true;
  long ms = runUntil(STATE_BACKING_UP, TURN_180_DURATION);
  CHECK(ms > 200 && ms < 500);
}

// Turns that end on the angle the gyro measures
bool printed(const char* text) { return serialText.find(text) != std::string::npos; }

// Makes one turn. Returns the degrees really turned the wanted way, rolling on included.
double turned(TurnDir dir, unsigned long duration = TURN_90_DURATION) {
  double before = heading;
  startTurn(dir, STATE_LINE_FOLLOWING, duration);
  runUntil(STATE_LINE_FOLLOWING, 3000);
  runFor(1000);
  return dir == TURN_LEFT ? heading - before : before - heading;
}

#define CHECK_ANGLE(got, want) do { \
  double _got = got; \
  if (fabs(_got - (want)) > 5) { failures++; printf("    line %d: turned %.0f degrees, expected %d\n", __LINE__, _got, (int)(want)); } \
} while (0)

// Every distance is out of range here, so the robot looks at the gyro only every 24 ms: the hardest case.
void gyroTurnsAreRightFor(double dps) {
  gyroFitted = true;
  spinDps = dps;
  boot();
  CHECK_ANGLE(turned(TURN_LEFT), 90);
  CHECK_ANGLE(turned(TURN_RIGHT), 90);
  CHECK_ANGLE(turned(TURN_LEFT, TURN_180_DURATION), 180);
  CHECK_ANGLE(turned(TURN_RIGHT, TURN_180_DURATION), 180);
}

void gyroTurnsAreRightAtNormalSpeed() { gyroTurnsAreRightFor(300); }
void gyroTurnsAreRightOnALowBattery() { gyroTurnsAreRightFor(200); }
void gyroTurnsAreRightOnAFullBattery() { gyroTurnsAreRightFor(400); }

void rollingOnIsLearnedFromTheLastTurn() {
  gyroFitted = true;
  spinLagMs = 150;
  boot();
  CHECK(turned(TURN_LEFT) > 96);
  CHECK_ANGLE(turned(TURN_LEFT), 90);
  CHECK_ANGLE(turned(TURN_RIGHT), 90);
}

void gyroTurnWaitsUntilTheRobotIsStill() {  // or the next state starts while it still swings round
  gyroFitted = true;
  boot();
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  CHECK(runUntil(STATE_LINE_FOLLOWING, 3000) >= 0);
  CHECK(turnDps < 25);
}

// On a low battery, so that a timed turn is easy to tell from a gyro turn: it takes no longer, and ends short.
void nextTurnIsTimed() {
  spinDps = 200;
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  long ms = runUntil(STATE_LINE_FOLLOWING, 3000);
  CHECK(ms >= TURN_90_DURATION && ms < TURN_90_DURATION + 50);
  CHECK(printed("turns are timed"));
}

void withoutAGyroTurnsAreTimed() {
  boot();
  nextTurnIsTimed();
}

void gyroMovedWhileMeasuredAtRestIsNotUsed() {
  gyroFitted = handShakes = true;
  boot();
  handShakes = false;
  nextTurnIsTimed();
}

void gyroLostInATurnEndsItOnTheTimer() {
  gyroFitted = true;
  spinDps = 200;
  boot();
  unsigned long start = millis();
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  runFor(100);
  CHECK(currentState == STATE_TURNING);
  gyroFitted = false;
  CHECK(runUntil(STATE_LINE_FOLLOWING, 3000) >= 0);
  CHECK(millis() - start < TURN_90_DURATION + 50);
  gyroFitted = true;  // the plug makes contact again: no second chance
  nextTurnIsTimed();
}

void oneLostGyroReadIsTriedAgain() {
  gyroFitted = true;
  spinDps = 200;
  boot();
  gyroMisses = 1;  // waking it for the turn
  CHECK_ANGLE(turned(TURN_LEFT), 90);
  double before = heading;
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  runFor(100);
  gyroMisses = 1;  // reading it
  runUntil(STATE_LINE_FOLLOWING, 3000);
  runFor(1000);
  CHECK_ANGLE(heading - before, 90);
}

// The wheels turn, but the measured angle never gets there: the robot must recover, and not trust the gyro again.
void turnTimesOutAndTheNextIsTimed() {
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  long ms = runUntil(STATE_BACKING_UP, 5000);
  CHECK(ms >= TURN_TIMEOUT_MS && ms < TURN_TIMEOUT_MS + 100);
  CHECK(runUntil(STATE_LINE_FOLLOWING, 3000) >= 0);
  nextTurnIsTimed();
}

void turnThatNeverReachesItsAngleTimesOut() {  // the wheels slip
  gyroFitted = true;
  spinDps = 0;
  boot();
  turnTimesOutAndTheNextIsTimed();
}

void frozenGyroDoesNotEndTheRun() {
  gyroFitted = true;
  gyroGain = 0;
  boot();
  turnTimesOutAndTheNextIsTimed();
}

void gyroMountedUpsideDownDoesNotEndTheRun() {
  gyroFitted = true;
  gyroGain = -1;
  boot();
  turnTimesOutAndTheNextIsTimed();
}

void gyroThatRestartedIsWokenForTheNextTurn() {  // its 3.3 V dropped out for a moment: it answers, but sleeps
  gyroFitted = true;
  boot();
  mpu = {};
  CHECK_ANGLE(turned(TURN_LEFT), 90);
}

void gyroThatRestartsInATurnEndsItOnTheTimer() {  // asleep it reads 0, so the angle would never come
  gyroFitted = true;
  spinDps = 200;
  boot();
  unsigned long start = millis();
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  runFor(150);
  mpu = {};
  CHECK(runUntil(STATE_LINE_FOLLOWING, 3000) >= 0);
  CHECK(millis() - start < TURN_90_DURATION + 50);
  nextTurnIsTimed();
}

// Turning sags a half-used pack. A turn that runs until TURN_TIMEOUT_MS does so for longer than BATT_LOW_READS allows.
void wrongGyroOnAHalfUsedPackDoesNotEndTheRun() {
  gyroFitted = true;
  gyroGain = -1;
  boot();
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  packVolts = 6.7;
  CHECK(runUntil(STATE_BACKING_UP, 5000) >= 0);
  packVolts = 7.4;
  CHECK(runUntil(STATE_LINE_FOLLOWING, 3000) >= 0);
}

void stalledTurnKeepsTheGyro() {  // the wheels are held, which says nothing against the gyro
  gyroFitted = true;
  spinDps = 200;
  boot();
  jammed[0] = jammed[1] = true;
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  long ms = runUntil(STATE_BACKING_UP, 3000);
  CHECK(ms > 200 && ms < 500);
  jammed[0] = jammed[1] = false;
  CHECK(runUntil(STATE_LINE_FOLLOWING, 3000) >= 0);
  CHECK_ANGLE(turned(TURN_LEFT), 90);
}

// The junction cooldown is long enough for a timed turn and the drive out. A gyro turn takes longer, because it waits
// until the robot is still. If that used up the cooldown, the next junction turn would come too early.
void waitingAfterAGyroTurnDoesNotShortenTheDriveOut() {
  gyroFitted = true;
  spinLagMs = 150;
  bootIntoCorridor(80);
  walls(80, 80, 80);
  CHECK(runUntil(STATE_TURNING, 1000) >= 0);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 3000) >= 0);
  long ms = runUntil(STATE_TURNING, 5000);  // the sides stay open, so it turns again after the cooldown and JUNCTION_ENTRY_MM
  long driveOut = JUNCTION_COOLDOWN_MS - TURN_90_DURATION, driveIn = 600;
  CHECK(ms > driveOut + driveIn - 100 && ms < driveOut + driveIn + 200);
}

// IR calibration: which reading means tape?
void calibratesFrom(bool a, bool b, bool c, bool d, bool readsHigh) {
  tape[0] = a; tape[1] = b; tape[2] = c; tape[3] = d;
  tapeReadsHigh = readsHigh;
  boot();
  CHECK(irCalibrated);
  CHECK(irHighOnLine == readsHigh);
}
void tapeUnderOneMiddleSensorHigh() { calibratesFrom(0, 1, 0, 0, true); }
void tapeUnderOneMiddleSensorLow()  { calibratesFrom(0, 0, 1, 0, false); }
void tapeUnderBothMiddleSensorsHigh() { calibratesFrom(0, 1, 1, 0, true); }
void tapeUnderBothMiddleSensorsLow()  { calibratesFrom(0, 1, 1, 0, false); }
void tapeUnderAllSensorsHigh() { calibratesFrom(1, 1, 1, 1, true); }
void tapeUnderAllSensorsLow()  { calibratesFrom(1, 1, 1, 1, false); }

// --- Steering between the walls ---

struct Steering { int mostLeft = 0, mostRight = 0; };  // the largest PWM difference each way

Steering steeringOver(unsigned long ms) {
  Steering seen;
  unsigned long until = clockUs + ms * 1000;
  while (clockUs < until) {
    step();
    seen.mostRight = std::max(seen.mostRight, pwm[0] - pwm[1]);
    seen.mostLeft = std::max(seen.mostLeft, pwm[1] - pwm[0]);
  }
  return seen;
}

Steering steeringBetween(int left, int right) {  // once the smoothed readings have settled
  bootIntoCorridor(CLEAR);
  walls(CLEAR, left, right);
  runFor(1500);
  return steeringOver(500);
}

void nearTheLeftWallSteersRight() {  // a 40 cm corridor: 25 cm from the right wall is not the middle
  Steering s = steeringBetween(3, 26);
  CHECK(s.mostRight > 50 && s.mostLeft == 0);
}

void nearTheRightWallSteersLeft() {
  Steering s = steeringBetween(26, 3);
  CHECK(s.mostLeft > 50 && s.mostRight == 0);
}

void middleOfANarrowCorridorDrivesStraight() {
  Steering s = steeringBetween(14, 14);
  CHECK(s.mostLeft < 5 && s.mostRight < 5);
}

void middleOfAWideCorridorDrivesStraight() {
  Steering s = steeringBetween(29, 29);
  CHECK(s.mostLeft < 5 && s.mostRight < 5);
}

void keepsItsDistanceWhenOneWallEnds() {
  steeringBetween(14, 14);
  wallRight = CLEAR;
  Steering s = steeringOver(1000);
  CHECK(currentState == STATE_WALL_FOLLOWING);
  CHECK(s.mostLeft < 5 && s.mostRight < 5);
}

void wallBehindAnOpeningIsNotFollowed() {  // 60 cm away, so the smoothed reading takes a while to pass WALL_FAR_THRESH
  steeringBetween(14, 14);
  wallRight = 60;
  Steering s = steeringOver(1000);
  CHECK(s.mostLeft < 5 && s.mostRight < 5);
}

void driftingFromTheOnlyWallIsCorrected() {  // on the left; the middle was 14 cm away
  steeringBetween(14, 14);
  walls(CLEAR, 9, CLEAR);
  runFor(1000);
  Steering s = steeringOver(500);
  CHECK(s.mostRight > 50 && s.mostLeft == 0);
  wallLeft = 19;
  runFor(1000);
  s = steeringOver(500);
  CHECK(s.mostLeft > 50 && s.mostRight == 0);
}

void deadRightSensorFollowsTheLeftWall() {  // never saw both walls, so it aims for WALL_SETPOINT
  boot();
  for (bool& t : tape) t = false;
  walls(CLEAR, (int)WALL_SETPOINT, CLEAR);
  runUntil(STATE_WALL_FOLLOWING, 2000);
  runFor(1500);
  Steering s = steeringOver(500);
  CHECK(currentState == STATE_WALL_FOLLOWING);
  CHECK(s.mostLeft < 5 && s.mostRight < 5);
}

// In the middle of a corridor, some time after a turn that ended on the gyro.
void driveOnAfterAGyroTurn() {
  gyroFitted = true;
  bootIntoCorridor(CLEAR);
  walls(CLEAR, 14, 14);
  startTurn(TURN_LEFT, STATE_WALL_FOLLOWING);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 3000) >= 0);
  runFor(4000);
}

Steering swinging(double dps) {  // for half a second, with the walls no closer yet
  slewDps = dps;
  Steering s = steeringOver(500);
  slewDps = 0;
  return s;
}

void swingToTheLeftIsSteeredBack() {
  driveOnAfterAGyroTurn();
  Steering s = swinging(20);
  CHECK(s.mostRight >= 10 * KP_GYRO && s.mostLeft < 5);
}

void swingToTheRightIsSteeredBack() {
  driveOnAfterAGyroTurn();
  Steering s = swinging(-20);
  CHECK(s.mostLeft >= 10 * KP_GYRO && s.mostRight < 5);
}

void swingIsSteeredBackWithNoWallInSight() {  // in a junction, where nothing else keeps it straight
  driveOnAfterAGyroTurn();
  walls(CLEAR, CLEAR, CLEAR);
  runFor(200);
  Steering s = swinging(20);
  CHECK(currentState == STATE_WALL_FOLLOWING);
  CHECK(s.mostRight >= 10 * KP_GYRO && s.mostLeft < 5);
}

void swingIsForgotten() {  // or the gyro's drift would add up and push the robot off the middle
  driveOnAfterAGyroTurn();
  CHECK(swinging(20).mostRight >= 10 * KP_GYRO);
  runFor(6000);
  Steering s = steeringOver(500);
  CHECK(currentState == STATE_WALL_FOLLOWING);
  CHECK(s.mostLeft < 8 && s.mostRight < 8);
}

void gyroDoesNotSteerBeforeItsFirstTurn() {  // upside down it would steer into the wall, and only a turn shows that
  gyroFitted = true;
  gyroGain = -1;
  bootIntoCorridor(CLEAR);
  walls(CLEAR, 14, 14);
  runFor(1500);
  Steering s = swinging(20);
  CHECK(s.mostLeft < 5 && s.mostRight < 5);
}

void gyroThatRestartsInACorridorDoesNotSteer() {  // asleep it reads 0, which looks like a steady swing the other way
  driveOnAfterAGyroTurn();
  mpu = {};
  Steering s = steeringOver(1500);
  CHECK(s.mostLeft < 8 && s.mostRight < 8);
  CHECK_ANGLE(turned(TURN_LEFT), 90);
}

void gyroThatHangsInACorridorDoesNotSteer() {  // stuck in the middle of a swing, it would steer the robot into the wall
  driveOnAfterAGyroTurn();
  slewDps = 30;
  runFor(100);
  gyroHangs = true;
  slewDps = 0;
  runFor(500);
  Steering s = steeringOver(1000);
  CHECK(s.mostLeft < 5 && s.mostRight < 5);
}

void gyroUnpluggedInACorridorDoesNotSteer() {
  driveOnAfterAGyroTurn();
  CHECK(swinging(20).mostRight >= 10 * KP_GYRO);
  gyroFitted = false;
  Steering s = steeringOver(1000);
  CHECK(currentState == STATE_WALL_FOLLOWING);
  CHECK(s.mostLeft < 5 && s.mostRight < 5);
}

void readingAfterAGapDoesNotCountForTheGap() {  // a loose plug, or a turn in the line maze just before the wall maze
  driveOnAfterAGyroTurn();
  gyroFitted = false;
  runFor(1000);
  gyroFitted = true;
  slewDps = 30;
  Steering s = steeringOver(60);  // 2 degrees by now
  CHECK(s.mostRight < 25 && s.mostLeft < 5);
}

void lostReadingInACorridorKeepsTheGyro() {  // it is read there hundreds of times a run, and the turns need it more
  driveOnAfterAGyroTurn();
  gyroMisses = 2;  // the first try and the second
  runFor(200);
  CHECK(gyroMisses == 0);
  CHECK(!printed("turns are timed"));
  CHECK_ANGLE(turned(TURN_LEFT), 90);
}

// Each test gets its own process, because the sketch keeps state in function statics.
#define TEST(f) {#f, f}
// The network that guesses where the robot is (PlaceNet.h). It only advises, so these check what it says, not what the robot does.
void placeNeedsAFullWindow() {
  bootIntoCorridor(CLEAR);
  CHECK(placeGuess == PLACE_UNKNOWN);
  runFor(PLACE_EVERY_MS * PLACE_READS * 2);
  CHECK(placeGuess == PLACE_CORRIDOR);
}

void placeTellsLeftFromRight() {
  for (bool left : {true, false}) {
    walls(110, 25, 25);
    if (left) bootIntoCorridor(CLEAR);
    else { currentState = STATE_WALL_FOLLOWING; runFor(1000); }
    walls(110, left ? CLEAR : 25, left ? 25 : CLEAR);
    MazePlace want = left ? PLACE_LEFT : PLACE_RIGHT, other = left ? PLACE_RIGHT : PLACE_LEFT;
    bool said = false, saidOther = false;
    for (unsigned long start = millis(); millis() - start < 600 && currentState == STATE_WALL_FOLLOWING;) {
      step();
      said |= placeGuess == want;
      saidOther |= placeGuess == other;
    }
    CHECK(said && !saidOther);
  }
}

void placeForgetsWhatItSawBeforeATurn() {
  bootIntoCorridor(CLEAR);
  runFor(1000);
  CHECK(placeGuess != PLACE_UNKNOWN);
  startTurn(TURN_LEFT, STATE_WALL_FOLLOWING);
  step();
  CHECK(placeGuess == PLACE_UNKNOWN);
  CHECK(runUntil(STATE_WALL_FOLLOWING, 1000) >= 0);
  runFor(PLACE_EVERY_MS * (PLACE_READS - 3));
  CHECK(placeGuess == PLACE_UNKNOWN);
}

void placeOfSteadyReadings() {
  const struct { uint8_t front, left, right; MazePlace want; } steady[] = {
    {200, 22, 22, PLACE_CORRIDOR}, {110, 200, 22, PLACE_LEFT}, {110, 22, 200, PLACE_RIGHT},
    {45, 200, 200, PLACE_JUNCTION}, {15, 22, 22, PLACE_DEAD_END}, {200, 200, 200, PLACE_OPEN}};
  for (const auto& s : steady) {
    uint8_t reads[PLACE_READS][3];
    for (auto& r : reads) { r[0] = s.front; r[1] = s.left; r[2] = s.right; }
    CHECK(placeOf(reads) == s.want);
  }
}

void placeAgreesWithTheTraining() {  // the same readings through ml/train.py's own arithmetic
  int differ = 0;
  for (const auto& c : CASES) differ += placeOf(c.reads) != c.place;
  CHECK(differ == 0);
}

// Power
void oneBatteryDipIsIgnored() {
  boot();
  runFor(1000);
  packVolts = 6.3;
  runFor(BATT_CHECK_MS + 100);  // at least one low reading
  packVolts = 8.0;
  runFor(4000);
  CHECK(currentState == STATE_LINE_FOLLOWING);
}

void batteryDipsWithGoodReadingsBetweenAreIgnored() {
  boot();
  runFor(1000);
  for (int i = 0; i < 6; i++) {
    packVolts = 6.3;
    runFor(2 * BATT_CHECK_MS);
    packVolts = 6.9;
    runFor(BATT_CHECK_MS + 100);
  }
  CHECK(currentState == STATE_LINE_FOLLOWING);
}

void sustainedLowBatteryStopsTheRobot() {
  boot();
  runFor(1000);
  packVolts = 6.7;
  long ms = runUntil(STATE_ERROR, 5000);
  CHECK(ms > 1400 && ms < 2100);
  CHECK(pwm[0] == 0 && pwm[1] == 0);
}

void lowBatteryAtStartUpStopsTheRobotBeforeItDrives() {
  packVolts = 6.5;
  boot();
  step();
  CHECK(currentState == STATE_ERROR);
  CHECK(pwm[0] == 0 && pwm[1] == 0);
}

void usbPowerStopsTheRobotBeforeItDrives() {  // A4 reads 0 V; later the stall check would stop it with the wrong error
  packVolts = 0;
  boot();
  step();
  CHECK(currentState == STATE_ERROR);
  CHECK(pwm[0] == 0 && pwm[1] == 0);
}

void eachSideDrivesTheMotorsWiredToIt() {  // the L298N sits with OUT1/OUT2 on the robot's right
  boot();
  driveTank(80, 120);
  CHECK(pwm[0] == 80 && pwm[1] == 120);
  CHECK(directionBits == ((1 << EXP_IN3) | (1 << EXP_IN1)));
  driveTank(-100, 100);  // left wheels back, right wheels forward
  CHECK(directionBits == ((1 << EXP_IN4) | (1 << EXP_IN1)));
}

void expanderRestartRecoversOnTheNextDirectionChange() {
  boot();
  runFor(1000);
  expanderRestarts();
  driveTank(-100, 100);
  CHECK(directionBits == ((1 << EXP_IN4) | (1 << EXP_IN1)));
}

void expanderRestartOnTheLineDoesNotEndTheRun() {  // dead motors look like a stall; backing up brings them back
  boot();
  runFor(1000);
  expanderRestarts();
  runFor(6000);
  CHECK(currentState == STATE_LINE_FOLLOWING);
  CHECK(timesEntered(STATE_BACKING_UP) == 1);
}

void unansweredDirectionRegisterWriteStopsTheRobot() {
  boot();
  runFor(1000);
  silentRegister = EXP_REG_IODIR;
  driveTank(-100, 100);
  CHECK(pwm[0] == 0 && pwm[1] == 0);
  step();
  CHECK(currentState == STATE_ERROR);
}

// Out of driving forward, only the side that reverses needs new direction bits. The left side is commanded first.
void turnWithOneLostWrite(TurnDir dir, uint8_t bits) {
  boot();
  lostWrites = 1;
  for (firstLost = 1; firstLost <= 2; firstLost++) {  // the latch write, then the direction register write
    driveTank(80, 80);
    expanderWrites = 0;
    startTurn(dir, STATE_LINE_FOLLOWING);
    step();
    CHECK(expanderWrites >= firstLost);
    CHECK(currentState == STATE_TURNING);
    CHECK(pwm[0] == TURN_SPEED && pwm[1] == TURN_SPEED);
    CHECK(directionBits == bits);
  }
}

void oneLostWriteDoesNotSpoilALeftTurn() { turnWithOneLostWrite(TURN_LEFT, (1 << EXP_IN4) | (1 << EXP_IN1)); }
void oneLostWriteDoesNotSpoilARightTurn() { turnWithOneLostWrite(TURN_RIGHT, (1 << EXP_IN3) | (1 << EXP_IN2)); }

void twoLostWritesInATurnStopTheRobot() {  // even if the chip answers the other side after that
  boot();
  driveTank(80, 80);
  expanderWrites = 0;
  firstLost = 1;
  lostWrites = 2;
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  step();
  CHECK(currentState == STATE_ERROR);
  CHECK(pwm[0] == 0 && pwm[1] == 0);
}

// The gyro was cut off in the middle of a reading and holds the data line low
const char* const READING_OF_0 = "000000001";  // the longest it can hold it: 8 bits, then it waits for an answer

void dataLineHeldAtStartUpIsFreed() {  // the UNO was reset, but the gyro was not
  gyroFitted = true;
  Wire1.unsent = READING_OF_0;
  boot();
  CHECK(currentState == STATE_LINE_FOLLOWING);
  CHECK(Wire1.hz == EXP_I2C_HZ && !Wire1.misused);
  CHECK_ANGLE(turned(TURN_LEFT), 90);
}

void dataLineHeldAgainByTheNextBitIsFreed() {  // high for one bit is not yet free
  boot();
  Wire1.unsent = "0100000001";
  CHECK(i2cStart());
  CHECK(Wire1.unsent.empty());
}

void linesHeldByTheDriverAreFreed() {  // its try moved the gyro on to a 1, so the data line is free once the driver lets go
  boot();
  driveTank(80, 80);
  Wire1.unsent = "01";
  Wire1.driverHangs = true;
  driveTank(-100, 100);
  CHECK(directionBits == ((1 << EXP_IN4) | (1 << EXP_IN1)));
  CHECK(pwm[0] == 100 && pwm[1] == 100);
}

void dataLineHeldInATurnDoesNotEndTheRun() {
  gyroFitted = true;
  boot();
  startTurn(TURN_LEFT, STATE_LINE_FOLLOWING);
  runFor(100);
  Wire1.unsent = READING_OF_0;
  CHECK(runUntil(STATE_LINE_FOLLOWING, 3000) >= 0);
  runFor(500);
  CHECK(currentState == STATE_LINE_FOLLOWING);
  CHECK(pwm[0] > 0 && pwm[1] > 0 && (directionBits & 15) == 5);
}

void dataLineIsFreedWithinAMillisecond() {  // the motors are running
  boot();
  driveTank(80, 80);
  Wire1.unsent = READING_OF_0;
  unsigned long before = clockUs;
  driveTank(-100, 100);
  CHECK(clockUs - before < 1000);
  CHECK(directionBits == ((1 << EXP_IN4) | (1 << EXP_IN1)));
  CHECK(pwm[0] == 100 && pwm[1] == 100);
  CHECK(Wire1.hz == EXP_I2C_HZ && !Wire1.misused);
}

void dataLineHeldForGoodStopsTheRobot() {
  boot();
  driveTank(80, 80);
  Wire1.unsent = "0";
  driveTank(-100, 100);
  CHECK(pwm[0] == 0 && pwm[1] == 0);
  step();
  CHECK(currentState == STATE_ERROR);
  CHECK(printed("MCP23008 expander stopped answering"));
  CHECK(Wire1.clocks == 9);  // tried once, not again while stopping
}

void dataLineHeldForGoodAtStartUpStopsTheRobot() {
  Wire1.unsent = "0";
  setup();
  CHECK(currentState == STATE_ERROR);
  CHECK(printed("MCP23008 expander not found"));
  CHECK(Wire1.clocks == 9);
}

void silentExpanderOnAFreeBusIsNotClocked() {
  boot();
  driveTank(80, 80);
  expanderWorks = false;
  driveTank(-100, 100);
  step();
  CHECK(currentState == STATE_ERROR);
  CHECK(Wire1.clocks == 0);
}

void drivingStraightOnSendsNothingToTheExpander() {
  boot();
  runFor(1000);
  expanderWrites = 0;
  runFor(3000);
  CHECK(pwm[0] > 0 && pwm[1] > 0);
  CHECK(expanderWrites == 0);
}

// Run log
void runIsLoggedFiveTimesASecond() {
  boot();
  runFor(3000);
  CHECK(logCount >= 13 && logCount <= 16);
}

void stateChangeIsLoggedAtOnce() {  // a 300 ms turn must not fall between two rows
  bootIntoCorridor(CLEAR);
  walls(10, 25, CLEAR);
  CHECK(runUntil(STATE_TURNING, 5000) >= 0);
  step();
  CHECK(logRows[(logCount - 1) % RUN_LOG_ROWS].state == STATE_TURNING);
}

void lastRowShowsTheMomentBeforeTheStop() {
  boot();
  runFor(1000);
  enterErrorState("x");
  const LogRow& r = logRows[(logCount - 1) % RUN_LOG_ROWS];
  CHECK(r.state == STATE_LINE_FOLLOWING && r.pwm[0] > 0 && r.pwm[1] > 0);
  CHECK(!strcmp(stopReason, "x"));
}

void motorsStopBeforeAnythingIsPrinted() {
  boot();
  runFor(1000);
  unsigned long before = serialPrints;
  enterErrorState("x");
  CHECK(pwm[0] == 0 && pwm[1] == 0);
  CHECK(printsAtStop == before);
}

// --- Encoder ticks after a stop ---
// The scripted wheels stop dead, so these tests make the edges of a rolling wheel themselves.
void roll(int edges, int msApart) {  // both sides; one edge on each front wheel at a time
  for (int i = 0; i < edges; i++) {
    tick(msApart * 1000);
    isrOnPin[PIN_ENC_LF]();
    isrOnPin[PIN_ENC_RF]();
    encoderUpdate();
  }
}
void letTimePass(int ms) {  // with the encoders read, but nothing decided
  for (int i = 0; i < ms; i += 50) { tick(50000); encoderUpdate(); }
}

void coastingTicksKeepTheirDirection() {
  boot();
  driveTank(-TURN_SPEED, TURN_SPEED);
  tick(200000);
  driveStop();
  int32_t left = encCount[0], right = encCount[2];
  roll(3, 40);
  CHECK(encCount[0] == left - 3);
  CHECK(encCount[2] == right + 3);
}

void brakingTicksAreCounted() {
  boot();
  driveTank(BASE_SPEED, BASE_SPEED);
  tick(200000);
  driveBrake();
  int32_t left = encCount[0];
  roll(2, 40);
  CHECK(encCount[0] == left + 2);
}

// A strong line correction reverses the inner side for a moment, too weakly to turn the wheel back.
void lineCorrectionStillCountsForward() {
  boot();
  driveTank(BASE_SPEED, BASE_SPEED);
  tick(200000);
  driveTank(LINE_MIN_SPEED, BASE_SPEED);
  int32_t left = encCount[0];
  roll(2, 40);
  CHECK(encCount[0] == left + 2);
  addLogRow();
  CHECK(logRows[logCount - 1].pwm[0] == LINE_MIN_SPEED);  // the log still shows the command
  driveTank(-BACKUP_SPEED, -BACKUP_SPEED);
  left = encCount[0];
  tick(200000);
  CHECK(encCount[0] < left);
}

void robotMovedByHandIsNotCounted() {
  boot();
  driveTank(BASE_SPEED, BASE_SPEED);
  tick(200000);
  driveStop();
  roll(2, 40);
  int32_t stopped = encCount[0];
  letTimePass(1000);
  roll(5, 40);
  CHECK(encCount[0] == stopped);
  driveTank(BASE_SPEED, BASE_SPEED);
  roll(2, 150);  // a slow start is still driving
  CHECK(encCount[0] > stopped);
}

// After the final stop loop() no longer navigates, so these go through loop() from start to end.
// Every edge so far was forward, so the distance is right if it equals the edges per wheel.
void finalCoastIsCountedThenNothingElse() {
  int32_t stopped = odomTicks[0];
  CHECK(stopped > 0 && stopped == encEdges[0] / 2);
  float driven = runStats.lineMm + runStats.wallMm;
  CHECK(fabs(driven - drivenMm()) < 1);
  for (int& slots : rollOn) slots = 20;
  runFor(1000);  // carried away by hand
  CHECK(rollOn[0] == 0 && odomTicks[0] == stopped);
  CHECK(runStats.lineMm + runStats.wallMm == driven);
}

void coastAfterAnErrorIsCounted() {
  boot();
  runFor(1000);
  packVolts = 6;
  for (int& slots : rollOn) slots = 5;
  CHECK(runUntil(STATE_ERROR, 5000) >= 0);
  runFor(1500);
  CHECK(rollOn[0] == 0);
  finalCoastIsCountedThenNothingElse();
}

void coastAtTheExitIsCounted() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, 150, 150);
  for (int& slots : rollOn) slots = 5;
  CHECK(runUntil(STATE_EXIT_FOUND, 4000) >= 0);
  runFor(1500);
  CHECK(rollOn[0] == 0);
  finalCoastIsCountedThenNothingElse();
}

void rowShowsWhatTheRobotKnows() {  // a different value in every column, so a swap shows
  boot();
  dist[US_FRONT] = 11; dist[US_LEFT] = 22; dist[US_RIGHT] = 33;
  odomSpeedMmS[0] = 101; odomSpeedMmS[1] = -102;
  sidePwm[0] = 150; sidePwm[1] = -160;
  lastPidOutput = -7;
  irOnLine[0] = irOnLine[1] = irOnLine[3] = false;
  irOnLine[2] = true;
  placeGuess = PLACE_LEFT;
  currentState = STATE_WALL_FOLLOWING;
  addLogRow();
  LogRow& r = logRows[logCount - 1];
  r.ms = 4952;
  char line[100];
  rowLine(line, sizeof(line), r);
  CHECK(!strcmp(line, "4952,wall,11,22,33,101,-102,150,-160,-7,..#.,left open\n"));
  CHECK(!strcmp(LOG_COLUMNS, "ms,state,front,left,right,mmsL,mmsR,pwmL,pwmR,pid,tape,place\n"));
}

void statesAreNamedRight() {
  CHECK(!strcmp(STATE_NAMES[STATE_LINE_FOLLOWING], "line") && !strcmp(STATE_NAMES[STATE_WALL_FOLLOWING], "wall"));
  CHECK(!strcmp(STATE_NAMES[STATE_TURNING], "turn") && !strcmp(STATE_NAMES[STATE_BACKING_UP], "backup"));
  CHECK(!strcmp(STATE_NAMES[STATE_MODE_SWITCH], "switch"));
}

void statsTextIsRight() {
  RunStats s = {};
  s.startMs = 1000; s.stopMs = 5000; s.loops = 2; s.maxLoopMs = 3; s.turns = 4;
  s.wallSwitches = 5; s.lineLost = 6; s.minBattMv = 7; s.wallModeMs = 8;
  s.lineMm = 9.9; s.wallMm = 10;
  char line[200];
  statsLine(line, sizeof(line), s);
  CHECK(!strcmp(line, "run_ms=4000 loops=2 max_loop_ms=3 turns=4 wall_switches=5 line_lost=6 min_batt_mv=7 wall_mode_ms=8 line_mm=9 wall_mm=10"));
}

void runTimeLeavesOutCalibration() {
  boot();
  runFor(3000);
  enterErrorState("x");
  CHECK(runStats.stopMs - runStats.startMs >= 3000 && runStats.stopMs - runStats.startMs < 3200);
}

void wallSwitchesAreCounted() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, 25, CLEAR);
  runFor(1500);
  CHECK(!followRightWall && runStats.wallSwitches == 1);
  walls(CLEAR, CLEAR, 25);
  runFor(1500);
  CHECK(followRightWall && runStats.wallSwitches == 2);
}

void distanceIsSplitBetweenTheMazes() {
  boot();
  runFor(3000);
  float line = runStats.lineMm;
  CHECK(line > 500 && fabs(line - drivenMm()) < 1 && runStats.wallMm == 0);
  for (bool& t : tape) t = false;
  walls(CLEAR, 25, 25);
  CHECK(runUntil(STATE_MODE_SWITCH, 2000) >= 0);
  line = runStats.lineMm;
  runFor(3000);
  CHECK(runStats.lineMm == line);
  CHECK(runStats.wallMm > 500 && fabs(line + runStats.wallMm - drivenMm()) < 1);
}

void reversingAddsDistanceAndSpinningDoesNot() {
  boot();
  driveTank(-BASE_SPEED, -BASE_SPEED);
  letTimePass(1000);  // 33 slots of 10.2 mm
  float reversed = runStats.lineMm;
  CHECK(reversed > 300 && reversed < 370);
  driveTank(-BASE_SPEED, BASE_SPEED);
  letTimePass(1000);
  CHECK(fabs(runStats.lineMm - reversed) < 40);  // each side rolled 337 mm; the rest is counting jitter
}

void longRunKeepsTheNewestRows() {
  boot();
  runFor(100000);
  CHECK(logCount > RUN_LOG_ROWS);
  for (uint32_t i = logCount - RUN_LOG_ROWS + 1; i < logCount; i++)
    CHECK(logRows[i % RUN_LOG_ROWS].ms > logRows[(i - 1) % RUN_LOG_ROWS].ms);
}

void statsAreCounted() {
  bootIntoCorridor(CLEAR);
  walls(10, 25, CLEAR);
  CHECK(runUntil(STATE_TURNING, 5000) >= 0);
  CHECK(runStats.turns == 1 && runStats.lineLost > 0 && runStats.wallModeMs > 0);
  CHECK(runStats.maxLoopMs > 0 && runStats.maxLoopMs < 50);
  CHECK(runStats.minBattMv > 7900 && runStats.minBattMv < 8100);  // the test pack is 8.0 V
}

std::string download() {  // a phone opens the page
  wifiSent.clear();
  wifiVisitor = true;
  wifiRequest = "GET / HTTP/1.1\r\nHost: x\r\n\r\n";
  step();
  return wifiSent;
}

bool has(const std::string& s, const char* text) { return s.find(text) != std::string::npos; }

void wifiStaysOffWhileDriving() {
  boot();
  runFor(3000);
  jammed[0] = jammed[1] = true;  // ends in the error state, through turns and backing up
  while (currentState != STATE_ERROR) { CHECK(wifiCalls == 0); step(); }
  CHECK(pwm[0] == 0 && pwm[1] == 0);
  step();
  CHECK(wifiCalls > 0);
}

void exitLogIsServed() {
  bootIntoCorridor(CLEAR);
  walls(CLEAR, 150, 150);
  CHECK(runUntil(STATE_EXIT_FOUND, 4000) >= 0);
  std::string s = download();
  CHECK(s.rfind("HTTP/1.1 200 OK\r\n", 0) == 0);
  CHECK(has(s, "# stopped: Exit found\n") && has(s, ",wall,200,150,150,"));
}

void fullLogIsServedWhole() {
  boot();
  runFor(100000);
  enterErrorState("x");
  std::string s = download();
  CHECK(std::count(s.begin(), s.end(), '\n') == RUN_LOG_ROWS + 8);  // 4 HTTP lines, 4 lines above the rows
  CHECK(has(s, "\n# run_ms="));
  size_t at = s.find(LOG_COLUMNS);
  CHECK(at != std::string::npos);
  long last = 0;
  for (at = s.find('\n', at) + 1; at < s.size(); at = s.find('\n', at) + 1) {  // oldest first
    long ms = atol(s.c_str() + at);
    CHECK(ms > last || (ms == last && s.find('\n', at) + 1 == s.size()));  // the stop can share its millisecond
    last = ms;
  }
  CHECK(wifiRequest.empty() && !wifiVisitor);  // read to the end, then hung up
}

void setupFaultIsServed() {
  expanderWorks = false;
  setup();
  std::string s = download();
  CHECK(has(s, "# stopped: MCP23008 expander not found") && has(s, "# rows 1 of 1\n"));
}

void noAccessPointIsTriedOnce() {
  wifiWorks = false;
  boot();
  enterErrorState("x");
  runFor(2000);
  CHECK(wifiCalls == 1 && pwm[0] == 0 && pwm[1] == 0);
}

void silentVisitorDoesNotBlockTheNext() {
  boot();
  enterErrorState("x");
  step();  // opens the network
  wifiVisitor = true;  // connects, sends nothing
  unsigned long t = millis();
  step();
  CHECK(millis() - t < 1500);
  CHECK(has(download(), "# stopped: x\n"));
}

void longStopReasonIsCutShort() {  // or it would write past the end of logText
  boot();
  static const std::string reason(600, 'x');
  enterErrorState(reason.c_str());
  std::string s = download();
  CHECK(has(s, ("\n# stopped: " + std::string(100, 'x') + "\n# run_ms=").c_str()));
  CHECK(s.size() < sizeof(logText));  // one row, so one buffer
}

void visitorWhoLeavesIsDropped() {  // on the board each failed send can take seconds
  boot();
  runFor(100000);
  enterErrorState("x");
  wifiVisitorLeft = true;
  download();
  CHECK(wifiCalls < 10);
  wifiVisitorLeft = false;
  CHECK(has(download(), "# rows 400 of "));
}

void logCanBeDownloadedTwice() {
  boot();
  runFor(2000);
  enterErrorState("x");
  std::string first = download();
  CHECK(first.size() > 300 && download() == first);
}

const struct { const char* name; void (*run)(); } tests[] = {
  TEST(openLineMazeIsNotStuck), TEST(lineBesideOneSteadyWallIsNotStuck), TEST(lostLineWithJammedWheelsIsStuck),
  TEST(lineLostOnTheRightIsSearchedThere), TEST(lineLostOnTheLeftIsSearchedThere), TEST(searchEndsWhenTheLineIsBack),
  TEST(searchInVainEndsFacingTheOldWay), TEST(lineLostInTheMiddleIsNotSearched), TEST(lineLostUnderAllSensorsIsNotSearched),
  TEST(lineEndingBetweenWallsIsNotSearched), TEST(turningAwayForgetsWhereTheLineWas), TEST(falseReadingAfterATurnIsNotSearched),
  TEST(wallAsTheLineIsLostStopsTheSearch), TEST(wallDuringTheSpinWaits), TEST(wallDuringTheSpinBackWaits),
  TEST(wallGoneAgainDoesNotStartALateSearch),
  TEST(falseReadingOnBareFloorIsNotSearched), TEST(falseReadingDuringASearchDoesNotStartItAgain),
  TEST(wheelsSlippingAgainstAWallIsStuck), TEST(stalledWheelOnTheLineIsCaughtFast),
  TEST(longCorridorIsDrivenStraight), TEST(jammedInACorridorIsStuck), TEST(oneJammedSideInACorridorIsStuck),
  TEST(nearTheLeftWallSteersRight), TEST(nearTheRightWallSteersLeft), TEST(middleOfANarrowCorridorDrivesStraight),
  TEST(middleOfAWideCorridorDrivesStraight), TEST(keepsItsDistanceWhenOneWallEnds),
  TEST(wallBehindAnOpeningIsNotFollowed), TEST(driftingFromTheOnlyWallIsCorrected), TEST(deadRightSensorFollowsTheLeftWall),
  TEST(openingOnTheRightIsPassed), TEST(openingOnTheLeftIsTaken),
  TEST(rightHandRuleTakesOpeningsOnTheRight), TEST(alternatingPassesSideOpenings), TEST(randomPassesSideOpenings),
  TEST(deadLeftSensorIsNotAnOpening), TEST(shortGapOnTheLeftIsNotAnOpening), TEST(halfTheLeftEchoesMissedIsNotAnOpening),
  TEST(tJunctionTurnsOnce), TEST(junctionIsEnteredBeforeTurning), TEST(tightTJunctionTurnsWithoutBackingUp),
  TEST(frontWallInATightTTurnsLeft), TEST(tightTIsLeftWithoutASecondTurn),
  TEST(frontWallAtAWideRightCornerTurnsRight), TEST(frontWallAtAWideLeftCornerTurnsLeft),
  TEST(oneMissedEchoAtACornerIsNotATJunction), TEST(openSideWhileLeavingAJunctionIsNotTurnedInto),
  TEST(shortGapOnBothSidesIsNotAJunction), TEST(halfTheEchoesMissedIsNotAJunction), TEST(lineDriveDoesNotCountAsTheDriveIn),
  TEST(aTurnStartsTheDriveInAgain),
  TEST(oneShortFrontReadingFurtherOutIsIgnored), TEST(fourWayTurnsOnceAndDrivesOut),
  TEST(exitIsFoundReadingLeftFirst), TEST(exitIsFoundReadingRightFirst),
  TEST(exitIsFoundWithThingsBesideIt), TEST(oneShortFrontReadingAtTheExitIsIgnored),
  TEST(longCrossingIsAJunctionNotTheExit), TEST(longCrossingDrivenAtAnAngleIsAJunction),
  TEST(oneShortSideReadingAtTheExitIsIgnored), TEST(drivingOutOfALongCrossingIsNotASecondOne),
  TEST(exitIsFoundWithAWallFurtherAhead), TEST(oldReadingsAfterATurnAreNotTheExit),
  TEST(drivingBeforeATurnDoesNotCountTowardsTheExit), TEST(missedEchoesInACorridorAreNotACrossing),
  TEST(wallEdgesFlickeringAtTheExitAreNotAJunction),
  TEST(deadEndTurnsAround), TEST(stalledWheelInATurnIsCaught),
  TEST(gyroTurnsAreRightAtNormalSpeed), TEST(gyroTurnsAreRightOnALowBattery), TEST(gyroTurnsAreRightOnAFullBattery),
  TEST(rollingOnIsLearnedFromTheLastTurn), TEST(gyroTurnWaitsUntilTheRobotIsStill),
  TEST(withoutAGyroTurnsAreTimed), TEST(gyroMovedWhileMeasuredAtRestIsNotUsed), TEST(gyroLostInATurnEndsItOnTheTimer),
  TEST(oneLostGyroReadIsTriedAgain), TEST(turnThatNeverReachesItsAngleTimesOut), TEST(frozenGyroDoesNotEndTheRun),
  TEST(gyroMountedUpsideDownDoesNotEndTheRun), TEST(gyroThatRestartedIsWokenForTheNextTurn), TEST(gyroThatRestartsInATurnEndsItOnTheTimer),
  TEST(wrongGyroOnAHalfUsedPackDoesNotEndTheRun), TEST(stalledTurnKeepsTheGyro),
  TEST(waitingAfterAGyroTurnDoesNotShortenTheDriveOut),
  TEST(swingToTheLeftIsSteeredBack), TEST(swingToTheRightIsSteeredBack),
  TEST(swingIsSteeredBackWithNoWallInSight), TEST(swingIsForgotten),
  TEST(gyroDoesNotSteerBeforeItsFirstTurn), TEST(gyroThatRestartsInACorridorDoesNotSteer),
  TEST(gyroThatHangsInACorridorDoesNotSteer), TEST(gyroUnpluggedInACorridorDoesNotSteer), TEST(readingAfterAGapDoesNotCountForTheGap),
  TEST(lostReadingInACorridorKeepsTheGyro),
  TEST(tapeUnderOneMiddleSensorHigh), TEST(tapeUnderOneMiddleSensorLow),
  TEST(tapeUnderBothMiddleSensorsHigh), TEST(tapeUnderBothMiddleSensorsLow),
  TEST(tapeUnderAllSensorsHigh), TEST(tapeUnderAllSensorsLow),
  TEST(placeNeedsAFullWindow), TEST(placeTellsLeftFromRight), TEST(placeForgetsWhatItSawBeforeATurn), TEST(placeOfSteadyReadings), TEST(placeAgreesWithTheTraining),
  TEST(oneBatteryDipIsIgnored), TEST(batteryDipsWithGoodReadingsBetweenAreIgnored), TEST(sustainedLowBatteryStopsTheRobot),
  TEST(lowBatteryAtStartUpStopsTheRobotBeforeItDrives), TEST(usbPowerStopsTheRobotBeforeItDrives),
  TEST(eachSideDrivesTheMotorsWiredToIt), TEST(expanderRestartRecoversOnTheNextDirectionChange), TEST(expanderRestartOnTheLineDoesNotEndTheRun),
  TEST(unansweredDirectionRegisterWriteStopsTheRobot), TEST(drivingStraightOnSendsNothingToTheExpander),
  TEST(oneLostWriteDoesNotSpoilALeftTurn), TEST(oneLostWriteDoesNotSpoilARightTurn), TEST(twoLostWritesInATurnStopTheRobot),
  TEST(dataLineHeldAtStartUpIsFreed), TEST(dataLineHeldAgainByTheNextBitIsFreed), TEST(linesHeldByTheDriverAreFreed), TEST(dataLineHeldInATurnDoesNotEndTheRun),
  TEST(dataLineIsFreedWithinAMillisecond), TEST(dataLineHeldForGoodStopsTheRobot), TEST(dataLineHeldForGoodAtStartUpStopsTheRobot),
  TEST(silentExpanderOnAFreeBusIsNotClocked),
  TEST(runIsLoggedFiveTimesASecond), TEST(stateChangeIsLoggedAtOnce), TEST(lastRowShowsTheMomentBeforeTheStop),
  TEST(motorsStopBeforeAnythingIsPrinted), TEST(rowShowsWhatTheRobotKnows), TEST(statesAreNamedRight),
  TEST(coastingTicksKeepTheirDirection), TEST(brakingTicksAreCounted), TEST(lineCorrectionStillCountsForward), TEST(robotMovedByHandIsNotCounted),
  TEST(coastAfterAnErrorIsCounted), TEST(coastAtTheExitIsCounted),
  TEST(statsTextIsRight), TEST(runTimeLeavesOutCalibration), TEST(wallSwitchesAreCounted),
  TEST(distanceIsSplitBetweenTheMazes), TEST(reversingAddsDistanceAndSpinningDoesNot),
  TEST(longRunKeepsTheNewestRows), TEST(statsAreCounted),
  TEST(wifiStaysOffWhileDriving), TEST(exitLogIsServed), TEST(fullLogIsServedWhole), TEST(setupFaultIsServed),
  TEST(noAccessPointIsTriedOnce), TEST(silentVisitorDoesNotBlockTheNext), TEST(visitorWhoLeavesIsDropped),
  TEST(longStopReasonIsCutShort),
  TEST(logCanBeDownloadedTwice),
};

int main() {
  int failed = 0, total = 0;
  for (const auto& t : tests) {
    fflush(stdout);
    pid_t child = fork();
    if (child == 0) {
      alarm(20);  // a hung test fails instead of blocking the run
      t.run();
      fflush(stdout);
      _exit(failures != 0);
    }
    int status = 1;
    waitpid(child, &status, 0);
    printf("%s  %s\n", status == 0 ? "PASS" : "FAIL", t.name);
    failed += status != 0;
    total++;
  }
  printf("%d of %d passed\n", total - failed, total);
  return failed != 0;
}
