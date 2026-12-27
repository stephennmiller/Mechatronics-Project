// Drives the real MazeRobot.ino around a virtual 2D maze.
//   sim out.json < maze    run one maze (sim/run.py writes the input)
//   sim --check            check the virtual robot against known distances and turns
// Positions are in mm and radians: x right, y up, angles counterclockwise.
#include "Arduino.h"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <map>
#include <random>
#include <string>
#include <vector>

unsigned long irNoiseSeed();  // The Arduino build adds this prototype itself
#include "../MazeRobot/MazeRobot.ino"

namespace sim {

struct Vec { double x, y; };
struct Segment { Vec a, b; };
struct Pose { double x, y, th; };

// --- Robot shape, from the CAD (x forward, y left, from the middle of the four wheels) ---
const Vec BODY[] = {{142, 22}, {137, 58}, {116, 72}, {94, 78}, {-94, 78}, {-116, 72}, {-130, 20},
                    {-130, -20}, {-116, -72}, {-94, -78}, {94, -78}, {116, -72}, {137, -58}, {142, -22}};
const double BODY_RADIUS = 150;
const double IR_X = 123, IR_Y[4] = {24, 8, -8, -24};
const struct { double x, y, th; } SONAR[3] = {{142, 0, 0}, {115, 58, M_PI / 2}, {115, -58, -M_PI / 2}};  // front, left, right
const double TAPE_HALF_WIDTH = 9.5;

// --- Settings run.py can change. Everything here is a GUESS until it is measured on the robot. ---
std::map<std::string, double> set = {
  {"speed", 337},        // mm/s at PWM 150 (the sketch's comments expect about 67 encoder edges/s per side)
  {"startPwm", 60},      // below this the motors do not turn
  {"lag", 0.08},         // s for the wheels to catch up with a new speed
  {"track", 154},        // mm, effective width in a turn: makes TURN_90_DURATION at TURN_SPEED equal 90 degrees
  {"leftGain", 1}, {"rightGain", 1}, {"turnGain", 1},  // how far this robot is from the figures above
  {"beam", 15},          // degrees either side of the ultrasonic axis
  {"steep", 30},         // degrees off square at which a wall reflects the ping away
  {"sonarNoise", 0.3},   // cm
  {"sonarDrop", 0},      // chance that a ping hears nothing
  {"irNoise", 10},       // ADC counts
  {"battery", 8.0},      // V
  {"startOffset", 0}, {"startAngle", 0},   // mm and degrees off the start mark
  {"gyro", 1},           // 0 = not fitted: turns are timed
  {"gyroRest", 5},       // deg/s it reads standing still (up to 20 either way on a real MPU-6050)
  {"gyroScale", 1},      // what it reads for each real deg/s (up to 3% off)
  {"gyroNoise", 0.3},    // deg/s
  {"seed", 1}, {"limit", 60},              // s of driving before giving up
  {"places", 0},         // 1 = record what the place network was given (ml/train.py)
  // Faults: seconds after calibration, -1 = never. deadSonar: 0 front, 1 left, 2 right.
  {"jamLeftAt", -1}, {"expanderFailAt", -1}, {"deadSonar", -1}, {"gyroFailAt", -1},
};

std::vector<Segment> walls, tape;
Pose start{0, 0, 0}, pose{0, 0, 0};
struct Place { Vec at; double radius; };
std::vector<Place> goals;  // reaching any one ends the run...
std::vector<Place> vias;   // ...but only after having been here

// --- State of the virtual hardware ---
unsigned long clockUs = 0;
double physicsUs = 0, drivingSince = -1;     // drivingSince: when calibration ended, us
int adcRef = AR_DEFAULT, pwm[2];
uint8_t directionBits = 0;
void (*isrOnPin[20])();
double speed[2] = {0, 0}, travel[2] = {0, 0};  // left, right
double turnRate = 0;                         // deg/s the robot really turns, positive to the left
std::mt19937 rng, gyroRng;                   // the gyro has its own, so that the other noise is the same with and without it

// --- What happened, for the report ---
double goalAt = -1, touchedAt = -1e9, pushMs = 0, longestPushMs = 0, lostMs = 0, longestLostMs = 0;
struct Touch { double t; int state; };
std::vector<Touch> touches;
std::vector<std::pair<double, int>> states;
std::string samples, places;

double secondsDriving() { return drivingSince < 0 ? -1 : (clockUs - drivingSince) / 1e6; }
bool faultActive(const char* name) { return set[name] >= 0 && secondsDriving() >= set[name]; }
double noise(double sd) { return sd > 0 ? std::normal_distribution<double>(0, sd)(rng) : 0; }
double cross(Vec a, Vec b) { return a.x * b.y - a.y * b.x; }
Vec sub(Vec a, Vec b) { return {a.x - b.x, a.y - b.y}; }
Vec onRobot(const Pose& p, double x, double y) {
  return {p.x + x * cos(p.th) - y * sin(p.th), p.y + x * sin(p.th) + y * cos(p.th)};
}

double distanceTo(Vec p, const Segment& s) {
  Vec d = sub(s.b, s.a), v = sub(p, s.a);
  double len2 = d.x * d.x + d.y * d.y;
  double t = len2 > 0 ? constrain((v.x * d.x + v.y * d.y) / len2, 0.0, 1.0) : 0;
  return hypot(v.x - t * d.x, v.y - t * d.y);
}

bool crosses(Vec a, Vec b, const Segment& s) {
  double d1 = cross(sub(b, a), sub(s.a, a)), d2 = cross(sub(b, a), sub(s.b, a));
  double d3 = cross(sub(s.b, s.a), sub(a, s.a)), d4 = cross(sub(s.b, s.a), sub(b, s.a));
  return d1 * d2 < 0 && d3 * d4 < 0;
}

const Segment* wallHit(const Pose& p) {
  const int n = sizeof(BODY) / sizeof(BODY[0]);
  for (const Segment& s : walls) {
    if (distanceTo({p.x, p.y}, s) > BODY_RADIUS) continue;
    bool inside = true;  // a wall end inside the body
    for (int i = 0; i < n; i++) {
      Vec a = onRobot(p, BODY[i].x, BODY[i].y), b = onRobot(p, BODY[(i + 1) % n].x, BODY[(i + 1) % n].y);
      if (crosses(a, b, s)) return &s;
      if (cross(sub(b, a), sub(s.a, a)) > 0) inside = false;
    }
    if (inside) return &s;
  }
  return nullptr;
}

// Moves the robot. Against a wall it slides or turns if it can.
// Returns how much of the wanted movement happened, 0 to 1.
double move(double forward, double turn) {
  double mid = pose.th + turn / 2;
  Vec d{forward * cos(mid), forward * sin(mid)};
  const Segment* wall = wallHit({pose.x + d.x, pose.y + d.y, pose.th + turn});
  if (!wall) { pose = {pose.x + d.x, pose.y + d.y, pose.th + turn}; return 1; }

  double t = clockUs / 1e6;
  if (t - touchedAt > 0.5) touches.push_back({secondsDriving(), currentState});
  touchedAt = t;
  Vec along = sub(wall->b, wall->a);
  double len = hypot(along.x, along.y), slide = (d.x * along.x + d.y * along.y) / len;
  Vec s{slide * along.x / len, slide * along.y / len};
  const double wanted = fabs(forward) + fabs(turn) * 100;
  const Pose options[] = {{pose.x + s.x, pose.y + s.y, pose.th + turn}, {pose.x + s.x, pose.y + s.y, pose.th},
                          {pose.x, pose.y, pose.th + turn}};
  const double got[] = {fabs(slide) + fabs(turn) * 100, fabs(slide), fabs(turn) * 100};
  for (int i = 0; i < 3; i++)
    if (!wallHit(options[i])) { pose = options[i]; return got[i] / wanted; }
  return 0;
}

void sample() {
  char line[160];
  bool touching = clockUs / 1e6 - touchedAt < 0.06;
  int sign[4] = {0, 1, -1, 0};
  snprintf(line, sizeof line, "%s[%.2f,%.0f,%.0f,%.3f,%d,%d,%d,%.0f,%.0f,%.0f,%d]", samples.empty() ? "" : ",\n",
           secondsDriving(), pose.x, pose.y, pose.th, (int)currentState,
           pwm[0] * sign[(directionBits >> 2) & 3], pwm[1] * sign[directionBits & 3],
           (double)dist[US_FRONT], (double)dist[US_LEFT], (double)dist[US_RIGHT], touching);
  samples += line;
}

void recordPlace() {  // where the robot is, the network's guess, the smoothed distances, then what the network was given
  char line[80];
  snprintf(line, sizeof line, "%s[%.0f,%.0f,%.3f,%d,%.1f,%.1f,%.1f", places.empty() ? "" : ",\n", pose.x, pose.y, pose.th,
           (int)placeGuess, distFiltered[US_FRONT], distFiltered[US_LEFT], distFiltered[US_RIGHT]);
  places += line;
  for (auto& read : placeReads) for (int cm : read) places += "," + std::to_string(cm);
  places += "]";
}

void physics(double dt) {  // one step, seconds
  static const int encoderPins[2][2] = {{PIN_ENC_LF, PIN_ENC_LR}, {PIN_ENC_RF, PIN_ENC_RR}};
  static const char* gain[2] = {"leftGain", "rightGain"};
  bool driven = false;
  for (int side = 0; side < 2; side++) {
    int dir = (directionBits >> (side ? 0 : 2)) & 3;  // left motors on OUT3/OUT4, right on OUT1/OUT2: 1 forward, 2 backward, 0 coast, 3 brake
    bool on = (dir == 1 || dir == 2) && pwm[side] >= set["startPwm"];
    double target = on ? (dir == 1 ? 1 : -1) * set["speed"] * pwm[side] / 150.0 * set[gain[side]] : 0;
    speed[side] += (target - speed[side]) * dt / set["lag"];
    if (side == 0 && faultActive("jamLeftAt")) speed[side] = 0;
    driven |= on;
  }
  double forward = (speed[0] + speed[1]) / 2 * dt, turn = (speed[1] - speed[0]) / set["track"] * set["turnGain"] * dt;
  bool stalled = false;
  double facing = pose.th;
  if (forward != 0 || turn != 0) stalled = move(forward, turn) < 0.3;  // held by a wall: the wheels stop too
  if (stalled) speed[0] = speed[1] = 0;
  turnRate = (pose.th - facing) / dt * 180 / M_PI;
  pushMs = stalled && driven ? pushMs + dt * 1000 : 0;
  longestPushMs = std::max(longestPushMs, pushMs);
  bool lost = currentState == STATE_LINE_FOLLOWING && lineCount() == 0 && goalAt < 0;
  lostMs = lost ? lostMs + dt * 1000 : 0;
  longestLostMs = std::max(longestLostMs, lostMs);

  for (int side = 0; side < 2; side++)
    for (int wheel = 0; wheel < 2; wheel++) {
      double before = travel[side] / MM_PER_TICK + wheel * 0.5, after = before + fabs(speed[side]) * dt / MM_PER_TICK;
      if (floor(after) > floor(before) && isrOnPin[encoderPins[side][wheel]]) isrOnPin[encoderPins[side][wheel]]();
      if (wheel == 1) travel[side] += fabs(speed[side]) * dt;
    }

  auto here = [](const Place& p) { return hypot(pose.x - p.at.x, pose.y - p.at.y) < p.radius; };
  vias.erase(std::remove_if(vias.begin(), vias.end(), here), vias.end());
  if (goalAt < 0 && vias.empty() && std::any_of(goals.begin(), goals.end(), here)) goalAt = secondsDriving();
}

// A person holds the robot during calibration: still for 1 s, then swept 35 mm left and right, then back.
void handSweep() {
  double t = clockUs / 1e6;
  double side = t > 1.1 && t < 3.8 ? 35 * sin(2 * M_PI * (t - 1.1) / 2.7) : 0;
  Vec p = onRobot(start, 0, side);
  pose = {p.x, p.y, start.th};
}

// Distance in cm a ping hears, or a negative number for no echo. Only the nearest wall counts;
// shortcut: no second bounces and no cross-talk between sensors, add them if the real ones misread.
double echo(int which) {
  Vec from = onRobot(pose, SONAR[which].x, SONAR[which].y);
  double best = -1;
  for (double off = -set["beam"]; off <= set["beam"] + 1e-9; off += set["beam"] / 6) {
    double a = pose.th + SONAR[which].th + off * M_PI / 180, nearest = 1e9, incidence = 0;
    Vec ray{cos(a), sin(a)};
    for (const Segment& s : walls) {
      Vec d = sub(s.b, s.a), w = sub(s.a, from);
      double den = cross(ray, d);
      if (fabs(den) < 1e-9) continue;
      double r = cross(w, d) / den, u = cross(w, ray) / den;
      if (r > 0 && r < nearest && u >= 0 && u <= 1) {
        nearest = r;
        incidence = acos(std::min(1.0, fabs(den) / hypot(d.x, d.y))) * 180 / M_PI;
      }
    }
    if (nearest < 1e9 && incidence <= set["steep"] && (best < 0 || nearest < best)) best = nearest;
  }
  return best < 0 ? -1 : best / 10;
}

}  // namespace sim

// --- The Arduino calls, connected to the virtual robot ---
unsigned long nowUs() { return sim::clockUs; }

void tick(unsigned long us) {
  sim::clockUs += us;
  for (sim::physicsUs += us; sim::physicsUs >= 1000; sim::physicsUs -= 1000) {
    static int ms = 0;
    if (sim::drivingSince < 0) sim::handSweep();
    else sim::physics(0.001);
    if (sim::drivingSince >= 0 && sim::states.back().second != currentState)
      sim::states.push_back({sim::secondsDriving(), currentState});
    if (++ms % 50 == 0 && sim::drivingSince >= 0) sim::sample();
  }
}

int analogRead(int pin) {
  tick(20);
  if (pin == PIN_BATTERY) return sim::adcRef == AR_INTERNAL ? (int)(sim::set["battery"] / VOLTAGE_SCALE) : 0;
  sim::Vec p = sim::onRobot(sim::pose, sim::IR_X, sim::IR_Y[pin - PIN_IR1]);
  double d = 1e9;
  for (const sim::Segment& s : sim::tape) d = std::min(d, sim::distanceTo(p, s));
  double covered = constrain((sim::TAPE_HALF_WIDTH + 2.5 - d) / 5.0, 0.0, 1.0);  // the sensor sees a 5 mm spot
  return constrain((int)(60 + 740 * covered + sim::noise(sim::set["irNoise"])), 0, 1023);
}

unsigned long pingCm(int trig, int maxCm) {
  int which = trig == PIN_TRIG_FRONT ? US_FRONT : trig == PIN_TRIG_LEFT ? US_LEFT : US_RIGHT;
  double cm = sim::echo(which);
  bool lost = cm < 0 || which == (int)sim::set["deadSonar"] ||
              std::uniform_real_distribution<double>(0, 1)(sim::rng) < sim::set["sonarDrop"];
  if (!lost) cm = std::max(2.0, cm + sim::noise(sim::set["sonarNoise"]));  // an HC-SR04 reads no less than 2 cm
  if (lost || cm > maxCm) { tick(450 + 57ul * maxCm); return 0; }
  tick(450 + (unsigned long)(57 * cm));
  return (unsigned long)cm;  // NewPing drops the fraction
}

void analogReference(int ref) { sim::adcRef = ref; }
void analogWrite(int pin, int value) { sim::pwm[pin == PIN_ENA] = value; }  // ENA is the right side
void attachInterrupt(int pin, void (*isr)(), int) { sim::isrOnPin[pin] = isr; }
bool expanderWrite(uint8_t reg, uint8_t value) {
  if (sim::faultActive("expanderFailAt")) return false;
  if (reg == EXP_REG_OLAT) sim::directionBits = value;
  return true;
}

bool gyroAnswers() { return sim::set["gyro"] && !sim::faultActive("gyroFailAt"); }
double gyroDps() {  // shortcut: without the 5 ms its filter lags behind, add them if a real turn ends late
  return sim::set["gyroRest"] + sim::set["gyroScale"] * sim::turnRate + std::normal_distribution<double>(0, sim::set["gyroNoise"])(sim::gyroRng);
}

void powerUp() {
  sim::rng.seed((unsigned)sim::set["seed"]);
  sim::gyroRng.seed((unsigned)sim::set["seed"]);
  setup();
  sim::pose = sim::start;
  sim::drivingSince = sim::clockUs;
  sim::states.push_back({0, currentState});
}

// --- Self-check: the virtual robot against distances and angles worked out by hand ---
int wrong = 0;
void near(const char* what, double got, double want, double tolerance) {
  bool ok = fabs(got - want) <= tolerance;
  printf("%s  %s: %.1f (expected %.1f)\n", ok ? "ok   " : "WRONG", what, got, want);
  wrong += !ok;
}
void place(double x, double y, double degrees) {
  driveStop();
  delay(1000);
  sim::pose = {x, y, degrees * M_PI / 180};
}
void drive(int left, int right, unsigned long ms) {
  driveTank(left, right);
  delay(ms);
  driveStop();
  delay(1000);
}

int selfCheck() {
  using namespace sim;
  // Fixed values, so that the answers below stay right when the settings change.
  set["speed"] = 337; set["startPwm"] = 60; set["lag"] = 0.08; set["track"] = 154; set["beam"] = 15; set["steep"] = 30;
  set["sonarNoise"] = set["irNoise"] = 0;
  set["gyro"] = set["gyroScale"] = 1; set["gyroRest"] = 5; set["gyroNoise"] = 1e-9;
  tape = {{{-1000, 0}, {1000, 0}}};
  powerUp();
  near("calibration worked", irCalibrated && irHighOnLine, 1, 0);

  place(0, 0, 0);
  int32_t ticks = encCount[0];
  drive(150, 150, 2000);
  near("2 s at PWM 150, mm forward", pose.x, 674, 5);  // the slow start and the coast cancel out
  near("  and mm sideways", pose.y, 0, 0.1);
  near("  encoder distance, mm", (encCount[0] - ticks) * MM_PER_TICK, 674, 15);  // the 27 mm coast included
  place(0, 0, 0);
  drive(-110, -110, 200);
  near("backing up 0.2 s at PWM 110, mm", pose.x, -49, 2);
  place(0, 0, 0);
  drive(-TURN_SPEED, TURN_SPEED, TURN_90_DURATION);
  near("left spin turn, degrees", pose.th * 180 / M_PI, 90, 2);
  place(0, 0, 0);
  driveTank(-TURN_SPEED, TURN_SPEED);
  delay(1000);
  near("  gyro in a steady left spin, deg/s", gyroDps(), 5 + 2 * 337 * 1.2 / 154 * 180 / M_PI, 1);
  place(0, 0, 0);
  near("  and standing still", gyroDps(), 5, 0.1);
  drive(150, 100, 1000);
  near("left side faster curves right (y < 0)", pose.y < -20, 1, 0);

  walls = {{{-900, 200}, {900, 200}}, {{-900, -300}, {900, -300}}, {{900, -300}, {900, 200}}};
  place(0, 0, 0);
  near("front ultrasonic, cm", echo(US_FRONT), 75.8, 0.1);
  near("left ultrasonic, cm", echo(US_LEFT), 14.2, 0.1);
  near("right ultrasonic, cm", echo(US_RIGHT), 24.2, 0.1);
  place(0, 0, 180);
  near("facing back: left ultrasonic, cm", echo(US_LEFT), 24.2, 0.1);
  near("facing back: open end, no echo", echo(US_FRONT), -1, 0);
  place(0, 0, 60);
  near("wall 30 degrees off square is heard", echo(US_FRONT) > 0, 1, 0);
  place(0, 0, 40);
  near("wall 50 degrees off square is not", echo(US_FRONT), -1, 0);

  place(0, 0, 0);
  readIRSensors();
  near("centered on tape: middle sensors only", irOnLine[0] * 1000 + irOnLine[1] * 100 + irOnLine[2] * 10 + irOnLine[3], 110, 0);
  place(0, -16, 0);
  readIRSensors();
  near("16 mm right of tape: left two sensors", irOnLine[0] * 1000 + irOnLine[1] * 100 + irOnLine[2] * 10 + irOnLine[3], 1100, 0);

  place(500, 0, 0);
  touches.clear();
  longestPushMs = 0;
  ticks = encCount[0];
  drive(150, 150, 3000);
  near("stopped by the wall, mm", pose.x, 900 - 142, 2);
  near("  counted as one touch", touches.size(), 1, 0);
  near("  wheels stop with it, encoder mm", (encCount[0] - ticks) * MM_PER_TICK, 258, 15);
  near("  pushed for, ms", longestPushMs, 2150, 150);
  printf("%s\n", wrong ? "The virtual robot is WRONG" : "The virtual robot matches the hand calculations");
  return wrong != 0;
}

int main(int argc, char** argv) {
  using namespace sim;
  if (argc == 2 && std::string(argv[1]) == "--check") return selfCheck();
  if (argc != 2) { fprintf(stderr, "usage: sim out.json < maze, or sim --check\n"); return 2; }

  std::string word;
  while (std::cin >> word) {
    if (word == "wall" || word == "tape") {
      Segment s;
      std::cin >> s.a.x >> s.a.y >> s.b.x >> s.b.y;
      (word == "wall" ? walls : tape).push_back(s);
    } else if (word == "start") {
      std::cin >> start.x >> start.y >> start.th;
      start.th *= M_PI / 180;
    } else if (word == "goal" || word == "via") {
      Place p;
      std::cin >> p.at.x >> p.at.y >> p.radius;
      (word == "goal" ? goals : vias).push_back(p);
    } else if (set.count(word)) std::cin >> set[word];
    else { fprintf(stderr, "unknown setting: %s\n", word.c_str()); return 2; }
  }
  Vec p = onRobot(start, 0, set["startOffset"]);
  start = pose = {p.x, p.y, start.th + set["startAngle"] * M_PI / 180};
  if (wallHit(pose)) { fprintf(stderr, "the robot starts inside a wall\n"); return 2; }

  powerUp();
  auto over = [] { return currentState == STATE_ERROR || currentState == STATE_EXIT_FOUND; };
  while (!over() && goalAt < 0 && secondsDriving() < set["limit"]) {
    unsigned long lastPlace = placeReadAt;
    loop();
    if (set["places"] && placeCount == PLACE_READS && placeReadAt != lastPlace) recordPlace();
    tick(50);
  }
  delay(1);  // record the last change of state
  double endedAt = over() ? states.back().first : secondsDriving();
  Pose end = pose;
  if (over()) delay(500);  // let it coast to a stop
  bool motorsOff = pwm[0] == 0 && pwm[1] == 0;

  std::ofstream out(argv[1]);
  out << "{\"calibrated\":" << (irCalibrated && irHighOnLine ? "true" : "false")
      << ",\"state\":" << (int)currentState << ",\"endedAt\":" << endedAt << ",\"goalAt\":" << goalAt
      << ",\"x\":" << end.x << ",\"y\":" << end.y << ",\"motorsOff\":" << (motorsOff ? "true" : "false")
      << ",\"longestPushMs\":" << longestPushMs << ",\"longestLostMs\":" << longestLostMs << ",\"junctions\":" << (int)junctionCount << ",\"states\":[";
  for (size_t i = 0; i < states.size(); i++) out << (i ? "," : "") << "[" << states[i].first << "," << states[i].second << "]";
  out << "],\"touches\":[";
  for (size_t i = 0; i < touches.size(); i++) out << (i ? "," : "") << "[" << touches[i].t << "," << touches[i].state << "]";
  out << "],\"body\":[";
  for (const Vec& p : BODY) out << (&p == BODY ? "" : ",") << "[" << p.x << "," << p.y << "]";
  out << "],\"sonar\":[";
  for (const auto& s : SONAR) out << (&s == SONAR ? "" : ",") << "[" << s.x << "," << s.y << "," << s.th << "]";
  out << "],\"places\":[" << places << "],\"samples\":[" << samples << "]}\n";
  return 0;
}
