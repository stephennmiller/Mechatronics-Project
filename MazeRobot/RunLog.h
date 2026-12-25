// The run log: what the robot saw and did, one small row at a time, and the run's statistics.
// Only the row layout and its text form are here. The sketch fills the log (Section 12) and
// sends it over Wi-Fi once the robot has stopped.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include "PlaceNet.h"  // PLACE_NAMES

struct LogRow {
  uint32_t ms;      // millis()
  uint8_t state;    // RobotState
  uint8_t dist[3];  // Front, left, right (cm, unfiltered), 200 = no echo
  int16_t mmS[2];   // Measured speed, left and right
  int16_t pwm[2];   // Commanded PWM, negative = reverse
  int16_t pid;      // Last PID output
  uint8_t tape;     // Bit i: IR sensor i+1 sees the line
  uint8_t place;    // MazePlace
};
static_assert(sizeof(LogRow) == 20, "LogRow changed size: check that RUN_LOG_ROWS still fits in memory");

struct RunStats {
  uint32_t startMs, stopMs;  // End of setup(), and the stop
  uint32_t loops, maxLoopMs;
  uint32_t turns, wallSwitches;
  uint32_t lineLost;         // Loops in which no sensor saw the tape
  uint32_t minBattMv;        // 0 = never read
  uint32_t wallModeMs;       // From the start to the switch to wall following, 0 = never switched
  float lineMm, wallMm;      // Driven before and after that switch, reversing included (see encoderUpdate())
};

const char* const STATE_NAMES[] = { "line", "wall", "turn", "backup", "switch", "error", "exit" };  // As in RobotState
const char* const LOG_COLUMNS = "ms,state,front,left,right,mmsL,mmsR,pwmL,pwmR,pid,tape,place\n";

// Both return the length written, like snprintf.
int statsLine(char* buf, size_t size, const RunStats& s) {
  return snprintf(buf, size,
                  "run_ms=%lu loops=%lu max_loop_ms=%lu turns=%lu wall_switches=%lu line_lost=%lu min_batt_mv=%lu wall_mode_ms=%lu line_mm=%lu wall_mm=%lu",
                  (unsigned long)(s.stopMs - s.startMs), (unsigned long)s.loops, (unsigned long)s.maxLoopMs,
                  (unsigned long)s.turns, (unsigned long)s.wallSwitches, (unsigned long)s.lineLost,
                  (unsigned long)s.minBattMv, (unsigned long)s.wallModeMs,
                  (unsigned long)s.lineMm, (unsigned long)s.wallMm);
}

int rowLine(char* buf, size_t size, const LogRow& r) {
  return snprintf(buf, size, "%lu,%s,%d,%d,%d,%d,%d,%d,%d,%d,%c%c%c%c,%s\n",
                  (unsigned long)r.ms, STATE_NAMES[r.state], r.dist[0], r.dist[1], r.dist[2],
                  r.mmS[0], r.mmS[1], r.pwm[0], r.pwm[1], r.pid,
                  r.tape & 1 ? '#' : '.', r.tape & 2 ? '#' : '.', r.tape & 4 ? '#' : '.', r.tape & 8 ? '#' : '.',  // Not 0110: a spreadsheet makes that 110
                  PLACE_NAMES[r.place]);
}
