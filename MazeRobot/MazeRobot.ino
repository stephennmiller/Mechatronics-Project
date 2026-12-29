// ========================================================
//  MazeRobot.ino - Maze-Solving Robot for Arduino UNO R4 WiFi
//  Hardware: 4 DC motors (1x L298N, 2 motors per channel),
//            4 IR sensors, 3 Ultrasonic sensors,
//            status shown on the board's 12x8 LED matrix
//  UCF Mechatronics Project
//
//  OVERVIEW:
//  This robot navigates two types of mazes in sequence:
//    1. LINE MAZE - follows black tape on a light surface
//       using 4 IR reflectance sensors and PID control.
//    2. WALL MAZE - follows walls using 3 ultrasonic
//       distance sensors and PID control.
//
//  The robot automatically detects when the line maze
//  transitions into the wall maze (an overlap zone where
//  both tape and walls are present) and switches modes.
//
//  ARCHITECTURE:
//  - Non-blocking state machine: the main loop() never
//    blocks. All timed actions (turns, pauses) use
//    millis()-based timers so sensors keep reading.
//  - Isolated PID controllers: line and wall modes each
//    have their own PID state (integral, previous error)
//    to prevent cross-contamination on mode switches.
//  - Motor abstraction: each side (two motors wired in
//    parallel) is a struct with its own trim offset.
//
//  STATE MACHINE DIAGRAM:
//    LINE_FOLLOWING ──> MODE_SWITCH ──> WALL_FOLLOWING
//          │                               │
//          │ (stuck)                  ┌─────┼─────┐
//          └──────> BACKING_UP <─────┘     v     v
//                        │          (stuck) │  EXIT_FOUND
//                        v                  │
//                    TURNING ───────────────┘
//
//    Any state can transition to ERROR_STATE on low battery
//    or repeated stuck detection.
//
//  DEPENDENCIES:
//  - NewPing library (install via Arduino IDE Library Manager)
//  - Arduino_LED_Matrix (bundled with the UNO R4 board package)
//  - Wire (bundled): MCP23008 I/O expander and the optional MPU-6050 gyro on the Qwiic bus (Wire1)
//  - WiFiS3 (bundled): serves the run log after the robot has stopped
// ========================================================

#include <NewPing.h>
#include <Arduino_LED_Matrix.h>
#include <Wire.h>
#include <WiFiS3.h>        // Only used once the robot has stopped: every call blocks
#include <FspLinkIrq.h>   // getIrqIndexFromPin(): encoder interrupt self-check
#include "PlaceNet.h"      // placeOf(): neural network that guesses where in the maze the robot is
#include "RunLog.h"        // LogRow, RunStats: the run log and its text form

// Forward declarations to prevent Arduino auto-prototype errors.
// The Arduino preprocessor generates function prototypes at the top
// of the file, before struct/enum definitions. Explicit prototypes
// with forward-declared types suppress the broken auto-prototypes.
struct PIDController;
struct Motor;
struct Timer;
enum RobotState : uint8_t;
enum TurnDir : uint8_t;
enum JunctionStrategy : uint8_t;

void pidReset(PIDController* pid);
float pidCompute(PIDController* pid, float error);
void motorInit(const Motor* m);
void motorSet(const Motor* m, int speed);
bool motorDir(const Motor* m, bool in1, bool in2);
void motorBrake(const Motor* m);
void timerStart(Timer* t, unsigned long durationMs);
bool timerExpired(Timer* t);
bool timerRunning(Timer* t);
TurnDir getJunctionTurn();
void startTurn(TurnDir dir, RobotState afterState, unsigned long duration);
void startBackupAndTurn(TurnDir dir, RobotState afterState, unsigned long turnDuration);
bool sideWallInRange();
bool gyroWake();
void gyroGiveUp(const char* why);
bool checkStuck();
void measureFinalCoast();

// =====================================================
// SECTION 1: DEBUG TOGGLE
//
// When DEBUG is defined, serial output is compiled in.
// When commented out, all DEBUG_* macros expand to nothing,
// saving ~2KB flash and eliminating serial blocking delays.
//
// Use 115200 baud in the Serial Monitor to view output.
// Debug messages are throttled (DEBUG_PRINT_MS, Section 3) to avoid
// flooding the serial buffer and slowing down the loop.
// =====================================================
#define DEBUG

#ifdef DEBUG
  // DEBUG_PRINT/PRINTLN: direct wrappers around Serial
  #define DEBUG_PRINT(x)    Serial.print(x)
  #define DEBUG_PRINTLN(x)  Serial.println(x)

  // DEBUG_PRINTF: formatted output using snprintf into a stack buffer.
  // Limited to 120 chars per message. Uses the GCC ## extension to
  // handle zero variadic arguments gracefully.
  #define DEBUG_PRINTF(fmt, ...) do { \
    char _dbuf[120]; \
    snprintf(_dbuf, sizeof(_dbuf), fmt, ##__VA_ARGS__); \
    Serial.print(_dbuf); \
  } while(0)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  #define DEBUG_PRINTF(fmt, ...)
#endif

// =====================================================
// SECTION 2: PIN ASSIGNMENTS
//
// Change these ONLY when you physically rewire the robot.
// Board: Arduino UNO R4 WiFi (5 V I/O). PWM-capable pins are
// 3, 5, 6, 9, 10 and 11, so ENA/ENB must be on two of those.
// Direction pins (IN1-IN4) are on an MCP23008 I/O expander on the
// proto shield, reached over the Qwiic socket (Wire1, 3.3 V).
// That frees native pins with hardware interrupts for the wheel
// encoders, which must count while loop() blocks on the ultrasonics.
//
// WIRING SUMMARY:
//   One L298N drives both sides (skid-steer). It sits with its power
//   terminals toward the front, so OUT1/OUT2 are on the robot's right:
//     Channel A (OUT1/OUT2): both RIGHT motors in parallel
//     Channel B (OUT3/OUT4): both LEFT motors in parallel
//     ENA/ENB jumpers removed: speed comes from the PWM pins
//   Two TT motors per channel can draw ~2 A at stall, the
//   L298N's per-channel limit: avoid holding the robot stalled.
// =====================================================

// L298N - Right Motors (Channel A)
#define PIN_ENA  5    // Right Speed (PWM)
#define EXP_IN1  0    // Right Direction 1 (MCP23008 GP0)
#define EXP_IN2  1    // Right Direction 2 (MCP23008 GP1)

// L298N - Left Motors (Channel B)
#define PIN_ENB  6    // Left Speed (PWM)
#define EXP_IN3  2    // Left Direction 1  (MCP23008 GP2)
#define EXP_IN4  3    // Left Direction 2  (MCP23008 GP3)

// MCP23008 on the proto shield: A0-A2 tied to GND, powered from Qwiic 3.3 V.
// A 3.3 V high is above the L298's 2.3 V input-high minimum.
#define EXP_ADDR      0x20
#define EXP_REG_IODIR 0x00
#define EXP_REG_OLAT  0x0A

// Optional gyro: MPU-6050 (Adafruit 3886), flat on the top deck, AD0 open. It measures how far the robot
// has turned; without it turns are timed and only the walls steer. It shares Wire1 (3.3 V) with the MCP23008
// through chained Qwiic cables, so a loose plug can also cut off the MCP23008, and that does stop the robot.
#define GYRO_ADDR       0x68
#define GYRO_REG_FILTER 0x1A   // CONFIG
#define GYRO_REG_RANGE  0x1B   // GYRO_CONFIG
#define GYRO_REG_RATE_Z 0x47   // GYRO_ZOUT_H, then the low byte
#define GYRO_REG_POWER  0x6B   // PWR_MGMT_1
#define GYRO_AWAKE      0x01   // Out of sleep, on the gyro's own clock
#define GYRO_FILTER_40  0x03   // Filter at about 40 Hz, against motor vibration
#define GYRO_RANGE_1000 0x10   // +/-1000 deg/s (a turn reaches about 300). GYRO_LSB_PER_DPS belongs to this range

// Wheel encoders (LM393 slot sensors, one per wheel, DO output).
// Interrupt-capable pins per UNO R4 core 1.5.3 (variants/UNOWIFIR4/pinmux.inc),
// each on its own IRQ channel: D8=9, D12=5, D0=6, A5=2. Arduino's docs list only
// D2/D3; setup() checks the channels were really granted.
#define PIN_ENC_LF  8    // Left front
#define PIN_ENC_LR  12   // Left rear
#define PIN_ENC_RF  0    // Right front (D0: Serial1 RX, unused; USB serial is separate)
#define PIN_ENC_RR  A5   // Right rear

// IR Sensors
// Arranged in a line across the front of the robot, evenly spaced.
// Viewed from behind the robot: IR1 is leftmost, IR4 is rightmost.
// These are analog inputs returning 0-1023.
#define PIN_IR1  A0   // Leftmost sensor
#define PIN_IR2  A1   // Center-left sensor
#define PIN_IR3  A2   // Center-right sensor
#define PIN_IR4  A3   // Rightmost sensor

// Ultrasonic Sensors (HC-SR04 compatible, used with NewPing library)
// Each sensor has a TRIG (output) and ECHO (input) pin.
#define PIN_TRIG_FRONT 2
#define PIN_ECHO_FRONT 3
#define PIN_TRIG_LEFT  4
#define PIN_ECHO_LEFT  9
#define PIN_TRIG_RIGHT 10
#define PIN_ECHO_RIGHT 11

// Status indicators (no pins: drawn on the onboard 12x8 LED matrix)
// Six 2-column blocks across the matrix, left to right, in this order.
#define LED_POWER  0   // ON when robot is powered and running
#define LED_ERROR  1   // ON when in error state (e.g., low battery)
#define LED_LINE   2   // ON during line-following mode
#define LED_WALL   3   // ON during wall-following mode
#define LED_RIGHT  4   // ON when following the right wall
#define LED_LEFT   5   // ON when following the left wall
#define NUM_STATUS_LEDS 6

// Battery voltage sense (divided to stay under the 1.43 V internal reference, see Section 3)
#define PIN_BATTERY    A4

// randomSeed() noise comes from the IR inputs (A5 is now an encoder).

// =====================================================
// SECTION 3: CALIBRATION CONSTANTS
// >>> TUNE THESE ON THE ACTUAL ROBOT <<<
// =====================================================

// -- Motor Calibration --
#define NUM_MOTORS            2   // Left side, right side (two motors each, wired in parallel)
#define BASE_SPEED          150   // Default forward PWM (0-255)
#define SLOW_SPEED          100   // Tight-space PWM
#define TURN_SPEED          180   // PWM during spin turns (a 1 kg skid-steer needs ~110-240 to scrub round)
#define BACKUP_SPEED        110   // PWM during reverse before turns (75 may not start on a low battery)
#define LINE_MIN_SPEED      -50   // Min wheel speed in line PID (negative = reverse for sharp turns)

// Per-side speed trim offsets (-30 to +30).
// If the robot drifts right, increase the left trim or decrease the right trim.
#define TRIM_LEFT             0
#define TRIM_RIGHT            0

// -- Motor Direction Expander --
#define EXP_I2C_HZ       400000   // Wire1 clock, for the MCP23008 and the gyro; drop to 100000 if long wires cause NACKs
#define I2C_TIMEOUT_US     5000   // Give up on a call after this. The core waits 100 ms, too long with the motors running
#define I2C_FREE_CLOCKS       9   // Clock pulses to free a held data line: the 8 bits of a byte and its answer
#define I2C_FREE_STEP_US      5   // Wait after each change of a line. A pulse has 4, so 9 pulses take 0.2 ms

// -- Wheel Encoder Calibration --
#define ENC_SLOTS_PER_REV    20   // Slots in the encoder disk (one RISING edge per slot)
#define WHEEL_DIAMETER_MM  65.0   // TT motor wheel
#define ENC_SPEED_WINDOW_MS 100   // Speed is averaged over this window
#define ENC_MIN_REVERSE_PWM  80   // A weaker reverse only slows a wheel that rolls forward (line corrections, LINE_MIN_SPEED), so its ticks stay forward
static_assert(BACKUP_SPEED >= ENC_MIN_REVERSE_PWM && TURN_SPEED >= ENC_MIN_REVERSE_PWM, "Backing up or turning would count as driving forward");
#define ENC_DEBUG_MS        500   // Odometry debug print period
#define FINAL_COAST_MS     1000   // Keep measuring this long after the final stop. At least 2x ENC_DEBUG_MS, so the last ODOM line has the whole distance

// -- Turn Timing (ms) --
// These depend on motor speed, wheel diameter, and track width.
// Calibrate by running a 90-degree turn and adjusting until accurate.
#define TURN_90_DURATION    300   // ms to spin for ~90 degrees at TURN_SPEED (not yet calibrated for TURN_SPEED 180)
#define BACKUP_DURATION     200   // ms to reverse before turning
#define TURN_180_DURATION   (2 * TURN_90_DURATION)  // Derived from 90° duration
#define MODE_SWITCH_PAUSE   500   // ms pause when switching line->wall
#define LINE_SEARCH_MS TURN_90_DURATION  // Line lost under an outer sensor: spin this long to that side, then back again
#define LINE_SURE_MS        200   // Search only for a line that was in sight this long without a break. Less is a mark on the floor or a false reading

// -- Gyro Turns --
// With a gyro, a turn ends on the measured angle, and TURN_90_DURATION is what a turn takes if the gyro fails.
#define GYRO_SIGN             1   // 1 = chip side up (left turns count as positive), -1 = upside down
#define GYRO_LSB_PER_DPS   32.8   // Counts per deg/s, up to 3% off per chip. If 90-degree turns end at 93, multiply by 90/93
#define GYRO_STILL_DPS      3.0   // Readings further apart than this at startup: the robot was moved, so its rest value is no good
#define TURN_COAST_MS       100   // Rolling on after the motors stop, in ms at the speed of that moment. A guess for the
                                  // first turn only: every turn measures it for the next (0 to twice this)
#define TURN_SETTLED_DPS     20   // Slower than this after a turn = still enough to drive on
#define TURN_MOVING_MS      100   // This long into a turn the robot surely moves, so a gyro that reads 0 has restarted

// -- Gyro Steering (wall maze) --
// The gyro notices that the nose swings round before the walls do. Not yet tuned on the robot.
#define KP_GYRO             4.0   // PWM per degree the nose has swung. 0 = off; lower it if the robot shakes its nose or is slow back to the middle
#define GYRO_FORGET_S       2.0   // A swing is forgotten over about this long, so that the gyro's drift does not add up
#define GYRO_GAP_MS         100   // Not read for longer than this: start again from 0, nobody knows what the nose did meanwhile
#define GYRO_SAME_READS       6   // This many equal readings in a row: the gyro hangs. A working one always flickers a little

// -- IR Sensor Calibration --
// Hardcoded defaults (fallback if auto-calibration fails)
#define IR_DEFAULT_HIGH_ON_LINE   1
#define IR_DEFAULT_LINE_THRESH  500
#define IR_DEFAULT_NO_LINE_THRESH 200

// Auto-calibration parameters
#define NUM_IR_SENSORS           4
#define IR_CAL_DURATION_MS    4000   // Total calibration window
#define IR_CAL_SETTLE_MS      1000   // Phase 1: on-line baseline collection
#define IR_CAL_SAMPLE_INTERVAL  10   // ms between reads during cal
#define IR_CAL_MIN_RANGE       100   // Min (max-min) per sensor for valid cal

// -- Wall/Ultrasonic Calibration --
#define MAX_DISTANCE        200   // Max ultrasonic range (cm)
// Named indices for ultrasonic sensor arrays (dist[], distFiltered[])
enum USIndex : uint8_t { US_FRONT = 0, US_LEFT = 1, US_RIGHT = 2, NUM_US_SENSORS = 3 };
#define WALL_SETPOINT      25.0   // Distance to keep from a single wall until both have been in sight once (cm)
#define WALL_CLOSE_THRESH    30   // "Wall is nearby" (cm)
#define WALL_FAR_THRESH      50   // "Wall is far away" (cm)
#define FRONT_OBSTACLE_DIST  15   // Front wall trigger distance (cm)
#define EXIT_THRESHOLD      100   // Open space (cm). Open on every side = the exit, or a crossing with long arms
#define EXIT_CONFIRM_MM     700   // Drive this far with every side open before calling it the exit. Must be
                                  // longer than a corridor is wide. Needs 1.3 m clear ahead of the exit, 1 m each side
#define CROSSING_MIN_MM     200   // An open stretch shorter than this is missed echoes, not a crossing
#define JUNCTION_ENTRY_MM   200   // Drive this far into a junction before turning, so it turns near the middle (suits
                                  // 50-60 cm corridors, try 300 for 70-80 cm). Raise it if the tail clips the corridor, lower it if the nose hits the far wall
#define JUNCTION_MIN_MM     100   // A wall ahead with both sides open is a T only if they stayed open this far
                                  // (less is a missed echo at a corner). Lower it if a T in a narrow corridor gets the wrong turn
#define DEBOUNCE_COUNT        3   // Consecutive loops before a wall switch, or before an open stretch has ended
#define WALL_TRANSITION_DEBOUNCE 5 // Consecutive readings before line->wall switch

// -- PID Tuning --
// Start with Kp only (Ki=0, Kd=0). Increase Kp until oscillation,
// then back off ~20%. Add Kd to dampen overshoot. Add Ki last, small values.
#define KP_LINE           25.0
#define KI_LINE            0.1
#define KD_LINE           10.0
#define INTEGRAL_MAX_LINE 100.0   // Anti-windup clamp

#define KP_WALL           20.0
#define KI_WALL            0.05
#define KD_WALL           15.0
#define INTEGRAL_MAX_WALL  80.0

// -- Battery --
// Voltage divider: V_battery * R2/(R1+R2) = V_pin
// Read against the internal reference (not the 5 V rail, which sags in a stall),
// so the divider keeps a full pack (8.4 V -> 1.27 V) under BATT_VREF.
// Adjust DIVIDER_R1 and DIVIDER_R2 to match YOUR resistor values.
#define DIVIDER_R1          56000.0  // High-side resistor (ohms)
#define DIVIDER_R2          10000.0  // Low-side resistor (ohms)
#define BATT_VREF           1.43     // R4 internal reference (core AR_INTERNAL_VOLTAGE); spec ±5%: trim once against a meter
#define BATT_SAMPLES        8        // A4 readings averaged in each battery read
#define BATT_CHECK_MS       500      // Time between battery reads
#define BATT_LOW_READS      4        // Low reads in a row that stop the robot: 1.5-2 s, longer than a turn or stall sags the pack
#define BATT_SETTLE_US      5        // Settle after switching the reference (same as the core uses)
#define VOLTAGE_SCALE       (((DIVIDER_R1 + DIVIDER_R2) / DIVIDER_R2) * (BATT_VREF / 1023.0))
static_assert(8.4 * DIVIDER_R2 / (DIVIDER_R1 + DIVIDER_R2) < BATT_VREF, "Divider puts a full 2S pack above BATT_VREF");
#define VOLTAGE_THRESHOLD   6.8   // 3.4 V/cell: keeps VIN above the R4's 6 V minimum when a stall sags the pack

// -- Ultrasonic Filtering --
#define US_ALPHA            0.3   // EMA smoothing factor (0-1, higher = less smoothing)

// -- Stuck Detection / Watchdog --
// Monitors ultrasonic readings during active navigation. If no sensor
// changes by more than STUCK_DIST_THRESHOLD for STUCK_TIMEOUT_MS, the
// robot is assumed stuck and a recovery maneuver is attempted. When nothing
// is in range ahead, the wheel encoders are used as well (see checkStuck()).
#define STUCK_TIMEOUT_MS       3000   // No progress for this long = stuck
#define STUCK_DIST_THRESHOLD    2.0   // cm change in any sensor = "moving"
                                      // (well above ~0.5cm EMA noise floor)
#define STUCK_MAX_RETRIES         2   // Recovery attempts before error state
#define STUCK_COOLDOWN_MS      5000   // Repeated stuck within this window
                                      // increments retry counter; outside
                                      // this window resets counter to 1
#define STUCK_PID_THRESHOLD  10.0     // PID output within this of ±255 = saturated
#define TURN_TIMEOUT_MS      2000     // Turn exceeding this duration = stuck
// Wheel stall: a side driven at >= STALL_MIN_PWM with no encoder edge for
// STALL_TIMEOUT_MS is stalled. Two stalled TT motors pull 2-3 A through one
// L298N channel (rated 2 A), so this trips well before the 3 s stagnation check.
// Below STALL_MIN_PWM a stalled channel averages under ~1 A, so slower driving
// is not checked. That leaves out backing up (BACKUP_SPEED, 200 ms) but includes
// spin turns (TURN_SPEED). A turn shorter than STALL_TIMEOUT_MS can end before
// its stall is caught; the follow state after it then times the stall afresh.
#define STALL_MIN_PWM         120     // Only check sides commanded at least this hard
#define STALL_TIMEOUT_MS      300     // ~20 edges expected per side at BASE_SPEED

// -- Junction Strategy --
// See Section 6 (junctionStrategy) for maze-solving algorithm selection.
// Junctions are ignored for this long after a junction turn starts (the turn is
// included), so the robot drives out instead of seeing the same one again. Tune with
// BASE_SPEED: it should cover the turn plus about one corridor width of driving.
#define JUNCTION_COOLDOWN_MS 1500

// -- Place Network --
// The network was trained on readings this far apart (8 of them: 0.4 s, about 13 cm
// at BASE_SPEED). After changing this, run ml/train.py again.
#define PLACE_EVERY_MS       50

// -- Run Log --
// 20 bytes a row. When the log is full the oldest rows go: the end of a run explains the stop.
#define RUN_LOG_ROWS        400   // About 80 s
#define RUN_LOG_EVERY_MS    200   // A change of state adds a row at once
#define RUN_LOG_WIFI "MazeRobot"  // Network the robot opens after it has stopped. No password: the log is read-only

// -- Debug Output --
#define DEBUG_PRINT_MS      200   // Time between LINE and WALL debug lines. Odometry has its own: ENC_DEBUG_MS

// =====================================================
// SECTION 4: TYPE DEFINITIONS
//
// Three core structs power the robot:
//   PIDController - feedback control for line/wall following
//   Motor         - hardware abstraction for a single DC motor
//   Timer         - non-blocking delay replacement
// =====================================================

// --- PID Controller ---
//
// A self-contained PID (Proportional-Integral-Derivative) controller.
// Each navigation mode (line following, wall following) gets its own
// instance so they don't share state. This prevents bugs like:
//   - Integral carryover from one mode poisoning the other
//   - Derivative spikes when switching modes (prevError mismatch)
//
// TWO-LAYER ANTI-WINDUP:
//   Layer 1 (direct clamping): The integral accumulator is clamped
//     to +/- integralMax every cycle. This sets a hard ceiling on
//     how much the integral term can contribute.
//   Layer 2 (conditional integration): When the PID output is
//     saturated (hit outMin or outMax), the integral is only updated
//     if the error would REDUCE the saturation. This prevents the
//     integral from growing deeper into saturation when the robot
//     is stuck (e.g., against a wall).
//
// USAGE:
//   PIDController pid = { Kp, Ki, Kd, outMin, outMax, integralMax,
//                         0, 0, 0, false };
//   pidReset(&pid);           // Call before first use or on mode switch
//   float out = pidCompute(&pid, error);  // Call each loop iteration
//
struct PIDController {
  // Configuration (set once at initialization, tune as needed)
  float Kp, Ki, Kd;      // Proportional, Integral, Derivative gains
  float outMin, outMax;   // Output clamp range (e.g., -255 to 255)
  float integralMax;      // Max absolute value for integral accumulator

  // State (managed internally by pidReset/pidCompute)
  float integral;         // Running integral sum (accumulated error * dt)
  float prevError;        // Error from previous iteration (for derivative)
  unsigned long lastTime; // Timestamp of last computation (ms)
  bool initialized;       // False until first pidCompute() call
};

// pidReset: Clear all PID state. Call this when:
//   - Switching between navigation modes
//   - Switching which wall to follow (resets integral to prevent overshoot)
//   - The robot has been stopped and is resuming
void pidReset(PIDController* pid) {
  pid->integral = 0.0;
  pid->prevError = 0.0;
  pid->lastTime = millis();
  pid->initialized = false;
}

// pidCompute: Calculate PID output given the current error.
//
// Parameters:
//   pid   - pointer to the PID controller instance
//   error - current error (setpoint - measurement, or measurement - setpoint
//           depending on your convention; be consistent)
//
// Returns:
//   Control output, clamped to [outMin, outMax].
//
// On the FIRST call after reset, only the P term is used. This avoids
// a derivative spike from (error - 0) / dt when prevError hasn't been set.
//
// If less than 1ms has elapsed since the last call, only the P term is
// returned to avoid division-by-nearly-zero in the derivative calculation.
float pidCompute(PIDController* pid, float error) {
  unsigned long now = millis();

  // First call after reset: use P-only to avoid derivative spike
  if (!pid->initialized) {
    pid->lastTime = now;
    pid->prevError = error;
    pid->initialized = true;
    return constrain(pid->Kp * error, pid->outMin, pid->outMax);
  }

  // Calculate time delta in seconds
  float dt = (now - pid->lastTime) / 1000.0;
  if (dt <= 0.001) {
    // Less than 1ms elapsed - too short for a meaningful derivative.
    // This can happen if loop() runs faster than 1ms.
    return constrain(pid->Kp * error, pid->outMin, pid->outMax);
  }

  // P term: proportional to current error
  float pTerm = pid->Kp * error;

  // I term: integral of error over time (anti-windup layer 1: direct clamp)
  float newIntegral = pid->integral + error * dt;
  newIntegral = constrain(newIntegral, -pid->integralMax, pid->integralMax);
  float iTerm = pid->Ki * newIntegral;

  // D term: rate of change of error
  float dTerm = pid->Kd * (error - pid->prevError) / dt;

  // Sum all terms
  float output = pTerm + iTerm + dTerm;

  // Anti-windup layer 2: conditional integration.
  // If output is saturated, only allow the integral to change if it
  // would move AWAY from saturation (i.e., the error has reversed).
  if (output > pid->outMax) {
    output = pid->outMax;
    if (error < 0) pid->integral = newIntegral;  // Error reversed: allow shrink
    // else: error is still pushing into saturation, don't grow integral
  } else if (output < pid->outMin) {
    output = pid->outMin;
    if (error > 0) pid->integral = newIntegral;  // Error reversed: allow shrink
  } else {
    pid->integral = newIntegral;  // Normal operation: commit integral
  }

  pid->prevError = error;
  pid->lastTime = now;
  return output;
}

// --- Motor ---
//
// Represents a single DC motor connected to one channel of an L298N
// H-bridge driver. Each motor has:
//   - enablePin: PWM output controlling speed (0-255)
//   - in1Bit/in2Bit: direction control on the MCP23008 (see truth table below)
//   - trim: per-motor speed offset for physical calibration
//
// L298N DIRECTION TRUTH TABLE:
//   IN1=HIGH, IN2=LOW  -> Forward
//   IN1=LOW,  IN2=HIGH -> Backward
//   IN1=LOW,  IN2=LOW  -> Coast (motor free-spins)
//   IN1=HIGH, IN2=HIGH -> Short brake (motor resists rotation)
//
struct Motor {
  uint8_t enablePin;  // PWM pin for speed control
  uint8_t in1Bit;     // Direction 1: MCP23008 GPIO bit
  uint8_t in2Bit;     // Direction 2: MCP23008 GPIO bit
  uint8_t side;       // 0 = left, 1 = right (index into sideDir[])
  int8_t trim;        // Speed offset (-30 to +30) to compensate for
                      // physical differences between motors. If robot
                      // drifts right, increase left motor trims.
};

// --- MCP23008 direction outputs ---
// expOut shadows the output latch, so unchanged directions cost no bus
// traffic at all.
uint8_t expOut = 0;
bool expOk = false;
volatile int8_t sideDir[NUM_MOTORS] = {0, 0};  // Direction each side counts in (+1/-1), 0 once it has stopped rolling; read by the encoder ISRs
int16_t sidePwm[NUM_MOTORS] = {0, 0};          // PWM actually written per side, negative = reverse; read by the stall check and the run log

bool i2cWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  Wire1.write(val);
  return Wire1.endTransmission() == 0;
}

// expSetDirs: write the direction bits, then make GP0-GP7 outputs. IODIR goes along because an
// expander that lost its 3.3 V restarts with all pins as inputs, but still answers.
bool expSetDirs(uint8_t bits) {
  return i2cWriteReg(EXP_ADDR, EXP_REG_OLAT, bits) && i2cWriteReg(EXP_ADDR, EXP_REG_IODIR, 0x00);
}

// i2cPull: pull a Qwiic line low, or let it go. Never drive it high: the lines are level-shifted.
void i2cPull(uint8_t pin, bool low) {
  digitalWrite(pin, LOW);
  pinMode(pin, low ? OUTPUT : INPUT_PULLUP);
  delayMicroseconds(I2C_FREE_STEP_US);
}

// i2cStart: start Wire1, and free the data line first if a chip holds it low. The gyro does that when the UNO
// is reset, or noise adds a clock pulse, in the middle of a reading. The core only reports a busy bus then.
// Every pulse ends in a STOP, because the gyro's next bit can pull the line low again.
// Returns true if the line was held and is free now. Uses no new interrupts (core 1.5.3 keeps those of the first begin()).
bool i2cStart() {
  bool held = digitalRead(WIRE1_SDA_PIN) == LOW;   // Read first: end() lets go of both lines, which can be all it takes
  Wire1.end();
  for (uint8_t i = 0; i < I2C_FREE_CLOCKS && digitalRead(WIRE1_SDA_PIN) == LOW; i++) {
    i2cPull(WIRE1_SCL_PIN, true);
    i2cPull(WIRE1_SDA_PIN, true);
    i2cPull(WIRE1_SCL_PIN, false);
    i2cPull(WIRE1_SDA_PIN, false);
  }
  bool freed = held && digitalRead(WIRE1_SDA_PIN) == HIGH;
  Wire1.begin();
  Wire1.setClock(EXP_I2C_HZ);
  Wire1.setWireTimeout(I2C_TIMEOUT_US);
  return freed;
}

// expInit: all outputs LOW (both sides coast), then GP0-GP7 as outputs.
bool expInit() {
  i2cStart();
  expOut = 0;
  expOk = expSetDirs(expOut);
  return expOk;
}

// motorDir: set both direction bits of one motor with a single latch write.
// A lost write is tried once more, because a turn commands each side only once, and
// once again if the data line was held low and could be freed.
// Returns false if that fails too. expOk then stays false, so the other side's write
// cannot hide the failure from loop(), which stops the robot.
bool motorDir(const Motor* m, bool in1, bool in2) {
  uint8_t next = expOut;
  next = in1 ? (next | (1 << m->in1Bit)) : (next & ~(1 << m->in1Bit));
  next = in2 ? (next | (1 << m->in2Bit)) : (next & ~(1 << m->in2Bit));
  if (!expOk || next == expOut) return expOk;
  expOk = expSetDirs(next) || expSetDirs(next) || (i2cStart() && expSetDirs(next));
  if (expOk) expOut = next;
  return expOk;
}

// motorInit: the PWM pin is native; direction bits live on the expander.
void motorInit(const Motor* m) {
  pinMode(m->enablePin, OUTPUT);
  analogWrite(m->enablePin, 0);
}

// motorSet: Set motor speed with a signed convention.
//   Positive speed (1 to 255)  = forward
//   Negative speed (-255 to -1) = backward
//   Zero                        = coast (free-spin stop)
//
// The trim offset is applied only to non-zero speeds (and preserves the
// original sign), so speed=0 always coasts regardless of trim.
void motorSet(const Motor* m, int speed) {
  int adjustedSpeed;
  if (speed > 0) {
    adjustedSpeed = constrain(speed + m->trim, 1, 255);
  } else if (speed < 0) {
    adjustedSpeed = constrain(speed - m->trim, -255, -1);
  } else {
    adjustedSpeed = 0;
  }

  // If the expander misses a write the direction is unknown: cut PWM
  // rather than drive with a stale direction.
  bool ok;
  if (adjustedSpeed > 0) {
    ok = motorDir(m, HIGH, LOW);
    analogWrite(m->enablePin, ok ? adjustedSpeed : 0);
    sidePwm[m->side] = ok ? adjustedSpeed : 0;
    sideDir[m->side] = 1;
  } else if (adjustedSpeed < 0) {
    ok = motorDir(m, LOW, HIGH);
    analogWrite(m->enablePin, ok ? -adjustedSpeed : 0);  // analogWrite takes positive value
    sidePwm[m->side] = ok ? adjustedSpeed : 0;
    if (speed <= -ENC_MIN_REVERSE_PWM) sideDir[m->side] = -1;
  } else {
    // Coast: both direction bits LOW, no PWM
    analogWrite(m->enablePin, 0);
    motorDir(m, LOW, LOW);
    sidePwm[m->side] = 0;   // sideDir stays: the wheels roll on (see encoderUpdate())
  }
}

// motorBrake: Active short-brake using the L298N.
// Both direction pins HIGH causes the H-bridge to short the motor
// terminals, creating electromagnetic braking. This stops the motor
// much faster than coast (motorSet with 0), which just lets it spin down.
void motorBrake(const Motor* m) {
  analogWrite(m->enablePin, motorDir(m, HIGH, HIGH) ? 255 : 0);
  sidePwm[m->side] = 0;   // Shorted brake: no supply current to stall
}

// --- Non-Blocking Timer ---
//
// Replaces delay() calls with millis()-based timing. This is critical
// because delay() blocks the entire loop - no sensor reads, no battery
// checks, no emergency stops during the delay.
//
// USAGE:
//   Timer t = { 0, 0, false };
//   timerStart(&t, 300);              // Start a 300ms timer
//   // ... in loop() ...
//   if (timerExpired(&t)) { ... }     // Check if time has elapsed
//
// The timer automatically marks itself as not running when it expires.
// timerExpired() returns true if the timer has expired OR was never started.
struct Timer {
  unsigned long duration;   // How long the timer runs (ms)
  unsigned long startTime;  // When the timer was started (millis())
  bool running;             // True while counting down
};

// timerStart: Begin a countdown of durationMs milliseconds.
void timerStart(Timer* t, unsigned long durationMs) {
  t->duration = durationMs;
  t->startTime = millis();
  t->running = true;
}

// timerExpired: Check if the timer's duration has elapsed.
// Returns true if expired or if the timer was never started.
// Automatically sets running=false on expiration.
bool timerExpired(Timer* t) {
  if (!t->running) return true;  // Not running = "done"
  if (millis() - t->startTime >= t->duration) {
    t->running = false;
    return true;
  }
  return false;
}

// timerRunning: Check if the timer is currently counting down.
bool timerRunning(Timer* t) {
  return t->running;
}

// =====================================================
// SECTION 5: STATE MACHINE
//
// The robot's behavior is governed by a finite state machine (FSM).
// Each state represents a distinct operating mode. Transitions
// between states happen based on sensor readings and timer events.
//
// Key design principle: EVERY state returns quickly from loop().
// No state ever blocks. Long-duration actions (turns, pauses) use
// the Timer struct and check for completion each loop iteration.
// This ensures sensors are always being read and the battery is
// always being checked, even mid-maneuver.
//
// STATE DESCRIPTIONS:
//   LINE_FOLLOWING - PID tracks the black tape using IR sensors.
//                    Transitions to MODE_SWITCH when tape disappears
//                    and walls are detected (overlap zone).
//
//   MODE_SWITCH    - Brief non-blocking pause (MODE_SWITCH_PAUSE ms)
//                    while transitioning from line to wall mode.
//                    Resets wall PID, updates LEDs. Transitions to
//                    WALL_FOLLOWING when timer expires.
//
//   WALL_FOLLOWING - PID maintains distance from the nearest wall.
//                    Handles junction detection, wall switching, and
//                    speed adjustment. Transitions to BACKING_UP or
//                    TURNING on obstacles/junctions, or EXIT_FOUND
//                    when all sensors read open space.
//
//   BACKING_UP     - Robot reverses for BACKUP_DURATION ms before
//                    a turn. Needed because the robot may be too
//                    close to a front wall to turn in place.
//                    Transitions to TURNING when timer expires.
//
//   TURNING        - Robot spins in place until the gyro has measured the
//                    angle, then waits until it is still. Without a gyro
//                    it spins for TURN_90_DURATION ms (see turnDone()).
//                    Transitions to returnState (usually WALL_FOLLOWING).
//
//   ERROR_STATE    - Motors stopped, error LED on. Currently requires
//                    a hardware reset to recover. Could be extended
//                    with a timed retry (e.g., re-check battery after
//                    5 seconds).
//
//   EXIT_FOUND     - Maze solved. Motors stopped, victory LED blink.
//                    Terminal state.
// =====================================================

enum RobotState : uint8_t {
  STATE_LINE_FOLLOWING,   // Following black tape with IR sensors
  STATE_WALL_FOLLOWING,   // Following walls with ultrasonic sensors
  STATE_TURNING,          // Non-blocking spin turn in progress
  STATE_BACKING_UP,       // Non-blocking reverse before a turn
  STATE_MODE_SWITCH,      // Pause between line -> wall transition
  STATE_ERROR,            // Fault detected, motors stopped
  STATE_EXIT_FOUND        // Maze solved, robot stopped
};
static_assert(sizeof(STATE_NAMES) / sizeof(STATE_NAMES[0]) == STATE_EXIT_FOUND + 1, "RunLog.h: STATE_NAMES must match RobotState");

// Direction for spin turns (used by startTurn/startBackupAndTurn)
enum TurnDir : uint8_t { TURN_LEFT, TURN_RIGHT };

// Junction-handling strategy for wall maze navigation.
// Controls which direction the robot turns at T-junctions, four-way
// intersections and openings on one side. See Section 6 for the active strategy selection.
enum JunctionStrategy : uint8_t {
  STRATEGY_LEFT_WALL,    // Always turn left (left-wall following), also where only the left side opens
  STRATEGY_RIGHT_WALL,   // Always turn right (right-wall following), also where only the right side opens
  STRATEGY_ALTERNATING,  // Alternate left/right at each junction. Passes openings on one side
  STRATEGY_RANDOM        // Random turn direction (seeded from floating pin). Passes openings on one side
};

// =====================================================
// SECTION 6: GLOBAL INSTANCES
//
// All runtime objects are declared here. Each motor, sensor,
// and PID controller is initialized with values from the
// calibration constants in Section 3.
// =====================================================

// --- Motors ---
// One L298N channel per side; each channel drives that side's
// two motors in parallel (skid-steer).
// The trim offsets come from the TRIM_* calibration constants.
Motor motorL = { PIN_ENB, EXP_IN3, EXP_IN4, 0, TRIM_LEFT };    // Left side
Motor motorR = { PIN_ENA, EXP_IN1, EXP_IN2, 1, TRIM_RIGHT };   // Right side
Motor* allMotors[] = { &motorL, &motorR };                      // Array for batch ops

// --- Wheel encoders ---
// The slot disks give no direction, so each ISR adds the direction its side was
// last driven (sideDir, see motorSet()) at the moment of the edge. After a stop that goes on until
// the wheels have stopped rolling (see encoderUpdate()).
// shortcut: a reversal counts the new direction at once, though the wheels still roll the old
// way for a moment (16-22 mm short in the simulator); quadrature encoders if that matters.
const uint8_t encPins[4] = { PIN_ENC_LF, PIN_ENC_LR, PIN_ENC_RF, PIN_ENC_RR };
volatile int32_t encCount[4] = {0, 0, 0, 0};  // Signed running total per wheel
volatile uint16_t encEdges[NUM_MOTORS] = {0, 0};  // Unsigned edge count per side, for the stall check (wraps; only change matters)
void encIsrLF() { encCount[0] += sideDir[0]; encEdges[0]++; }
void encIsrLR() { encCount[1] += sideDir[0]; encEdges[0]++; }
void encIsrRF() { encCount[2] += sideDir[1]; encEdges[1]++; }
void encIsrRR() { encCount[3] += sideDir[1]; encEdges[1]++; }
void (* const encIsrs[4])() = { encIsrLF, encIsrLR, encIsrRF, encIsrRR };

int32_t odomTicks[NUM_MOTORS] = {0, 0};      // Signed ticks per side (mean of front and rear wheel)
                                             // Rebuilt from encCount every window: don't write it; measure distance as the difference of two readings
float odomSpeedMmS[NUM_MOTORS] = {0, 0};     // Signed speed per side, mm/s
const float MM_PER_TICK = PI * WHEEL_DIAMETER_MM / ENC_SLOTS_PER_REV;

// --- Status display ---
// The six status indicators are 2x4 blocks on the onboard LED matrix.
ArduinoLEDMatrix matrix;
uint8_t ledFrame[8][12];
bool statusOn[NUM_STATUS_LEDS];

// setLed: turn status indicator `led` (LED_*) on or off; redraws only on change.
void setLed(uint8_t led, bool on) {
  if (led >= NUM_STATUS_LEDS || statusOn[led] == on) return;
  statusOn[led] = on;
  for (uint8_t r = 2; r < 6; r++) {
    ledFrame[r][2 * led] = on;
    ledFrame[r][2 * led + 1] = on;
  }
  matrix.renderBitmap(ledFrame, 8, 12);
}

// --- Ultrasonic Sensors ---
// NewPing handles the trigger/echo pulse timing internally.
// ping_cm() returns distance in cm, or 0 if no echo received.
NewPing sonarFront(PIN_TRIG_FRONT, PIN_ECHO_FRONT, MAX_DISTANCE);
NewPing sonarLeft(PIN_TRIG_LEFT, PIN_ECHO_LEFT, MAX_DISTANCE);
NewPing sonarRight(PIN_TRIG_RIGHT, PIN_ECHO_RIGHT, MAX_DISTANCE);

// --- PID Controllers ---
// Separate instances for line and wall modes. This prevents the
// integral and derivative state from one mode leaking into the other.
// Format: { Kp, Ki, Kd, outMin, outMax, integralMax,
//           integral, prevError, lastTime, initialized }
PIDController pidLine = {
  KP_LINE, KI_LINE, KD_LINE,
  -255.0, 255.0, INTEGRAL_MAX_LINE,
  0, 0, 0, false
};
PIDController pidWall = {
  KP_WALL, KI_WALL, KD_WALL,
  -255.0, 255.0, INTEGRAL_MAX_WALL,
  0, 0, 0, false
};

// --- State Machine ---
RobotState currentState = STATE_LINE_FOLLOWING;  // Start in line mode
Timer stateTimer = { 0, 0, false };              // Shared timer for timed states
                                                  // INVARIANT: only one timed state
                                                  // (BACKING_UP, TURNING, MODE_SWITCH)
                                                  // is active at a time by FSM design

// --- Turn Management ---
// When a turn or backup is initiated, these track what turn to perform
// and which state to return to after the maneuver completes.
TurnDir pendingTurn;        // Direction of the next/current turn
RobotState returnState;     // State to resume after turn completes
unsigned long pendingTurnDuration = TURN_90_DURATION;  // Duration for the next turn

// --- Gyro Turns ---
bool gyroOk = false;                // It answered at startup and nothing has gone wrong with it since
float gyroRest = 0;                 // What it reads standing still, deg/s
float turnTarget = 90;              // Degrees to turn
float turnAngle = 0;                // Degrees turned so far, in the direction of the turn
float turnRate = 0;                 // deg/s at the last reading, in the direction of the turn
unsigned long turnReadUs = 0;       // micros() of the last reading
bool turnRollingOn = false;         // The motors are off, the robot still swings round
float stopAngle = 0, stopRate = 0;  // turnAngle and turnRate when they were switched off
float turnCoastS = TURN_COAST_MS / 1000.0;  // Rolling on, learned from the last turn
bool gyroProven = false;            // A turn has ended at its measured angle, so the gyro works and GYRO_SIGN is right
float swing = 0;                    // Degrees the nose has swung to the left since the last turn (see gyroSwing())

// --- Junction Strategy ---
// Controls turn direction at T-junctions, four-ways and side openings.
// Change junctionStrategy to experiment with different solving algorithms.
// See JunctionStrategy enum in Section 5 for options.
JunctionStrategy junctionStrategy = STRATEGY_LEFT_WALL;
uint8_t junctionCount = 0;  // Junction counter for STRATEGY_ALTERNATING
int32_t junctionTicks = 0;                 // Sum of odomTicks[] where the robot entered the junction
Timer junctionCooldown = { 0, 0, false };  // Ignores junctions just after a junction turn
float openMm = 0;                          // Length of the last stretch driven with every side open (see isExitFound())
uint8_t closedLoops = DEBOUNCE_COUNT;      // Loops since every side was last open; DEBOUNCE_COUNT = not in an open stretch

// --- IR Calibration State ---
// Populated by calibrateIRSensors() at startup. If auto-calibration fails,
// all arrays are loaded with IR_DEFAULT_* values and irCalibrated stays false.
int  irLineThresh[NUM_IR_SENSORS];      // Per-sensor line detection threshold
int  irNoLineThresh[NUM_IR_SENSORS];    // Per-sensor "no line" threshold
bool irHighOnLine = IR_DEFAULT_HIGH_ON_LINE;  // Polarity (runtime)
bool irCalibrated = false;              // Whether auto-cal succeeded

// --- Sensor Data ---
// Updated every loop iteration by readIRSensors() and readUltrasonicSensors().
int irRaw[NUM_IR_SENSORS];               // Raw analog readings (0-1023) from IR sensors
bool irOnLine[NUM_IR_SENSORS];           // Processed: true if sensor i detects the line
float dist[NUM_US_SENSORS] = { MAX_DISTANCE, MAX_DISTANCE, MAX_DISTANCE }; // Ultrasonic distances indexed by USIndex (cm)
float distFiltered[NUM_US_SENSORS] = { MAX_DISTANCE, MAX_DISTANCE, MAX_DISTANCE }; // EMA-smoothed distances
float lastPidOutput = 0;            // Last PID output (line or wall), for stuck detection
int8_t lineSide = 0;                // Where the line was last seen: 1 = far right, -1 = far left, 0 = neither, or searched already
bool lineInSight = false;           // The last reading in line mode saw the line
int8_t lineSearch = 0;              // 1 = spinning to that side to find it, -1 = spinning back, 0 = not searching

// --- Wall Following State ---
bool followRightWall = true; // Which wall is the near one (true=right, false=left). followWall() Step 2 falls back on it
int wallSwitchCounter = 0;   // Debounce counter for wall switching
int wallTransitionCounter = 0; // Debounce counter for line->wall transition

// --- Place Network State ---
// Advice only: nothing may steer or turn by it until it has proved itself on the robot.
uint8_t placeReads[PLACE_READS][NUM_US_SENSORS];  // Last distances, oldest first (cm)
uint8_t placeCount = 0;                           // How many of them are filled in
unsigned long placeReadAt = 0;                    // millis() of the newest one
MazePlace placeGuess = PLACE_UNKNOWN;

// --- Run Log ---
LogRow logRows[RUN_LOG_ROWS];   // Row n is at n % RUN_LOG_ROWS
uint32_t logCount = 0;          // Rows ever written
RunStats runStats = {};
const char* stopReason = "";
char logText[512];              // Where the log is turned into text. Too big for the 1 KB stack

// =====================================================
// SECTION 7: DRIVE HELPERS
//
// High-level drive functions that coordinate all four motors.
// The robot uses skid-steer (tank drive): left and right sides
// are controlled independently. Turning is achieved by running
// the sides at different speeds or opposite directions.
// =====================================================

// driveTank: Set left and right side speeds independently.
//   leftSpeed/rightSpeed: -255 (full reverse) to +255 (full forward)
//   Examples:
//     driveTank(150, 150)   -> drive straight forward
//     driveTank(-180, 180)  -> spin left in place
//     driveTank(100, 50)    -> gentle right curve
//     driveTank(-100, -100) -> drive straight backward
void driveTank(int leftSpeed, int rightSpeed) {
  motorSet(&motorL, leftSpeed);
  motorSet(&motorR, rightSpeed);
}

// driveStop: Coast all motors (free-spin to a stop).
// Use this for normal stops where gradual deceleration is fine.
void driveStop() {
  for (int i = 0; i < NUM_MOTORS; i++) motorSet(allMotors[i], 0);
}

// driveBrake: Active electromagnetic braking on all motors.
// Use this when you need the robot to stop quickly (e.g., before
// hitting a wall). The L298N shorts the motor terminals, creating
// back-EMF resistance. Much faster stop than driveStop().
void driveBrake() {
  for (int i = 0; i < NUM_MOTORS; i++) motorBrake(allMotors[i]);
}

// getJunctionTurn: Decide which direction to turn at a junction based on
// the active junctionStrategy. Called from followWall() at a T-junction, a
// four-way, or an opening on the side that a left- or right-hand rule turns to.
TurnDir getJunctionTurn() {
  junctionCount++;
  TurnDir dir;
  switch (junctionStrategy) {
    case STRATEGY_RIGHT_WALL:
      dir = TURN_RIGHT;
      break;
    case STRATEGY_ALTERNATING:
      dir = (junctionCount % 2 == 1) ? TURN_LEFT : TURN_RIGHT;
      break;
    case STRATEGY_RANDOM:
      dir = random(2) ? TURN_LEFT : TURN_RIGHT;
      break;
    case STRATEGY_LEFT_WALL:
    default:
      dir = TURN_LEFT;
      break;
  }
  DEBUG_PRINTF("Junction #%d -> %s\n", (int)junctionCount,
               dir == TURN_LEFT ? "LEFT" : "RIGHT");
  return dir;
}

// startTurn: Begin a non-blocking spin turn.
//
// The robot spins in place by running left and right sides in
// opposite directions at TURN_SPEED. A timer is started for
// the given duration (defaults to TURN_90_DURATION). Callers can
// pass a different duration for non-90° turns (e.g. 180° U-turns).
// With a gyro the duration only sets the angle: 90° for each TURN_90_DURATION.
// The main loop checks turnDone() each iteration and
// transitions to afterState when the turn completes.
//
// Parameters:
//   dir        - TURN_LEFT or TURN_RIGHT
//   afterState - state to transition to when the turn finishes
//                (usually STATE_WALL_FOLLOWING)
//   duration   - turn time in ms (default: TURN_90_DURATION)
void startTurn(TurnDir dir, RobotState afterState, unsigned long duration = TURN_90_DURATION) {
  runStats.turns++;
  pendingTurn = dir;
  returnState = afterState;
  openMm = 0;  // What was open before the turn says nothing about the new direction
  lineSide = 0;  // Nor does the side the line was on
  lineSearch = 0;
  lineInSight = false;
  closedLoops = DEBOUNCE_COUNT;
  junctionTicks = odomTicks[0] + odomTicks[1];

  // Spin: one side forward, other side backward
  if (dir == TURN_LEFT) {
    driveTank(-TURN_SPEED, TURN_SPEED);   // Left side back, right side forward
  } else {
    driveTank(TURN_SPEED, -TURN_SPEED);   // Left side forward, right side back
  }
  timerStart(&stateTimer, duration);
  currentState = STATE_TURNING;

  turnTarget = 90.0f * duration / TURN_90_DURATION;
  turnAngle = turnRate = 0;
  turnRollingOn = false;
  // Every time, because a gyro that lost its 3.3 V for a moment is asleep: it still answers, but reads 0
  if (gyroOk && !gyroWake() && !gyroWake()) gyroGiveUp("it does not answer");
  turnReadUs = micros();

  DEBUG_PRINTF("Turn %s\n", dir == TURN_LEFT ? "LEFT" : "RIGHT");
}

// startBackupAndTurn: Reverse briefly, then turn.
//
// When the robot detects a front obstacle too close to turn in place,
// it first backs up for BACKUP_DURATION ms, then initiates a spin turn.
// The state machine handles this as a two-step sequence:
//   STATE_BACKING_UP -> (timer expires) -> startTurn() -> STATE_TURNING
//
// Parameters:
//   dir        - direction to turn after backing up
//   afterState - state to resume after the full maneuver
void startBackupAndTurn(TurnDir dir, RobotState afterState, unsigned long turnDuration = TURN_90_DURATION) {
  pendingTurn = dir;
  returnState = afterState;
  pendingTurnDuration = turnDuration;
  driveTank(-BACKUP_SPEED, -BACKUP_SPEED);  // Reverse at backup speed
  timerStart(&stateTimer, BACKUP_DURATION);
  currentState = STATE_BACKING_UP;
}

// =====================================================
// SECTION 8: SENSOR FUNCTIONS
//
// These functions read raw sensor data and convert it into
// usable values for the navigation algorithms.
//
// Called every loop() iteration, even during turns and pauses,
// because the state machine is non-blocking.
// =====================================================

// readIRSensors: Read all IR sensors and determine which ones see the line.
//
// Populates two arrays:
//   irRaw[0..3]    - raw analog values (0-1023)
//   irOnLine[0..3] - boolean: true if that sensor detects the line
//
// Uses per-sensor thresholds from irLineThresh[] and runtime polarity
// from irHighOnLine, both set by calibrateIRSensors() at startup.
void readIRSensors() {
  static const int irPins[] = { PIN_IR1, PIN_IR2, PIN_IR3, PIN_IR4 };
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    irRaw[i] = analogRead(irPins[i]);
    if (irHighOnLine) {
      irOnLine[i] = (irRaw[i] >= irLineThresh[i]);
    } else {
      irOnLine[i] = (irRaw[i] <= irLineThresh[i]);
    }
  }
}

// readUltrasonicSensors: Read ultrasonic sensors with front-priority scheduling.
//
// Reads TWO sensors per call (~60ms): the front sensor every time, plus
// one side sensor alternating left/right. This halves front-obstacle
// detection latency compared to a simple round-robin.
//
// Populates dist[] and distFiltered[] indexed by USIndex.
//
// NewPing's ping_cm() returns 0 when no echo is received (object
// is beyond MAX_DISTANCE or sensor error). We map 0 -> MAX_DISTANCE
// so the navigation code treats "no echo" as "far away" rather
// than "zero distance" (which would look like a wall touching the sensor).
void readUltrasonicSensors() {
  // Read two sensors per call: FRONT every time (halves obstacle-detection
  // latency from ~90ms to ~60ms), plus one side sensor alternating L/R.
  // TRADEOFF: ~60ms blocking per loop() vs ~30ms with single-sensor round-robin.
  // Revert to single-read if loop timing budget is too tight.
  static uint8_t sideIndex = US_LEFT;  // alternates between US_LEFT and US_RIGHT
  static NewPing* const sonars[] = { &sonarFront, &sonarLeft, &sonarRight };

  // Always read front sensor first
  float raw = sonars[US_FRONT]->ping_cm();
  dist[US_FRONT] = (raw == 0) ? MAX_DISTANCE : raw;
  distFiltered[US_FRONT] = US_ALPHA * dist[US_FRONT]
                          + (1.0 - US_ALPHA) * distFiltered[US_FRONT];

  // Then read alternating side sensor
  raw = sonars[sideIndex]->ping_cm();
  dist[sideIndex] = (raw == 0) ? MAX_DISTANCE : raw;
  distFiltered[sideIndex] = US_ALPHA * dist[sideIndex]
                           + (1.0 - US_ALPHA) * distFiltered[sideIndex];

  sideIndex = (sideIndex == US_LEFT) ? US_RIGHT : US_LEFT;
}

// gyroWake: wake the gyro and set it up. False if it does not answer.
bool gyroWake() {
  return i2cWriteReg(GYRO_ADDR, GYRO_REG_POWER, GYRO_AWAKE) && i2cWriteReg(GYRO_ADDR, GYRO_REG_FILTER, GYRO_FILTER_40) &&
         i2cWriteReg(GYRO_ADDR, GYRO_REG_RANGE, GYRO_RANGE_1000);
}

// gyroGiveUp: turns are timed and only the walls steer for the rest of the run. The robot drives on.
void gyroGiveUp(const char* why) {
  gyroOk = false;
  DEBUG_PRINT("GYRO off, turns are timed: ");
  DEBUG_PRINTLN(why);
}

// gyroRead: the turn rate in deg/s, positive to the left. A lost reading is tried once more.
bool gyroRead(float* dps) {
  for (uint8_t tries = 0; tries < 2; tries++) {
    Wire1.beginTransmission(GYRO_ADDR);
    Wire1.write(GYRO_REG_RATE_Z);
    if (Wire1.endTransmission() != 0 || Wire1.requestFrom(GYRO_ADDR, 2) != 2) continue;
    uint8_t high = Wire1.read(), low = Wire1.read();
    *dps = GYRO_SIGN * (int16_t)(high << 8 | low) / GYRO_LSB_PER_DPS;
    return true;
  }
  return false;
}

// gyroSampleRest: call again and again while the robot stands still. gyroRest is the mean of all readings.
void gyroSampleRest() {
  static float sum = 0, low = 0, high = 0;
  static uint16_t count = 0;
  float rate;
  if (!gyroOk) return;
  if (!gyroRead(&rate)) {
    gyroGiveUp("it does not answer");
    return;
  }
  if (count == 0 || rate < low) low = rate;
  if (count == 0 || rate > high) high = rate;
  sum += rate;
  gyroRest = sum / ++count;
  if (high - low > GYRO_STILL_DPS) gyroGiveUp("the robot moved in calibration phase 1");
}

// turnDone: call every loop while turning. True once the turn is over and the motors are off.
//
// With the gyro: add up the turn rate, switch the motors off early by as much as the robot
// will roll on, then wait until it is still and note how far it really rolled, for the next turn.
// Without it, or once it fails in the turn: when the time is up.
// A turn that never gets to its angle is ended by checkStuck() (TURN_TIMEOUT_MS).
bool turnDone() {
  float rate;
  if (gyroOk && !gyroRead(&rate)) gyroGiveUp("it does not answer");
  // Asleep it reads exactly 0, which a turning robot does not
  if (gyroOk && rate == 0 && !turnRollingOn && millis() - stateTimer.startTime > TURN_MOVING_MS) gyroGiveUp("it reads 0 in a turn (restarted?)");
  if (!gyroOk) {
    if (!timerExpired(&stateTimer)) return false;
    driveStop();
    return true;
  }

  unsigned long now = micros();
  float seconds = (now - turnReadUs) / 1e6f;
  turnReadUs = now;
  rate = (pendingTurn == TURN_LEFT) ? rate - gyroRest : gyroRest - rate;
  turnAngle += (turnRate + rate) / 2 * seconds;
  turnRate = rate;

  if (!turnRollingOn) {
    // The next look is a loop away, so stop now if that is nearer to the right moment
    if (turnAngle + rate * (turnCoastS + seconds / 2) < turnTarget) return false;
    driveStop();
    turnRollingOn = true;
    stopAngle = turnAngle;
    stopRate = rate;
    return false;
  }
  if (rate > TURN_SETTLED_DPS) return false;
  if (stopRate > TURN_SETTLED_DPS) {
    float rolled = turnAngle + rate * turnCoastS - stopAngle;  // with the little still to come
    turnCoastS = constrain(rolled / stopRate, 0.0f, 2 * TURN_COAST_MS / 1000.0f);
  }
  // The junction cooldown allows for a timed turn: what this one took longer must not shorten the drive out
  junctionCooldown.startTime += millis() - stateTimer.startTime - stateTimer.duration;
  gyroProven = true;
  swing = 0;
  DEBUG_PRINTF("Turned %d of %d deg, rolls on %d ms\n", (int)turnAngle, (int)turnTarget, (int)(turnCoastS * 1000));
  return true;
}

// gyroSwing: call every loop while following walls. Returns how far the nose has swung to the left since the last turn,
// in degrees, slowly forgotten. 0 without a gyro and until one has measured a whole turn, because a gyro mounted upside
// down would steer the robot into the wall. After a lost reading it starts again from 0; the next turn finds out if the gyro is gone.
float gyroSwing() {
  static float lastRate = 0;
  static unsigned int same = 0;
  float rate;
  if (!gyroOk || !gyroProven || !gyroRead(&rate)) return swing = 0;
  same = (rate == lastRate) ? same + 1 : 1;
  lastRate = rate;
  if (rate == 0) rate = gyroRest;  // Exactly 0 is a gyro that restarted and is asleep: no swing. The next turn wakes it
  unsigned long now = micros();
  float seconds = (now - turnReadUs) / 1e6f;
  turnReadUs = now;
  if (seconds > GYRO_GAP_MS / 1000.0f || same >= GYRO_SAME_READS) return swing = 0;
  swing = (swing + (rate - gyroRest) * seconds) * (1 - seconds / GYRO_FORGET_S);
  return swing;
}

// updatePlace: every PLACE_EVERY_MS while wall following, note the distances and
// ask the network where the robot is. Any other state empties the notes, because
// after a turn the old distances belong to other walls.
void updatePlace() {
  MazePlace before = placeGuess;
  if (currentState != STATE_WALL_FOLLOWING) {
    placeCount = 0;
    placeGuess = PLACE_UNKNOWN;
    return;
  }
  if (placeCount > 0 && millis() - placeReadAt < PLACE_EVERY_MS) return;
  placeReadAt = millis();
  memmove(placeReads[0], placeReads[1], sizeof(placeReads) - sizeof(placeReads[0]));
  for (uint8_t i = 0; i < NUM_US_SENSORS; i++) placeReads[PLACE_READS - 1][i] = (uint8_t)dist[i];
  if (placeCount < PLACE_READS) placeCount++;
  if (placeCount == PLACE_READS) placeGuess = placeOf(placeReads);
  if (placeGuess != before) { DEBUG_PRINT("PLACE "); DEBUG_PRINTLN(PLACE_NAMES[placeGuess]); }
}

// lineCount: Return how many of the 4 IR sensors currently detect the line.
// Useful for detecting intersections (3-4 sensors) or line loss (0 sensors).
int lineCount() {
  int count = 0;
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    if (irOnLine[i]) count++;
  }
  return count;
}

// linePosition: Calculate the weighted centroid position of the line.
//
// Returns a float from 0.0 (line is hard left) to 3.0 (line is hard right).
// The center position is 1.5 (line is between sensors 1 and 2).
// Returns -1.0 if NO sensors detect the line (line lost).
//
// The weighting uses the raw analog intensity: a sensor that is squarely
// over the line contributes more weight than one at the edge. This gives
// sub-sensor-spacing resolution for smooth PID tracking.
//
// Example with irHighOnLine=true:
//   irRaw = [50, 800, 900, 50]  -> sensors 1,2 see the line
//   position = (0*0 + 800*1 + 900*2 + 0*3) / (0+800+900+0) = 2600/1700 = 1.53
//   Error = 1.53 - 1.5 = +0.03 (very slightly right of center)
float linePosition() {
  float weightedSum = 0;
  float totalWeight = 0;
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    // Weight = raw intensity for on-line sensors, 0 for off-line sensors.
    // If irHighOnLine=false, we invert the raw value so higher = more line.
    float weight = irOnLine[i] ? (float)(irHighOnLine ? irRaw[i] : 1023 - irRaw[i]) : 0.0;
    weightedSum += weight * i;   // Multiply by sensor index (0,1,2,3)
    totalWeight += weight;
  }
  if (totalWeight < 1.0) return -1.0;  // No line detected
  return weightedSum / totalWeight;
}

// calibrateIRSensors: Auto-calibrate IR thresholds at startup.
//
// Two-phase blocking routine (runs once in setup()):
//   Phase 1 (0 to IR_CAL_SETTLE_MS): Robot sits centered ON the line, so
//     the tape is under one or both middle sensors.
//     Samples all sensors at IR_CAL_SAMPLE_INTERVAL, tracks min/max,
//     accumulates initial averages for polarity detection, and
//     measures what the gyro reads at rest.
//     LINE LED blinks fast to indicate "hold still on line."
//   Phase 2 (IR_CAL_SETTLE_MS to IR_CAL_DURATION_MS): User sweeps the
//     robot left and right so every sensor crosses the tape, and ends
//     back on the line. Continues tracking min/max.
//     LINE LED solid ON to indicate "sweep now."
//
// After sampling, validates that each sensor's range >= IR_CAL_MIN_RANGE.
// If any sensor fails, falls back to IR_DEFAULT_* for ALL sensors and
// blinks the ERROR LED 3 times as a visual warning.
//
// Polarity detection: irHighOnLine = true if the phase 1 averages are high
// under the middle sensors, which are the ones on the tape (see the vote below).
//
// Threshold computation:
//   irLineThresh[i]  = min + 50% of range (midpoint)
//   irNoLineThresh[i] = min + 25% of range (high-on-line)
//                     or max - 25% of range (low-on-line)
void calibrateIRSensors() {
  static const int irPins[] = { PIN_IR1, PIN_IR2, PIN_IR3, PIN_IR4 };

  int irMin[NUM_IR_SENSORS];
  int irMax[NUM_IR_SENSORS];
  long irInitialSum[NUM_IR_SENSORS];
  int initialCount = 0;

  // Initialize min/max/sum
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    int val = analogRead(irPins[i]);
    irMin[i] = val;
    irMax[i] = val;
    irInitialSum[i] = 0;
  }

  DEBUG_PRINTLN("=== IR CALIBRATION ===");
  DEBUG_PRINTLN("Phase 1: Hold robot centered ON the line...");

  unsigned long calStart = millis();
  unsigned long lastSample = calStart;
  unsigned long lastBlink = calStart;
  bool phase1 = true;
  bool ledState = false;

  // Main calibration sampling loop
  while (millis() - calStart < IR_CAL_DURATION_MS) {
    unsigned long now = millis();
    unsigned long elapsed = now - calStart;

    // Phase transition
    if (phase1 && elapsed >= IR_CAL_SETTLE_MS) {
      phase1 = false;
      setLed(LED_LINE, HIGH);  // Solid ON for phase 2
      DEBUG_PRINTLN("Phase 2: Sweep left and right across the line, end on it...");
    }

    // Phase 1 LED: fast blink (100ms toggle)
    if (phase1 && (now - lastBlink >= 100)) {
      lastBlink = now;
      ledState = !ledState;
      setLed(LED_LINE, ledState ? HIGH : LOW);
    }

    // Sample at IR_CAL_SAMPLE_INTERVAL
    if (now - lastSample >= IR_CAL_SAMPLE_INTERVAL) {
      lastSample = now;
      for (int i = 0; i < NUM_IR_SENSORS; i++) {
        int val = analogRead(irPins[i]);
        if (val < irMin[i]) irMin[i] = val;
        if (val > irMax[i]) irMax[i] = val;
        if (phase1) irInitialSum[i] += val;
      }
      if (phase1) {
        initialCount++;
        gyroSampleRest();
      }
    }
  }

  setLed(LED_LINE, LOW);

  // Validate: every sensor must have sufficient range
  bool valid = true;
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    int range = irMax[i] - irMin[i];
    if (range < IR_CAL_MIN_RANGE) {
      valid = false;
      break;
    }
  }

  if (!valid) {
    // Fallback to hardcoded defaults
    DEBUG_PRINTLN("CAL FAILED: insufficient range. Using defaults.");
    irHighOnLine = IR_DEFAULT_HIGH_ON_LINE;
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      irLineThresh[i]  = IR_DEFAULT_LINE_THRESH;
      irNoLineThresh[i] = IR_DEFAULT_NO_LINE_THRESH;
    }
    irCalibrated = false;

    // Blink ERROR LED 3 times as visual warning
    for (int i = 0; i < 3; i++) {
      setLed(LED_ERROR, HIGH);
      delay(150);
      setLed(LED_ERROR, LOW);
      delay(150);
    }
    return;
  }

  // Detect polarity from the phase 1 averages. The tape sits under the middle
  // sensors and may miss the outer ones, so what matters is whether the middle
  // pair reads higher than the outer pair. Middle votes count double, so one
  // middle sensor on tape is enough, and all four on tape still works.
  int middleHigh = 0, outerHigh = 0;
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    int midpoint = (irMin[i] + irMax[i]) / 2;
    int initialAvg = (initialCount > 0) ? (int)(irInitialSum[i] / initialCount) : midpoint;
    if (initialAvg > midpoint) {
      if (i == 0 || i == NUM_IR_SENSORS - 1) outerHigh++;
      else middleHigh++;
    }
  }
  irHighOnLine = (2 * middleHigh > outerHigh);

  // Compute per-sensor thresholds
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    int range = irMax[i] - irMin[i];
    irLineThresh[i] = irMin[i] + range / 2;          // 50% = midpoint
    if (irHighOnLine) {
      irNoLineThresh[i] = irMin[i] + range / 4;      // 25% from bottom
    } else {
      irNoLineThresh[i] = irMax[i] - range / 4;      // 25% from top
    }
  }
  irCalibrated = true;

  // Debug output (integers only — keeps it portable to AVR, which lacks %f)
  DEBUG_PRINTLN("CAL OK:");
  DEBUG_PRINTF("  Polarity: %s\n", irHighOnLine ? "HIGH_ON_LINE" : "LOW_ON_LINE");
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    DEBUG_PRINTF("  IR%d: min=%d max=%d thresh=%d noLine=%d\n",
                 i, irMin[i], irMax[i], irLineThresh[i], irNoLineThresh[i]);
  }

  // Indicate success: LINE LED solid ON briefly
  setLed(LED_LINE, HIGH);
}

// =====================================================
// SECTION 9: LINE FOLLOWING
//
// Uses PID control to keep the robot centered on the black tape.
//
// The line position (0.0 to 3.0) from linePosition() is compared
// to the center setpoint (1.5). The PID output is used to create
// a speed differential between left and right motors:
//   - Positive error (line is to the right) -> increase left speed,
//     reduce right speed -> robot steers right toward the line
//   - Negative error (line is to the left) -> opposite
//
// LINE LOSS HANDLING:
//   When no sensor detects the line (linePosition returns -1.0), what the
//   sensors saw last decides:
//   - One outer sensor and not the other (the inner ones do not matter), no
//     wall beside the robot: the line bends away to that side. Spin there for
//     LINE_SEARCH_MS. If it does not turn up, spin back, because the tape may
//     just have ended.
//   - Anything else (a gap, dirt, the tape ends at the wall maze), or the
//     search is over: creep straight on.
//   The PID is NOT updated during line loss, preserving the last good
//   error state for when the line reappears.
// =====================================================

void followLine() {
  static unsigned long sightStart = 0, lastLoopAt = 0;
  static long spunMs = 0;  // Time spun to the line's side and not yet spun back
  unsigned long now = millis();
  long loopMs = now - lastLoopAt;
  lastLoopAt = now;
  float pos = linePosition();

  if (pos < 0) {
    runStats.lineLost++;
    DEBUG_PRINTLN("Line lost!");
    lastPidOutput = 0;  // No PID active; avoid false saturation detection
    if (!lineInSight) spunMs += lineSearch * loopMs;
    lineInSight = false;
    // The raw distances too, because the smoothed ones notice a wall late
    bool wallBeside = sideWallInRange() || dist[US_LEFT] < WALL_FAR_THRESH || dist[US_RIGHT] < WALL_FAR_THRESH;
    if (lineSearch == 0 && lineSide && !wallBeside) {
      lineSearch = 1;
      spunMs = 0;
    } else if (lineSearch == 1 && spunMs >= LINE_SEARCH_MS) {
      lineSearch = -1;
    } else if (lineSearch == -1 && spunMs < loopMs / 2) {  // The next look is a loop away: this is nearer to the old heading
      lineSearch = 0;
    }
    if (lineSearch) {
      int spin = lineSearch * lineSide * TURN_SPEED;
      driveTank(spin, -spin);
    } else {
      lineSide = 0;  // Searched already, or not worth it: do not start later, somewhere else
      driveTank(SLOW_SPEED, SLOW_SPEED);  // Half of SLOW_SPEED (50) may not start on a low battery
    }
    return;
  }
  if (!lineInSight) sightStart = now;
  lineInSight = true;
  if (now - sightStart >= LINE_SURE_MS) {
    lineSide = irOnLine[NUM_IR_SENSORS - 1] - irOnLine[0];
    lineSearch = 0;
  }

  // Calculate error from center position (1.5 = perfectly centered)
  // Positive error = line is to the right of center
  // Negative error = line is to the left of center
  float error = pos - 1.5;
  float output = pidCompute(&pidLine, error);
  lastPidOutput = output;

  // Apply PID output as a differential: add to left, subtract from right.
  // In differential/skid-steer drive, the robot turns toward the SLOWER side.
  // Positive output (line is right of center) -> we need to steer RIGHT:
  //   error > 0 -> Kp * error > 0 -> output > 0
  //   -> leftSpeed = BASE + output (faster)
  //   -> rightSpeed = BASE - output (slower)
  //   -> slower right side -> robot turns RIGHT toward the line
  int leftSpeed = constrain(BASE_SPEED + (int)output, LINE_MIN_SPEED, 255);
  int rightSpeed = constrain(BASE_SPEED - (int)output, LINE_MIN_SPEED, 255);
  driveTank(leftSpeed, rightSpeed);

  // Throttled debug output (avoids serial flooding)
  #ifdef DEBUG
    static unsigned long lastLinePrint = 0;
    if (millis() - lastLinePrint > DEBUG_PRINT_MS) {
      Serial.print("LINE pos="); Serial.print(pos, 1);
      Serial.print(" err=");     Serial.print(error, 1);
      Serial.print(" out=");     Serial.print(output, 0);
      Serial.print(" L=");      Serial.print(leftSpeed);
      Serial.print(" R=");      Serial.println(rightSpeed);
      lastLinePrint = millis();
    }
  #endif
}

// =====================================================
// SECTION 10: WALL FOLLOWING
//
// Uses PID control to stay in the middle of the corridor. Where only one
// wall is in sight, it keeps the distance it had in the middle.
//
// ALGORITHM FLOW (each call):
//   1. Check for junctions (T, four-way, side opening) -> turn if found
//   2. Check for front obstacle -> back up and turn if found
//   3. Note which wall is the near one (the fallback for step 2)
//   4. Adjust speed for tight corridors
//   5. Run PID on the distance from the middle, steer back what the gyro
//      says the nose has swung -> apply speed differential
//
// JUNCTION HANDLING:
//   Turn direction at junctions is determined by junctionStrategy
//   (see getJunctionTurn() in Section 7). Default is left-wall following,
//   which guarantees solving any simply-connected maze (no loops/islands).
//
// WALL SWITCHING:
//   The robot notes which wall is close while the other side is open, with
//   a debounce counter. Step 2 turns away from that wall when the side
//   readings do not show which way is open. The PID is reset on switch to
//   prevent integral carryover.
//
// PID SIGN CONVENTION:
//   error = how far the robot is left of the middle (cm)
//   Positive error -> steer right
//   -> increase left speed, decrease right speed
// =====================================================

void followWall() {

  // --- Step 1: Junction detection ---
  // A junction is open (no wall within WALL_FAR_THRESH cm) on BOTH sides:
  // a T if there is a wall ahead, a four-way if not. Both get the same turn.
  // Walls on both sides are a corridor. With one side open, the left-hand rule
  // turns left if that is the open side, and the right-hand rule turns right.
  // Otherwise Step 3 follows the remaining wall, straight past the opening.
  // The side sensors see the opening while the robot is still in the corridor, so
  // it drives JUNCTION_ENTRY_MM further in first. With every side beyond
  // EXIT_THRESHOLD it may be the exit: then it drives on until isExitFound() has
  // seen enough, or the walls come back.
  bool bothSidesOpen = (distFiltered[US_LEFT]  > WALL_FAR_THRESH &&
                        distFiltered[US_RIGHT] > WALL_FAR_THRESH);
  bool maybeExit = (closedLoops < DEBOUNCE_COUNT);
  bool leavingJunction = !timerExpired(&junctionCooldown);

  // A wall beside the robot again after an open stretch: it was a crossing with
  // long arms, and the robot has just driven across. Back into it and turn.
  // Either side will do: at a slight angle one wall comes back well before the other.
  bool wallBack = (dist[US_LEFT] < WALL_FAR_THRESH || dist[US_RIGHT] < WALL_FAR_THRESH);
  // Just after a junction turn it is only the robot driving out of that junction.
  if (wallBack && closedLoops >= DEBOUNCE_COUNT && openMm >= CROSSING_MIN_MM) {
    openMm = 0;
    if (!leavingJunction) {
      timerStart(&junctionCooldown, JUNCTION_COOLDOWN_MS);
      startBackupAndTurn(getJunctionTurn(), STATE_WALL_FOLLOWING);
      return;
    }
  }

  // The raw readings must agree: one missed echo on each side is enough to lift
  // both filtered distances past WALL_FAR_THRESH for several loops.
  bool rawSidesOpen = (dist[US_LEFT] > WALL_FAR_THRESH && dist[US_RIGHT] > WALL_FAR_THRESH);
  bool handRule = (junctionStrategy == STRATEGY_LEFT_WALL || junctionStrategy == STRATEGY_RIGHT_WALL);
  int hand = (junctionStrategy == STRATEGY_RIGHT_WALL) ? US_RIGHT : US_LEFT;
  static bool handWallSeen = false;  // Until it has seen a wall, that sensor may just be dead or unplugged
  if (dist[hand] < WALL_FAR_THRESH) handWallSeen = true;
  bool handOpen = (handRule && handWallSeen && dist[hand] > WALL_FAR_THRESH && distFiltered[hand] > WALL_FAR_THRESH);
  bool inJunction = (bothSidesOpen && rawSidesOpen) || handOpen;
  int32_t ticks = odomTicks[0] + odomTicks[1];
  if (!inJunction || leavingJunction) junctionTicks = ticks;  // Not in a junction, or not yet
  float drivenIn = (ticks - junctionTicks) * 0.5f * MM_PER_TICK;  // mm into the junction so far
  if (!maybeExit && drivenIn >= JUNCTION_ENTRY_MM) {
    timerStart(&junctionCooldown, JUNCTION_COOLDOWN_MS);
    startTurn(getJunctionTurn(), STATE_WALL_FOLLOWING);
    return;
  }

  // --- Dead-end detection ---
  // All three sides blocked = dead end. Perform a 180-degree U-turn
  // instead of the two-cycle 90+90 recovery.
  bool deadEnd = (distFiltered[US_FRONT] < FRONT_OBSTACLE_DIST) &&
                 (distFiltered[US_LEFT]  < WALL_CLOSE_THRESH) &&
                 (distFiltered[US_RIGHT] < WALL_CLOSE_THRESH);

  if (deadEnd) {
    DEBUG_PRINTLN("Dead end detected");
    TurnDir dir = followRightWall ? TURN_LEFT : TURN_RIGHT;
    startBackupAndTurn(dir, STATE_WALL_FOLLOWING, TURN_180_DURATION);
    return;
  }

  // --- Step 2: Front obstacle avoidance ---
  // If a wall is directly ahead and too close, back up first (to create
  // clearance), then turn to the side that is open. With both sides open it is
  // a T whose far wall came before the drive-in ended (corridors under about
  // 45 cm): the junction turn. They must have been open for JUNCTION_MIN_MM,
  // because one missed echo at a corner looks the same. With walls on both
  // sides, or just after a junction turn (the open side is then the junction
  // itself), it turns away from the wall noted in Step 3.
  if (distFiltered[US_FRONT] < FRONT_OBSTACLE_DIST) {
    bool leftOpen  = distFiltered[US_LEFT]  > WALL_FAR_THRESH;
    bool rightOpen = distFiltered[US_RIGHT] > WALL_FAR_THRESH;
    TurnDir dir = followRightWall ? TURN_LEFT : TURN_RIGHT;
    if (leftOpen && rightOpen && drivenIn >= JUNCTION_MIN_MM) {  // drivenIn is 0 just after a junction turn
      timerStart(&junctionCooldown, JUNCTION_COOLDOWN_MS);
      dir = getJunctionTurn();
    } else if (leftOpen != rightOpen && !leavingJunction) {
      dir = leftOpen ? TURN_LEFT : TURN_RIGHT;
    }
    startBackupAndTurn(dir, STATE_WALL_FOLLOWING);
    return;
  }

  // --- Step 3: Dynamic wall selection with debounce ---
  // Step 2 turns away from the wall noted here when it cannot tell which side is open. We don't
  // want to switch every cycle due to sensor noise, so we require
  // DEBOUNCE_COUNT consecutive readings before committing to a switch.
  //
  // Switch conditions:
  //   To right wall: right wall is close AND left wall is far
  //   To left wall:  left wall is close AND right wall is far
  bool shouldSwitchToRight = (distFiltered[US_RIGHT] < WALL_CLOSE_THRESH && distFiltered[US_LEFT]  > WALL_FAR_THRESH);
  bool shouldSwitchToLeft  = (distFiltered[US_LEFT]  < WALL_CLOSE_THRESH && distFiltered[US_RIGHT] > WALL_FAR_THRESH);

  if (shouldSwitchToRight && !followRightWall) {
    wallSwitchCounter++;
    if (wallSwitchCounter >= DEBOUNCE_COUNT) {
      followRightWall = true;
      wallSwitchCounter = 0;
      pidReset(&pidWall);  // Reset PID to prevent integral carryover
      setLed(LED_RIGHT, HIGH);
      setLed(LED_LEFT, LOW);
      runStats.wallSwitches++;
      DEBUG_PRINTLN("Switched to RIGHT wall");
    }
  } else if (shouldSwitchToLeft && followRightWall) {
    wallSwitchCounter++;
    if (wallSwitchCounter >= DEBOUNCE_COUNT) {
      followRightWall = false;
      wallSwitchCounter = 0;
      pidReset(&pidWall);
      setLed(LED_RIGHT, LOW);
      setLed(LED_LEFT, HIGH);
      runStats.wallSwitches++;
      DEBUG_PRINTLN("Switched to LEFT wall");
    }
  } else {
    wallSwitchCounter = 0;  // Reset counter if condition isn't sustained
  }

  // --- Step 4: Speed adjustment for tight corridors ---
  // When walls are close on BOTH sides, reduce speed for safety.
  // The robot is in a narrow passage and needs finer control.
  int speed = (distFiltered[US_LEFT] < WALL_CLOSE_THRESH && distFiltered[US_RIGHT] < WALL_CLOSE_THRESH)
              ? SLOW_SPEED : BASE_SPEED;

  // --- Step 5: PID steering ---
  // Between two walls, steer for the middle, however wide the corridor is. Next to
  // one wall, keep the distance that was the middle when both were last in sight.
  static float halfGap = WALL_SETPOINT;
  float left = distFiltered[US_LEFT], right = distFiltered[US_RIGHT];
  bool leftWall  = left  < WALL_FAR_THRESH && dist[US_LEFT]  < WALL_FAR_THRESH;
  bool rightWall = right < WALL_FAR_THRESH && dist[US_RIGHT] < WALL_FAR_THRESH;

  // Steer back what the nose has swung. Not part of lastPidOutput: that is for checkStuck(), which looks for a robot held off its line.
  int steerBack = KP_GYRO * gyroSwing();

  // In or leaving a junction there may be no wall at all: drive straight
  if (!leftWall && !rightWall) {
    pidReset(&pidWall);
    lastPidOutput = 0;
    driveTank(constrain(speed + steerBack, 0, 255), constrain(speed - steerBack, 0, 255));
    return;
  }

  if (leftWall && rightWall) halfGap = (left + right) / 2;
  float error = rightWall ? right - halfGap : halfGap - left;
  // shortcut: just after a turn the D term reacts to the smoothed distance still settling and can swing the
  // robot towards the open side. Leaving D out until then made slow motors worse with timed turns; try it again with gyro turns.
  float output = pidCompute(&pidWall, error);
  lastPidOutput = output;
  output += steerBack;

  // In skid-steer, the robot turns toward the SLOWER side
  int leftSpeed  = constrain(speed + (int)output, 0, 255);
  int rightSpeed = constrain(speed - (int)output, 0, 255);
  driveTank(leftSpeed, rightSpeed);

  // Throttled debug output
  #ifdef DEBUG
    static unsigned long lastWallPrint = 0;
    if (millis() - lastWallPrint > DEBUG_PRINT_MS) {
      Serial.print("WALL ");    Serial.print(followRightWall ? "R" : "L");
      Serial.print(" l=");      Serial.print(left, 0);
      Serial.print(" r=");      Serial.print(right, 0);
      Serial.print(" err=");    Serial.print(error, 1);
      Serial.print(" swing=");  Serial.print(swing, 0);
      Serial.print(" out=");    Serial.print(output, 0);
      Serial.print(" L=");      Serial.print(leftSpeed);
      Serial.print(" R=");      Serial.println(rightSpeed);
      lastWallPrint = millis();
    }
  #endif
}

// =====================================================
// SECTION 11: STATE TRANSITIONS
//
// Functions that detect when the robot should switch between
// navigation modes (line -> wall) and when the maze is solved.
//
// OVERLAP ZONE HANDLING:
//   The physical maze has a transition zone where both black tape
//   and walls are present. The robot keeps line-following until
//   ALL IR sensors report low confidence (no tape detected) AND
//   at least one ultrasonic sensor detects a wall nearby. This
//   dual condition prevents false transitions from:
//   - Temporary line loss (no walls = still in line maze)
//   - Walls appearing alongside the tape (still have tape = stay in line mode)
// =====================================================

// sideWallInRange: true if a side sensor's smoothed distance shows a wall.
bool sideWallInRange() {
  return distFiltered[US_LEFT] < WALL_FAR_THRESH || distFiltered[US_RIGHT] < WALL_FAR_THRESH;
}

// isWallMazeTransition: Check if we should switch from line to wall mode.
//
// Returns true when BOTH conditions are met:
//   1. Low line confidence: ALL IR sensors read below their per-sensor
//      irNoLineThresh[] (meaning the tape has ended or the robot has left it)
//   2. Walls present: at least one side ultrasonic sensor detects a wall
//      within WALL_FAR_THRESH cm
//
// This is checked every loop iteration while in STATE_LINE_FOLLOWING.
bool isWallMazeTransition() {
  // Check if ALL sensors have low confidence (tape gone)
  bool lowLineConfidence = true;
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    if (irHighOnLine) {
      // High = on line: any sensor above threshold means tape is still visible
      if (irRaw[i] >= irNoLineThresh[i]) { lowLineConfidence = false; break; }
    } else {
      // Low = on line: any sensor below threshold means tape is still visible
      if (irRaw[i] <= irNoLineThresh[i]) { lowLineConfidence = false; break; }
    }
  }

  return lowLineConfidence && sideWallInRange();
}

// switchToWallMode: Transition from line following to wall following.
//
// This doesn't immediately start wall following. Instead, it enters
// STATE_MODE_SWITCH (a brief non-blocking pause) to allow the robot
// to settle before beginning PID wall tracking. This prevents
// transient sensor readings from causing erratic initial behavior.
void switchToWallMode() {
  runStats.wallModeMs = millis() - runStats.startMs;
  DEBUG_PRINTLN("=== SWITCHING TO WALL MODE ===");
  currentState = STATE_MODE_SWITCH;
  driveStop();
  timerStart(&stateTimer, MODE_SWITCH_PAUSE);

  // Update LEDs to reflect new mode
  setLed(LED_LINE, LOW);
  setLed(LED_WALL, HIGH);
  setLed(LED_RIGHT, HIGH);  // Start with right wall by default
  setLed(LED_LEFT, LOW);

  // Fresh PID state for wall following (no carryover from line mode)
  pidReset(&pidWall);
  followRightWall = true;
  wallSwitchCounter = 0;
  junctionTicks = odomTicks[0] + odomTicks[1];
}

// isExitFound: Check if the robot has reached the maze exit.
//
// The exit is open space in ALL three directions (front, left, right)
// beyond EXIT_THRESHOLD cm that lasts for EXIT_CONFIRM_MM of driving.
// In the middle of a crossing with long arms every side is open too, but
// the walls come back within a corridor's width (followWall() turns there).
//
// Uses the raw distances: the filtered ones lag, and after a turn they
// still hold what the sensors saw in the old direction. A side that reads
// short for fewer than DEBOUNCE_COUNT loops does not end the open stretch.
//
// Call once per loop while wall following: it keeps openMm up to date.
bool isExitFound() {
  static int32_t startTicks = 0;
  int32_t ticks = odomTicks[0] + odomTicks[1];              // Twice the mean of the two sides
  if (closedLoops >= DEBOUNCE_COUNT) startTicks = ticks;    // Not in an open stretch: one may start here
  float drivenCm = (ticks - startTicks) * 0.05f * MM_PER_TICK;

  // Ahead counts from where the stretch began, or a room wall 1.5 m past the exit would hide it
  bool allOpen = (dist[US_FRONT] + drivenCm > EXIT_THRESHOLD &&
                  dist[US_LEFT]  > EXIT_THRESHOLD &&
                  dist[US_RIGHT] > EXIT_THRESHOLD);

  if (allOpen) {
    closedLoops = 0;
    openMm = drivenCm * 10;
  } else if (closedLoops < DEBOUNCE_COUNT) {
    closedLoops++;
  }
  return allOpen && openMm >= EXIT_CONFIRM_MM;
}

// victoryBlink: Visual celebration when the maze is solved.
// Blinks the wall LED 5 times. INTENTIONAL: Uses blocking delay() here
// because the robot is permanently stopped at this point - no need for
// non-blocking timing.
void victoryBlink() {
  DEBUG_PRINTLN("=== EXIT FOUND ===");
  for (int i = 0; i < 5; i++) {
    setLed(LED_WALL, HIGH);
    delay(200);
    setLed(LED_WALL, LOW);
    delay(200);
  }
}

// =====================================================
// SECTION 12: ERROR / BATTERY / STUCK HANDLING
//
// Safety systems to protect the robot and its environment.
//
// BATTERY MONITORING:
//   The battery voltage is read through a voltage divider on A4.
//   If it stays below VOLTAGE_THRESHOLD (6.8V for a 2S 7.4V pack)
//   for BATT_LOW_READS reads in a row, the robot enters ERROR_STATE
//   to prevent erratic behavior from low-voltage motor driving or
//   brownout resets. A shorter dip is motor current, not an empty pack.
//   Reads during a turn do not count.
//   The first read after a reset has the motors off, so one low is enough.
//
//   IMPORTANT: DIVIDER_R1/R2 MUST match the resistors fitted, and
//   BATT_VREF should be trimmed once against a meter. See Section 3.
//
// ERROR STATE:
//   Currently a terminal state (requires hardware reset). The error
//   LED turns on and the error message is printed via serial.
//   Future improvement: add a timed recovery check (e.g., re-read
//   battery after 5 seconds and resume if voltage has recovered).
//
// STUCK DETECTION:
//   Monitors ultrasonic sensor readings during active navigation.
//   If no sensor changes by > STUCK_DIST_THRESHOLD for STUCK_TIMEOUT_MS,
//   the robot is assumed stuck, unless nothing is in range ahead and the
//   wheels are turning. Recovery uses startBackupAndTurn()
//   with alternating turn directions. After STUCK_MAX_RETRIES
//   within STUCK_COOLDOWN_MS, escalates to ERROR_STATE.
//   PID saturation, turn timeout and wheel stall (encoders) also count
//   as stuck; see checkStuck().
//
// RUN LOG:
//   logRun() notes what the robot sees and does while it drives, in
//   memory only. noteStop() closes the log with the reason for the stop.
//   Then serveRunLog() opens a Wi-Fi network and serves it as a text page.
//   Wi-Fi calls block, for up to 10 s each if the radio does not answer:
//   never make one in a state where the motors may run.
// =====================================================

// addLogRow: note the current readings, speeds and state in the run log.
void addLogRow() {
  LogRow& r = logRows[logCount++ % RUN_LOG_ROWS];
  r.ms = millis();
  r.state = currentState;
  for (uint8_t i = 0; i < NUM_US_SENSORS; i++) r.dist[i] = (uint8_t)dist[i];
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    r.mmS[i] = (int16_t)odomSpeedMmS[i];
    r.pwm[i] = sidePwm[i];
  }
  r.pid = (int16_t)lastPidOutput;
  r.tape = 0;
  for (uint8_t i = 0; i < NUM_IR_SENSORS; i++) r.tape |= irOnLine[i] << i;
  r.place = placeGuess;
}

// logRun: call once per loop. Adds a row every RUN_LOG_EVERY_MS and whenever the state has changed.
void logRun() {
  static unsigned long lastLoopMs = 0, lastRowMs = 0;
  static RobotState lastState;
  unsigned long now = millis();
  bool first = runStats.loops++ == 0;
  if (!first && now - lastLoopMs > runStats.maxLoopMs) runStats.maxLoopMs = now - lastLoopMs;
  lastLoopMs = now;
  if (!first && currentState == lastState && now - lastRowMs < RUN_LOG_EVERY_MS) return;
  lastRowMs = now;
  lastState = currentState;
  addLogRow();
}

// noteStop: close the log. Call before the state changes and the motors stop,
// so the last row shows what the robot was doing. Prints nothing: that would delay the stop.
void noteStop(const char* reason) {
  addLogRow();
  stopReason = reason;
  runStats.stopMs = millis();
}

// enterErrorState: Safely stop the robot and indicate an error.
// All motors are stopped, the error LED is lit, and all other
// mode LEDs are turned off. The error message is printed to serial.
void enterErrorState(const char* message) {
  noteStop(message);
  currentState = STATE_ERROR;
  driveStop();
  setLed(LED_ERROR, HIGH);
  setLed(LED_LINE, LOW);
  setLed(LED_WALL, LOW);
  setLed(LED_RIGHT, LOW);
  setLed(LED_LEFT, LOW);
  DEBUG_PRINT("ERROR: ");
  DEBUG_PRINTLN(message);
}

// serveRunLog: call every loop once the robot has stopped. Prints the statistics and
// opens the Wi-Fi network on the first call, then sends the log to each visitor, whatever they ask for.
void serveRunLog() {
  static WiFiServer server(80);  // Built on the first call: its 1 KB receive buffer does not exist while driving
  static bool tried = false, up = false;
  if (!tried) {
    tried = true;
    measureFinalCoast();
    #ifdef DEBUG
      statsLine(logText, sizeof(logText), runStats);
      DEBUG_PRINTLN(logText);
    #endif
    up = WiFi.beginAP(RUN_LOG_WIFI) == WL_AP_LISTENING;
    if (up) server.begin();
    DEBUG_PRINTLN(up ? "Run log: join Wi-Fi " RUN_LOG_WIFI " and open http://192.168.4.1" : "Run log: Wi-Fi did not start");
  }
  if (!up) return;

  WiFiClient client = server.available();
  if (!client) return;

  // Read to the blank line that ends the request: closing with data unread can cut the page short
  unsigned long start = millis();
  for (uint8_t newlines = 0; newlines < 2 && millis() - start < 1000;) {
    if (!client.available()) continue;
    char c = client.read();
    if (c == '\n') newlines++;
    else if (c != '\r') newlines = 0;
  }

  // Every write is a round trip to the radio, so send nearly full buffers, not lines.
  // A failed one means the visitor has gone, and the rest would fail as slowly.
  const int size = sizeof(logText);
  uint32_t rows = logCount < RUN_LOG_ROWS ? logCount : RUN_LOG_ROWS;
  int n = snprintf(logText, size, "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\n# stopped: %.100s\n# ", stopReason);  // .100: a longer reason could overflow logText
  n += statsLine(logText + n, size - n, runStats);
  n += snprintf(logText + n, size - n, "\n# rows %lu of %lu\n%s", (unsigned long)rows, (unsigned long)logCount, LOG_COLUMNS);
  bool sent = true;
  for (uint32_t i = logCount - rows; i < logCount && sent; i++) {
    if (n > size - 100) {  // A row takes up to 78
      sent = client.write((const uint8_t*)logText, n) > 0;
      n = 0;
    }
    n += rowLine(logText + n, size - n, logRows[i % RUN_LOG_ROWS]);
  }
  if (sent) sent = client.write((const uint8_t*)logText, n) > 0;
  client.stop();
  DEBUG_PRINTF("Log %s: %lu rows in %lu ms\n", sent ? "sent" : "cut off", (unsigned long)rows, millis() - start);
}

// readBatteryRaw: average of BATT_SAMPLES A4 readings against the internal
// reference. The reference is shared by every analog pin (the core reopens
// both ADC units), so it goes back to AVCC (5 V) for the IR sensors after.
float readBatteryRaw() {
  analogReference(AR_INTERNAL);
  delayMicroseconds(BATT_SETTLE_US);
  analogRead(PIN_BATTERY);         // discard: first conversion after reopening the ADC
  uint32_t sum = 0;
  for (uint8_t i = 0; i < BATT_SAMPLES; i++) sum += analogRead(PIN_BATTERY);
  analogReference(AR_DEFAULT);
  return (float)sum / BATT_SAMPLES;
}

// checkBattery: Read battery voltage and enter error state if too low.
//
// Called every loop() iteration, but reads the battery only once per
// BATT_CHECK_MS and returns true in between. Returns false (and enters error
// state) once BATT_LOW_READS reads in a row are below VOLTAGE_THRESHOLD, or if
// the very first one is. The main loop uses this as an early exit:
// if (!checkBattery()) return;
//
// VOLTAGE DIVIDER MATH:
//   The ADC reads 0-BATT_VREF (internal 1.43 V reference) mapped to 0-1023.
//   A voltage divider with R1 (high side) and R2 (low side) scales:
//     V_pin = V_battery * R2 / (R1 + R2)
//   To recover V_battery from the ADC reading:
//     V_battery = raw * (BATT_VREF / 1023.0) * (R1 + R2) / R2
//   This combined factor is VOLTAGE_SCALE (see Section 3).
bool checkBattery() {
  static unsigned long lastEvalTime = 0;
  static uint8_t lowReads = BATT_LOW_READS - 1;  // The first read has the motors still off: low is an empty pack or USB power, not sag

  // Switching the reference twice per loop would be wasted work
  unsigned long now = millis();
  if (now - lastEvalTime < BATT_CHECK_MS) return true;
  lastEvalTime = now;

  float voltage = readBatteryRaw() * VOLTAGE_SCALE;
  DEBUG_PRINTF("BATT %d mV\n", (int)(voltage * 1000));  // Compare with a meter to trim BATT_VREF
  uint32_t mv = (uint32_t)(voltage * 1000);
  if (runStats.minBattMv == 0 || mv < runStats.minBattMv) runStats.minBattMv = mv;
  // A turn that ends in TURN_TIMEOUT_MS sags the pack for long enough to look like an empty one
  if (currentState != STATE_TURNING) lowReads = voltage < VOLTAGE_THRESHOLD ? lowReads + 1 : 0;
  if (lowReads >= BATT_LOW_READS) {
    enterErrorState("Battery voltage below threshold");
    return false;
  }
  return true;
}

// wheelStalled: true if either side has been driven at >= STALL_MIN_PWM with
// no encoder edge for STALL_TIMEOUT_MS. Call every loop so the quiet timer
// restarts whenever a side is slowed, stopped or its wheels move.
bool wheelStalled() {
  static uint16_t lastEdges[NUM_MOTORS];
  static unsigned long quietSince[NUM_MOTORS];
  static bool primed = false;
  unsigned long now = millis();
  bool stalled = false;
  for (uint8_t side = 0; side < NUM_MOTORS; side++) {
    uint16_t edges = encEdges[side];  // 16-bit read is atomic on the RA4M1
    if (!primed || abs(sidePwm[side]) < STALL_MIN_PWM || edges != lastEdges[side]) {
      lastEdges[side] = edges;
      quietSince[side] = now;
    } else if (now - quietSince[side] >= STALL_TIMEOUT_MS) {
      stalled = true;
    }
  }
  primed = true;
  return stalled;
}

// checkStuck: Detect if the robot is stuck and attempt recovery.
//
// Called every loop() iteration after sensor reads. Returns false
// if stuck recovery has escalated to error state. Returns true
// otherwise (including during active recovery maneuvers).
//
// Four independent stuck signals:
//   1. Ultrasonic stagnation — no distFiltered[] sensor changes by
//      > STUCK_DIST_THRESHOLD for STUCK_TIMEOUT_MS during
//      LINE_FOLLOWING or WALL_FOLLOWING. With nothing within
//      WALL_FAR_THRESH ahead, wheels turning on both sides also
//      count as movement.
//   2. PID-output saturation — lastPidOutput stays within
//      STUCK_PID_THRESHOLD of its ±255 limit for STUCK_TIMEOUT_MS.
//      Reset when ultrasonic movement is detected.
//   3. Turn timeout — STATE_TURNING exceeds TURN_TIMEOUT_MS: the robot
//      cannot physically complete the rotation, or the gyro reads wrong.
//      The gyro is not used again in this run.
//   4. Wheel stall — a side driven at >= STALL_MIN_PWM sees no encoder
//      edge for STALL_TIMEOUT_MS, while following or turning
//      (protects the L298N; see wheelStalled()).
//
// Any signal triggers recovery via startBackupAndTurn() with
// alternating direction. After STUCK_MAX_RETRIES within
// STUCK_COOLDOWN_MS, enters error state.
bool checkStuck() {
  static float snapDist[NUM_US_SENSORS] = { MAX_DISTANCE, MAX_DISTANCE, MAX_DISTANCE };
  static uint16_t snapEdges[NUM_MOTORS] = {0, 0};
  static unsigned long snapTime = 0;
  static unsigned long pidSatTime = 0;
  static unsigned long lastRecoveryTime = 0;
  static uint8_t stuckRetryCount = 0;
  static bool wasChecking = false;

  unsigned long now = millis();
  bool stuckDetected = false;
  RobotState resumeState = currentState;
  bool stalled = wheelStalled();  // Every call, so its timer tracks all states

  // --- Signals 3 & 4: Turn timeout, wheel stall in a turn ---
  // Active during STATE_TURNING. If the turn has been running longer
  // than TURN_TIMEOUT_MS, or a side has stalled, the robot is physically
  // unable to rotate.
  if (currentState == STATE_TURNING) {
    if (stalled || (stateTimer.running &&
        (now - stateTimer.startTime > TURN_TIMEOUT_MS))) {
      stuckDetected = true;
      resumeState = returnState;  // Resume the state the turn was returning to
      if (gyroOk && !stalled) gyroGiveUp("a turn never got to its angle (is GYRO_SIGN right?)");
    } else {
      wasChecking = false;
      return true;
    }
  }

  // --- Signals 1, 2 & 4: Ultrasonic stagnation, PID saturation, wheel stall ---
  // Active during LINE_FOLLOWING and WALL_FOLLOWING only.
  if (!stuckDetected) {
    bool shouldCheck = (currentState == STATE_LINE_FOLLOWING ||
                        currentState == STATE_WALL_FOLLOWING);

    if (!shouldCheck) {
      wasChecking = false;
      return true;
    }

    // Just entered a monitored state from a non-monitored state —
    // capture fresh snapshot so prior maneuver time doesn't accumulate.
    if (!wasChecking) {
      for (uint8_t i = 0; i < NUM_US_SENSORS; i++) snapDist[i] = distFiltered[i];
      snapTime = now;
      pidSatTime = 0;
      wasChecking = true;
      return true;
    }

    // Signal 4: wheel stall. Checked before ultrasonic movement, because
    // HC-SR04 noise near a wall can look like movement while the wheels are stopped.
    if (stalled) {
      stuckDetected = true;
    }

    // Check if any ultrasonic sensor has changed meaningfully.
    // Skip sensors where both snapshot and current reading are beyond
    // WALL_FAR_THRESH — HC-SR04 noise at long range (3-4 cm) exceeds
    // the threshold and would cause false snapshot refreshes.
    bool hasMoved = false;
    for (uint8_t i = 0; i < NUM_US_SENSORS; i++) {
      if (distFiltered[i] > WALL_FAR_THRESH && snapDist[i] > WALL_FAR_THRESH)
        continue;
      float diff = distFiltered[i] - snapDist[i];
      if (diff > STUCK_DIST_THRESHOLD || diff < -STUCK_DIST_THRESHOLD) {
        hasMoved = true;
        break;
      }
    }

    if (hasMoved && !stuckDetected) {
      for (uint8_t i = 0; i < NUM_US_SENSORS; i++) snapDist[i] = distFiltered[i];
      snapTime = now;
      pidSatTime = 0;  // Movement detected — reset PID saturation timer
      return true;
    }

    // With nothing in range ahead, driving straight changes no distance: the
    // side walls stay level and open floor gives no echo. Go by the wheels
    // instead: both sides turning restarts the window. A wall in range ahead
    // must still get closer, so wheels slipping against it count as stuck.
    if (distFiltered[US_FRONT] > WALL_FAR_THRESH &&
        encEdges[0] != snapEdges[0] && encEdges[1] != snapEdges[1]) {
      for (uint8_t side = 0; side < NUM_MOTORS; side++) snapEdges[side] = encEdges[side];
      snapTime = now;
    }

    // Signal 2: PID-output saturation
    float pidOut = lastPidOutput;
    if (pidOut > (255.0 - STUCK_PID_THRESHOLD) ||
        pidOut < (-255.0 + STUCK_PID_THRESHOLD)) {
      if (pidSatTime == 0) pidSatTime = now;
      if (now - pidSatTime >= STUCK_TIMEOUT_MS) stuckDetected = true;
    } else {
      pidSatTime = 0;
    }

    // Signal 1: Ultrasonic stagnation
    if (!stuckDetected && (now - snapTime >= STUCK_TIMEOUT_MS)) {
      stuckDetected = true;
    }

    if (!stuckDetected) return true;
  }

  // === STUCK DETECTED ===
  if (stalled) { DEBUG_PRINTF("STALL L pwm %d R pwm %d\n", sidePwm[0], sidePwm[1]); }
  if (lastRecoveryTime > 0 && (now - lastRecoveryTime < STUCK_COOLDOWN_MS)) {
    stuckRetryCount++;
  } else {
    stuckRetryCount = 1;
  }

  DEBUG_PRINTF("STUCK #%d  F=%d L=%d R=%d\n",
               stuckRetryCount,
               (int)distFiltered[US_FRONT], (int)distFiltered[US_LEFT],
               (int)distFiltered[US_RIGHT]);

  if (stuckRetryCount > STUCK_MAX_RETRIES) {
    enterErrorState("Stuck: max retries exceeded");
    return false;
  }

  // Recovery: backup-and-turn in alternating direction
  TurnDir escapeDir = (stuckRetryCount % 2 == 1) ? TURN_LEFT : TURN_RIGHT;
  startBackupAndTurn(escapeDir, resumeState);

  lastRecoveryTime = now;
  wasChecking = false;
  return true;
}

// =====================================================
// SECTION 13: SETUP & MAIN LOOP
//
// setup() runs once on power-up or reset. It configures all
// hardware pins and initializes the robot in LINE_FOLLOWING mode.
//
// loop() runs continuously and implements the state machine.
// CRITICAL DESIGN: loop() must always return quickly (< 50ms).
// No function called from loop() should ever block. This ensures:
//   - Sensors are read every iteration (~10-50ms cycle time)
//   - Battery is checked every iteration
//   - The robot can react to emergencies during any maneuver
//
// EXECUTION FLOW PER LOOP ITERATION:
//   1. Check battery -> enter error state if low
//   2. Read all sensors (IR + ultrasonic) and note them in the run log
//   3. Check stuck -> attempt recovery or enter error state
//   4. Execute current state's logic
//   5. State logic may change currentState for next iteration
// =====================================================

void setup() {
  #ifdef DEBUG
    Serial.begin(115200);  // 115200 baud: fast enough to minimize
                           // serial blocking time
    DEBUG_PRINTLN("MazeRobot starting...");
  #endif

  // Seed random number generator from IR-reading noise (LSBs) and timing.
  // Needed by STRATEGY_RANDOM but cheap and harmless to always include.
  randomSeed(irNoiseSeed());

  // Initialize motor PWM pins, then the direction expander
  for (int i = 0; i < NUM_MOTORS; i++) motorInit(allMotors[i]);

  // Start the LED matrix with all six status indicators off
  matrix.begin();
  matrix.renderBitmap(ledFrame, 8, 12);

  // Without the expander there is no motor direction: stop here.
  if (!expInit()) {
    enterErrorState("MCP23008 expander not found on Qwiic (Wire1)");
    return;
  }

  // The gyro is optional. It needs 30 ms to start; calibrateIRSensors() then measures it at rest.
  gyroOk = gyroWake() || gyroWake();
  if (gyroOk) delay(50);
  else gyroGiveUp("none found on Qwiic (Wire1)");

  // Wheel encoders: count RISING edges. Each pin must get its own IRQ channel.
  for (int i = 0; i < 4; i++) {
    pinMode(encPins[i], INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(encPins[i]), encIsrs[i], RISING);
    if (getIrqIndexFromPin(encPins[i]) < 0) {
      enterErrorState("Encoder pin has no interrupt (check core version)");
      return;
    }
  }

  // Turn on power LED (indicates robot is running) and
  // line mode LED (initial navigation mode)
  setLed(LED_POWER, HIGH);
  setLed(LED_LINE, HIGH);

  // Ensure all motors start stopped
  driveStop();

  // Auto-calibrate IR sensors (4-second window replaces the old countdown).
  // Phase 1: hold robot centered on line. Phase 2: sweep across it both ways.
  // Falls back to hardcoded defaults if calibration fails.
  calibrateIRSensors();

  // Ensure LEDs reflect initial state after calibration
  setLed(LED_POWER, HIGH);
  setLed(LED_LINE, HIGH);

  // Log active junction strategy
  #ifdef DEBUG
  {
    const char* stratName;
    switch (junctionStrategy) {
      case STRATEGY_LEFT_WALL:   stratName = "LEFT_WALL";   break;
      case STRATEGY_RIGHT_WALL:  stratName = "RIGHT_WALL";  break;
      case STRATEGY_ALTERNATING: stratName = "ALTERNATING";  break;
      case STRATEGY_RANDOM:      stratName = "RANDOM";       break;
      default:                   stratName = "UNKNOWN";      break;
    }
    DEBUG_PRINTF("Junction strategy: %s\n", stratName);
  }
  #endif

  runStats.startMs = millis();
  DEBUG_PRINTLN("Setup complete. Starting line following.");
}

// irNoiseSeed: fold the noisy low bits of the IR inputs and micros()
// into a seed (replaces the floating-pin seed; A5 is now an encoder).
unsigned long irNoiseSeed() {
  const uint8_t irPins[4] = { PIN_IR1, PIN_IR2, PIN_IR3, PIN_IR4 };
  unsigned long seed = micros();
  for (int i = 0; i < 32; i++) {
    seed = (seed << 1) ^ (seed >> 31) ^ (analogRead(irPins[i & 3]) & 0x3);
  }
  return seed;
}

// encoderUpdate: every ENC_SPEED_WINDOW_MS, turn the signed edge totals into
// per-side ticks and speed. Each side is the mean of its two wheels.
// A side with its motor off and no edge for a whole window has stopped rolling:
// edges after that are a hand moving the robot, and are not counted.
// Also adds up how far the middle of the robot has driven in each maze: reversing
// adds to it, and in a spin the two sides cancel out.
void encoderUpdate() {
  static int32_t lastSum[NUM_MOTORS] = {0, 0};
  static unsigned long lastMs = 0;
  unsigned long now = millis();
  if (now - lastMs < ENC_SPEED_WINDOW_MS) return;
  int32_t snap[4];
  noInterrupts();
  for (int i = 0; i < 4; i++) snap[i] = encCount[i];
  interrupts();
  int32_t edges = 0;  // In this window, all four wheels together
  for (int side = 0; side < NUM_MOTORS; side++) {
    int32_t sum = snap[2 * side] + snap[2 * side + 1];
    edges += sum - lastSum[side];
    odomTicks[side] = sum / 2;  // From the totals, so the halving never accumulates rounding
    odomSpeedMmS[side] = (sum - lastSum[side]) * 0.5f * MM_PER_TICK * 1000.0f / (now - lastMs);
    if (sidePwm[side] == 0 && sum == lastSum[side]) sideDir[side] = 0;
    lastSum[side] = sum;
  }
  lastMs = now;
  float& mazeMm = runStats.wallModeMs ? runStats.wallMm : runStats.lineMm;
  mazeMm += fabs(edges * 0.25f * MM_PER_TICK);
  #ifdef DEBUG
    static unsigned long lastOdomPrint = 0;
    if (now - lastOdomPrint >= ENC_DEBUG_MS) {
      lastOdomPrint = now;
      DEBUG_PRINTF("ODOM L %ld ticks %ld mm/s | R %ld ticks %ld mm/s\n",  // integers: no float printf needed
                   (long)odomTicks[0], (long)odomSpeedMmS[0], (long)odomTicks[1], (long)odomSpeedMmS[1]);
    }
  #endif
}

// measureFinalCoast: after the final stop, count the distance while the wheels roll on.
// Blocks, so call it only with the motors off for good. Nothing updates the distance after it.
void measureFinalCoast() {
  while (millis() - runStats.stopMs < FINAL_COAST_MS) encoderUpdate();
}

void loop() {
  // --- Stopped for good: only serve the run log ---
  if (currentState == STATE_ERROR || currentState == STATE_EXIT_FOUND) {
    serveRunLog();
    return;
  }

  // --- Safety: expander lost mid-run ---
  // motorSet() already cut that side's PWM; stop the other side too and say why.
  // Checked here, not in motorSet(): enterErrorState() calls back into motorSet().
  if (!expOk) {
    enterErrorState("MCP23008 expander stopped answering (Wire1)");
    return;
  }

  // --- Safety: check battery voltage every iteration ---
  // If battery is low, checkBattery() enters ERROR_STATE and
  // returns false. We skip all navigation logic.
  if (!checkBattery()) return;

  // --- Read ALL sensors every iteration ---
  // This happens even during turns and pauses because the state
  // machine is non-blocking. Continuous sensor updates mean we
  // can detect emergencies (e.g., unexpected obstacle) mid-maneuver.
  readIRSensors();
  readUltrasonicSensors();
  updatePlace();
  encoderUpdate();
  logRun();

  // --- Safety: detect stuck condition ---
  // If max retries exceeded, checkStuck() enters ERROR_STATE and
  // returns false. During active recovery, it returns true.
  if (!checkStuck()) return;

  // --- State machine dispatch ---
  // Each case handles one state's behavior. States transition by
  // setting currentState to a new value, which takes effect on
  // the next loop() iteration.
  switch (currentState) {

    case STATE_LINE_FOLLOWING:
      // Run PID line tracking. Also check if we've entered the
      // wall maze transition zone (tape gone + walls detected).
      followLine();
      // A search ends first, or the wall maze would start at the angle of the spin.
      if (lineSearch == 0 && isWallMazeTransition()) {
        wallTransitionCounter++;
        if (wallTransitionCounter >= WALL_TRANSITION_DEBOUNCE) {
          wallTransitionCounter = 0;
          switchToWallMode();  // -> STATE_MODE_SWITCH
        }
      } else {
        wallTransitionCounter = 0;
      }
      break;

    case STATE_MODE_SWITCH:
      // Brief pause while transitioning from line to wall mode.
      // Motors are stopped. Wait for timer, then start wall following.
      if (timerExpired(&stateTimer)) {
        currentState = STATE_WALL_FOLLOWING;
        DEBUG_PRINTLN("Wall following active.");
      }
      break;

    case STATE_WALL_FOLLOWING:
      // Run PID wall tracking. Check for maze exit first.
      if (isExitFound()) {
        noteStop("Exit found");
        currentState = STATE_EXIT_FOUND;
        driveStop();
        measureFinalCoast();
        victoryBlink();
      } else {
        followWall();  // May transition to BACKING_UP or TURNING
      }
      break;

    case STATE_BACKING_UP:
      // Reversing before a turn. Motors are running backward.
      // When timer expires, initiate the actual spin turn.
      if (timerExpired(&stateTimer)) {
        startTurn(pendingTurn, returnState, pendingTurnDuration);  // -> STATE_TURNING
      }
      break;

    case STATE_TURNING:
      // Spinning in place. Motors running in opposite directions.
      // turnDone() stops them at the right angle, or without a gyro at the right time.
      if (turnDone()) currentState = returnState;  // Usually STATE_WALL_FOLLOWING
      break;

    case STATE_ERROR:
      // Motors stopped, error LED on. Requires hardware reset.
      // Future: could add timed battery re-check for recovery.
      break;

    case STATE_EXIT_FOUND:
      // Maze solved. Robot is permanently stopped.
      break;
  }
}
