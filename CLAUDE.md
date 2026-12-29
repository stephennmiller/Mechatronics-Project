# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Arduino UNO R4 WiFi-based maze-solving robot for UCF Mechatronics course. Solves a dual-maze problem: line maze (IR sensors + PID) then wall maze (ultrasonic sensors + PID), with automatic transition detection. The firmware is a single monolithic Arduino sketch at `MazeRobot/MazeRobot.ino`, plus `PlaceNet.h` and its generated weights, and `RunLog.h`.

## Build & Upload

- **IDE:** Arduino IDE (no Makefile, PlatformIO, or CLI build system)
- **Board:** Arduino UNO R4 WiFi (`arduino:renesas_uno` core; status LEDs are drawn on its built-in LED matrix via `Arduino_LED_Matrix`)
- **Library dependency:** NewPing (install via Arduino Library Manager)
- **Serial monitor:** 115200 baud for debug output
- **Tests:** `test/run.sh` builds the real sketch for your computer (needs only a C++ compiler) and checks its decisions against scripted sensor readings: lost line, stuck check, junctions, exit, dead end, IR calibration, low battery, expander restart, gyro turns and steering. Its only physics is a simple spin for the gyro turns
- **Simulator:** `sim/run.py` drives the real sketch around virtual mazes (`sim/mazes/*.txt`), prints pass or fail per scenario and writes `sim/out/replay.html`. It exits with 1 if any scenario fails, and some do. The causes are mixed: firmware logic (no turn where the tape ends in a T or bends sharper than a square corner, a rare false exit while scraping along a wall at an angle), turns that end short or long (40 cm corridors leave little room for that; far worse with `gyro=0`, which times them) and results that depend on a guessed setting. Vary the settings before blaming the sketch. Robot shape comes from the CAD; speed, motor lag, turn rate and sensor noise are guesses (settings block in `sim/sim.cpp`), so PID gains and turn timing are still verified via serial debug output and physical testing. Don't tune the simulator to make a scenario pass
- **Place network:** `MazeRobot/PlaceNet.h` guesses where the robot is from the last 8 distance readings. It only advises: nothing may drive by it until it has proved itself on the robot. `ml/train.py` (numpy) trains it in the simulator and generates `PlaceWeights.h` and `ml/BoardCheck/cases.h`; don't edit those. It trains on timed turns (`gyro=0`). Train again after changing `PLACE_EVERY_MS`, the sensor positions or how `dist[]` is read. Don't tune anything on `ml/train.py score`: `sim/mazes/` is its exam. Tuned distance limits score about as well, so don't add network features without comparing with them
- **Run log:** `MazeRobot/RunLog.h` has the row layout and its text form. `logRun()` fills the log in memory while driving; `serveRunLog()` serves it over Wi-Fi (Section 12). **Wi-Fi only in `STATE_ERROR` and `STATE_EXIT_FOUND`:** every `WiFiS3` call blocks, for up to 10 s if the radio does not answer. The network has no password (this repo is public), so never act on what a visitor sends. Keep at least 12,000 bytes "left for local variables" in the build report: 9,216 of them are the core's heap and stack
- **CI:** `.github/workflows/build.yml` runs `test/run.sh`, compiles the sketch for `arduino:renesas_uno:unor4wifi` on every PR and reports flash/SRAM usage. Reproduce the compile locally with:
  ```
  arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi --warnings all MazeRobot
  ```
  A green build means it compiles and its decisions pass the scripted tests. It says nothing about PID gains, turn timing or the hardware, and it does not run the simulator.
- **PR review:** `.github/workflows/claude-review.yml` runs Claude on every non-draft PR. Requires both the [Claude GitHub App](https://github.com/apps/claude) installed on the repo and a `CLAUDE_CODE_OAUTH_TOKEN` secret; without the secret the job emits a warning and skips.

## Code Architecture

### Single-file layout (MazeRobot.ino, ~1500 lines, 13 numbered sections)

| Section | Purpose |
|---------|---------|
| 1 | Debug toggle — compile-time `DEBUG_PRINT`/`DEBUG_PRINTF` macros via `#ifdef DEBUG` |
| 2 | Pin assignments — all hardware wiring constants |
| 3 | **Calibration constants — all tunable parameters live here** |
| 4 | Type definitions — `PIDController`, `Motor`, `Timer` structs with associated functions |
| 5 | State machine — `RobotState` enum (8 states), `TurnDir` enum |
| 6 | Global instances — motor/sensor/PID objects and state variables |
| 7 | Drive helpers — `driveTank`, `driveStop`, `driveBrake`, `startTurn` |
| 8 | Sensor functions — IR reading, ultrasonic reading, line position calculation |
| 9 | Line following — weighted centroid PID control |
| 10 | Wall following — dynamic wall selection, junction/dead-end handling |
| 11 | State transitions — mode switch logic, exit detection |
| 12 | Error/battery/stuck detection — safety systems and watchdog, and the run log |
| 13 | `setup()` and `loop()` — initialization and state dispatch |

### State machine

```
LINE_FOLLOWING → MODE_SWITCH → WALL_FOLLOWING
     ↓                               ↓
  BACKING_UP ←──────────────────── TURNING
Any state → ERROR_STATE or EXIT_FOUND (terminal)
```

### Key design patterns

- **Non-blocking:** No `delay()` during navigation; `loop()` target < 50ms using `millis()`-based `Timer` structs
- **Isolated PID controllers:** Separate instances for line and wall modes with two-layer anti-windup (integral clamping + conditional integration)
- **EMA filtering:** Ultrasonic distances smoothed with alpha=0.3
- **Sensor scheduling:** Front ultrasonic every cycle; left/right alternate per cycle
- **Debug throttling:** Serial output limited to 200ms intervals (`DEBUG_PRINT_MS`) to prevent flooding

## Important Conventions

- **All tuning happens in Section 3** (calibration constants). Never scatter magic numbers elsewhere.
- **Motor direction encoding:** Positive speed = forward, negative = backward, zero = coast. Trim offsets are clamped to preserve sign.
- **Portability:** keep debug output free of `%f` in `snprintf` (cast to int) so the sketch still builds on AVR boards too.
- **Naming:** `camelCase` for functions, `UPPER_CASE` for constants, descriptive pin names in Section 2.
- **Memory:** Stack buffers limited to 120 bytes for `snprintf`. No dynamic allocation.

## Hardware Reference

- **Motors:** 4x DC gear motors, skid-steer (tank drive), driven by 1x L298N — each channel drives one side's two motors in parallel
- **Sensors:** 4x analog IR reflectance (A0-A3) for line detection, 3x HC-SR04 ultrasonic (front/left/right) for wall detection
- **Status:** 6 indicators (power, error, line mode, wall mode, right wall, left wall) as blocks on the onboard LED matrix — `setLed(LED_*, on)`
- **Battery monitor:** Voltage divider on A4
- **Motor direction:** L298N IN1–IN4 come from an MCP23008 expander on the Qwiic bus (`Wire1`, 0x20); only ENA/ENB PWM are native pins
- **Wheel encoders:** 4x LM393 slot sensors on interrupt pins D8, D12, D0, A5 (IRQ channels from the core 1.5.3 pin table, checked in `setup()`)
- **Gyro (optional):** MPU-6050 on `Wire1`, 0x68. Ends turns on the measured angle (`turnDone()`, Section 8) and steadies the steering in the wall maze (`gyroSwing()`, only after a gyro turn has ended well). It must stay optional: a gyro fault in a turn goes through `gyroGiveUp()`, which makes turns timed and leaves the steering to the walls for the rest of the run, and never stops the robot
- Full pin mapping is in Section 2 and `README.md`
