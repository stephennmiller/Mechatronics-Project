<!-- markdownlint-disable MD024 -->
# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- **Wiring (README):** a 1N5408 diode across the battery wires, after the fuse and switch, protects the L298N from a reversed battery by blowing the fuse. The UNO already has its own protection on `VIN`
- **Wiring (README and shield guides):** a warning never to plug an adapter into the UNO's DC jack while the battery is connected. The jack is wired to `VIN`, so the adapter would feed straight into the pack
- `hardware/shield/`: shield V1.1 design files and the scripts that generate them. `make_schematic.py` writes the two-sheet schematic (`shield.sch`) and its parts library (`shield.lbr`); `make_board.py` writes the outline, part placement and silkscreen labels (`place.scr`, `labels.scr`); `make_route.py` routes the board with `router.cpp` (needs clang++) and writes `route.scr`. Load `shield.dru` before replaying `route.scr`. Not yet built or tested on real parts
- Shield V1.1 review fixes: at least 0.35 mm from tracks to pads (0.5 mm for +5V and VBAT), R5/R6 moved off the UNO's ESP32 header, a 5 mm hole centered over the reset button, 1.5 mm battery terminal holes, a 22 µF capacitor (C7) on +5V, a ground track to every ground pin, and R1 = 56 kΩ to match the firmware on `main`. The print warns against using the DC jack with the battery, keeps the battery labels clear of the terminal block, points J1–J3's names at their connectors and marks the side for the UNO headers
- `hardware/shield/maze_robot_shield_v1.1_gerbers.zip`: the files to order the shield from JLCPCB. Its labels are now at least 1 mm tall, apart from the names of J1–J3 (0.9 mm) and J8–J10 (0.95 mm), and `make_board.py` refuses smaller ones. The board has not been ordered yet
- `hardware/shield/heat.py`: calculates how warm the shield gets from the tracks in `route.scr`, prints a table and draws a map (`heat.svg`). Needs numpy and clang++ (`heat.cpp`). The shield's own heat warms it by about 1 °C while the robot runs, and by 12 to 20 °C in a fault that holds the fuse at its rating. Calculated, not measured; the cooling and contact figures are guesses, marked in the script
- Run log over Wi-Fi: after a finish or a fault the robot opens the network `MazeRobot` and serves the last 80 s or so of the run, the reason for the stop and the run's statistics at `http://192.168.4.1` (`RUN_LOG_ROWS`, `RUN_LOG_EVERY_MS` and `RUN_LOG_WIFI`, Section 3). The robot does not use Wi-Fi while it drives. The statistics are also printed over serial. On a bare UNO R4 WiFi a full log reaches a phone complete, in 2.3 s. Not tried on the moving robot ([#8](https://github.com/stephennmiller/Mechatronics-Project/issues/8))
- Distance driven in the line maze and in the wall maze, as `line_mm` and `wall_mm` in the run statistics (serial monitor and run log). Checked in the simulator, not on the robot ([#31](https://github.com/stephennmiller/Mechatronics-Project/issues/31))
- Gyro turns: with an optional MPU-6050 (Adafruit 3886) on the Qwiic bus, 90 and 180 degree turns end at the measured angle instead of after a fixed time. The robot measures the gyro at rest during calibration, stops the motors early by as much as it rolls on, and learns that amount from each turn. Without the gyro, or if it fails in a run, turns are timed as before and the serial monitor says so. In the simulator the average miss of a 90 degree turn drops from 11 to 2 degrees after the first turn, but a turn takes about 0.3 s longer, and the full run in 40 cm corridors, which nearly always fails, fails a little more often. Not tested on a robot. A map of the maze and the shortest path back ([#10](https://github.com/stephennmiller/Mechatronics-Project/issues/10)) are later steps ([#20](https://github.com/stephennmiller/Mechatronics-Project/issues/20))
- Gyro steering in the wall maze: with the gyro the robot also steers back as soon as its nose swings round, before the smoothed distances show it, and holds its direction where no wall is in sight (`KP_GYRO` and `GYRO_FORGET_S`, Section 3). It starts after the first turn that ends at its measured angle, so a gyro mounted upside down never steers, and stops while the gyro hangs, sleeps or does not answer. Without the gyro the robot drives exactly as before. In the simulator 400 of 400 robots now do the full run with 60 cm corridors without a fault, instead of 383, also when the gyro shakes and reads 3 degrees per second wrong while driving (200 robots). With 40 cm corridors it makes no real difference. `KP_GYRO` is a guess, not tuned on a robot ([#20](https://github.com/stephennmiller/Mechatronics-Project/issues/20))
- The simulator has a gyro too, with its own errors and noise. `sim/run.py gyro=0` runs every scenario without it
- Search for a lost line: if one outer IR sensor saw the tape last and the other did not, the robot spins to that side for `LINE_SEARCH_MS` (Section 3), and back again if the tape does not turn up. Before, it always crept straight on and drove off at tight bends. It still creeps straight on over a gap in the middle, where a wall is beside it as the tape ends, and after a sighting shorter than `LINE_SURE_MS` (a mark on the floor). In the simulator 20 cm bends and square corners now work, and 192 instead of 168 of 200 robots do the full run with 60 cm corridors without a fault. Not solved: tape that ends in a T, corners sharper than square, and a gap right behind a tape that crosses at an angle, which it now follows more often than before. A search can take 0.6 s, so the simulator now calls the tape lost after 1.6 s instead of 1 s; no scenario changes its result by that. Not tried on the robot

### Changed

- A call on the Qwiic bus that hangs is now given up after 5 ms (`I2C_TIMEOUT_US`, Section 3) instead of 100 ms
- CI now runs `test/run.sh` before it compiles, so a PR that breaks a tested decision fails `Build`. The Claude review prompt no longer says there are no tests
- A direction change now also writes the MCP23008's direction register, one more I2C write. Unchanged directions still send nothing
- The time between line and wall debug prints is now `DEBUG_PRINT_MS` in Section 3, still 200 ms ([#47](https://github.com/stephennmiller/Mechatronics-Project/issues/47))
- Battery readings during a turn no longer count towards `BATT_LOW_READS`. A turn that runs into `TURN_TIMEOUT_MS` sags the pack for longer than those 4 readings and would have ended the run
- The simulated robot no longer has the two front corner tabs, which were removed from both decks in the CAD. They stuck out about 4 mm. No simulator scenario changes between pass and fail

### Fixed

- **Wiring:** the left and right motors were on the wrong L298N channels. The driver sits with OUT1/OUT2 on the robot's right, so the right motors now use channel A (D5, GP0, GP1) and the left motors channel B (D6, GP2, GP3). Wired to the nearest terminals, the old sketch steered toward the walls. If your robot is wired the old way, swap the left and right motor wires at the driver. The README now also says how to find each motor's M+ tab. Checked in the tests and the simulator, not on the robot
- One low battery reading no longer ends the run. Motor current in a turn or a stall pulls the pack down for a moment, so the robot now stops only after `BATT_LOW_READS` (Section 3, 4) readings in a row below `VOLTAGE_THRESHOLD`, which takes 1.5-2 s. A low first reading at startup, with the motors still off, stops it at once as before
- After a brief loss of its 3.3 V, the MCP23008 came back with all pins as inputs but still answered, so the motors stayed dead with no expander error. They now work again at the next direction change
- One lost write to the MCP23008 at the start of a turn could leave one side's motors off for the whole turn with no error, because the other side's write hid the failure. On the other side it ended the run. While driving, a lost write is now tried once more, and if that fails too the robot stops with the expander error. Checked in the tests, not on the robot
- A gyro cut off in the middle of a reading (the UNO is reset, or noise adds a clock pulse) can hold the Qwiic data line low. No direction write got through then, so the robot stopped, or did not start until its power was switched off. The robot now frees the line with up to 9 clock pulses, at startup and when a direction write has failed twice (`I2C_FREE_CLOCKS` and `I2C_FREE_STEP_US`, Section 3). If that does not help it stops with the expander error as before. Checked in the tests, not on hardware
- Encoder ticks were dropped while the wheels rolled on after a stop, so the measured distance came out short each time. They now count in the direction last driven, until the wheels have stopped. After the final stop the robot measures for `FINAL_COAST_MS` (Section 3, 1 s) before the exit blink or the run log's Wi-Fi. Checked in the simulator, not on the robot ([#46](https://github.com/stephennmiller/Mechatronics-Project/issues/46))
- Following a line, the measured distance came out about 20% short in the simulator, and the speeds in the run log too low. A strong correction reverses the inner wheels for a moment, too weakly to turn them back, but their edges counted as backward. A reverse weaker than `ENC_MIN_REVERSE_PWM` (Section 3, 80) no longer changes the counting direction ([#31](https://github.com/stephennmiller/Mechatronics-Project/issues/31))
- **Wiring (shield guide):** it said R3 and R4 can be left out if the UNO has its own Qwiic pull-ups. It has, but they are too weak for 400 kHz over the cables, so fit both
- README and sketch comments: they still described the hand-wired proto shield. They now describe shield V1.1
- Shield spec: it said not to cut the harness yet, because the cut list was for the proto shield. The cut list has been remade for V1.1

## [v3.0.1](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v3.0.1) - 2026-12-22 ([#57](https://github.com/stephennmiller/Mechatronics-Project/pull/57))

### Fixed

- **Wiring (README):** it said the L298N's `5V` output can power the UNO. It must not: remove the 5V-EN jumper, feed the L298N's `5V` terminal from the UNO's 5V pin, and feed the UNO's `VIN` from the battery
- README parts list: added the wheel encoders, fuse, power switch and motor noise capacitors

## [v3.0.0](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v3.0.0) - 2026-12-22 ([#50](https://github.com/stephennmiller/Mechatronics-Project/pull/50), [#51](https://github.com/stephennmiller/Mechatronics-Project/pull/51), [#52](https://github.com/stephennmiller/Mechatronics-Project/pull/52), [#53](https://github.com/stephennmiller/Mechatronics-Project/pull/53), [#54](https://github.com/stephennmiller/Mechatronics-Project/pull/54), [#55](https://github.com/stephennmiller/Mechatronics-Project/pull/55))

### Added

- Wheel-stall detection (signal 4 in `checkStuck()`): a side driven at `STALL_MIN_PWM` (120) or more with no encoder edge for `STALL_TIMEOUT_MS` (300 ms) triggers the back-up-and-turn recovery, so a stall no longer overloads the L298N for 3 s. It covers line following, wall following and spin turns
- **Wiring:** C6, 100 nF from A4 to GND on the shield, filters motor noise off the battery reading
- `docs/SHIELD_PCB_SPEC.md`: draft spec for a custom shield PCB to replace the hand-wired proto shield
- `test/run.sh`: runs the real sketch on a computer against scripted sensor readings
- `sim/run.py`: drives the real sketch around virtual mazes, with a pass or fail per scenario and a replay to watch in a browser
- `JUNCTION_ENTRY_MM` (Section 3, 200 mm): how far the robot drives into a junction before it turns
- `EXIT_CONFIRM_MM` (700 mm) and `CROSSING_MIN_MM` (200 mm) in Section 3, for telling the exit from a crossing
- `JUNCTION_COOLDOWN_MS` (Section 3, 1500 ms): junctions are ignored for this long after a junction turn starts
- `JUNCTION_MIN_MM` (Section 3, 100 mm): how far both sides must stay open before a wall ahead counts as a T-junction
- `MazeRobot/PlaceNet.h`: a small neural network that guesses where in the maze the robot is from its last 8 distance readings (`PLACE_EVERY_MS`, Section 3). It prints the guess and does not drive. `ml/train.py` trains it in the simulator; `ml/BoardCheck` checks it on a bare board

### Changed

- **Wiring: battery divider R1 30 kΩ → 56 kΩ.** Fit it together with this firmware. New firmware with 30 kΩ never sees a low pack; old firmware with 56 kΩ reads a full pack as about 5.1 V and goes to the error state
- **Wiring:** the 10 kΩ pull-downs on ENA and ENB (R5, R6) sit on the proto shield, not at the L298N, where ENA and ENB have no GND pin nearby (`docs/SHIELD_BUILD.md`)
- The battery is read against the R4's internal 1.43 V reference instead of the 5 V rail, which sags in a stall and made the pack read high. Trim `BATT_VREF` once against a meter, using the new `BATT` debug line
- `VOLTAGE_THRESHOLD` 6.5 → 6.8 V (3.4 V per cell), to keep VIN above the R4's 6 V minimum when a stall sags the pack
- `TURN_SPEED` 75 → 180 and `BACKUP_SPEED` 75 → 110. At 75 the four TT motors (through the L298N on 2S) give under half the torque a ~1 kg skid-steer needs to scrub round in a spin turn, and backing up may not start on a low battery. `TURN_90_DURATION` must be recalibrated on the floor
- Line-lost creep in `followLine()` runs at `SLOW_SPEED` (100) instead of half of it (50), which may not start on a low battery

### Fixed

- Stuck watchdog false alarms: with nothing in range ahead, no distance changed while driving, so the robot declared itself stuck every 3 s and stopped in `STATE_ERROR` after 10 s, on an open line maze or in a straight corridor. Wheel encoder edges on both sides now also count as movement when nothing is within `WALL_FAR_THRESH` ahead
- A straight corridor was taken for a T-junction, so the robot kept turning left into the wall. A junction is now open on both sides, whatever is ahead, which also catches a T whose far wall is 30-50 cm away
- The same junction set off one turn after another. After a junction turn the robot now drives straight out before it looks for the next one
- At the exit the robot saw a four-way and turned before it stopped. Junctions now have to last, and readings beyond `EXIT_THRESHOLD` on all three sensors no longer count towards one
- The robot steered to 25 cm from one wall whatever the corridor width, which put it 2-3 cm from the other wall in a 40 cm corridor. It now steers for the middle, and beside a single wall it keeps the distance it had there. `WALL_SETPOINT` is only the starting value
- The robot drove past an opening on one side, even if it was the only way out. `STRATEGY_LEFT_WALL` now turns into openings on the left and `STRATEGY_RIGHT_WALL` into openings on the right, **dead ends included**
- The robot turned at the edge of a junction, as soon as the side sensors saw it, and clipped the walls or drove back the way it came. It now drives `JUNCTION_ENTRY_MM` in first
- The robot stopped inside the maze, thinking it was out, at crossings with long arms and just after some junction turns. It now drives `EXIT_CONFIRM_MM` with every side open before it stops, so **it stops about 70 cm past the exit and needs 1.3 m clear ahead of it and 1 m to each side**. If a wall comes back first it was a crossing, and it takes the junction turn
- Two missed ultrasonic echoes, one on each side, could set off a junction turn in a straight corridor
- Stopped by a wall ahead, the robot turned away from the wall it had last noted beside it. That note says nothing at a T, and is never made in corridors wider than about 60 cm, so it could turn the wrong way at a T in a 40 cm corridor (where the far wall comes before the drive-in ends) and at corners in 80 cm corridors. It now turns to the side that is open, and makes the junction turn when both are
- IR calibration got tape and floor the wrong way round when the tape was under only the middle sensors. **Calibration steps changed:** start centered on the line, sweep both ways so all four sensors cross the tape, and end on the line (README)
- Section 9 and 10 header comments described the steering backwards (the code was right)

## [v2.0.0](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v2.0.0) - 2026-12-16 ([#39](https://github.com/stephennmiller/Mechatronics-Project/pull/39), [#40](https://github.com/stephennmiller/Mechatronics-Project/pull/40))

### Added

- Wheel encoders: four LM393 slot sensors counted by interrupts on D8, D12, D0 and A5 (IRQ channels from the UNO R4 core 1.5.3 pin table). `encoderUpdate()` fills `odomTicks[]` and `odomSpeedMmS[]` per side; `setup()` checks every encoder pin was granted an interrupt
- MCP23008 I/O expander on the Qwiic bus (`Wire1`) drives L298N IN1–IN4 from GP0–GP3, leaving the native interrupt pins for the encoders. A direction write happens only when the bits change; if the expander stops acknowledging, the robot stops and enters the error state
- New Section 3 tunables: `ENC_SLOTS_PER_REV`, `WHEEL_DIAMETER_MM`, `ENC_SPEED_WINDOW_MS`, `ENC_DEBUG_MS`, `EXP_I2C_HZ`
- `docs/SHIELD_BUILD.md`: build sheet for the proto shield (MCP23008, battery divider, Qwiic pads)

### Changed

- **Board: Arduino Mega 2560 → Arduino UNO R4 WiFi.** The UNO has 20 I/O pins, so the pin map in Section 2 is rewritten: motor PWM on 5/6 (direction on the expander); ultrasonics on 2/3, 4/9, 10/11; IR and battery unchanged on A0–A4
- Motors: one L298N, each channel driving one side's two motors in parallel. `NUM_MOTORS` is 2, `motorL`/`motorR` replace the four per-motor structs, and `TRIM_LEFT`/`TRIM_RIGHT` replace the four per-motor trims. `driveTank()` keeps its signature
- **Wiring:** ENA and ENB each need a 10 kΩ pull-down to GND, so the motors stay off while the UNO resets or takes an upload (README)
- Status LEDs are drawn on the built-in 12x8 LED matrix: `setLed(LED_*, on)` replaces `digitalWrite(PIN_LED_*, …)`; the six external LEDs and resistors are no longer needed
- CI compiles for `arduino:renesas_uno:unor4wifi` (core 1.5.3)
- `randomSeed()` takes noise from the IR inputs instead of floating A5, which is now an encoder input

## [v1.4.1](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v1.4.1) - 2026-08-11 ([#38](https://github.com/stephennmiller/Mechatronics-Project/pull/38))

### Added

- `.github/workflows/build.yml` — compiles the sketch for `arduino:avr:mega` with `--warnings all` on every PR and push to `main`, and posts a flash/SRAM size table to the run summary
- `.github/workflows/claude-review.yml` — automated Claude review of every non-draft PR, prompted for embedded failure modes (SRAM pressure, `millis()` rollover, 16-bit `int` overflow, blocking calls in `loop()`) rather than a generic web-app checklist
- CI setup instructions in README and `CLAUDE.md`

## [v1.4.0](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v1.4.0) - 2026-02-23 ([#37](https://github.com/stephennmiller/Mechatronics-Project/pull/37))

### Added

- `calibrateIRSensors()` function in Section 8 — 4-second auto-calibration routine at startup that samples on-line and off-line surfaces, computes per-sensor thresholds, and auto-detects polarity via majority vote
- `irLineThresh[]`, `irNoLineThresh[]`, `irHighOnLine`, `irCalibrated` globals in Section 6 for runtime calibration state
- `NUM_IR_SENSORS`, `IR_CAL_DURATION_MS`, `IR_CAL_SETTLE_MS`, `IR_CAL_SAMPLE_INTERVAL`, `IR_CAL_MIN_RANGE` calibration constants in Section 3
- LED feedback during calibration: fast blink (phase 1), solid ON (phase 2), error blink on failure
- Debug output of per-sensor min/max/threshold/noLine values after calibration
- Calibration usage instructions in README

### Changed

- `readIRSensors()` now uses per-sensor `irLineThresh[i]` and runtime `irHighOnLine` instead of compile-time `IR_LINE_THRESHOLD` and `IR_HIGH_ON_LINE`
- `linePosition()` uses runtime `irHighOnLine` instead of compile-time `IR_HIGH_ON_LINE`
- `lineCount()` and `linePosition()` loop bounds use `NUM_IR_SENSORS` instead of hardcoded `4`
- `isWallMazeTransition()` uses per-sensor `irNoLineThresh[i]` and runtime `irHighOnLine`
- `setup()` replaces the 3-second countdown with `calibrateIRSensors()` call
- Renamed `IR_HIGH_ON_LINE`, `IR_LINE_THRESHOLD`, `IR_NO_LINE_THRESH` to `IR_DEFAULT_HIGH_ON_LINE`, `IR_DEFAULT_LINE_THRESH`, `IR_DEFAULT_NO_LINE_THRESH` (hardcoded fallback values)

## [v1.3.0](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v1.3.0) - 2026-02-23 ([#36](https://github.com/stephennmiller/Mechatronics-Project/pull/36))

### Added

- `JunctionStrategy` enum with four maze-solving strategies: `STRATEGY_LEFT_WALL`, `STRATEGY_RIGHT_WALL`, `STRATEGY_ALTERNATING`, `STRATEGY_RANDOM`
- `getJunctionTurn()` function in Section 7 that returns a `TurnDir` based on the active strategy
- `junctionStrategy` and `junctionCount` globals in Section 6 for strategy selection and junction tracking
- `PIN_RANDOM_SEED` constant in Section 2 for the floating analog pin used by `randomSeed()`
- Debug logging of strategy name at startup and turn direction at each junction

### Changed

- Junction handling in `followWall()` now calls `getJunctionTurn()` instead of hardcoded `TURN_LEFT`

## [v1.2.1](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v1.2.1) - 2026-02-22 ([#35](https://github.com/stephennmiller/Mechatronics-Project/pull/35))

### Added

- `USIndex` enum (`US_FRONT`, `US_LEFT`, `US_RIGHT`) replacing raw `[0]`/`[1]`/`[2]` indices on `dist[]` and `distFiltered[]`
- `BACKUP_SPEED` constant replacing `BASE_SPEED / 2` in `startBackupAndTurn()`
- `LINE_MIN_SPEED` constant (`-50`) allowing negative wheel speeds in `followLine()` for sharper PID corrections
- `NUM_MOTORS` constant replacing magic `4` in motor loop iterations
- `stateTimer` FSM invariant comment documenting single-timed-state design

### Changed

- `readUltrasonicSensors()` now uses front-priority scheduling: front sensor reads every call, left/right alternate — halves obstacle detection latency (~90ms to ~60ms)
- `followLine()` PID constrain floor changed from `0` to `LINE_MIN_SPEED` (`-50`)
- `DEBUG_PRINTF` buffer increased from 80 to 120 characters
- `VOLTAGE_SCALE` macro now has explicit parentheses around division: `(((R1+R2)/R2) * (5.0/1023.0))`

## [v1.2.0](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v1.2.0) - 2026-02-22 ([#34](https://github.com/stephennmiller/Mechatronics-Project/pull/34))

### Added

- Stuck detection watchdog (`checkStuck()`) with three independent signals:
  - Ultrasonic stagnation — no `distFiltered[]` change >2 cm for 3 seconds
  - PID-output saturation — control output pinned near ±255 for 3 seconds
  - Turn timeout — `STATE_TURNING` exceeds 2 seconds
- Auto-recovery via `startBackupAndTurn()` with alternating left/right escape direction
- Escalation to `ERROR_STATE` after 2 failed retries within a 5-second cooldown window
- `NUM_US_SENSORS` constant replacing magic number 3 in sensor arrays
- `lastPidOutput` global for PID saturation tracking
- `docs/ARCHITECTURE.md` with Mermaid state machine diagram, loop execution flow, stuck detection algorithm description, and file layout table
- Constants: `STUCK_TIMEOUT_MS`, `STUCK_DIST_THRESHOLD`, `STUCK_MAX_RETRIES`, `STUCK_COOLDOWN_MS`, `STUCK_PID_THRESHOLD`, `TURN_TIMEOUT_MS`

### Fixed

- Use `%d` with `(int)` casts in `DEBUG_PRINTF` instead of `%.0f` — AVR `snprintf` does not support float format specifiers
- Skip long-range sensors (>`WALL_FAR_THRESH`) in stuck movement check to prevent HC-SR04 noise from causing false snapshot refreshes

## [v1.1.0](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v1.1.0) - 2026-02-21 ([#33](https://github.com/stephennmiller/Mechatronics-Project/pull/33))

### Added

- Dead-end detection in `followWall()` — walls on all three sides trigger a single backup + 180-degree U-turn instead of two 90-degree recovery cycles
- `TURN_180_DURATION` constant for tuning U-turn timing
- `pendingTurnDuration` global to carry turn duration through the backup-then-turn state sequence
- Optional `duration` parameter to `startTurn()` and `startBackupAndTurn()` with defaults preserving existing behavior

## [v1.0.1](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v1.0.1) - 2026-02-21 ([#2](https://github.com/stephennmiller/Mechatronics-Project/pull/2))

### Fixed

- Replace `DEBUG_PRINTF` calls using `%f` with chained `Serial.print()` — AVR `snprintf` does not support `%f`, so debug output was printing garbage
- Use `distFiltered[0]` instead of raw `dist[0]` for front obstacle check, preventing false triggers from noisy 0 cm spikes
- Initialize `dist[]` to `MAX_DISTANCE` to prevent phantom 0 cm walls during the first 3 loop iterations
- Clamp trim in `motorSet()` to preserve motor direction — adjusted speed stays within `[1, 255]` or `[-255, -1]`

### Changed

- Make `irPins[]` and `sonars[]` `static const` to avoid rebuilding constant arrays on the stack every `loop()` iteration

## [v1.0.0](https://github.com/stephennmiller/Mechatronics-Project/releases/tag/v1.0.0) - 2026-02-21 ([#1](https://github.com/stephennmiller/Mechatronics-Project/pull/1))

### Added

- Dual-mode navigation: line following (IR PID) transitions automatically to wall following (ultrasonic PID)
- Non-blocking 7-state FSM with millis()-based timers
- Isolated PID controllers for line and wall modes with two-layer anti-windup
- Motor abstraction with per-motor trim offsets, signed speed convention, coast and active brake modes
- Dynamic wall selection with debounced switching
- Left-wall-following strategy at T-junctions and four-way intersections
- Exit detection when all three ultrasonic sensors read open space
- Staggered ultrasonic reads (one per loop) to prevent echo crosstalk
- EMA-filtered distances for stable navigation
- 3-second startup countdown with LED blinks
- Low-battery detection with automatic error state and motor shutdown
- Single config section at the top of `MazeRobot.ino` for all tunable constants
