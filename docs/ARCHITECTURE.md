# MazeRobot

Autonomous maze-solving robot for Arduino UNO R4 WiFi using IR and ultrasonic sensors with PID control.

## State Machine

The robot is driven by a non-blocking finite state machine. The `loop()` function never blocks; all timed actions (turns, pauses, mode-switch delays) use `millis()`-based `Timer` structs so that sensors continue to be read and the battery continues to be checked even during multi-step maneuvers. Each state returns from `loop()` quickly (target < 50 ms), and transitions happen by setting `currentState` to a new value that takes effect on the next iteration.

```mermaid
stateDiagram-v2
    [*] --> LINE_FOLLOWING

    LINE_FOLLOWING --> MODE_SWITCH : line lost + walls detected
    LINE_FOLLOWING --> BACKING_UP : stuck detected
    LINE_FOLLOWING --> ERROR : low battery / max retries

    MODE_SWITCH --> WALL_FOLLOWING : timer expires

    WALL_FOLLOWING --> BACKING_UP : front obstacle / stuck detected
    WALL_FOLLOWING --> EXIT_FOUND : all sensors open for 700 mm
    WALL_FOLLOWING --> ERROR : low battery / max retries

    BACKING_UP --> TURNING : timer expires
    BACKING_UP --> ERROR : low battery

    TURNING --> WALL_FOLLOWING : angle reached and still (no gyro: timer expires)
    TURNING --> ERROR : low battery

    EXIT_FOUND --> [*]
    ERROR --> [*]
```

## Loop Execution Flow

Each iteration of `loop()` follows these steps. Once the robot has stopped (`ERROR_STATE` or `EXIT_FOUND`) it only serves the run log (see below).

1. **Check battery** -- every 500 ms, read the voltage divider on A4 against the internal 1.43 V reference (average of 8 samples). Enter `ERROR_STATE` after `BATT_LOW_READS` (4) readings in a row below `VOLTAGE_THRESHOLD`, so a dip from motor current does not end the run. Readings during a turn do not count. A low first reading after a reset, with the motors still off, is enough by itself.
2. **Read all sensors** -- sample the 4 IR reflectance sensors (`readIRSensors()`) and one ultrasonic sensor per cycle with EMA filtering (`readUltrasonicSensors()`), then note them in the run log (`logRun()`).
3. **Check stuck** -- if in `LINE_FOLLOWING` or `WALL_FOLLOWING`, compare current filtered distances against a stored snapshot. If nothing has changed by more than 2.0 cm for 3000 ms (and, with nothing in range ahead, the wheels are not turning), trigger recovery or escalate to `ERROR_STATE`. A wheel stall or an overlong turn triggers the same recovery.
4. **Execute current state's logic** -- a `switch` on `currentState` dispatches to the appropriate handler (e.g., `followLine()`, `followWall()`, timer checks).
5. **State logic may change `currentState`** -- any handler can set `currentState` to a new value, which takes effect on the next iteration.

## Stuck Detection & Recovery

The stuck-detection watchdog monitors the robot using four independent signals:

1. **Ultrasonic stagnation** -- during `LINE_FOLLOWING` and `WALL_FOLLOWING`, a snapshot of the `distFiltered[]` array is captured at watchdog start and whenever the robot re-enters a monitored state from a non-monitored state (e.g. returning to `WALL_FOLLOWING` after a turn). Each loop iteration, the watchdog compares current filtered distances against the snapshot. If no sensor value has changed by more than 2.0 cm for a continuous 3000 ms window, the robot is declared stuck. When nothing is within `WALL_FAR_THRESH` (50 cm) ahead, driving straight changes no distance (steady side walls, or open floor with no echo), so encoder edges on both sides also restart the window. With a wall in range ahead they do not, so wheels slipping against it still count as stuck.
2. **PID-output saturation** -- during `LINE_FOLLOWING` and `WALL_FOLLOWING`, the watchdog tracks how long the PID control output stays within `STUCK_PID_THRESHOLD` of its +/- limit. Sustained saturation for 3000 ms indicates the robot is pushing against an obstacle it cannot overcome. The saturation timer resets whenever ultrasonic movement is detected.
3. **Turn timeout** -- during `STATE_TURNING`, if a turn exceeds `TURN_TIMEOUT_MS` the robot is assumed physically unable to complete the rotation. If the gyro was in use it may also be reading wrong, so turns are timed for the rest of the run.
4. **Wheel stall** -- during `LINE_FOLLOWING`, `WALL_FOLLOWING` and `STATE_TURNING`, a side driven at `STALL_MIN_PWM` (120) or more with no encoder edge for `STALL_TIMEOUT_MS` (300 ms) is stalled. This protects the L298N, which a stalled pair of motors overloads. Backing up runs below `STALL_MIN_PWM` and is not checked.

Recovery is handled by `startBackupAndTurn()`. The turn direction alternates with each retry: odd-numbered retries turn left, even-numbered retries turn right. This prevents the robot from repeating the same failed escape path. A retry counter tracks the number of recovery attempts within a 5000 ms cooldown window.

If the retry counter reaches 2 without the robot making meaningful progress, the watchdog escalates to `ERROR_STATE` and the robot stops permanently (requiring a hardware reset).

The distance snapshot and PID saturation timer are captured fresh whenever the robot transitions into `LINE_FOLLOWING` or `WALL_FOLLOWING` from a state where stuck detection is not active. This prevents false positives during turns and backup maneuvers, where the robot is intentionally moving but the filtered distances may not change significantly.

## Steering between walls

With a wall in sight on both sides, the robot steers for the middle, however wide the corridor is. Beside a single wall it keeps the distance it had in the middle, so it does not swerve when the other wall ends. `WALL_SETPOINT` (25 cm) is only used until both walls have been in sight once. With no wall on either side it drives straight.

With the gyro it also steers back what its nose has swung (`gyroSwing()`, Section 8), by `KP_GYRO` PWM for each degree. The gyro shows a swing at once, the smoothed distances only later. It also works where no wall is in sight. A swing counts from the end of the last turn and is forgotten over about `GYRO_FORGET_S`, for two reasons: the gyro drifts, and which way the corridor runs is only known from the walls. So the walls decide where the robot drives, and the gyro only steadies it.

The gyro does not steer:

- before a turn has ended at its measured angle, because one mounted upside down would steer the robot into the wall
- once `gyroGiveUp()` was called
- while it reads exactly 0: it has restarted and is asleep, until the next turn wakes it
- while it gives the same reading `GYRO_SAME_READS` times in a row: it hangs, and what it says about the nose is no longer true
- in a loop where it does not answer, or was last read more than `GYRO_GAP_MS` ago; the swing then starts again from 0. A lost reading alone does not give the gyro up, but the next turn does if it is really gone

This part of the steering is left out of the PID output that stuck detection watches.

## Junctions

In `WALL_FOLLOWING`, a junction is open (more than `WALL_FAR_THRESH`, 50 cm) on both sides for `JUNCTION_ENTRY_MM` (200 mm) of driving: a T if there is a wall ahead, a four-way if not. The side sensors are ahead of the wheels, so at the first open reading the robot itself is still in the corridor and would clip the walls if it turned there. `junctionStrategy` picks the turn. Walls on both sides are a corridor. With only one side open, `STRATEGY_LEFT_WALL` turns left into an opening on the left and drives straight past one on the right, which it takes on the way back if straight on was a dead end. `STRATEGY_RIGHT_WALL` is the mirror image. The other two strategies pass every opening on one side. The sensor on the turning side must have seen a wall once before, so a dead or unplugged one is not taken for an opening. For the same reason the robot drives past an opening right where the tape ends. The raw side readings must agree with the filtered ones, so a missed echo does not look like a junction.

When all three raw readings are beyond `EXIT_THRESHOLD` (100 cm), the robot is either out of the maze or in a crossing with long arms. It can't tell which from where it stands, so it drives on and measures the distance with the encoders (`isExitFound()`):

- Still open after `EXIT_CONFIRM_MM` (700 mm, longer than a corridor is wide): it is the exit.
- A wall comes back on either side first: it was a crossing. The robot backs into it and makes the junction turn. An open stretch shorter than `CROSSING_MIN_MM` (200 mm) is ignored as missed echoes.

The distance ahead counts from where the open stretch began, so a room wall 1.3 m or more past the exit does not hide it. A closer one looks like a T-junction, and the robot turns. A turn starts the measurement again.

A wall closer than `FRONT_OBSTACLE_DIST` (15 cm) ahead stops the robot before any of this is settled: it backs up and turns to the side that is open. If both sides have been open for `JUNCTION_MIN_MM` (100 mm) of driving, it is a T whose far wall came before the drive-in ended, as it does in corridors narrower than about 45 cm, and the robot makes the junction turn. One missed echo at a corner also reads as both sides open, but only for a loop or two, which is what the distance is for. With walls on both sides, or while `JUNCTION_COOLDOWN_MS` is running (the open side is then the junction the robot has just turned in), it turns away from the wall it last noted as the near one.

For `JUNCTION_COOLDOWN_MS` after the turn starts, new junctions are ignored. Steering is the same as anywhere else: on whichever walls are in sight, and straight ahead while there are none.

## Turns

`startTurn()` starts the motors and `turnDone()` (Section 8) decides every loop whether the turn is over.

With the gyro it adds up the turn rate, less the rate measured at rest during calibration phase 1. It switches the motors off early, by the angle the robot will still roll on: the present rate times `turnCoastS`. Then it waits until the robot turns slower than `TURN_SETTLED_DPS`, works out how far it really rolled and uses that for the next turn. The first turn of a run has only the guess `TURN_COAST_MS`, so it is the least accurate. The wait makes a turn longer than a timed one, so the junction cooldown is extended by the difference.

Turns are timed (`TURN_90_DURATION`) from the start if no gyro answers or the robot moved in phase 1, and for the rest of the run after two failed reads in a row or a turn that hits `TURN_TIMEOUT_MS`. The turn timer always runs along, so a turn that loses its gyro halfway ends on time. The gyro is woken again before every turn, because one that lost its 3.3 V for a moment still answers but reads 0. If that happens during a turn, the turn ends on time.

Later steps, not built: holding a heading in the line maze, a map of the maze, and the shortest path back.

## Qwiic Bus

The MCP23008 and the gyro share `Wire1`. If the UNO is reset, or noise adds a clock pulse, in the middle of a gyro reading, the gyro can keep the data line low. The core then only reports a busy bus, so no direction write gets through. `i2cStart()` (Section 4) frees the line with up to `I2C_FREE_CLOCKS` (9) clock pulses, each ending in a STOP, and starts `Wire1` again. If the line is high it sends no pulses. They take at most about 0.2 ms, the whole recovery an estimated 0.3 to 0.5 ms.

It runs at startup, and in `motorDir()` after a direction write has failed twice. If the line was held and is free again, the write is tried once more. Otherwise, or if that fails too, the robot stops with the MCP23008 error. This comes from reading the driver's source and is checked in the tests only: the fault has not been seen, nor the cure tried, on hardware.

## Run Log

`logRun()` adds a 20-byte row to a ring buffer of `RUN_LOG_ROWS` (400) every `RUN_LOG_EVERY_MS` (200 ms) and at every change of state, so it holds about the last 80 s. When it is full the oldest rows go, because the end of a run explains the stop. It also counts the run's statistics, except the distance driven in each maze, which `encoderUpdate()` adds up. `noteStop()` adds the last row, before the motors stop, and keeps the reason. It prints nothing, because serial output would delay the stop.

`serveRunLog()` runs only in the two stopped states. The first call prints the statistics and opens the Wi-Fi network, but not before `measureFinalCoast()` has counted the distance the wheels roll on, for `FINAL_COAST_MS` (1 s) after the stop. At the exit that second comes before the blink. After that each visitor gets the log as a text page, whatever they ask for. `WiFiS3` calls wait for the radio, for up to 10 s if it does not answer, which is why none is made while the motors may run. If the network does not start, the robot does not try again until the next reset.

## File Layout

`MazeRobot/MazeRobot.ino` is organized into 13 sequential sections:

| Section | Name | Description |
| ------- | ---- | ----------- |
| 1 | Debug Toggle | Compile-time debug output control |
| 2 | Pin Assignments | Hardware pin definitions |
| 3 | Calibration Constants | Tunable parameters (motor, sensor, PID, stuck detection) |
| 4 | Type Definitions | `PIDController`, `Motor`, `Timer` structs |
| 5 | State Machine | State enum and `TurnDir` enum |
| 6 | Global Instances | Motors, sensors, PID controllers, state variables |
| 7 | Drive Helpers | Motor control functions (tank drive, brake, turn) |
| 8 | Sensor Functions | IR, ultrasonic and gyro reading, end of a turn, swing of the nose |
| 9 | Line Following | PID-based line tracking |
| 10 | Wall Following | PID-based wall tracking with junction detection |
| 11 | State Transitions | Mode switching and exit detection |
| 12 | Error / Battery / Stuck Handling | Safety systems, stuck watchdog and run log |
| 13 | Setup & Main Loop | Initialization and state machine dispatch |

`MazeRobot/PlaceNet.h` holds the place network and `MazeRobot/PlaceWeights.h` its weights, generated by `ml/train.py`. `updatePlace()` (Section 8) notes the three distances every `PLACE_EVERY_MS` while wall following, clears the notes in any other state, and prints the network's guess when it changes. Nothing drives by the guess.

`MazeRobot/RunLog.h` holds the run log's row layout and turns rows and statistics into text.
