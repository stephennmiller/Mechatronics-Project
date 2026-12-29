# Mechatronics Project

Arduino UNO R4 WiFi sketch for a maze-solving robot with line and wall navigation.

## Description

This project implements a maze-solving robot using an Arduino UNO R4 WiFi. The robot navigates a line maze (black tape on a light surface) using 4 IR sensors, then transitions through an overlap zone into a walled maze using 3 ultrasonic sensors. It uses PID control for both modes, a non-blocking state machine, and dynamic wall switching to solve simply-connected mazes.

## Features

- **Dual navigation modes** — line following (IR) and wall following (ultrasonic) with automatic transition
- **PID control** — separate, isolated controllers for each mode with two-layer anti-windup
- **Non-blocking state machine** — no `delay()` calls during navigation; sensors read continuously even during turns
- **Dynamic wall switching** — debounced left/right wall selection based on sensor readings
- **Junction handling** — T-junction, four-way and side-opening detection, solved with the left-hand rule
- **IR auto-calibration** — per-sensor thresholds and polarity detected at startup; falls back to hardcoded defaults on failure
- **Calibration-friendly** — all tunable constants in a single config section at the top of the file
- **Run log over Wi-Fi** — after a finish or a fault, a phone can read what the robot saw and did, and why it stopped
- **Togglable debug output** — `#define DEBUG` compiles serial output in or out
- **Per-motor trim offsets** — compensate for physical motor differences without changing PID gains
- **Turns measured by a gyro (optional)** — 90 and 180 degree turns end at the measured angle; without the gyro they are timed
- **Steering by the gyro (optional)** — in the wall maze the robot also steers back as soon as its nose swings round, before the walls show it
- **L298N short-brake** — active braking for faster stops

## Hardware

### Bill of Materials

| Qty | Component | Purpose | Notes |
| ----- | --------- | ------- | ----- |
| 1 | Arduino UNO R4 WiFi | Main controller | 14 digital I/O (6 PWM), 6 analog inputs, 5 V logic, built-in 12x8 LED matrix used for status |
| 4 | DC gear motors | Drive wheels | One per wheel; skid-steer (tank drive) configuration |
| 4 | Wheels | Locomotion | Sized to match motor shafts |
| 1 | L298N dual H-bridge motor driver | Motor control | Channel A drives both right motors in parallel, channel B both left motors |
| 4 | IR reflectance sensors (analog) | Line detection | Mounted in a row across the front; detect black tape on light surface |
| 3 | HC-SR04 ultrasonic sensors | Wall detection | Front, left, and right facing; 2-200 cm range |
| 4 | LM393 slot-type speed sensors + 20-slot disks, 25 mm | Wheel encoders | One sensor and one disk per wheel |
| 1 | 8V battery pack (e.g., 6xAA or 2S LiPo) | Power supply | Must supply enough current for 4 motors + logic; the battery monitor reads up to 9.4 V |
| 1 | Fuse, 5x20 mm, 3.15 A slow-blow + in-line holder | Short-circuit protection | On the battery's positive lead, before the switch |
| 1 | Power switch, 5 A at 28 V DC or more | Main power | Check the DC rating; many small toggles are rated for AC only |
| 1 | 1N5408 rectifier diode (3 A, 200 A surge) | Reverse-polarity protection for the L298N | Across the battery wires, after the fuse and switch; banded end to positive |
| 4 | Ceramic capacitors, 100 nF, 50 V | Motor noise suppression | One soldered across each motor's tabs |
| 2 | Resistors for voltage divider, 56k + 10k | Battery monitoring | Scale the pack down to under 1.43 V for analog pin A4; on the shield, with 100 nF from A4 to GND |
| 1 | Robot chassis / frame | Structure | Must fit 4 motors, sensors, and the UNO R4 |
| 1 | Maze Robot Shield V1.1, our own board | Carries the MCP23008, battery divider and ENA/ENB pull-downs, and has a plug for every sensor and the motor driver | Not ordered or tested yet. Order files: [hardware/shield/](hardware/shield/). Parts and plugs: [docs/SHIELD_PCB_SPEC.md](docs/SHIELD_PCB_SPEC.md). The older hand-wired version: [docs/SHIELD_BUILD.md](docs/SHIELD_BUILD.md) |
| 1 | Qwiic cable, plugs at both ends | Joins the UNO to the shield | The gyro needs a second one |
| 1 | MCP23008-E/P (DIP-18) + 2× 4.7 kΩ + 100 nF | L298N direction pins over Qwiic | On the shield |
| 1 | Adafruit 3886 (MPU-6050 gyro) + second Qwiic cable, optional | Ends turns at the right angle, steadies the steering in the wall maze | Flat on the top deck, see the wiring below |
| - | Dupont jumper wires, standoffs | Wiring | As needed for connections |

### Wiring Summary

Pin numbers are the UNO's. On the shield every sensor and the L298N has its own plug, listed in [docs/SHIELD_PCB_SPEC.md](docs/SHIELD_PCB_SPEC.md#2-connectors).

**Motor Drivers (L298N):**

| Channel | Motors (wired in parallel) | PWM Pin | Direction Pins |
| --------- | ------- | --------- | ---------------- |
| A (OUT1/OUT2) | Right front + right rear | 5 | MCP23008 GP0, GP1 |
| B (OUT3/OUT4) | Left front + left rear | 6 | MCP23008 GP2, GP3 |

- The L298N sits with its power terminals toward the front, so OUT1/OUT2 are on the robot's right. If you mount it the other way round, the sides swap
- Before soldering, find each motor's M+ tab: put 3–6 V across the two tabs and note which one is on + when the wheel turns forward. Wire M+ to OUT1 (right) or OUT3 (left), and the other tab to OUT2 or OUT4. The front and rear motors of a side sit turned round from each other, so their M+ tabs are at different heights. Wired alike by height, the two motors would push against each other
- IN1–IN4 come from an MCP23008 I/O expander on the shield, which a Qwiic cable joins to the UNO's Qwiic socket (`Wire1`, 3.3 V, address 0x20: A0–A2 to GND, RESET to 3.3 V, 4.7 kΩ pull-ups on SDA/SCL, 100 nF across VDD/VSS). A 3.3 V high is above the L298's 2.3 V input threshold
- If the expander does not answer at startup, or stops answering during a run, the robot stops and enters the error state

- Connect the L298N's `VCC` to the battery pack positive terminal (through the fuse, then the power switch)
- Connect the L298N's `GND` to common ground (shared with Arduino GND)
- Connect the 1N5408 across the L298N's `VCC` and `GND` wires, on the L298N side of the switch, with its **banded end to `VCC`**. If the battery is ever reversed, the diode conducts and blows the fuse. Fitted backwards it shorts the battery, so check the band before switching on. Don't put it in series: its voltage drop could take `VIN` below the UNO's 6 V minimum
- Remove the L298N's `5V-EN` jumper. Its `5V` terminal is then an input: feed it from the UNO's 5V pin, and feed the UNO's `VIN` from the battery, after the power switch. Never power the UNO from the L298N's `5V` terminal; two regulators would fight on one rail
- **Never plug an adapter into the UNO's DC jack while the battery is connected.** The jack is wired to `VIN`, so the adapter would push current into the pack with no charge control, and a lithium pack can catch fire. Tape over the jack
- Two TT motors per channel can draw ~2 A at stall, the L298N's per-channel limit. The firmware backs off when a side driven at `STALL_MIN_PWM` or more has no encoder edges for `STALL_TIMEOUT_MS`; slower stalls are not caught, so don't hold the robot stalled
- The ENA/ENB jumpers must be **removed** — the PWM pins replace them
- 10 kΩ pull-downs from D5 (ENA) and D6 (ENB) to GND sit on the shield (R5 and R6). While the UNO resets or takes an upload the PWM pins float, and the MCP23008 (RESET tied to 3.3 V) keeps driving the last direction; the pull-downs keep both channels off until `setup()` drives the PWM pins

**Gyro (Adafruit 3886, MPU-6050), optional:**

- Mount it flat on the top deck, chip side up. Which way it points does not matter. If it has to go upside down, set `GYRO_SIGN` to -1 (Section 3)
- It goes between the UNO and the shield: one Qwiic cable from the UNO's Qwiic socket to the gyro, one from the gyro to the shield. That gives it 3.3 V and `Wire1`. Its address is 0x68 (leave `AD0` open), so it does not clash with the MCP23008
- **A loose plug there also cuts off the MCP23008**, and without that the robot stops with an error. Fix both cables so they can't shake loose
- Without the gyro, or if it stops answering, turns are timed (`TURN_90_DURATION`) and only the walls steer for the rest of the run. The robot drives on, and the serial monitor says `GYRO off, turns are timed` and why

**IR Sensors:**

| Sensor | Position | Pin |
| -------- | ---------- | ----- |
| IR1 | Leftmost | A0 |
| IR2 | Center-left | A1 |
| IR3 | Center-right | A2 |
| IR4 | Rightmost | A3 |

- Mount in a straight line across the front of the chassis, evenly spaced to span the tape width
- Power from Arduino 5V; signal wire to the analog pin

**Ultrasonic Sensors (HC-SR04):**

| Sensor | Direction | Trig Pin | Echo Pin |
| -------- | ----------- | ---------- | ---------- |
| Front | Forward | 2 | 3 |
| Left | Left side | 4 | 9 |
| Right | Right side | 10 | 11 |

- Power from Arduino 5V; GND to common ground
- Mount at consistent height (~5-10 cm from ground) for reliable wall detection

**Wheel Encoders (LM393 slot sensors, 20-slot disks):**

| Wheel | Pin | IRQ channel |
| ----- | --- | ----------- |
| Left front | D8 | 9 |
| Left rear | D12 | 5 |
| Right front | D0 | 6 |
| Right rear | A5 | 2 |

- Power from 5V; `DO` to the pin above, `AO` unused
- The interrupt pins come from the UNO R4 core 1.5.3 pin table (`variants/UNOWIFIR4/pinmux.inc`); Arduino's documentation lists only D2/D3. `setup()` enters the error state if any encoder pin is refused an interrupt
- `encoderUpdate()` gives signed ticks (`odomTicks[]`) and speed in mm/s (`odomSpeedMmS[]`) per side every 100 ms. The disks give no direction, so each edge takes the sign of that side's last motor command, also while the wheels roll on after a stop. A reverse weaker than `ENC_MIN_REVERSE_PWM` (Section 3, 80) only slows the wheel, so the edges stay forward

**Status display (no wiring):**

The six status indicators are drawn on the UNO R4 WiFi's built-in 12x8 LED matrix as 2-column blocks, left to right:

| Block | Indicator | Meaning |
| ----- | --------- | ------- |
| 1 | Power | Robot is running |
| 2 | Error | Fault detected (e.g., low battery) |
| 3 | Line | Line-following mode active |
| 4 | Wall | Wall-following mode active |
| 5 | Right | Following right wall |
| 6 | Left | Following left wall |

D0 is a wheel encoder input; D1, D7 and D13 are free (USB serial on the R4 does not use D0/D1). The shield has a window over the LED matrix so the status blocks stay visible.

**Battery Monitor:**

- Voltage divider from battery positive to pin A4 (on the shield; the battery wires go into its screw terminal J14)
- Formula: `R2 / (R1 + R2)` must scale the max battery voltage to under 1.43 V, the UNO R4's internal reference. A4 is read against that reference, not the 5 V rail, which sags when the motors stall
- R1 = 56k, R2 = 10k → 8.4 V * 10/(56+10) = 1.27 V at the pin
- C6, 100 nF from A4 to GND, filters motor noise
- **R1 and the firmware must match.** With R1 = 30k this firmware reads about 9.4 V at any charge and never sees a low pack
- Set `DIVIDER_R1` and `DIVIDER_R2` in Section 3 of `MazeRobot.ino` to your measured resistors, then trim `BATT_VREF` (±5% from board to board) once against a meter

## Dependencies

- [NewPing library](https://bitbucket.org/teckel12/arduino-new-ping/downloads/) (install via Arduino Library Manager)
- Arduino UNO R4 Boards package (Boards Manager), which includes `Arduino_LED_Matrix` and `WiFiS3`

## Setup

1. Wire the components as per the pin definitions in Section 2 of `MazeRobot.ino`.
2. Install the NewPing library in the Arduino IDE.
3. Upload `MazeRobot.ino` to your Arduino UNO R4 WiFi.

## Continuous Integration

Two GitHub Actions workflows run on every pull request:

| Workflow | What it does |
| --- | --- |
| `Build` | Runs `test/run.sh`, then compiles the sketch for `arduino:renesas_uno:unor4wifi` with `--warnings all` and posts flash/SRAM usage to the run summary. |
| `Claude Review` | Reviews the diff for embedded-specific problems — SRAM pressure, `millis()` rollover, 16-bit `int` overflow, blocking calls in `loop()`. |

A green `Build` means the sketch compiles and its decisions pass the scripted tests. PID gains, turn timing and the wiring still need the hardware.

To run the same checks locally:

```
test/run.sh
arduino-cli core install arduino:renesas_uno@1.5.3
arduino-cli lib install NewPing@1.9.7
arduino-cli compile --fqbn arduino:renesas_uno:unor4wifi --warnings all MazeRobot
```

### Enabling `Claude Review`

Two one-time setup steps, both required:

1. Install the [Claude GitHub App](https://github.com/apps/claude) on this repository. The action authenticates to GitHub through the app, so the workflow fails without it.
2. Generate a token with `claude setup-token` and save it as a repository secret named `CLAUDE_CODE_OAUTH_TOKEN` (Settings > Secrets and variables > Actions).

Until the secret exists the job logs a warning and skips rather than failing the PR. `Build` needs no setup and runs immediately.

## Simulator

`sim/run.py` drives the real, unmodified `MazeRobot.ino` around virtual mazes on your computer. It needs Python 3 and a C++ compiler (macOS: `xcode-select --install`).

```bash
sim/run.py
```

It prints a pass or fail for each scenario and writes `sim/out/replay.html`; open that in a browser to watch the runs. To try your own maze, copy `sim/mazes/full.txt` (its comments explain the format) and pass the file. Corridor width and other settings can be changed on the same line:

```bash
sim/run.py my_maze.txt cell=45 speed=300
```

Without a maze file the settings (all but `cell`) apply to every scenario. This runs them all without the gyro, so turns are timed and only the walls steer:

```bash
sim/run.py gyro=0
```

The robot's shape and sensor positions come from the CAD model. Its speed, motor response, turn rate and sensor noise are estimates, so trust the simulator to find mistakes in the logic, not to choose PID gains or `TURN_90_DURATION`. To bring it closer to the real robot, measure these and change them in the settings block at the top of `sim/sim.cpp`: speed at PWM 150 (`speed`), the lowest PWM that moves it (`startPwm`) and the angle turned in `TURN_90_DURATION` (a smaller `track` turns further).

What the gyro changes in the simulator, with robots that differ in speed, grip and gyro error:

| | No gyro | Gyro for turns only (`KP_GYRO` 0) | Gyro for turns and steering |
| --- | --- | --- | --- |
| 90 degree turns, average miss (worst) | 11° (39°) | 2° (7°); the first turn of a run 8° (19°) | the same |
| 180 degree turns, average miss (worst) | 23° (76°) | 3° (9°) | the same |
| Time for a 90 degree turn | 0.3 s | 0.6 s, because it waits until the robot is still | the same |
| Wall maze runs without a fault, 60 cm corridors | 94% | 99% | 2199 of 2200 |
| Wall maze runs without a fault, 40 cm corridors | 75% | 84% | 85% |
| Full run (line, then maze) without a fault, 60 cm corridors, 400 robots | 92% | 96% | 100% |

Not everything gets better. The full run with 40 cm corridors nearly always fails, with the gyro (8% succeed) or without (9.5%), and the four-way with 40 cm corridors fails 6 to 8 times in 10 either way. In a four-way with 50 cm corridors 3 of 200 robots got stuck for good, against 2 without the gyro, because a gyro turn keeps pushing when the tail catches a corner; still, 197 instead of 160 got through without a fault. In a four-way with 80 cm corridors the steering makes failures a little more frequent (36% instead of 32%), unless `JUNCTION_COOLDOWN_MS` is raised to about 3000. None of this has been measured on a real robot.

## Place Network (experimental)

A small neural network guesses where the robot is while it follows walls: corridor, left open, right open, junction, dead end or outside the maze. It reads the last 8 distances of the three ultrasonic sensors (about 0.4 s). **It only advises:** the sketch prints the guess to the serial monitor (`PLACE junction`) and never drives by it.

It was trained on simulated robots in random mazes, then scored once on `sim/mazes/`, which it never saw (1 = always right, every place counting the same):

| | Every echo heard | without dead ends | 10% of echoes missed | without dead ends |
|---|---|---|---|---|
| Distance limits the robot uses today | 0.628 | 0.760 | 0.462 | 0.566 |
| The same kind of limits, tuned on the training drives | 0.749 | 0.765 | 0.633 | 0.656 |
| Network | 0.761 | 0.760 | 0.660 | 0.679 |

With every echo heard, the network only adds dead ends, and tuned limits do that about as well. With missed echoes it is slightly better than tuned limits. Two things to know about the first row: today's limits have no rule for a dead end as such (15 cm ahead is where the robot brakes), and the robot also waits a while before it believes a junction or an exit, which these single guesses do not. About one in four "dead end" guesses is wrong, so don't drive by it.

All of this is simulated; it has not been tried on the robot. On a bare UNO R4 WiFi it takes 0.22 ms per guess.

To train it again, for example after moving a sensor or changing `PLACE_EVERY_MS` (needs numpy):

```bash
ml/train.py collect && ml/train.py train && test/run.sh
```

`ml/train.py score` repeats the comparison above. `ml/BoardCheck` checks the network on a bare board; the commands are at the top of the sketch.

## Calibration

### IR Auto-Calibration (at startup)

IR thresholds and polarity are automatically calibrated each time the robot powers on. The 4-second calibration window has two phases:

1. **Phase 1 (0–1 s):** Hold the robot still, centered on the line, so the tape is under one or both middle IR sensors. The LINE LED blinks fast. The gyro, if fitted, is measured at rest in this second; if the robot moves, turns are timed for that run.
2. **Phase 2 (1–4 s):** Sweep the robot left and right so that **all four** sensors cross the tape, and finish back on the line: it drives off as soon as calibration ends. The LINE LED stays solid.

After calibration, per-sensor thresholds and polarity are printed to the serial monitor. If the calibration fails (e.g., the robot wasn't moved), the ERROR LED blinks 3 times and hardcoded defaults (`IR_DEFAULT_*` in Section 3) are used.

### Manual Tuning

Tune these values in **Section 3** of `MazeRobot.ino`:

| Constant | What to do |
| --- | --- |
| `IR_DEFAULT_*` | Fallback IR thresholds used when auto-calibration fails. |
| `DIVIDER_R1`, `DIVIDER_R2` | Set to your measured voltage divider resistors. |
| `BATT_VREF` | Trim once so the `BATT` reading in the serial monitor matches a meter on the pack. |
| `TRIM_*` | If the robot drifts, adjust per-motor offsets (+/- 30). |
| `TURN_90_DURATION` | Run a turn test and adjust until the robot turns exactly 90 degrees. With a gyro it is only the fallback: to tune it, take the gyro out and plug the shield's Qwiic cable straight into the UNO. |
| `LINE_SEARCH_MS` | How long the robot spins to look for a lost line (the same as `TURN_90_DURATION`). Lower it if it finds the tape it came from and drives back, raise it if it stops short of the line at a square corner. |
| `GYRO_SIGN` | -1 if the gyro is mounted upside down. With the wrong sign the first turn runs for 2 s, then the gyro is not used again in that run. |
| `GYRO_LSB_PER_DPS` | If gyro turns all end the same amount off, scale it: turns that end at 93 instead of 90 degrees need 32.8 × 90/93. |
| `KP_GYRO` | How hard the robot steers back when its nose swings round (4 = 40 PWM for 10 degrees). A first guess: lower it if the nose shakes or the robot is slow back to the middle, 0 switches it off. Set `TRIM_*` and tune `KP/KD_WALL` first, with this at 0. |
| `JUNCTION_ENTRY_MM` | How far to drive into a junction before turning (200, for 50-60 cm corridors; try 300 for 70-80 cm, and `JUNCTION_COOLDOWN_MS` 3000 for 80 cm). Raise it if the tail clips the corridor walls, lower it if the nose hits the far wall. Calibrate `TURN_90_DURATION` first. |
| `JUNCTION_MIN_MM` | How far both sides must stay open before a wall ahead counts as a T-junction (100). Lower it if the robot takes the wrong turn at a T in corridors narrower than 45 cm. |
| `EXIT_CONFIRM_MM` | How far to drive in the open before calling it the exit (700). Keep it longer than your corridors are wide. |
| `KP/KI/KD_LINE/WALL` | Start with Kp only, increase until oscillation, back off 20%, then add Kd and Ki. |

## Usage

- Place the robot at the start of a line maze.
- It follows the line until transitioning to a wall maze (detected when IR confidence drops and walls appear).
- The robot navigates walls, handles junctions, and stops with a victory blink at the exit. To be sure it is out and not in a crossing, it first drives about 70 cm with open space on all three sensors, so keep 1.3 m clear ahead of the exit and 1 m to each side of the opening. With a wall, table or person closer than that it sees a junction, turns, and may drive back into the maze.
- Open the Serial Monitor at **115200 baud** to see debug output (when `DEBUG` is defined).

### Run Log

The robot notes what it sees and does while it drives. When it has stopped, at the exit or because of a fault, it opens its own Wi-Fi network:

1. On your phone, join the network `MazeRobot`. It has no password. If it is not in the list, turn the phone's Wi-Fi off and on. If the phone says there is no internet, stay connected.
2. Open `http://192.168.4.1`. A full log takes about 2.5 seconds. Reload the page to get the same log again.
3. Save the page, then switch the robot off. The log is only in memory, so it goes with the power, and Wi-Fi keeps draining the pack until then.

If you end a run yourself, make the robot stop with a fault first: hold the wheels on both sides until the error light comes on. That should take a few seconds, but it has not been tried on the robot yet. If you just switch it off, the log is gone.

Anyone nearby can read the log. Nobody can control the robot over Wi-Fi, and the robot does not use Wi-Fi while it drives.

The reset button clears the log but does not turn the network off. `MazeRobot` can then stay in the phone's list while the robot drives, but the page loads only once the robot has stopped. If the phone has dropped off the network by then, join it again.

The first lines say why it stopped and sum up the run:

| Name | Meaning |
| --- | --- |
| `run_ms` | Time from the end of calibration to the stop |
| `loops`, `max_loop_ms` | Times round the main loop, and the slowest one (should stay under 50) |
| `turns`, `wall_switches` | Turns started, and changes of the wall it keeps to |
| `line_lost` | Loops in which no sensor saw the tape |
| `min_batt_mv` | Lowest battery reading, 0 = never read |
| `wall_mode_ms` | Time from the start to the switch to wall following, 0 = never |
| `line_mm`, `wall_mm` | Distance driven in the line maze and in the wall maze, from the wheel encoders. Add them for the whole run. Reversing counts, turning on the spot does not |

Below them are the last 400 rows, about 80 seconds, five a second plus one at each change of state. The last row is the moment before the stop. Paste them into a spreadsheet as comma-separated values:

| Column | Meaning |
| --- | --- |
| `ms` | Time since power-on |
| `state` | `line`, `wall`, `turn`, `backup` or `switch` (the pause between line and wall) |
| `front`, `left`, `right` | Distances in cm, 200 = nothing in range |
| `mmsL`, `mmsR` | Measured speed of each side in mm/s |
| `pwmL`, `pwmR` | Drive of each side, -255 to 255, negative = reverse |
| `pid` | Last steering correction |
| `tape` | The four IR sensors, left to right, `#` = on the tape: `.##.` is centered |
| `place` | The place network's guess |

## Code Structure

The sketch is organized into numbered sections:

1. **Debug Toggle** — `#define DEBUG` and macros
2. **Pin Assignments** — hardware wiring
3. **Calibration Constants** — all tunable values
4. **Type Definitions** — `PIDController`, `Motor`, `Timer` structs
5. **State Machine** — `RobotState` enum
6. **Global Instances** — motors, sensors, PID controllers
7. **Drive Helpers** — `driveTank()`, `driveStop()`, `startTurn()`
8. **Sensor Functions** — IR, ultrasonic and gyro reading, end of a turn, swing of the nose
9. **Line Following** — PID line tracking with line-loss handling
10. **Wall Following** — PID wall tracking with junction detection
11. **State Transitions** — overlap zone detection, exit detection
12. **Error/Battery Handling** — voltage monitoring, error state, run log
13. **Setup & Main Loop** — initialization and state machine dispatch
