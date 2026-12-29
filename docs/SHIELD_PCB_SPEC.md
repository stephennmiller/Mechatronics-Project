# Custom Shield PCB Spec

Status: **V1.1 is drawn in Fusion, nothing ordered yet.** Its files are in [hardware/shield/](../hardware/shield/). Section 9 lists what to confirm first.

A custom two-layer shield that replaces the hand-wired proto shield in [SHIELD_BUILD.md](SHIELD_BUILD.md). The circuit and the pin map stay the same, and the firmware needs no changes.

**It works if** every sensor and the L298N plug straight in, and the robot boots on battery without entering the error state.

## 1. Scope

| On the board | Stays off the board |
|---|---|
| MCP23008 expander (L298N IN1–IN4) | L298N module and all motor current |
| 5V/GND distribution to every sensor | Battery, fuse F1, power switch |
| Battery divider and A4 filter | Motor noise capacitors C2–C5 (on the motor tabs) |
| ENA/ENB pull-downs | Sensor modules, UNO R4 WiFi |
| One connector per module | |

Left out on purpose: pass-through stacking sockets, breakouts for the spare pins (D1, D7, D13, GP4–GP7), and extra LEDs.

## 2. Connectors

Every sensor connector is a 1×4, 2.54 mm vertical male header **in the same pin order as the module**, so each cable is a straight-through 4-wire female-female lead.

| Ref | Module | Pin 1 | Pin 2 | Pin 3 | Pin 4 |
|---|---|---|---|---|---|
| J1 | HC-SR04 front | +5V | D2 (TRIG) | D3 (ECHO) | GND |
| J2 | HC-SR04 left | +5V | D4 (TRIG) | D9 (ECHO) | GND |
| J3 | HC-SR04 right | +5V | D10 (TRIG) | D11 (ECHO) | GND |
| J4 | IR1, leftmost | +5V | GND | not connected (DO) | A0 (AO) |
| J5 | IR2 | +5V | GND | not connected (DO) | A1 (AO) |
| J6 | IR3 | +5V | GND | not connected (DO) | A2 (AO) |
| J7 | IR4, rightmost | +5V | GND | not connected (DO) | A3 (AO) |
| J8 | Encoder left front | +5V | GND | D8 (DO) | not connected (AO) |
| J9 | Encoder left rear | +5V | GND | D12 (DO) | not connected (AO) |
| J10 | Encoder right front | +5V | GND | D0 (DO) | not connected (AO) |
| J11 | Encoder right rear | +5V | GND | A5 (DO) | not connected (AO) |

| Ref | Purpose | Type | Pins in order |
|---|---|---|---|
| J12 | L298N control | 1×6 male header | ENA, IN1, IN2, IN3, IN4, ENB |
| J13 | L298N logic supply (board feeds the L298N) | 1×2 male header | +5V, GND |
| J14 | Battery in, after the switch | 2-way screw terminal, 5.08 mm | VBAT, GND |
| J15 | Qwiic | JST-SH 4-pin, SM04B-SRSS-TB | GND, 3V3, SDA, SCL |
| J16–J19 | To the UNO | Male headers, 1×10, 1×8, 1×8, 1×6 | See section 5 |

- J13 and J14 are different types so battery voltage can't be plugged into the 5 V rail by mistake.
- J14 replaces three wires in the current harness: VIN (W43) and the battery-sense pair (W46, W47).
- Plain headers aren't keyed. Reversing an HC-SR04 plug swaps its 5V and GND, so the silkscreen must mark pin 1 (section 7).

## 3. Nets

| Net | Connects |
|---|---|
| +5V | UNO 5V pin, J1–J11 pin 1, J13.1, C7 |
| GND | UNO GND (all three pins), J1–J3 pin 4, J4–J11 pin 2, J13.2, J14.2, J15.1, IC1 VSS/A0/A1/A2, R2, R5, R6, C1, C6, C7 |
| VBAT | J14.1, UNO VIN, R1 |
| BATTERY | R1, R2, C6, UNO A4 |
| 3V3_QWIIC | J15.2, IC1 VDD, IC1 RESET, R3, R4, C1 |
| SDA1 | J15.3, IC1 SDA, R3 |
| SCL1 | J15.4, IC1 SCL, R4 |
| IN1, IN2, IN3, IN4 | IC1 GP0, GP1, GP2, GP3 to J12 pins 2, 3, 4, 5 |
| ENA | UNO D5, J12.1, R5 |
| ENB | UNO D6, J12.6, R6 |

The sensor signal nets are the pin numbers in section 2.

Rules that are easy to get wrong:

- **Qwiic needs its own cable.** The firmware talks to the MCP23008 on `Wire1`, which is only on the UNO's Qwiic socket. The SDA/SCL pins on the UNO header are a different bus. Leave them unconnected.
- **The gyro board sits between the UNO and J15.** In the CAD model, one 200 mm cable (JST-SH plugs at both ends) joins the UNO to the gyro board (MPU-6050, address 0x68) and a second joins the gyro board to J15. Without the gyro board, one cable joins the UNO straight to J15. The longer cables are not tested at the firmware's 400 kHz. If the expander stops answering, set `EXP_I2C_HZ` (Section 3) to 100000.
- **Fit R3 and R4, although the UNO has its own pull-ups.** Those are 5.1 kΩ, too weak for 400 kHz over the cables. The lines may take 300 ns at most to rise. By calculation, with a guessed 130 pF of wiring and the gyro board fitted, they take about 370 ns without R3 and R4, and 220 ns with them. Whichever chip pulls a line low then sinks about 2.7 mA, of the 3 mA that I²C allows: 1.5 mA from the three pull-ups on the cable side (4.7, 5.1 and 10 kΩ), plus 1.2 mA through the level shifters from the pull-ups behind them (5.1 kΩ to 5 V on the UNO, 10 kΩ to 3.3 V on the gyro board). So add no other board with pull-ups.
- **Keep 3V3_QWIIC separate** from +5V and from the UNO header's 3V3 pin.
- **Take +5V from the 5V pin, not IOREF.** Leave IOREF, RESET, AREF, 3V3 and the spare pins unconnected.
- **No motor current on this board.** The battery and motor grounds meet at the L298N GND terminal. Only logic and sense current returns through J13 and J14.
- **The L298N's 5V-EN, ENA and ENB jumpers must be off.** Its +5V terminal is an input here. With 5V-EN fitted, its regulator fights the UNO's.
- **Never use the UNO's DC jack while the battery is connected.** The jack is wired to VIN, which J14 feeds, so an adapter there would feed straight into the pack. The board prints a warning above the jack. Tape over the jack too.

## 4. Parts

Through-hole except J15. Reference names match the project schematic.

| Ref | Value | Purpose |
|---|---|---|
| IC1 | MCP23008-E/P, DIP-18 | Direction pins, address 0x20 |
| R1 | **56 kΩ**, 1 % | Divider, high side (see below) |
| R2 | 10 kΩ, 1 % | Divider, low side |
| R3, R4 | 4.7 kΩ | SDA, SCL pull-ups to 3V3_QWIIC |
| R5, R6 | 10 kΩ | ENA, ENB pull-downs, keep the motors off while the UNO resets |
| C1 | 100 nF ceramic | IC1 decoupling, within 5 mm of VDD |
| C6 | 100 nF ceramic | A4 to GND filter, close to the A4 pin |
| C7 | 22 µF electrolytic, 16 V or more, 5 mm wide | +5V reservoir for the sensors and the L298N logic |

**R1 must match the firmware.** The sketch in this repo uses 56 kΩ with the R4's internal 1.43 V reference, as the CAD schematic does. Firmware up to v2.0.0 used 30 kΩ with the ADC's 5 V reference.

| Full pack, 8.4 V | Firmware up to v2.0.0 (5 V reference) | Firmware in this repo (1.43 V internal reference) |
|---|---|---|
| R1 = 30 kΩ | Reads 8.4 V, correct | Stuck at about 9.4 V, so a low pack is never detected |
| R1 = 56 kΩ | Reads 5.1 V, goes straight to the error state | Reads 8.4 V, correct |

The footprint is the same for both. Change R1 and the firmware together.

## 5. Board outline and UNO headers

Coordinates are in mm, with the component side up. The origin is the corner at the DC-jack end and power/analog edge, as in Arduino's `ProtoShield_V4.0.brd`. X runs away from the jack, Y runs toward the digital edge.

- **Outline:** copy it from that file. It is 68.58 × 53.34 mm with the standard Uno end profile.
- **LED-matrix window:** x 33.1–58.9, y 10.5–27.9, internal corner radius at least 1 mm.
- **Mounting holes:** not needed. The headers hold the shield.

| UNO header | Y | Pins, in order | X of first pin | X of last pin |
|---|---:|---|---:|---:|
| Power, 1×8 | 2.54 | BOOT, IOREF, RESET, 3V3, 5V, GND, GND, VIN | 27.94 | 45.72 |
| Analog, 1×6 | 2.54 | A0, A1, A2, A3, A4, A5 | 50.80 | 63.50 |
| Digital high, 1×10 | 50.80 | SCL, SDA, AREF, GND, D13, D12, D11, D10, D9, D8 | 18.80 | 41.66 |
| Digital low, 1×8 | 50.80 | D7, D6, D5, D4, D3, D2, D1, D0 | 45.72 | 63.50 |

Pitch is 2.54 mm. The gap between D8 and D7 is 4.06 mm, not a multiple of 2.54, so place the two digital headers separately.

## 6. Height and keep-outs

**Fit the UNO headers with their plastic on the underside and solder them on top.** The 2.54 mm plastic then sits on the UNO's sockets with the pins fully home. The board's underside clears the DC jack by about 0.3 mm, estimated from photos of a printed mock on the real UNO. The CAD model gives 1.1 mm, because its jack is about 1 mm too short. The proto shield rests on the jack instead, with its pins more than 1.5 mm short.

| Area | Rule |
|---|---|
| DC jack: x 0–13.5, y 3.4–12.9 | No through-hole leads or vias. Put Kapton tape on the underside |
| USB-C: x 0–14, y 31.6–44.1 | No through-hole leads |
| Rest of the underside | Trim solder tails to 1 mm. The ESP32 2×3 header is about 2.5 mm below the board |
| LED window | No part, connector or cable over it |
| Qwiic | The UNO's socket opens at the end away from the jack, y 11.4–17.4. Put J15 at the same end, beside the window, opening outward |

Suggested placement, matching how the harness arrives:

- **Analog edge** (y 5–10): J4–J7.
- **Digital side** (y 29–48): J1–J3, J8–J10, J12 and IC1.
- **Jack end** (x 14–32): J11, J13, J14 and the resistors.

Leave at least 0.3 mm between neighbouring 1×4 housings, which are about 10.2 mm wide. Check that everything fits before routing. If it doesn't, use the SOIC version of IC1 (MCP23008-E/SO).

## 7. Layout rules

| Item | Value |
|---|---|
| Board | 2-layer FR-4, 1.6 mm, 1 oz copper, lead-free finish |
| Signal tracks | 0.25 mm or wider, 0.2 mm clearance or more |
| Tracks to pads | 0.35 mm or more (hand soldering); +5V and VBAT tracks 0.5 mm or more from other pads |
| J14 holes | 1.5 mm drill, 3.0 mm pad |
| Reset button | 5 mm hole at (6.37, 49.4), centered on the button in Arduino's 3D model, which leaves 1.4 mm of board beside it |
| UNO ESP32 header | No through-hole leads over x 14.7–22.8, y 39.2–44.8 |
| +5V and VBAT tracks | 1.0 mm or wider (about 0.4 A each) |
| Heat | About 1 °C from the shield itself while running, by calculation ([map](../hardware/shield/heat.svg)). Run `hardware/shield/heat.py` again after changing tracks or loads |
| Ground | Pour on both layers, joined with vias, unbroken under SDA1/SCL1 |
| SDA1/SCL1 | Short, and away from the ENA/ENB PWM tracks |
| Header holes | 1.0 mm finished |

Silkscreen:

- Each connector: its name (such as `US FRONT` or `ENC LF`), every pin's function, and a pin 1 mark. Pin 1 also gets a square pad. The names of J1–J3 are nearer to J8–J10, so each has an arrow to its own connector.
- J14: `VBAT+` and `8.4V MAX` past the end nearest the DC jack, `GND-` and `J14 BATTERY` past the other end. The terminal block hides anything printed under it.
- Above the DC jack: `DO NOT USE UNO DC JACK WITH BATTERY`.
- Near J12: `REMOVE 5V-EN, ENA, ENB JUMPERS`.
- `UNO R4 WIFI ONLY`, the board version and the date.
- Underside: `UNO HEADERS THIS SIDE`, mirrored.
- Labels are 1 mm tall or more, as JLCPCB recommends. The names of J1–J3 (0.9 mm) and J8–J10 (0.95 mm) are smaller, because two lines of text share the gap between those rows.

## 8. Checks

**Before ordering**

1. The schematic's netlist matches section 3 of this spec and the pin assignments in `MazeRobot.ino` (its Section 2).
2. Electrical and design-rule checks have no unexplained errors.
3. Print the board 1:1 on paper. Check it against the real UNO (headers, window, jack) and the real connectors.
4. Put the board in the robot's CAD model and check clearance to the top deck.

**When the boards arrive**

1. Unpowered and off the UNO, check that none of +5V, 3V3_QWIIC, VBAT and GND is shorted to another.
2. On the UNO with nothing else plugged in, power from USB. Check +5V on pin 1 and GND on the right pin of J1–J11, and 3.3 V at IC1 VDD. The firmware shows its low-battery error on USB alone, because A4 reads 0 V. That is expected.
3. Tape over the UNO's DC jack, then connect the battery at J14 with the wheels off the ground. A4 should read about 0.15 of the battery voltage, or 1.27 V at 8.4 V.
4. Boot the firmware. No error state means the MCP23008 answered, the encoder interrupts were granted and the battery reads above the cutoff.
5. Hold the UNO in reset. The motors must stay off.
6. Plug in one sensor at a time and check it in the serial debug output. Then check each motor side's direction.

## 9. Confirm before drawing or ordering

- [ ] **Module pin orders.** Read the silkscreen on your actual HC-SR04, IR, encoder and L298N boards. Sellers vary, and section 2 depends on it.
- [ ] **The circuit works on a breadboard** with the current firmware. Fit R3 and R4 there too (section 3).
- [ ] **All connectors fit** around the LED window, with plugs fitted (section 6).
- [x] **Jack and header heights** on the real UNO. A printed mock sits fully down on the sockets and clears the jack by about 0.3 mm (section 6). That is an estimate from photos, so when the real board arrives, check that a slip of paper still slides between it and the jack with the tape on.
- [ ] **UNO reset button** can still be reached with the shield on.
- [ ] **Course rules** allow a custom board, and the deadline leaves time for a second order.

**The harness cut list now matches this board,** with one cable per plug. It is kept with the CAD files, not in this repo. Confirm the pin orders above before you cut anything. The lengths are estimates (±2 cm), so try one cable of each kind on the robot before cutting the rest.
