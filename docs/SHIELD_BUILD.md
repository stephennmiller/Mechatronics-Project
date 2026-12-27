# Proto Shield Build

The shield sits on the UNO R4 WiFi. It carries:

- the MCP23008 expander (L298N IN1–IN4);
- the 5V/GND bus for every sensor;
- the battery divider and its A4 filter capacitor;
- the ENA/ENB pull-down resistors.

It also passes every UNO pin up through stacking headers, so the harness plugs in on top.

- **Board:** Arduino Proto Shield Rev3 (Uno size).
  - Design files: [ProtoShield_V4.0.zip](https://content.arduino.cc/assets/ProtoShield_V4.0.zip) (Eagle) and [schematic PDF](https://content.arduino.cc/assets/ProtoShield_V4.0_sch.pdf).
  - Every hole below is a hole in that board file.
- **3D model:** the hole positions below come from the CAD model of the robot, which places every part on a real hole of that board file.

## Hole coordinates

Hold the board component side up, with the power/analog header edge toward you. The DC-jack end is then on your **left**.

**Column** counts 0.1-inch steps to the right from the left-hand (DC-jack) edge. **Row** counts 0.1-inch steps up from the near (power/analog) edge. This is the Eagle file's own grid: col = x / 2.54 mm, row = y / 2.54 mm.

So the header rows are row 1 and row 20. The proto grid spans columns 4–23, rows 4–17.

## 1. Cut the LED-matrix window first

Cut out x 33.1–58.9 mm, y 10.5–27.9 mm, measured from that same corner. That is columns 13–23, rows 4–11, minus a 0.5 mm margin.

- The window keeps the R4's 12×8 LED matrix visible. The firmware draws its six status blocks there.
- It removes proto-grid holes only, no traces.
- Deburr the edges, and check that no copper whiskers bridge the remaining pads.

## 2. Parts

| Part | Qty | Notes |
|---|---:|---|
| Arduino Proto Shield Rev3 PCB | 1 | |
| Stacking headers, 1×10 + 1×8 + 1×8 + 1×6 | 1 set | Standard Uno R3 stacking set |
| MCP23008-E/P (DIP-18) | 1 | Solder it directly; a socket would raise it into the harness |
| Male header, 2×13 | 1 | 5V/GND bus |
| Male header, 1×4 | 1 | IN1–IN4 out |
| Male header, 1×2 | 1 | VBAT/GND in |
| Resistor 56 kΩ (R1), 10 kΩ (R2) | 1 each | Battery divider. Measure them and update `DIVIDER_R1` and `DIVIDER_R2`. R1 must match the firmware: with 30 kΩ it never sees a low pack |
| Resistor 4.7 kΩ (R3, R4) | 2 | Qwiic SDA/SCL pull-ups to 3.3 V |
| Resistor 10 kΩ (R5, R6) | 2 | ENA/ENB pull-downs: keep both motor channels off while the UNO resets |
| Capacitor 100 nF (C1) | 1 | MCP23008 VDD decoupling |
| Capacitor 100 nF (C6) | 1 | A4 to GND: filters motor noise off the battery reading |
| Qwiic cable (JST-SH 4-pin, one end cut) | 1 | UNO Qwiic socket to the shield pads |
| Kapton tape | | Under the board, over the DC jack and the ESP32 2×3 header |

## 3. Placement

| Part | Holes (col, row) |
|---|---|
| Bus +5V row (2×13, one side) | col 10, rows 4–16 |
| Bus GND row (2×13, other side) | col 11, rows 4–16 |
| MCP23008 | pin 1 at (13, 13); pins 1–9 along row 13, cols 13→21; pins 10–18 along row 16, cols 21→13 |
| IN1–IN4 header | row 17: IN1 (21), IN2 (20), IN3 (19), IN4 (18), directly above GP0–GP3 |
| VBAT/GND header | row 13: VBAT (4), GND (5) |
| R1 56 kΩ | col 12, rows 4–8 |
| R2 10 kΩ | col 12, rows 9–13 |
| R3 4.7 kΩ (SDA) | row 17, cols 6–10 |
| R4 4.7 kΩ (SCL) | row 15, cols 5–9 |
| R5 10 kΩ (ENA pull-down) | row 14, cols 4–8 |
| R6 10 kΩ (ENB pull-down) | row 16, cols 4–8 |
| C1 100 nF | col 12, rows 15–16 |
| C6 100 nF | col 9, rows 8–9 |
| Qwiic pads | col 23: GND (row 13), 3V3 (14), SDA (15), SCL (16) |

- Bus pairs, bottom to top (row 4 = pair 0):
  - L298N 5V, IR1–IR4, encoder RR;
  - US right, US front, US left;
  - encoder RF, LF, LR;
  - one spare (row 16).
- Trim every solder tail to about 1 mm. The shield rides about 1.5 mm above the UNO's headers (see section 5), and the ESP32 2×3 header sits under the R3/R4/VBAT area.

## 4. Wiring (solder side, insulated wire)

**5V and GND bus**
- **+5V row:** rows 4–12 of col 10 are the board's built-in strip. Arduino's file puts that strip on **IOREF**, which the UNO R4 ties to 5 V.
  - Link rows 12→16 of col 10 so the whole row is one strip.
  - Add a jumper from the shield's 5V pin to col 10, row 4. The 5V pin is the second power-header row, hole (15, 2). This way the sensor current doesn't rely on the IOREF pin.
  - Use this shield with UNO R4 only: on a 3.3 V board, IOREF is 3.3 V and this jumper would short it to 5 V.
- **GND row:** link col 11 rows 4–16, then run a jumper to the board's GND strip, col 24 (rows 4–17).

**MCP23008**
- VDD (pin 18) and RESET (pin 6) to the Qwiic **3V3** pad.
- VSS (pin 9) and A0, A1, A2 (pins 5, 4, 3) to GND. That sets the address to 0x20.
- SCL (pin 1) to the Qwiic SCL pad; SDA (pin 2) to the Qwiic SDA pad.
- GP0–GP3 (pins 10–13) to IN1–IN4, one short link each, straight up.
- C1: (12, 16) to pin 18 (VDD); (12, 15) to the bus GND, col 11.
- R3: (10, 17) to SDA; (6, 17) to 3V3. R4: (9, 15) to SCL; (5, 15) to 3V3.
- **Keep the Qwiic 3V3 net separate from the bus +5V.**

**Battery divider**
- R1 top (12, 4) to VBAT (4, 13).
- Bridge R1 bottom (12, 8) to R2 top (12, 9). This is the **tap**: run a wire from it to **A4**, the second analog-row hole at (24, 2).
- R2 bottom (12, 13) to the bus GND (11, 13).
- C6: (9, 8) to the tap (12, 8); (9, 9) to the bus GND (11, 9). Either way round works. Both wires cross the +5V column (col 10) on the solder side, so use insulated wire.

**ENA/ENB pull-downs**
- R5: (8, 14) to **D5**, the inner digital-row hole at (20, 19). R6: (8, 16) to **D6** at (19, 19).
- GND ends: link (4, 16) → (4, 15) → (4, 14), then (4, 14) to the VBAT header's GND pin (5, 13).
- The wires to D5/D6 have to cross the bus at cols 10–11 on the solder side. Use insulated wire, and don't let a bare end touch the bus pins.

**Qwiic cable:** UNO socket to the pads at col 23. Use the standard colours: black GND, red 3V3, blue SDA, yellow SCL. With the optional gyro, this cable starts at the gyro's second Qwiic socket instead, and another one joins the gyro to the UNO.

## 5. Fit and check

1. **Kapton tape:** put one layer under the board over the DC jack and the ESP32 2×3 header. **Tape over the jack's opening too.** The jack is wired to `VIN`, so with the battery connected an adapter there would feed straight into the pack.
2. **Height:** fit the shield. It should rest on the DC jack, whose top is about 1.4 mm above the UNO's header tops, with the stacking pins about 1.5 mm short of fully seated.
   - If the pins don't grip at that height, use longer-pin stacking headers.
   - The harness lengths assume this height.
3. **Continuity:** with the board unpowered, check:
   - bus +5V to UNO 5V;
   - bus GND to UNO GND;
   - 3V3 is **not** shorted to 5V;
   - 3V3 is **not** shorted to GND. Check (4, 15) against (5, 15) in particular: the pull-down GND link sits in the hole next to R4's 3V3 lead.
4. **Divider:** once powered, the A4 tap should read about 0.15 × VBAT (R2 / (R1 + R2)), or 1.27 V on a full 8.4 V pack.
5. **Firmware self-check:** flash the firmware. `setup()` enters the error state if the expander doesn't answer at 0x20. A boot that runs normally confirms the I²C wiring.
