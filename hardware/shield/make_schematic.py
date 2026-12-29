"""Custom shield schematic for Fusion Electronics, built from docs/SHIELD_PCB_SPEC.md and MazeRobot.ino.

UNO pins, expander bits and the R1/R2 values are read from the sketch's #defines, so the drawing cannot drift
from the firmware. Writes shield.sch, an EAGLE schematic with symbols and footprints embedded, and shield.lbr, the same library
alone, for updating a schematic that is already in Fusion (command: UPDATE).
Run: python3 hardware/shield/make_schematic.py, then in Fusion: File > Open > Open from my computer.
"""
import os
import re
from xml.sax.saxutils import quoteattr as q

HERE = os.path.dirname(os.path.abspath(__file__))
INO = open(os.path.join(HERE, '../../MazeRobot/MazeRobot.ino')).read()
P = 2.54


def define(name):
    return re.search(rf'^\s*#define\s+{name}\s+([\w.]+)', INO, re.M)[1]


def uno(name):
    v = define('PIN_' + name)
    return v if v.startswith('A') else 'D' + v


def gp(name):
    return 'GP' + define('EXP_' + name)


def ohms(name):
    return f'{float(define(name)) / 1000:g}k'


# ---- footprints: name -> (pads [(name, x, y, drill or None for SMD, (w, h))], outline boxes [(x0, y0, x1, y1)])
def header(n):
    return [(str(i + 1), round((i - (n - 1) / 2) * P, 3), 0, 1.0, None) for i in range(n)], [(-n * P / 2, -P / 2, n * P / 2, P / 2)]


# UNO header pins in the spec's section 5 frame: origin at the DC-jack end, power/analog edge
UNO_ROWS = [(27.94, 2.54, ['BOOT', 'IOREF', 'RESET', '3V3', '5V', 'GND', 'GND@1', 'VIN']),
            (50.80, 2.54, ['A0', 'A1', 'A2', 'A3', 'A4', 'A5']),
            (18.796, 50.80, ['SCL', 'SDA', 'AREF', 'GND@2', 'D13', 'D12', 'D11', 'D10', 'D9', 'D8']),
            (45.72, 50.80, ['D7', 'D6', 'D5', 'D4', 'D3', 'D2', 'D1', 'D0'])]
UNO_PADS = [(n, round(x0 + i * P, 3), y, 1.0, None) for x0, y, names in UNO_ROWS for i, n in enumerate(names)]
UNO_BOX = [(x0 - P / 2, y - P / 2, x0 + (len(n) - 0.5) * P, y + P / 2) for x0, y, n in UNO_ROWS]

PACKAGES = {
    'HDR-1X2': header(2), 'HDR-1X4': header(4), 'HDR-1X6': header(6),
    'UNO-R4-HEADERS': (UNO_PADS, UNO_BOX),
    'DIP-18': ([(str(i + 1), (i - 4) * P, -3.81, 0.8, None) for i in range(9)]
               + [(str(i + 10), (4 - i) * P, 3.81, 0.8, None) for i in range(9)], [(-11.43, -2.9, 11.43, 2.9)]),
    'AXIAL-10.16': ([('1', -5.08, 0, 0.8, None), ('2', 5.08, 0, 0.8, None)], [(-3.15, -1.25, 3.15, 1.25)]),
    'DISC-2.54': ([('1', -1.27, 0, 0.8, None), ('2', 1.27, 0, 0.8, None)], [(-2.0, -1.25, 2.0, 1.25)]),
    'RADIAL-2.0': ([('1', -1.0, 0, 0.8, None), ('2', 1.0, 0, 0.8, None)], [(-2.6, -2.6, 2.6, 2.6)]),
    'TERMINAL-5.08': ([('1', -2.54, 0, 1.5, None), ('2', 2.54, 0, 1.5, None)], [(-5.08, -4.0, 5.08, 4.0)]),
    # JST SM04B-SRSS-TB, side entry, opening toward -y; MP = mounting tabs (no net)
    'JST-SH-4': ([(str(i + 1), i - 1.5, 2.0, None, (0.6, 1.55)) for i in range(4)]
                 + [('MP1', -2.8, -1.875, None, (1.2, 1.8)), ('MP2', 2.8, -1.875, None, (1.2, 1.8))], [(-3.0, -2.6, 3.0, 1.0)]),
}

# pad size where the usual drill + 0.7 mm is too thin to survive screwing
PAD_SIZE = {'TERMINAL-5.08': 3.0}


def pad_size(package, drill):
    return PAD_SIZE.get(package, drill + 0.7)


# ---- symbols: name -> (left pins, right pins, half width); None leaves an empty row
MCP = ['SCL', 'SDA', 'A2', 'A1', 'A0', '~RESET', 'NC', 'INT', 'VSS'] + [f'GP{i}' for i in range(8)] + ['VDD']
MODULE = ['VCC', 'GND', 'DO', 'AO']
UNO_OPEN = ['3V3', 'IOREF', 'RESET', 'BOOT', 'AREF', 'SDA', 'SCL', 'D1', 'D7', 'D13']
BOXES = {
    'UNO_SIGNALS': ([uno(n) for n in ('IR1', 'IR2', 'IR3', 'IR4', 'ENC_LF', 'ENC_LR', 'ENC_RF', 'ENC_RR')] + [None] + UNO_OPEN,
                    [uno(n) for n in ('TRIG_FRONT', 'ECHO_FRONT', 'TRIG_LEFT', 'ECHO_LEFT', 'TRIG_RIGHT', 'ECHO_RIGHT')] + [None, uno('ENA'), uno('ENB')], 5),
    'UNO_POWER': (['VIN', None, None, uno('BATTERY')], ['5V', None, 'GND', 'GND@1', 'GND@2'], 5),
    'MCP_SIGNALS': ([None, 'SDA', 'SCL'], [gp(f'IN{i}') for i in range(1, 5)] + [None, 'GP4', 'GP5', 'GP6', 'GP7', 'INT', 'NC'], 4),
    'MCP_POWER': (['VDD', '~RESET', None, 'A0', 'A1', 'A2', 'VSS'], [], 4),
    'ULTRASONIC': (['TRIG', 'ECHO'], [], 3), 'SENSOR': ([], ['DO', 'AO'], 3), 'ENCODER': ([], ['DO', 'AO'], 3),
    'L298N_CTRL': (['ENA', 'IN1', 'IN2', 'IN3', 'IN4', 'ENB'], [], 3), 'BATTERY_IN': ([], ['VBAT', 'GND'], 3),
    'QWIIC_SIGNALS': ([], ['SDA', 'SCL'], 3), 'QWIIC_POWER': ([], ['3V3', None, 'GND'], 3),
}
# upright two-pin symbols: name -> (top pin, bottom pin, half width, half height, pin length)
UPRIGHT = {'RESISTOR': ('1', '2', 0.8, 1, 1), 'CAPACITOR': ('1', '2', 0.8, 1, 1), 'SUPPLY_VCC': ('VCC', 'GND', 1.5, 3, 2), 'SUPPLY_5V': ('5V', 'GND', 1.5, 3, 2)}
# pins left open on purpose; the 'nc' direction keeps the electrical check quiet about them
OPEN = {'UNO_SIGNALS': UNO_OPEN, 'MCP_SIGNALS': ['GP4', 'GP5', 'GP6', 'GP7', 'INT', 'NC'], 'SENSOR': ['DO'], 'ENCODER': ['AO']}


def pads(names):
    return {p: str(i + 1) for i, p in enumerate(names)}


# ---- devices: name -> (symbols, package, {pin: pad}, prefix, description). Two symbols = signal pins and power pins of one part.
DEVICES = {
    'UNO_R4': (['UNO_SIGNALS', 'UNO_POWER'], 'UNO-R4-HEADERS', {p[0]: p[0] for p in UNO_PADS}, 'A', 'Arduino UNO R4 WiFi: the four male headers J16-J19 as one footprint'),
    'MCP23008': (['MCP_SIGNALS', 'MCP_POWER'], 'DIP-18', pads(MCP), 'IC', 'MCP23008-E/P I2C expander, address 0x20'),
    'ULTRASONIC': (['ULTRASONIC', 'SUPPLY_VCC'], 'HDR-1X4', pads(['VCC', 'TRIG', 'ECHO', 'GND']), 'J', 'HC-SR04 connector'),
    'IR': (['SENSOR', 'SUPPLY_VCC'], 'HDR-1X4', pads(MODULE), 'J', 'IR reflectance module connector, DO unused'),
    'ENCODER': (['ENCODER', 'SUPPLY_VCC'], 'HDR-1X4', pads(MODULE), 'J', 'LM393 encoder module connector, AO unused'),
    'L298N_CTRL': (['L298N_CTRL'], 'HDR-1X6', pads(['ENA', 'IN1', 'IN2', 'IN3', 'IN4', 'ENB']), 'J', 'L298N control connector'),
    'L298N_LOGIC': (['SUPPLY_5V'], 'HDR-1X2', pads(['5V', 'GND']), 'J', 'L298N logic supply, fed by this board'),
    'BATTERY_IN': (['BATTERY_IN'], 'TERMINAL-5.08', pads(['VBAT', 'GND']), 'J', 'Switched battery input, 8.4 V max'),
    'QWIIC': (['QWIIC_SIGNALS', 'QWIIC_POWER'], 'JST-SH-4', pads(['GND', '3V3', 'SDA', 'SCL']), 'J', 'Qwiic, JST SM04B-SRSS-TB'),
    'RESISTOR': (['RESISTOR'], 'AXIAL-10.16', pads('12'), 'R', 'Axial resistor, 1/4 W'),
    'CAPACITOR': (['CAPACITOR'], 'DISC-2.54', pads('12'), 'C', 'Ceramic capacitor'),
    'CAPACITOR_POL': (['CAPACITOR'], 'RADIAL-2.0', pads('12'), 'C', 'Electrolytic capacitor, 16 V or more, pin 1 positive, 5 mm wide'),
}

# ---- parts: ref -> (device, value, one (x, y, note) per symbol); 2.54 mm grid steps, y is the top pin row (centre if upright).
# Sheet 1 holds signals, sheet 2 power and ground. Both share one plane: sheet 2 starts at x = S2, so every check covers both.
S2 = 1000
LADDER = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6', 'J7', 'J8', 'J9', 'J10', 'J11', 'J13']   # +5V loads, left to right on sheet 2
RUNG = {r: S2 + 58 + 9 * i for i, r in enumerate(LADDER)}


def load(ref, device, value, x, y, note=''):
    return device, value, [(x, y, note), (RUNG[ref], 70, '')]


PARTS = {
    'J4': load('J4', 'IR', 'IR1', 10, 82, 'leftmost'), 'J5': load('J5', 'IR', 'IR2', 10, 74, 'centre-left'),
    'J6': load('J6', 'IR', 'IR3', 10, 66, 'centre-right'), 'J7': load('J7', 'IR', 'IR4', 10, 58, 'rightmost'),
    'J8': load('J8', 'ENCODER', 'ENC LF', 10, 47, 'left front'), 'J9': load('J9', 'ENCODER', 'ENC LR', 10, 39, 'left rear'),
    'J10': load('J10', 'ENCODER', 'ENC RF', 10, 31, 'right front'), 'J11': load('J11', 'ENCODER', 'ENC RR', 10, 23, 'right rear'),
    'J1': load('J1', 'ULTRASONIC', 'US FRONT', 80, 83), 'J2': load('J2', 'ULTRASONIC', 'US LEFT', 80, 75), 'J3': load('J3', 'ULTRASONIC', 'US RIGHT', 80, 67),
    'A1': ('UNO_R4', 'UNO R4 WIFI', [(46, 66, 'male headers J16-J19, soldered from the top'), (S2 + 42, 74, '')]),
    'J15': ('QWIIC', 'SM04B-SRSS-TB', [(70, 48, 'cable to gyro, else UNO'), (S2 + 22, 44, '3.3 V from the UNO Qwiic')]),
    'R3': ('RESISTOR', '4k7', [(79, 53, '')]), 'R4': ('RESISTOR', '4k7', [(83, 53, '')]),
    'IC1': ('MCP23008', 'MCP23008-E/P', [(100, 49, ''), (S2 + 55, 44, 'A0-A2 low: address 0x20')]),
    'R5': ('RESISTOR', '10k', [(109, 56, '')]), 'R6': ('RESISTOR', '10k', [(109, 33, '')]),
    'J12': ('L298N_CTRL', 'L298N CTRL', [(120, 50, 'REMOVE 5V-EN, ENA, ENB JUMPERS')]),
    'J13': ('L298N_LOGIC', 'L298N 5V', [(RUNG['J13'], 70, '')]),
    'J14': ('BATTERY_IN', '8.4V MAX', [(S2 + 10, 74, '')]),
    'R1': ('RESISTOR', ohms('DIVIDER_R1'), [(S2 + 22, 70, '')]), 'R2': ('RESISTOR', ohms('DIVIDER_R2'), [(S2 + 22, 64, '')]),
    'C6': ('CAPACITOR', '100n', [(S2 + 28, 64, '')]), 'C1': ('CAPACITOR', '100n', [(S2 + 38, 40, '')]),
    'C7': ('CAPACITOR_POL', '22u', [(S2 + 53, 70, '')]),
}
# every drawn symbol: (ref, 'A' or 'B') -> (symbol, x, y, note)
UNITS = {(r, g): (DEVICES[d][0]['AB'.index(g)], *place) for r, (d, _, places) in PARTS.items() for g, place in zip('AB', places)}
TITLES = [(7, 88, 'LINE SENSORS'), (7, 52.5, 'WHEEL ENCODERS'), (41, 70, 'ARDUINO UNO R4 WIFI'), (77, 88, 'ULTRASONIC'),
          (67, 61, 'QWIIC AND MOTOR DIRECTION EXPANDER'), (117, 54, 'L298N'),
          (7, 14, 'SHEET 1: SIGNALS. Power and ground are on sheet 2: J4A here and J4B there are one part.'),
          (7, 11, 'Maze robot custom shield - DRAFT. Spec: docs/SHIELD_PCB_SPEC.md. No motor current on this board.'),
          (S2 + 7, 84, 'BATTERY INPUT AND SENSE'), (S2 + 37, 84, 'UNO SUPPLY'), (RUNG['J1'], 84, 'ULTRASONIC'), (RUNG['J4'], 84, 'LINE SENSORS'),
          (RUNG['J8'], 84, 'WHEEL ENCODERS'), (RUNG['J13'], 84, 'L298N LOGIC'), (S2 + 19, 54, 'MOTOR DIRECTION EXPANDER SUPPLY (3.3 V)'),
          (S2 + 7, 22, 'SHEET 2: POWER AND GROUND. J4B here and J4A on sheet 1 are one part, and so on.'),
          (S2 + 7, 19, 'J14 is the battery after the switch. R1 must match the firmware. All grounds are one net.')]

def sheet2(*paths):
    return [[(x + S2, y) for x, y in path] for path in paths]


# ---- wires: net -> paths of (x, y) corners in grid steps. A GND pin on sheet 1 without a path gets a short labelled stub.
WIRES = {
    'IR1': [[(39, 66), (36, 66), (36, 81), (15, 81)]], 'IR2': [[(39, 65), (35, 65), (35, 73), (15, 73)]],
    'IR3': [[(39, 64), (34, 64), (34, 65), (15, 65)]], 'IR4': [[(39, 63), (32, 63), (32, 57), (15, 57)]],
    'ENC_LF': [[(39, 62), (33, 62), (33, 47), (15, 47)]], 'ENC_LR': [[(39, 61), (34, 61), (34, 39), (15, 39)]],
    'ENC_RF': [[(39, 60), (35, 60), (35, 31), (15, 31)]], 'ENC_RR': [[(39, 59), (36, 59), (36, 23), (15, 23)]],
    'TRIG_FRONT': [[(53, 66), (58, 66), (58, 83), (75, 83)]], 'ECHO_FRONT': [[(53, 65), (59, 65), (59, 82), (75, 82)]],
    'TRIG_LEFT': [[(53, 64), (60, 64), (60, 75), (75, 75)]], 'ECHO_LEFT': [[(53, 63), (61, 63), (61, 74), (75, 74)]],
    'TRIG_RIGHT': [[(53, 62), (62, 62), (62, 67), (75, 67)]], 'ECHO_RIGHT': [[(53, 61), (63, 61), (63, 66), (75, 66)]],
    'ENA': [[(53, 59), (112, 59), (112, 50), (115, 50)], [(109, 59), (109, 58)]],
    'ENB': [[(53, 58), (64, 58), (64, 36), (112, 36), (112, 45), (115, 45)], [(109, 36), (109, 35)]],
    '3V3_QWIIC': [[(79, 55), (79, 56), (83, 56), (83, 55)]] + sheet2([(27, 44), (29, 44), (29, 50), (47, 50), (47, 43), (49, 43)], [(47, 44), (49, 44)], [(38, 50), (38, 42)]),
    'VBAT': sheet2([(15, 74), (35, 74)], [(22, 74), (22, 72)]),
    'BATTERY': sheet2([(22, 68), (22, 66)], [(22, 67), (31, 67), (31, 71), (35, 71)], [(28, 67), (28, 66)]),
    '+5V': sheet2([(49, 74), (51, 74), (51, 80), (RUNG['J13'] - S2, 80)], [(53, 80), (53, 72)]) + [[(x, 80), (x, 75)] for x in RUNG.values()],
    'GND': sheet2([(13, 60), (RUNG['J13'] - S2, 60)], [(15, 73), (17, 73), (17, 60)], [(22, 62), (22, 60)], [(28, 62), (28, 60)], [(51, 72), (51, 60)],
                  *[[(49, y), (51, y)] for y in (72, 71, 70)], [(13, 60), (13, 30), (47, 30), (47, 41)], *[[(49, y), (47, y)] for y in (41, 40, 39, 38)],
                  [(27, 42), (29, 42), (29, 30)], [(38, 38), (38, 30)], [(53, 68), (53, 60)]) + [[(x, 65), (x, 60)] for x in RUNG.values()],
    'SDA1': [[(75, 48), (94, 48)], [(79, 51), (79, 48)]], 'SCL1': [[(75, 47), (94, 47)], [(83, 51), (83, 47)]],
    **{f'IN{i}': [[(106, 50 - i), (115, 50 - i)]] for i in range(1, 5)},
}
# where each wire's name sits (left end of the text, just above the wire)
NAMES = {'IR1': [(18, 81)], 'IR2': [(18, 73)], 'IR3': [(18, 65)], 'IR4': [(18, 57)], 'ENC_LF': [(20, 47)], 'ENC_LR': [(20, 39)], 'ENC_RF': [(20, 31)], 'ENC_RR': [(20, 23)],
         'TRIG_FRONT': [(65, 83)], 'ECHO_FRONT': [(65, 82)], 'TRIG_LEFT': [(65, 75)], 'ECHO_LEFT': [(65, 74)], 'TRIG_RIGHT': [(65, 67)], 'ECHO_RIGHT': [(65, 66)],
         'ENA': [(66, 59)], 'ENB': [(66, 36)], 'VBAT': [(S2 + 24, 74)], 'BATTERY': [(S2 + 23, 67)], '3V3_QWIIC': [(79, 56), (S2 + 30, 50)], 'SDA1': [(87, 48)], 'SCL1': [(87, 47)],
         'IN1': [(108, 49)], 'IN2': [(108, 48)], 'IN3': [(108, 47)], 'IN4': [(108, 46)], 'GND': [(S2 + 54, 60), (S2 + 15, 30)], '+5V': [(S2 + 53, 80)]}


def build_nets():
    sens = [f'J{i}' for i in range(1, 12)]
    nets = {
        '+5V': ['A1.5V', 'J13.5V', 'C7.1'] + [f'{j}.VCC' for j in sens],
        'GND': ['A1.GND', 'A1.GND@1', 'A1.GND@2', 'J13.GND', 'J14.GND', 'J15.GND', 'IC1.VSS', 'IC1.A0', 'IC1.A1', 'IC1.A2',
                'R2.2', 'R5.2', 'R6.2', 'C1.2', 'C7.2', 'C6.2'] + [f'{j}.GND' for j in sens],
        'VBAT': ['J14.VBAT', 'A1.VIN', 'R1.1'],
        'BATTERY': ['R1.2', 'R2.1', 'C6.1', f'A1.{uno("BATTERY")}'],
        '3V3_QWIIC': ['J15.3V3', 'IC1.VDD', 'IC1.~RESET', 'R3.1', 'R4.1', 'C1.1'],
        'SDA1': ['J15.SDA', 'IC1.SDA', 'R3.2'], 'SCL1': ['J15.SCL', 'IC1.SCL', 'R4.2'],
        'ENA': [f'A1.{uno("ENA")}', 'J12.ENA', 'R5.1'], 'ENB': [f'A1.{uno("ENB")}', 'J12.ENB', 'R6.1'],
    }
    for i in range(1, 5):
        nets[f'IN{i}'] = [f'IC1.{gp(f"IN{i}")}', f'J12.IN{i}']
        nets[f'IR{i}'] = [f'A1.{uno(f"IR{i}")}', f'J{3 + i}.AO']
    for j, side in (('J1', 'FRONT'), ('J2', 'LEFT'), ('J3', 'RIGHT')):
        for s in ('TRIG', 'ECHO'):
            nets[f'{s}_{side}'] = [f'A1.{uno(f"{s}_{side}")}', f'{j}.{s}']
    for j, w in (('J8', 'LF'), ('J9', 'LR'), ('J10', 'RF'), ('J11', 'RR')):
        nets[f'ENC_{w}'] = [f'A1.{uno(f"ENC_{w}")}', f'{j}.DO']
    return nets


def pin_points(sym):
    """pin -> (x, y, outward dx, outward dy) from the symbol origin, in grid steps."""
    if sym in UPRIGHT:
        top, bottom, _, h, length = UPRIGHT[sym]
        return {top: (0, h + length, 0, 1), bottom: (0, -h - length, 0, -1)}
    left, right, hw = BOXES[sym]
    return {n: (s * (hw + 2), -i, s, 0) for s, names in ((-1, left), (1, right)) for i, n in enumerate(names) if n}


def extent(sym):
    """half width, bottom and top of the symbol body, in grid steps."""
    if sym in UPRIGHT:
        return UPRIGHT[sym][2], -UPRIGHT[sym][3], UPRIGHT[sym][3]
    return BOXES[sym][2], min(y for _, y, *_ in pin_points(sym).values()) - 1, 1


PINS = {f'{r}.{n}': (x + px, y + py, dx, dy) for (r, _), (sym, x, y, _) in UNITS.items() for n, (px, py, dx, dy) in pin_points(sym).items()}
GATE = {f'{r}.{n}': g for (r, g), (sym, *_) in UNITS.items() for n in pin_points(sym)}


def at(ref):
    return PINS[ref]


def on(pt, w):
    (x0, y0), (x1, y1) = w
    return min(x0, x1) <= pt[0] <= max(x0, x1) and min(y0, y1) <= pt[1] <= max(y0, y1)


def segments(net, refs):
    """Group one net's wires and pins into connected pieces: [(wires, pin refs, label or None)]."""
    wires = [(a, b) for path in WIRES.get(net, []) for a, b in zip(path, path[1:])]
    # Fusion only joins wires at their ends, so split each one wherever another wire end or a pin lands on it
    ends = {p for w in wires for p in w} | {at(r)[:2] for r in refs}
    wires = [cut for w in wires for c in [sorted(p for p in ends if on(p, w))] for cut in zip(c, c[1:])]
    pieces = []
    for w in wires:
        hit = [p for p in pieces if any(on(e, v) for v in p for e in w) or any(on(e, w) for v in p for e in v)]
        pieces = [p for p in pieces if p not in hit] + [sum(hit, []) + [w]]
    out = [(p, [r for r in refs if any(on(at(r)[:2], w) for w in p)], next(n for n in NAMES[net] if any(on(n, w) for w in p))) for p in pieces]
    for r in refs:
        x, y, dx, dy = at(r)
        if not any(on((x, y), w) for w in wires):
            assert net == 'GND' and x < S2, ('pin has no wire', net, r)
            out.append(([((x, y), (x + dx * 2, y + dy))], [r], None))
    return out


def self_check(nets):
    refs = [r for v in nets.values() for r in v]
    assert len(refs) == len(set(refs)), 'a pin is on two nets'
    every = set(PINS)
    left_open = {f'{r}.{n}' for (r, _), (sym, *_) in UNITS.items() for n in OPEN.get(sym, [])}
    assert set(refs) == every - left_open, (set(refs) ^ (every - left_open))
    for name, (symbols, pkg, pins, *_) in DEVICES.items():
        real = {p[0] for p in PACKAGES[pkg][0] if not p[0].startswith('MP')}
        assert sorted(n for sym in symbols for n in pin_points(sym)) == sorted(pins) and sorted(pins.values()) == sorted(real), ('pin/pad mismatch', name)
    # the drawing must show the same circuit: each net in one piece per sheet, and no wire touching another net
    drawn, crossings = [], 0
    for net, r in nets.items():
        segs = segments(net, r)
        sheets = [ws[0][0][0] >= S2 for ws, _, name in segs if name]
        assert len(sheets) == len(set(sheets)), ('net drawn in pieces', net)
        assert sorted(x for _, got, _ in segs for x in got) == sorted(r), ('pins missed', net)
        drawn += [(net, w) for ws, _, _ in segs for w in ws]
    for net, (a, b) in drawn:
        assert a[0] == b[0] or a[1] == b[1], ('slanted wire', net, a, b)
        for ref in every - set(nets[net]):
            assert not on(at(ref)[:2], (a, b)), ('wire runs through a pin', net, ref)
        for other, w in drawn:
            if other != net:
                assert not any(on(e, w) for e in (a, b)), ('wires touch', net, other, a, b)
                v, h = ((a, b), w) if a[0] == b[0] else (w, (a, b))
                crossings += v[0][0] == v[1][0] and h[0][1] == h[1][1] and on((v[0][0], h[0][1]), v) and on((v[0][0], h[0][1]), h)
        for part, (sym, x, y, _) in UNITS.items():
            hw, lo, hi = extent(sym)
            assert not (max(a[0], b[0]) > x - hw and min(a[0], b[0]) < x + hw and max(a[1], b[1]) > y + lo and min(a[1], b[1]) < y + hi), ('wire over a part', net, part)
    return crossings // 2


def box(x0, y0, x1, y1, layer, w):
    c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
    return ''.join(f'<wire x1="{a:g}" y1="{b:g}" x2="{d:g}" y2="{e:g}" width="{w}" layer="{layer}"/>' for (a, b), (d, e) in zip(c, c[1:]))


def library():
    out = ['<packages>']
    for name, (holes, boxes) in PACKAGES.items():
        top = max(b[3] for b in boxes)
        out.append(f'<package name="{name}">' + ''.join(box(*b, 21, 0.15) for b in boxes))
        for i, (n, x, y, drill, size) in enumerate(holes):
            if drill:
                shape = ' shape="square"' if i == 0 and name != 'UNO-R4-HEADERS' else ''
                out.append(f'<pad name="{n}" x="{x:g}" y="{y:g}" drill="{drill}" diameter="{pad_size(name, drill):g}"{shape}/>')
            else:
                out.append(f'<smd name="{n}" x="{x:g}" y="{y:g}" dx="{size[0]}" dy="{size[1]}" layer="1"/>')
        out.append(f'<text x="{boxes[0][0]:g}" y="{top + 0.5:g}" size="1" layer="25">&gt;NAME</text>'
                   f'<text x="{boxes[0][0]:g}" y="{boxes[0][1] - 1.5:g}" size="1" layer="27">&gt;VALUE</text></package>')
    out.append('</packages><symbols>')
    for name in [*BOXES, *UPRIGHT]:
        hw, lo, hi = extent(name)
        out.append(f'<symbol name="{name}">')
        if name == 'CAPACITOR':
            out += [f'<wire x1="{a * P:g}" y1="{b * P:g}" x2="{c * P:g}" y2="{d * P:g}" width="0.254" layer="94"/>'
                    for a, b, c, d in ((-hw, .3, hw, .3), (-hw, -.3, hw, -.3), (0, .3, 0, 1), (0, -.3, 0, -1))]
        else:
            out.append(box(-hw * P, lo * P, hw * P, hi * P, 94, 0.254))
        for n, (x, y, dx, dy) in pin_points(name).items():
            rot = {(-1, 0): 'R0', (1, 0): 'R180', (0, 1): 'R270', (0, -1): 'R90'}[dx, dy]
            vis = {'RESISTOR': 'off', 'CAPACITOR': 'off', 'UNO_SIGNALS': 'pin', 'UNO_POWER': 'pin'}.get(name, 'both')
            out.append(f'<pin name={q(n)} x="{x * P:g}" y="{y * P:g}" length="{"short" if name in ("RESISTOR", "CAPACITOR") else "middle"}" '
                       f'direction="{"nc" if n in OPEN.get(name, []) else "pas"}" visible="{vis}" rot="{rot}"/>')
        out.append('</symbol>')
    out.append('</symbols><devicesets>')
    for name, (symbols, pkg, pins, prefix, desc) in DEVICES.items():
        gates = ''.join(f'<gate name="{g}" symbol="{sym}" x="{'AB'.index(g) * 50}" y="0"/>' for g, sym in zip('AB', symbols))
        con = ''.join(f'<connect gate="{g}" pin={q(n)} pad={q(pins[n])}/>' for g, sym in zip('AB', symbols) for n in pin_points(sym))
        out.append(f'<deviceset name="{name}" prefix="{prefix}" uservalue="yes"><description>{desc}</description><gates>{gates}</gates>'
                   f'<devices><device name="" package="{pkg}"><connects>{con}</connects><technologies><technology name=""/></technologies></device></devices></deviceset>')
    return ''.join(out) + '</devicesets>'


def sheet(nets, x0):
    """One sheet: everything placed from x0 up to x0 + S2."""
    def xy(x, y):
        return f'x="{(x - x0) * P:g}" y="{y * P:g}"'
    # names and values are placed explicitly (smashed): Fusion did not draw the symbols' own >NAME/>VALUE text
    inst, text = '', ''.join(f'<text {xy(x, y)} size="2.54" layer="97">{t}</text>' for x, y, t in TITLES if x0 <= x < x0 + S2)
    for (r, g), (sym, x, y, note) in UNITS.items():
        if not x0 <= x < x0 + S2:
            continue
        hw, lo, hi = extent(sym)
        name, value = ((x + hw + 0.3, y + 0.15), (x + hw + 0.3, y - 0.75)) if sym in UPRIGHT else ((x - hw, y + hi + 0.3), (x - hw, y + lo - 0.9))
        text += f'<text {xy(value[0], value[1] - 0.8)} size="1.524" layer="97">{note}</text>' if note else ''
        inst += (f'<instance part="{r}" gate="{g}" {xy(x, y)} smashed="yes"><attribute name="NAME" {xy(*name)} size="1.778" layer="95"/>'
                 f'<attribute name="VALUE" {xy(*value)} size="1.778" layer="96"/></instance>')
    out = []
    for net, refs in nets.items():
        segs = []
        for wires, pins, name in segments(net, refs):
            if not x0 <= wires[0][0][0] < x0 + S2:
                continue
            ends = [p for w in wires for p in w] + [at(r)[:2] for r in pins]
            dots = {p for p in ends if ends.count(p) >= 3}   # a dot wherever three or more ends meet
            (ax, ay), (bx, by) = wires[0]
            lx, ly = (name[0], name[1] + 0.15) if name else (bx + 0.1 * (by != ay), by - 0.35)
            segs.append('<segment>' + ''.join(f'<pinref part="{r.split(".", 1)[0]}" gate="{GATE[r]}" pin={q(r.split(".", 1)[1])}/>' for r in pins)
                        + ''.join(f'<wire x1="{(a - x0) * P:g}" y1="{b * P:g}" x2="{(c - x0) * P:g}" y2="{d * P:g}" width="0.1524" layer="91"/>' for (a, b), (c, d) in wires)
                        + ''.join(f'<junction {xy(*p)}/>' for p in sorted(dots)) + f'<label {xy(lx, ly)} size="1.524" layer="95"/></segment>')
        if segs:
            out.append(f'<net name="{net}" class="{1 if net in ("+5V", "VBAT") else 0}">{"".join(segs)}</net>')
    return f'<sheet><plain>{text}</plain><instances>{inst}</instances><busses/><nets>{"".join(out)}</nets></sheet>'


LAYERS = [(1, 'Top', 4), (16, 'Bottom', 1), (17, 'Pads', 2), (18, 'Vias', 2), (19, 'Unrouted', 6), (20, 'Dimension', 24), (21, 'tPlace', 7), (22, 'bPlace', 7),
          (25, 'tNames', 7), (27, 'tValues', 7), (29, 'tStop', 7), (30, 'bStop', 7), (31, 'tCream', 7), (44, 'Drills', 7), (45, 'Holes', 7),
          (91, 'Nets', 2), (92, 'Busses', 1), (93, 'Pins', 2), (94, 'Symbols', 4), (95, 'Names', 7), (96, 'Values', 7), (97, 'Info', 7)]


def eagle(body):
    return ('<?xml version="1.0" encoding="utf-8"?>\n<!DOCTYPE eagle SYSTEM "eagle.dtd">\n<eagle version="9.6.2"><drawing><settings><setting alwaysvectorfont="no"/></settings>'
            '<grid distance="0.1" unitdist="inch" unit="inch" style="lines" multiple="1" display="no" altdistance="0.01" altunitdist="inch" altunit="inch"/><layers>'
            + ''.join(f'<layer number="{n}" name="{m}" color="{c}" fill="1" visible="yes" active="yes"/>' for n, m, c in LAYERS)
            + f'</layers>{body}</drawing></eagle>\n')


def schematic(nets):
    parts = ''.join(f'<part name="{r}" library="shield" deviceset="{d}" device="" value={q(v)}/>' for r, (d, v, _) in PARTS.items())
    sheets = ''.join(sheet(nets, x0) for x0 in (0, S2))
    return eagle('<schematic xreflabel="%F%N/%S.%C%R" xrefpart="/%S.%C%R"><libraries><library name="shield">' + library()
                 + '</library></libraries><attributes/><variantdefs/><classes><class number="0" name="default" width="0.25" drill="0"/><class number="1" name="power" width="1" drill="0"><clearance class="0" value="0.35"/></class></classes>'
                 + f'<parts>{parts}</parts><sheets>{sheets}</sheets></schematic>')


if __name__ == '__main__':
    nets = build_nets()
    crossings = self_check(nets)
    drawing = schematic(nets)   # build it all first, so an error cannot leave a half-written file
    with open(os.path.join(HERE, 'shield.sch'), 'w') as f:
        f.write(drawing)
    with open(os.path.join(HERE, 'shield.lbr'), 'w') as f:
        f.write(eagle('<library>' + library() + '</library>'))
    print(f'ok: {len(PARTS)} parts, {len(nets)} nets, {sum(map(len, nets.values()))} pin connections, {crossings} wire crossings, R1 = {PARTS["R1"][1]}')
