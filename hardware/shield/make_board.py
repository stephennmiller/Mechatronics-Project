"""Outline and part placement for the shield board, checked against docs/SHIELD_PCB_SPEC.md sections 5 and 6.

Writes place.scr and labels.scr (silkscreen, spec section 7). To rebuild the board linked to the shield schematic in Fusion:
1. run place.scr  2. load the design rules shield.dru (else Fusion pushes tracks off the edge)  3. run route.scr
4. set both GND pours to 0.4 mm thermal width  5. run labels.scr  6. move part names and values to layer 51, which is not printed
make_route.py writes route.scr; run it again if PLACE or the nets change. The bottom layer is 304 in a linked Fusion board.
Run: python3 hardware/shield/make_board.py
"""
import math
import os

from make_schematic import HERE, PACKAGES, PARTS, DEVICES, UNO_BOX, UNO_PADS, pad_size

# ref -> (x, y, rotation) in mm, spec section 5 frame
PLACE = {
    'A1': (0, 0, 0),
    'J12': (22.5, 47.9, 0), 'J1': (35.9, 47.9, 0), 'J2': (46.5, 47.9, 0), 'J3': (57.1, 47.9, 0),      # digital side, outer row
    'J8': (35.9, 42.9, 0), 'J9': (46.5, 42.9, 0), 'J10': (57.1, 42.9, 0), 'R5': (22.5, 36.6, 0), 'R6': (22.5, 33.8, 0),
    'IC1': (41.0, 34.7, 180), 'C1': (55.0, 31.2, 0), 'R3': (59.4, 37.6, 0), 'R4': (59.4, 34.8, 0),    # SDA/SCL end faces J15
    'J4': (30.2, 6.4, 0), 'J5': (40.8, 6.4, 0), 'J6': (51.4, 6.4, 0), 'J7': (62.0, 6.4, 0),           # analog edge
    'J15': (64.7, 15.7, 90), 'C6': (62.9, 10.6, 0),
    'J14': (5.0, 22.2, 90), 'R1': (17.3, 26.0, 0), 'R2': (17.3, 22.5, 0), 'J13': (23.5, 17.0, 90), 'J11': (31.0, 19.0, 90),   # jack end
    'C7': (26.2, 29.0, 0),
}
# Arduino ProtoShield_V4.0.brd outline: (x, y, curve to the next point)
OUTLINE = [(64.516, 53.34, 0), (66.04, 51.816, 0), (66.04, 40.386, 0), (68.58, 37.846, 0), (68.58, 5.08, 0), (66.04, 2.54, 0), (66.04, 1, -90),
           (65.04, 0, 0), (1, 0, -90), (0, 1, 0), (0, 52.34, -90), (1, 53.34, 0)]
WINDOW = (33.1, 10.5, 58.9, 27.9)
RESET = (6.37, 49.4, 2.5)    # hole over the UNO reset button: the button's centre in Arduino's 3D model (ABX00087), and radius
# ESP header: its 2x3 pins stand about 2.4 mm below the board (position scaled from the UNO datasheet, 1 mm margin)
NO_LEADS = {'DC jack': (0, 3.4, 13.5, 12.9), 'USB-C': (0, 31.6, 14, 44.1), 'ESP header': (14.7, 39.2, 22.8, 44.8)}
TERMINAL = (-0.1, 16.82, 10.1, 27.58)    # J14's terminal block in the robot model. It is bigger than J14's outline and hides any print under it
GAP = 0.3
SILK_GAP = 0.15    # printing to copper, JLCPCB's minimum; the fab clips it at the solder mask opening
CHAR = 0.85    # vector-font character with its gap, as a share of the text height. Measured on the board; the widest label, GND-, needs 0.88
SENSOR, ENCODER, IR = ('5V', 'TRG', 'ECH', 'GND'), ('5V', 'GND', 'DO', 'NC'), ('5V', 'GND', 'NC', 'AO')
PIN_NAMES = {'J12': ('ENA', 'IN1', 'IN2', 'IN3', 'IN4', 'ENB'), 'J1': SENSOR, 'J2': SENSOR, 'J3': SENSOR,
             'J8': ENCODER, 'J9': ENCODER, 'J10': ENCODER, 'J11': ENCODER, 'J4': IR, 'J5': IR, 'J6': IR, 'J7': IR, 'J15': ('GND', '3V3', 'SDA', 'SCL'),
             'J13': ('5V', 'GND')}    # J14's are in LABELS
# pin names that do not go below the row: dx from the pin, rotation
BESIDE = {'J11': (-2.1, 90), 'J13': (-2.9, 0), 'J15': (-2.34, 0)}
# mm to move each pin name along its row, so that neighbours do not read as one word
SPREAD = {'J12': (-0.28, -0.11, -0.04, 0.03, 0.1, 0.27), 'J15': (-0.225, -0.075, 0.075, 0.225),
          **dict.fromkeys(('J1', 'J2', 'J3'), (-0.15, -0.26, -0.08, 0.17)), **dict.fromkeys(('J8', 'J9', 'J10', 'J11'), (-0.15, 0, 0.15, 0)),
          **dict.fromkeys(('J4', 'J5', 'J6', 'J7'), (-0.15, 0, 0.12, 0))}
# (text, centre x, centre y, rotation, height) in mm
LABELS = [
    ('J12 L298N', 22.5, 44.75, 0, 1), ('J1 US FRONT', 36.65, 44.85, 0, 0.9), ('J2 US LEFT', 47.2, 44.85, 0, 0.9), ('J3 US RIGHT', 58.5, 44.85, 0, 0.9),
    ('J8 ENC LF', 35.9, 39.89, 0, 0.95), ('J9 ENC LR', 46.5, 39.89, 0, 0.95), ('J10 ENC RF', 57.1, 39.89, 0, 0.95), ('J11 ENC RR', 28, 25, 0, 1),
    ('J4 IR1', 30.2, 8.6, 0, 1), ('J5 IR2', 40.8, 8.6, 0, 1), ('J6 IR3', 51.4, 8.6, 0, 1), ('J7 IR4', 62, 8.6, 0, 1),
    ('J15 QWIIC', 63.8, 20, 0, 1), ('J13 L298N 5V', 22.6, 13.2, 0, 1),
    ('VBAT+', 4.5, 16, 0, 1), ('8.4V MAX', 4.8, 14.2, 0, 1.2), ('GND-', 4.5, 28.4, 0, 1), ('J14 BATTERY', 5.2, 30.1, 0, 1),    # past the ends of J14, + end first
    ('DO NOT USE', 8, 11.2, 0, 1.5), ('UNO DC JACK', 8, 9, 0, 1.5), ('WITH BATTERY', 7.9, 6.8, 0, 1.5),    # above the jack, which is on the same net as VBAT
    ('C1', 58.3, 31.2, 0, 1), ('C6', 59.82, 11.2, 0, 1), ('C7 22u', 26.2, 30.7, 0, 1), ('+', 23, 29, 0, 1), ('IC1 MCP23008', 41, 34.7, 0, 1), ('1', 51.16, 36.9, 0, 1),
    ('RESET', 6.3, 45.6, 0, 1), ('REMOVE L298N', 7.2, 43, 0, 1), ('5V-EN ENA ENB', 7.2, 41.6, 0, 1), ('JUMPERS', 7.2, 40.2, 0, 1),
    ('UNO R4 WIFI ONLY', 8.1, 37.6, 0, 1), ('MAZE ROBOT SHIELD', 8.1, 35.6, 0, 1), ('V1.1 2026-12-20', 8.1, 33.6, 0, 1),
] + [(f'{r} {PARTS[r][1]}', *PLACE[r][:2], 0, 1) for r in ('R1', 'R2', 'R3', 'R4', 'R5', 'R6')]
UNDERSIDE = [('UNO HEADERS', 8, 38.2, 0, 1.5), ('THIS SIDE', 8, 36, 0, 1.5)]    # mirrored, on the bottom print
ARROWS = {'J1': 31.91, 'J2': 43.01, 'J3': 53.85}    # x of an arrow up to the connector, because these names are nearer the row below


def turn(x, y, ref):
    px, py, rot = PLACE[ref]
    c, s = round(math.cos(math.radians(rot))), round(math.sin(math.radians(rot)))
    return px + x * c - y * s, py + x * s + y * c


def pads(ref):
    """(name, x0, y0, x1, y1, through-hole) for every pad, as placed."""
    for n, x, y, drill, size in PACKAGES[DEVICES[PARTS[ref][0]][1]][0]:
        w, h = size or [pad_size(DEVICES[PARTS[ref][0]][1], drill)] * 2
        (a, b), (c, d) = turn(x - w / 2, y - h / 2, ref), turn(x + w / 2, y + h / 2, ref)
        yield n, min(a, c), min(b, d), max(a, c), max(b, d), bool(drill)


def body(ref):
    """Bounding box of outline and pads, as placed."""
    xs, ys = [], []
    for x0, y0, x1, y1 in PACKAGES[DEVICES[PARTS[ref][0]][1]][1]:
        for x, y in (turn(x0, y0, ref), turn(x1, y1, ref)):
            xs.append(x), ys.append(y)
    for _, x0, y0, x1, y1, _ in pads(ref):
        xs += x0, x1
        ys += y0, y1
    return min(xs), min(ys), max(xs), max(ys)


def gap(a, b):
    """Clearance between two boxes; negative when they overlap."""
    return max(a[0] - b[2], b[0] - a[2], a[1] - b[3], b[1] - a[3])


def edge_room(box):
    """Smallest distance from a box corner to the outline (a convex shape except one notch; arcs taken as chords)."""
    room = 99
    for x, y in ((box[0], box[1]), (box[0], box[3]), (box[2], box[1]), (box[2], box[3])):
        inside = False
        for (x0, y0, _), (x1, y1, _) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]):
            if (y0 > y) != (y1 > y) and x < (x1 - x0) * (y - y0) / (y1 - y0) + x0:
                inside = not inside
            t = max(0, min(1, ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / ((x1 - x0) ** 2 + (y1 - y0) ** 2)))
            room = min(room, math.hypot(x - x0 - t * (x1 - x0), y - y0 - t * (y1 - y0)))
        if not inside:
            return -room
    return room


def pin_labels():
    """(connector, label) for every pin name: below the row, or beside it."""
    for ref, names in PIN_NAMES.items():
        for i, name in enumerate(names, 1):
            x, y = pad_centre(ref, str(i))
            dx, rot = BESIDE.get(ref, (0, 0))
            along = SPREAD.get(ref, (0,) * 6)[i - 1]
            yield ref, (name, x + (dx or along), y + along if dx else y - (2.03 if ref == 'J12' else 1.93), rot, 1)    # ENA passes under J12's pin 1 bar


def labels():
    return LABELS + [lab for _, lab in pin_labels()]


def pin1_bars():
    """Thick line at the pin 1 end of each connector and IC1."""
    for ref in PLACE:
        if ref[0] == 'J' and ref != 'J15' or ref == 'IC1':
            x0, y0, _, y1 = PACKAGES[DEVICES[PARTS[ref][0]][1]][1][0]
            yield (ref, *turn(x0, y0, ref), *turn(x0, y1, ref))


def label_box(text, x, y, rot, size):
    w, h = len(text) * size * CHAR / 2, size / 2
    return (x - h, y - w, x + h, y + w) if rot else (x - w, y - h, x + w, y + h)


def check_labels():
    bad = [(lab[0], 'smaller than JLCPCB prints clearly', lab[4]) for lab in labels() + UNDERSIDE
           if lab[4] < (0.9 if lab[0].split()[0] in ('J1', 'J2', 'J3', 'J8', 'J9', 'J10') else 1)]    # no room between these rows for 1 mm
    for ref, lab in pin_labels():    # a pin name must be nearer its own connector than any other part
        near = min((r for r in PLACE if r != 'A1'), key=lambda r: gap(label_box(*lab), body(r)))
        bad += [(lab[0], ref, 'reads as', near)] if near != ref else []
    y = {text: y for text, _, y, _, _ in LABELS}    # a reversed battery destroys parts, so each name must be at its own screw
    bad += [] if y['VBAT+'] < pad_centre('J14', '1')[1] < pad_centre('J14', '2')[1] < y['GND-'] else ['J14 + and - swapped']
    solid = [(f'{r}.{p[0]}', p[1:5]) for r in PLACE for p in pads(r)]
    bars = [(f'{r} bar', (min(a, c) - 0.2, min(b, d) - 0.2, max(a, c) + 0.2, max(b, d) + 0.2)) for r, a, b, c, d in pin1_bars()]
    bars += [(r, (x - 0.5, 44.33, x + 0.5, 45.37)) for r, x in ARROWS.items()]
    bad += [(n, p) for n, b in bars for p, q in solid if gap(b, q) < SILK_GAP]
    rx, ry, rr = RESET
    frames = [('LED window', WINDOW), ('J14 terminal', TERMINAL), ('reset hole', (rx - rr, ry - rr, rx + rr, ry + rr))] + bars + [(r, tuple(v + d for v, d in zip(body(r), (-0.08, -0.08, 0.08, 0.08)))) for r in PLACE if r != 'A1'] + [('UNO header', b) for b in UNO_BOX]
    for side in (labels(), UNDERSIDE):    # the underside also keeps clear of the parts on top, which is stricter than it needs
        done = []
        for lab in side:
            box = label_box(*lab)
            for name, other in solid:
                bad += [(lab[0], lab[1:3], name)] if gap(box, other) < SILK_GAP else []
            for name, other in done + [f for f in frames if f[0] != lab[0].split()[0]]:
                own = name == 'IC1' and lab[0] == '1'    # printed inside the chip outline
                bad += [(lab[0], lab[1:3], name)] if gap(box, other) < 0.05 and not own else []
            bad += [(lab[0], 'board edge', edge_room(box))] if edge_room(box) < 0.2 else []
            done.append((f'label {lab[0]}', box))
    assert not bad, bad


def label_script():
    out = ['GRID MM;', 'SET WIRE_BEND 2;', 'LAYER 21;', 'CHANGE FONT VECTOR;', 'CHANGE RATIO 20;', 'CHANGE ALIGN CENTER;']
    for text, x, y, rot, size in labels():
        out += [f'CHANGE SIZE {size:g};', f"TEXT '{text}' R{rot} ({x:g} {y:g});"]
    out += [f'WIRE 0.4 ({a:g} {b:g}) ({c:g} {d:g});' for _, a, b, c, d in pin1_bars()]
    for x in ARROWS.values():
        out += [f'WIRE 0.2 ({a:g} {b:g}) ({x:g} 45.27);' for a, b in ((x, 44.43), (x - 0.4, 44.87), (x + 0.4, 44.87))]
    out.append('LAYER 22;')
    for text, x, y, rot, size in UNDERSIDE:
        out += [f'CHANGE SIZE {size:g};', f"TEXT '{text}' MR{rot} ({x:g} {y:g});"]
    return '\n'.join(out) + '\n'


def pad_centre(ref, name):
    return next(((x0 + x1) / 2, (y0 + y1) / 2) for n, x0, y0, x1, y1, _ in pads(ref) if n == name)


def check():
    bad = [('not placed', set(PLACE) ^ set(PARTS))] if set(PLACE) != set(PARTS) else []
    boxes = {r: body(r) for r in PLACE if r != 'A1'}
    around = {**boxes, **{f'UNO header {i}': b for i, b in enumerate(UNO_BOX)}, 'LED window': WINDOW,
              'reset hole': (RESET[0] - RESET[2], RESET[1] - RESET[2], RESET[0] + RESET[2], RESET[1] + RESET[2])}
    tight = []
    for r, b in boxes.items():
        for o, c in around.items():
            if o != r and (o not in boxes or r < o):
                tight.append((round(gap(b, c), 2), r, o))
        tight.append((round(edge_room(b), 2), r, 'board edge')) if r != 'J15' else None
        for name, zone in NO_LEADS.items():
            bad += [('lead over', name, r, n) for n, *p, hole in pads(r) if hole and gap(p, zone) < 0]
    bad += [t for t in tight if t[0] < GAP - 1e-9]
    if edge_room([p for p in body('J15')]) < 0:
        bad.append(('J15 past the edge', body('J15')))
    for a, b, limit in ((('C1', '1'), ('IC1', '18'), 5), (('C6', '1'), ('A1', 'A4'), 10)):
        d = math.dist(pad_centre(*a), pad_centre(*b))
        print(f'{a[0]} to {b[0]} pin {b[1]}: {d:.1f} mm')
        bad += [('too far', a, b, d)] if d > limit else []
    print('tightest:', sorted(tight)[:8])
    assert not bad, bad


def script():
    x0, y0, x1, y1 = WINDOW
    hole = [(x0 + 1, y0, 0), (x1 - 1, y0, 90), (x1, y0 + 1, 0), (x1, y1 - 1, 90), (x1 - 1, y1, 0), (x0 + 1, y1, 90), (x0, y1 - 1, 0), (x0, y0 + 1, 90)]
    out = ['GRID MM;', 'SET WIRE_BEND 2;', 'LAYER 20;']
    for path in (OUTLINE, hole):
        for (a, b, curve), (c, d, _) in zip(path, path[1:] + path[:1]):
            out.append(f'WIRE 0.2 ({a:g} {b:g}) {f"{curve:+d} " if curve else ""}({c:g} {d:g});')
    out.append(f'CIRCLE 0.2 ({RESET[0]:g} {RESET[1]:g}) ({RESET[0] + RESET[2]:g} {RESET[1]:g});')
    out.append('LAYER 43;')
    out += [f'RECT ({a:g} {b:g}) ({c:g} {d:g});' for a, b, c, d in NO_LEADS.values()]
    for r, (x, y, rot) in PLACE.items():
        out += [f"ROTATE =R{rot} '{r}';", f"MOVE '{r}' ({x:g} {y:g});"]
    return '\n'.join(out + ['RATSNEST;', 'WINDOW FIT;']) + '\n'


if __name__ == '__main__':
    check()
    check_labels()
    with open(os.path.join(HERE, 'labels.scr'), 'w') as f:
        f.write(label_script())
    with open(os.path.join(HERE, 'place.scr'), 'w') as f:
        f.write(script())
    print(f'ok: {len(PLACE)} parts placed, {len(UNO_PADS)} UNO pads')
