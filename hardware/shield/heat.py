"""How warm the shield gets: solves the current in the tracks and ground pours of route.scr, then the temperature of the board.

Prints a table and writes heat.svg, a map to open in a browser. Calculated, not measured: the constants marked "guess" matter most.
Left out: the L298N, the UNO's own hot spots and air moving through the robot. Needs numpy and clang++. Run after make_route.py.
Run: python3 hardware/shield/heat.py
"""
import base64
import ctypes
import math
import os
import re
import struct
import subprocess
import tempfile
import zlib
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from make_board import OUTLINE, RESET, WINDOW, body
from make_route import NETS, PADS, VIA
from make_schematic import DEVICES, HERE, PARTS

# ---- loads
LOAD = {'ULTRASONIC': 0.015, 'IR': 0.020, 'ENCODER': 0.020, 'L298N_LOGIC': 0.039}    # A at 5 V, listed maximums; L298N 36 mA and its LED
UNO_AMPS, EFFICIENCY, PACK = 0.25, 0.85, 6.8    # guess, guess, and the firmware's battery cutoff (VOLTAGE_THRESHOLD), where the current is highest
CONVERTER, VIN_MIN, FARTHEST = 1.2, 6.0, 'J3'    # UNO 5 V converter rating (ISL854102), lowest VIN, and the +5V plug with the longest track
FUSE = 3.15    # A. A slow-blow fuse can carry 1.5 times this for an hour or more
PART_WATTS = {'R1': 0.9e-3, 'R2': 0.2e-3, 'R3': 2.3e-3, 'R4': 2.3e-3, 'R5': 2.5e-3, 'R6': 2.5e-3, 'IC1': 3.5e-3}    # worst case each
# ---- board and cooling
COPPER, RHO, ALPHA = 35e-6, 1.72e-8, 0.0039    # 1 oz thickness in m, ohm m at 20 C, and its growth per C
K_COPPER, K_ALONG, K_THROUGH, THICK = 385, 0.8, 0.3, 1.6e-3    # W/mK of copper and of FR-4 in both directions; board thickness in m
H_TOP, H_BOTTOM = 8, 4    # W/m2K to still air, with radiation. Guess: the underside faces the UNO
PIN_OHM, SCREW_OHM = 0.020, 0.005    # contact resistance. Guess: pins are usually 10 to 20 mohm
PIN_HEAT = 3e-3    # W/K down one header pin to the UNO: 0.64 mm brass, 11 mm long, and its contact
UNO_RISE = 20    # C the UNO board sits above the air. Guess: about 1.7 W from both faces
AIR = 40    # C inside the robot, used only for the resistance of warm copper

DX, NX, NY, F = 0.1, 686, 534, 2    # copper is drawn on a 0.1 mm grid and solved on one F times coarser
# shortcut: the pours keep slivers and islands that Fusion drops, which reads the hottest spot about 4 % low. Drop them if that ever matters
X, Y = np.meshgrid((np.arange(NX) + 0.5) * DX, (np.arange(NY) + 0.5) * DX)


# ---- copper, drawn from route.scr
def to_seg(a, b):
    l2 = math.dist(a, b) ** 2
    t = np.clip(((X - a[0]) * (b[0] - a[0]) + (Y - a[1]) * (b[1] - a[1])) / l2, 0, 1) if l2 else 0
    return np.hypot(X - a[0] - t * (b[0] - a[0]), Y - a[1] - t * (b[1] - a[1]))


def to_box(b):
    return np.hypot(np.maximum(np.maximum(b[0] - X, X - b[2]), 0), np.maximum(np.maximum(b[1] - Y, Y - b[3]), 0))


def to_pad(pad):
    x0, y0, x1, y1 = pad[3]
    return np.hypot(X - (x0 + x1) / 2, Y - (y0 + y1) / 2) - (x1 - x0) / 2 if pad[5] else to_box(pad[3])


def read_route():
    wires, vias, layer = [], [], 0
    for line in open(os.path.join(HERE, 'route.scr')):
        name, n = line.split("'")[1::2], [float(v) for v in re.findall(r'-?\d+\.?\d*', re.sub(r"'.*?'", '', line))]
        if line.startswith('LAYER'):
            layer = int(n[0] != 1)
        elif line.startswith('WIRE'):
            wires.append((name[0], layer, n[0], n[1:3], n[3:5]))
        elif line.startswith('VIA'):
            vias.append((name[0], n[1:3]))
    return wires, vias


def draw(wires, vias):
    """Board shape, net of the copper in each cell (index into NAMES, -1 for none), and the electrical and heat links between the layers."""
    edges = list(zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]))    # arcs taken as chords
    board = np.zeros((NY, NX), bool)
    for (x0, y0, _), (x1, y1, _) in edges:
        if y0 != y1:
            board ^= ((y0 > Y) != (y1 > Y)) & (X < (x1 - x0) * (Y - y0) / (y1 - y0) + x0)
    holes = np.minimum(to_box(WINDOW), np.hypot(X - RESET[0], Y - RESET[1]) - RESET[2])
    board &= holes > 0
    pour = np.stack([board & (holes > 0.5) & (np.min([to_seg(a[:2], b[:2]) for a, b in edges], axis=0) > 0.5)] * 2)
    net, spokes = np.full((2, NY, NX), -1), np.zeros((NY, NX), bool)
    amps, heat = np.zeros((NY, NX)), board * K_THROUGH * (DX * 1e-3) ** 2 / THICK
    for n, layer, w, a, b in wires:
        d = to_seg(a, b) - w / 2
        net[layer][d <= 0] = NAMES.index(n)
        if n != 'GND':
            pour[layer] &= d > 0.3
    for n, v in vias:
        d = np.hypot(X - v[0], Y - v[1]) - VIA / 2
        m, barrel = d <= 0, math.pi * 0.4e-3 * 25e-6 / THICK    # 0.4 mm hole, 25 um plating
        net[:, m] = NAMES.index(n)
        if n != 'GND':
            pour &= d > 0.3
        amps[m] = barrel / RHO / m.sum()
        heat[m] += barrel * K_COPPER / m.sum()
    for p in PADS:
        d, ground = to_pad(p), p[2] == 'GND'
        m = d <= 0
        for layer in range(2 if p[4] else 1):
            net[layer][m] = NAMES.index(p[2]) if p[2] else len(NAMES)
            pour[layer] &= d > (0.508 if ground else 0.3)
        if p[4]:    # the pin and its solder join the layers
            amps[m] = 1e4 / m.sum()
            heat[m] += 0.5 / m.sum()
        if p[4] and ground:    # four 0.4 mm thermal spokes
            spokes |= (d < 0.65) & ((abs(X - (p[3][0] + p[3][2]) / 2) < 0.2) | (abs(Y - (p[3][1] + p[3][3]) / 2) < 0.2))
    net[(pour | spokes) & board & (net < 0)] = NAMES.index('GND')
    return board, net, amps, heat


# ---- the grid. Maps are [layer, y, x] on the coarse grid from here on
def total(a):
    return a.reshape(-1, NY // F, F, NX // F, F).sum((2, 4))


def along(g):
    """Links along x between blocks of F cells: fine links in series on the way, rows side by side."""
    n = (g.shape[2] + 1) // F
    way = np.arange(n - 1)[:, None] * F + np.arange(2 * F - 1)
    with np.errstate(divide='ignore'):
        ohms = (np.minimum(np.arange(1, 2 * F), np.arange(2 * F - 1, 0, -1)) / F / g[:, :, way]).sum(3)
    return (1 / ohms).reshape(2, -1, F, n - 1).sum(2)


def links(cells):
    """Links to the next cell in x and in y, from each cell's own sheet conductance."""
    def between(a, b):
        return np.where((a > 0) & (b > 0), 2 * a * b / np.maximum(a + b, 1e-30), 0)
    return along(between(cells[:, :, 1:], cells[:, :, :-1])), along(between(cells[:, 1:], cells[:, :-1]).swapaxes(1, 2)).swapaxes(1, 2)


def solve(gx, gy, gz, ends, flow):
    """Voltage or temperature of every cell. ends: links to a fixed 0. flow: A or W put in."""
    d = ends + gz
    d[:, :, 1:] += gx
    d[:, :, :-1] += gx
    d[:, 1:] += gy
    d[:, :-1] += gy
    d[d == 0] = 1
    x, real = np.zeros(d.shape), ctypes.POINTER(ctypes.c_double)
    args = [np.ascontiguousarray(a, float) for a in (np.pad(gx, ((0, 0), (0, 0), (0, 1))), np.pad(gy, ((0, 0), (0, 1), (0, 0))), gz, d, flow)]
    passes = SOLVER.solve(d.shape[2], d.shape[1], *[a.ctypes.data_as(real) for a in args], x.ctypes.data_as(real), ctypes.c_double(1e-6), 12000)
    assert passes > 0, 'the solver did not settle: is some copper fed with current but not connected?'
    return x


def spot(pin):
    """1, spread over the solid middle of a pad on the component side. pin: such as 'J14.VBAT'."""
    ref, name = pin.split('.', 1)
    x0, y0, x1, y1 = next(p[3] for p in PADS if p[:2] == (ref, DEVICES[PARTS[ref][0]][2][name]))
    m = np.hypot(X - (x0 + x1) / 2, Y - (y0 + y1) / 2) < (x1 - x0) / 2 - 0.3    # rim cells can lose their only link on the coarse grid
    return total(np.stack([m, m & False]) / m.sum())


def current(copper, layers, ends, flow):
    """Watts lost in each cell of the copper, and the voltages."""
    gx, gy = links(copper * COPPER / RHO)
    gz = total(layers * copper.all(0))[0]
    v = solve(gx, gy, gz, ends, flow)
    watts, wx, wy = gz * (v[0] - v[1]) ** 2 / 2 + np.zeros(v.shape), gx * np.diff(v, axis=2) ** 2 / 2, gy * np.diff(v, axis=1) ** 2 / 2
    watts[:, :, 1:] += wx
    watts[:, :, :-1] += wx
    watts[:, 1:] += wy
    watts[:, :-1] += wy
    assert abs((watts.sum() + (ends * v ** 2).sum()) / (flow * v).sum() - 1) < 1e-3, 'electrical power in and heat out differ'
    return watts, v


def losses(five, battery):
    """Copper watts at 20 C, and contact watts, for +5V amps by plug and amps in at J14."""
    uno_ground = [p for p in NETS['GND'] if p.startswith('A1.')]
    jobs = [('+5V', ['A1.5V'], five), ('VBAT', ['A1.VIN'], {'J14.VBAT': battery}),
            ('GND', uno_ground, {**{p.split('.')[0] + '.GND': a for p, a in five.items()}, 'J14.GND': -battery})]
    copper = contacts = 0
    for net, held, loads in jobs:
        if loads:
            watts, v = current(NET == NAMES.index(net), LAYER_AMPS, sum(spot(p) for p in held) / PIN_OHM, sum(a * spot(p) for p, a in loads.items()))
            copper = copper + watts
            contacts = contacts + sum((v * spot(p)).sum() ** 2 / PIN_OHM * spot(p) for p in held)
            contacts = contacts + sum(a * a * spot(p) * (SCREW_OHM if p.startswith('J14.') else PIN_OHM) for p, a in loads.items())
    return copper, contacts


def warm(watts, uno=None):
    """C above the air. uno: C the UNO sits above the air, felt through the header pins and from below; None leaves the UNO out."""
    ends = total(BOARD * (DX * 1e-3) ** 2 * np.array([H_TOP, H_BOTTOM])[:, None, None])
    flow = watts.copy()
    if uno is not None:
        flow[1] += ends[1] * uno / 2    # the air between the boards is taken as half as warm as the UNO
        pins = PIN_HEAT * sum(total(np.stack([m & False, m]) / m.sum()) for m in (to_pad(p) <= 0 for p in PADS if p[0] == 'A1'))
        ends, flow = ends + pins, flow + pins * uno
    t = solve(*HEAT_LINKS, total(LAYER_HEAT)[0], ends, flow)
    assert abs((ends * t).sum() / flow.sum() - 1) < 1e-3, 'heat in and heat out differ'
    return t


def rise(copper, contacts, rest=0, amps=1, scale=1):
    """Add up the parts of a case. scale: on every contact resistance, pins and J14 screws alike. Copper gets more resistive, and so hotter, as it warms."""
    grow, last = 1, 0
    while abs(grow - last) > 1e-5:
        t = amps ** 2 * (grow * copper + scale * contacts) + rest
        grow, last = 1 + ALPHA * (AIR + t.max() - 20), grow
        assert grow < 5, 'no steady temperature: the track would burn out'
    return t


def check():
    """A 1 mm strip, 29.8 mm between its end cells, must have the resistance the formula gives."""
    strip = np.zeros((2, NY, NX), bool)
    strip[0, 100:110, 100:400] = True
    ends, flow = np.zeros((2, 2, NY // F, NX // F))
    ends[0, 50:55, 50], flow[0, 50:55, 199] = 1e9, 1 / 5
    watts, _ = current(strip, LAYER_AMPS * 0, ends, flow)
    assert abs(watts.sum() / (RHO * 29.8e-3 / (1e-3 * COPPER)) - 1) < 1e-3, watts.sum()


# ---- the map
RAMP = ['cce3fd', '84b9f3', '338ced', '1b64be', '0e3d7e']    # one hue, darker is hotter


def png(t, top):
    """Component side as a palette PNG, clear outside the board."""
    level = np.where(total(BOARD[None])[0] > 0, 1 + np.clip(t[0] / top, 0, 1) * 254, 0).astype('u1')[::-1]
    stops = np.array([list(bytes.fromhex(c)) for c in RAMP])
    colors = np.stack([np.interp(np.linspace(0, len(RAMP) - 1, 255), range(len(RAMP)), c) for c in stops.T], 1).astype('u1')
    parts = [(b'IHDR', struct.pack('>2I5B', level.shape[1], level.shape[0], 8, 3, 0, 0, 0)), (b'PLTE', b'\0\0\0' + colors.tobytes()), (b'tRNS', b'\0'),
             (b'IDAT', zlib.compress(b''.join(b'\0' + row.tobytes() for row in level), 9)), (b'IEND', b'')]
    return base64.b64encode(b'\x89PNG\r\n\x1a\n' + b''.join(struct.pack('>I', len(d)) + k + d + struct.pack('>I', zlib.crc32(k + d)) for k, d in parts)).decode()


def panel(x, title, note, t):
    w, h = NX * DX, NY * DX
    top = next(m * 10 ** e for e in range(-2, 4) for m in (1, 2, 5) if m * 10 ** e >= t[0].max())
    tracks = ''.join(f'<path d="M{a[0]} {h - a[1]:.2f}L{b[0]} {h - b[1]:.2f}" stroke-width="{s}"/>' for n, _, s, a, b in WIRES if n in ('+5V', 'VBAT'))
    out = [f'<g transform="translate({x} 14)"><text y="-8" font-size="3.4" font-weight="bold">{title}</text><text y="-3" class="s">{note}</text>',
           f'<image width="{w}" height="{h}" href="data:image/png;base64,{png(t, top)}"/><g stroke="#fff" stroke-linecap="round" opacity=".4">{tracks}</g>']
    for pin, name, dx, dy in (('A1.VIN', 'VIN pin', 5, -6), ('J14.VBAT', 'J14 battery', 4, 5)):
        where = spot(pin)[0]
        px, py = [((where * i).sum() + 0.5) * F * DX for i in np.indices(where.shape)[::-1]]
        out.append(f'<path d="M{px:.2f} {h - py:.2f}l{dx} {dy}" stroke="#191919" stroke-width=".2"/><circle cx="{px:.2f}" cy="{h - py:.2f}" r=".6"/>'
                   f'<text x="{px + dx:.2f}" y="{h - py + dy + 1:.2f}" class="l">{name} +{(t[0] * where).sum():.{int(top < 5)}f}</text>')
    out.append(f'<rect y="{h + 3}" width="40" height="2" fill="url(#ramp)"/><text x="42" y="{h + 4.8}" class="s">°C above the air</text>')
    out += [f'<text x="{20 * i}" y="{h + 8}" class="s" text-anchor="{a}">+{top * i / 2:g}</text>' for i, a in enumerate(('start', 'middle', 'end'))]
    return ''.join(out) + '</g>'


def svg(*panels):
    stops = ''.join(f'<stop offset="{i / (len(RAMP) - 1)}" stop-color="#{c}"/>' for i, c in enumerate(RAMP))
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="-3 0 154 82" font-family="Arial, sans-serif" fill="#191919"><style>.s{font-size:2.2px;fill:#666}'
            '.l{font-size:2.5px;font-weight:bold;paint-order:stroke;stroke:#fff;stroke-width:.9px;stroke-linejoin:round}</style>'
            f'<defs><linearGradient id="ramp">{stops}</linearGradient></defs><rect x="-3" width="154" height="82" fill="#fff"/>'
            + ''.join(panel(i * 78, *p) for i, p in enumerate(panels))
            + '<text y="80" class="s">Component side, darker is hotter, each map on its own scale. Pale lines are the +5V and VBAT tracks. Calculated by heat.py, not measured.</text></svg>\n')


if __name__ == '__main__':    # the functions above read the names set here, so they only work when this file is run
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['clang++', '-std=c++17', '-O3', '-march=native', '-ffast-math', '-shared', '-fPIC', '-o', f'{tmp}/heat.so', os.path.join(HERE, 'heat.cpp')], check=True)
        SOLVER = ctypes.CDLL(f'{tmp}/heat.so')
    NAMES = sorted(NETS)
    WIRES, VIAS = read_route()
    BOARD, NET, LAYER_AMPS, LAYER_HEAT = draw(WIRES, VIAS)
    HEAT_LINKS = links(((NET >= 0) * K_COPPER * COPPER + K_ALONG * THICK / 2) * BOARD)
    check()

    five = {p: LOAD[PARTS[p.split('.')[0]][0]] for p in NETS['+5V'] if p not in ('A1.5V', 'C7.1')}    # a KeyError here is a new +5V part with no current in LOAD
    battery = 5 * (sum(five.values()) + UNO_AMPS) / (EFFICIENCY * PACK)
    parts = sum(w * total(np.stack([m, m & False]) / m.sum()) for r, w in PART_WATTS.items() for m in [to_box(body(r)) <= 0])
    with ThreadPoolExecutor(4) as pool:
        cases = [(five, battery), ({f'{FARTHEST}.VCC': CONVERTER}, 5 * CONVERTER / (EFFICIENCY * VIN_MIN)), ({}, 1)]
        run, over, fault = pool.map(lambda c: losses(*c), cases)
        jobs = [(w, None) for w in (*run, parts, *over, parts)] + [(run[0], 0), (run[1], 0), (parts, UNO_RISE)] + [(w, 0) for w in fault]
        t = list(pool.map(lambda j: warm(*j), jobs))
    running, near_uno, crowded, fault = rise(*t[:3]), rise(*t[6:9]), rise(*t[3:6]), t[9:]
    held = rise(*fault, amps=FUSE, scale=0.5)
    print(f'+5V {sum(five.values()) * 1e3:.0f} mA, battery {battery * 1e3:.0f} mA, shield heat {sum(w.sum() for w in (*run, parts)) * 1e3:.0f} mW')
    print('hottest spot, C above the air:')
    print(f'  running, shield heat only          +{running.max():.1f}')
    print(f'  running, UNO {UNO_RISE} C above the air     +{near_uno.max():.0f}')
    print(f'  {CONVERTER} A of +5V, all through {FARTHEST}       +{crowded.max():.0f}')
    for amps in (FUSE, 1.5 * FUSE):
        low, high = [rise(*fault, amps=amps, scale=scale).max() for scale in (0.5, 1)]
        print(f'  fault, {amps:.2f} A through VIN          +{low:.0f} to +{high:.0f} (contact resistances halved, and in full)')
    with open(os.path.join(HERE, 'heat.svg'), 'w') as f:
        f.write(svg(('Robot running', f'Shield heat only. {sum(five.values()) * 1e3:.0f} mA on +5V, {battery * 1e3:.0f} mA from the battery.', running),
                    (f'Fault: {FUSE} A into VIN, held', f'The fuse rating. Contacts: {PIN_OHM * 500:g} mΩ at each pin, {SCREW_OHM * 500:g} mΩ at each J14 screw.', held)))
    print('ok: heat.svg written')
