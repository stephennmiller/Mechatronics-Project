"""Route the shield and write route.scr. Needs clang++. Run after make_schematic.py and make_board.py; see make_board.py for the Fusion steps.

Gaps are wider than the fab needs, because the headers are soldered by hand: 0.35 mm from track to pad, 0.5 mm for +5V and VBAT.
check() measures the finished tracks itself instead of trusting the router.
"""
import math
import os
import subprocess
import tempfile

from make_board import NO_LEADS, OUTLINE, PLACE, RESET, WINDOW, body, edge_room, gap, pads
from make_schematic import DEVICES, HERE, PARTS, build_nets

WIDTH = {'+5V': 1.0, 'VBAT': 1.0, 'GND': 0.5}
PAD_GAP = {'+5V': 0.5, 'VBAT': 0.5}
QUIET, NOISY = ('SDA1', 'SCL1'), ('ENA', 'ENB')    # I2C is kept away from the motor PWM
VIA, DRILL = 0.85, 0.4
SEED = '1'    # routing order; picked from a few tries for short ENA/ENB tracks. Try others if PLACE changes
NETS = build_nets()
ORDER = sorted(NETS, key=lambda n: (n == 'GND', -WIDTH.get(n, 0.25), n))
NET_OF = {(r, DEVICES[PARTS[r][0]][2][p]): n for n, refs in NETS.items() for r, p in (x.split('.', 1) for x in refs)}
PADS = [(r, p[0], NET_OF.get((r, p[0])), p[1:5], p[5], p[5] and not (p[0] == '1' and r != 'A1')) for r in PLACE for p in pads(r)]
HOLES = [WINDOW, (RESET[0] - 3, RESET[1] - 3, RESET[0] + 3, RESET[1] + 3)]    # wider than the 5 mm reset hole: a closer via would sit under the RESET label
NO_VIAS = list(NO_LEADS.values()) + [body(r) for r in PLACE if r != 'A1']
# extra ground vias that tie the two pours together, kept only where they fit
STITCH = [(x, y) for x in range(2, 68, 5) for y in range(2, 53, 5)]


def route():
    text = [f'edge {a:g} {b:g} {c:g} {d:g}' for (a, b, _), (c, d, _) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1])]
    text += ['hole %g %g %g %g' % h for h in HOLES] + ['novia %g %g %g %g' % b for b in NO_VIAS]
    text += [f'net {n} {WIDTH.get(n, 0.25)} {PAD_GAP.get(n, 0.35)} {int(n in QUIET)} {int(n in NOISY)}' for n in ORDER]
    text += [f'pad {ORDER.index(n) if n else -1} %.4f %.4f %.4f %.4f {int(th)} {int(rnd)}' % box for _, _, n, box, th, rnd in PADS]
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['clang++', '-std=c++17', '-O3', '-march=native', '-o', f'{tmp}/router', os.path.join(HERE, 'router.cpp')], check=True)
        out = subprocess.run([f'{tmp}/router', SEED], input='\n'.join(text), capture_output=True, text=True)
    print(out.stderr.strip())
    assert out.returncode == 0, 'some nets still clash'
    wires, vias = [], []
    for k, net, *v in (line.split() for line in out.stdout.splitlines()):
        v = [float(x) for x in v]
        wires.append((net, int(v[0]), v[1], tuple(v[2:4]), tuple(v[4:6]))) if k == 'W' else vias.append((net, tuple(v)))
    # the router works on a 0.1 mm grid; a short stub joins each track end to the exact pad centre
    for _, _, net, (x0, y0, x1, y1), through, _ in PADS:
        c = (round((x0 + x1) / 2, 4), round((y0 + y1) / 2, 4))
        for layer in range(2 if through else 1):
            ends = {e for n, l, _, *pts in wires if n == net and l == layer for e in pts if math.dist(e, c) < 0.08 and e != c}
            wires += [(net, layer, WIDTH.get(net, 0.25), e, c) for e in ends]
    return wires, vias


def point_seg(p, a, b):
    l2 = math.dist(a, b) ** 2
    t = max(0, min(1, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / l2)) if l2 else 0
    return math.dist(p, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))


def seg_seg(a, b, c, d):
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    if side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0:
        return 0
    return min(point_seg(a, c, d), point_seg(b, c, d), point_seg(c, a, b), point_seg(d, a, b))


def pad_seg(pad, a, b):
    x0, y0, x1, y1 = pad[3]
    if pad[5]:
        return point_seg(((x0 + x1) / 2, (y0 + y1) / 2), a, b) - (x1 - x0) / 2
    if any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for p in (a, b)):
        return 0
    c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return min(seg_seg(a, b, p, q) for p, q in zip(c, c[1:] + c[:1]))


def stitch(wires, vias):
    out = []
    for x, y in STITCH:
        for dx, dy in sorted(((i / 2, j / 2) for i in range(-3, 4) for j in range(-3, 4)), key=lambda d: math.hypot(*d)):
            p = (x + dx, y + dy)
            if (all(math.dist(p, v) > 5 for _, v in vias + out) and all(gap((*p, *p), b) > VIA / 2 + 0.6 for b in NO_VIAS + HOLES)
                    and edge(p, p) > VIA / 2 + 0.8 and all(pad_seg(q, p, p) > VIA / 2 + 0.5 for q in PADS)
                    and all(n == 'GND' or point_seg(p, a, b) > VIA / 2 + w / 2 + 0.5 for n, _, w, a, b in wires)
                    and all(n == 'GND' or math.dist(p, v) > VIA + 0.5 for n, v in vias)):
                out.append(('GND', p))
                break
    return vias + out


def edge(a, b):
    if min(edge_room(a * 2), edge_room(b * 2)) < 0:
        return -1    # off the board
    x0, y0, x1, y1 = WINDOW
    c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    walls = list(zip(c, c[1:] + c[:1])) + [(p[:2], q[:2]) for p, q in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1])]
    return min([seg_seg(a, b, p, q) for p, q in walls] + [point_seg(RESET[:2], a, b) - RESET[2]])


def check(wires, vias):
    bad, low = [], {'track to pad': 9, 'power to pad': 9, 'track to track': 9, 'via': 9, 'edge': 9}

    def note(kind, d, limit, *what):
        low[kind] = min(low[kind], d)
        if d < limit - 1e-6:
            bad.append((kind, round(d, 3), *what))
    for i, (n, l, w, a, b) in enumerate(wires):
        note('edge', edge(a, b) - w / 2, 0.5, n, a, b)
        for p in PADS:
            if p[2] != n and (p[4] or l == 0):
                note('power to pad' if n in PAD_GAP else 'track to pad', pad_seg(p, a, b) - w / 2, PAD_GAP.get(n, 0.35) - 0.05, n, p[:2])
        for m, k, u, c, d in wires[:i]:
            if m != n and k == l:
                note('track to track', seg_seg(a, b, c, d) - w / 2 - u / 2, 0.2, n, m, a, c)
        for m, v in vias:
            if m != n:
                note('via', point_seg(v, a, b) - w / 2 - VIA / 2, 0.2, n, m, v)
    for i, (n, v) in enumerate(vias):
        note('edge', edge(v, v) - VIA / 2, 0.5, 'via', n, v)
        for p in PADS:
            note('via', pad_seg(p, v, v) - VIA / 2, 0.3, 'pad', n, v, p[:2])
        for m, u in vias[:i]:
            note('via', math.dist(u, v) - VIA, 0.2, 'via', n, m, v)
        bad += [('via under a part', n, v) for b in NO_VIAS if gap((*v, *v), b) < VIA / 2]
    for net in NETS:    # every pad of a net must hang together on tracks alone, end to end, as Fusion sees it
        group = {}

        def top(k):
            while group.setdefault(k, k) != k:
                k = group[k]
            return k
        for n, l, _, a, b in wires:
            if n == net:
                group[top((l, a))] = top((l, b))
        for n, v in vias:
            if n == net:
                group[top((0, v))] = top((1, v))
        centres = [(round((b[0] + b[2]) / 2, 4), round((b[1] + b[3]) / 2, 4), th) for _, _, n, b, th, _ in PADS if n == net]
        for x, y, th in centres:
            if th:
                group[top((0, (x, y)))] = top((1, (x, y)))
        if len({top((0, (x, y))) for x, y, _ in centres}) > 1:
            bad.append(('not connected', net))
    print('smallest gaps, mm:', {k: round(v, 2) for k, v in low.items()})
    apart = min(seg_seg(a, b, c, d) for n, _, _, a, b in wires if n in QUIET for m, _, _, c, d in wires if m in NOISY)
    print(f'I2C to motor PWM: {apart:.1f} mm; {len(wires)} tracks, {len(vias)} vias')
    assert not bad, bad[:20]


def script(wires, vias):
    out = ['GRID MM;', 'SET WIRE_BEND 2;']
    for layer, number in ((0, 1), (1, 304)):
        out.append(f'LAYER {number};')
        out += [f"WIRE '{n}' {w:g} ({a[0]:g} {a[1]:g}) ({b[0]:g} {b[1]:g});" for n, l, w, a, b in wires if l == layer]
    out += [f'CHANGE DRILL {DRILL};']
    out += [f"VIA '{n}' {VIA} ROUND ({x:g} {y:g});" for n, (x, y) in vias]
    out += ['CHANGE ISOLATE 0.3;', 'CHANGE THERMALS ON;', 'CHANGE ORPHANS OFF;']    # the board edge rule trims the pours
    for number in (1, 304):
        out += [f'LAYER {number};', "POLYGON 'GND' 0.25 (0.3 0.3) (68.28 0.3) (68.28 53.04) (0.3 53.04) (0.3 0.3);"]
    return '\n'.join(out + ['RATSNEST;']) + '\n'


if __name__ == '__main__':
    wires, vias = route()
    vias = stitch(wires, vias)
    check(wires, vias)
    with open(os.path.join(HERE, 'route.scr'), 'w') as f:
        f.write(script(wires, vias))
    print('ok: route.scr written')
