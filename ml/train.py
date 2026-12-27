#!/usr/bin/env python3
"""Trains the small network in MazeRobot/PlaceNet.h on simulated robots.

  ml/train.py collect   drive robots through random mazes and save what they saw (ml/out/)
  ml/train.py train     train on that, write MazeRobot/PlaceWeights.h and ml/BoardCheck/cases.h
  ml/train.py score     compare the network with distance rules on sim/mazes/, which it never trained on

Needs Python 3 with numpy, and a C++ compiler. Don't tune anything on the result of score:
that would turn the exam into more training data.
"""
import json, math, random, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
OUT, SKETCH = HERE / "out", HERE.parent / "MazeRobot"
sys.path.insert(0, str(HERE.parent / "sim"))
import run as sim  # noqa: E402

PLACES = ["corridor", "left open", "right open", "junction", "dead end", "outside"]  # as in PlaceNet.h
CORRIDOR, LEFT, RIGHT, JUNCTION, DEAD_END, OUTSIDE = range(6)
READS, HIDDEN = 8, 16
AHEAD = [(1, 0), (0, 1), (-1, 0), (0, -1)]  # heading 0, 90, 180, 270 degrees


# --- Where the robot really is ---------------------------------------------
def side(cell, way):
    """The edge of a cell on that side (0 = right on the drawing, 1 = up, ...), named by its lower left end."""
    x, y = cell
    return [("v", x + 1, y), ("h", x, y + 1), ("v", x, y), ("h", x, y)][way]


def survey(maze):
    """The maze's walls as cell edges, and the cells inside it."""
    size = maze["cell"]
    walls = {("v" if a[0] == b[0] else "h", round(min(a[0], b[0]) / size), round(min(a[1], b[1]) / size)) for a, b in maze["walls"]}
    before, end = maze["tape"][-1][-2:]  # the tape ends in the first cell
    first = (math.floor(end[0] / size), math.floor(end[1] / size))
    came = round(math.atan2(before[1] - end[1], before[0] - end[0]) / (math.pi / 2)) % 4
    closed = walls | {side(first, came)}  # shut both doors, then see how far one can walk
    if maze["exit"]:
        ex, ey = maze["exit"][0] / size, maze["exit"][1] / size
        closed.add(("v", round(ex), math.floor(ey)) if abs(ex - round(ex)) < 1e-6 else ("h", math.floor(ex), round(ey)))
    inside, todo = {first}, [first]
    while todo:
        cell = todo.pop()
        for way, (dx, dy) in enumerate(AHEAD):
            on = (cell[0] + dx, cell[1] + dy)
            if side(cell, way) not in closed and on not in inside:
                if max(map(abs, on)) > 50:
                    raise ValueError("the maze has a hole in its outer wall")
                inside.add(on)
                todo.append(on)
    return walls, inside


def true_place(survey_, size, x, y, th):
    """The place at the side sensors, 115 mm ahead of the robot's centre. A corner counts as an opening."""
    walls, inside = survey_
    cell = (math.floor((x + 115 * math.cos(th)) / size), math.floor((y + 115 * math.sin(th)) / size))
    if cell not in inside:
        return OUTSIDE
    way = round(th / (math.pi / 2)) % 4
    ahead, left, right = (side(cell, (way + turn) % 4) not in walls for turn in (0, 1, 3))
    if left or right:
        return JUNCTION if left and right else LEFT if left else RIGHT
    return CORRIDOR if ahead else DEAD_END


def check_true_place():
    maze = sim.load_maze(sim.HERE / "mazes" / "t-junction.txt", 60)
    s = survey(maze)
    for x, y, degrees, want in [(2.5, .5, 90, CORRIDOR), (2.5, 2.4, 90, JUNCTION), (2.5, -.6, 90, OUTSIDE), (3.5, 2.5, 0, CORRIDOR),
                                (4.5, 2.5, 0, DEAD_END), (2.5, 2.5, 180, LEFT), (2.4, 2.5, 5, RIGHT), (.1, 2.5, 180, OUTSIDE)]:
        got = true_place(s, 600, x * 600, y * 600, math.radians(degrees))
        assert got == want, f"at {x},{y} heading {degrees}: {PLACES[got]}, expected {PLACES[want]}"


# --- Simulated drives --------------------------------------------------------
def random_maze(rng, path):
    """Writes a random maze: one way in at the bottom, one way out, few loops."""
    cols, rows = rng.randint(2, 5), rng.randint(2, 4)
    start = (rng.randrange(cols), 0)
    seen, stack, gone = {start}, [(start, 1)], set()
    while stack:
        cell, way = stack[-1]
        free = [w for w, (dx, dy) in enumerate(AHEAD)
                if 0 <= cell[0] + dx < cols and 0 <= cell[1] + dy < rows and (cell[0] + dx, cell[1] + dy) not in seen]
        if not free:
            stack.pop()
            continue
        way = way if way in free and rng.random() < .5 else rng.choice(free)  # some longer straights
        gone.add(side(cell, way))
        cell = (cell[0] + AHEAD[way][0], cell[1] + AHEAD[way][1])
        seen.add(cell)
        stack.append((cell, way))
    cells = [(x, y) for x in range(cols) for y in range(rows)]
    inner = [side(c, w) for c in cells for w in (0, 1) if (c[0] < cols - 1 if w == 0 else c[1] < rows - 1)]
    gone |= {e for e in inner if rng.random() < .12}  # and some crossings
    outer = [side(c, w) for c in cells for w, (dx, dy) in enumerate(AHEAD) if (c[0] + dx, c[1] + dy) not in cells]
    door = side(start, 3)
    way_out = rng.choice([e for e in outer if e != door])
    walls = (set(inner) | set(outer)) - gone - {door, way_out}
    art = []
    for y in range(rows, -1, -1):
        art.append("+" + "".join(("--" if ("h", x, y) in walls else "  ") + "+" for x in range(cols)))
        if y:
            art.append("".join("|  " if ("v", x, y - 1) in walls else "   " for x in range(cols + 1)))
    kind, x, y = way_out
    middle = start[0] + .5
    path.write_text(f"cell 60\nstart {middle},-1.5 90\ntape 0 {middle},-1.8 {middle},0.6\n"
                    f"exit {x if kind == 'v' else x + .5},{y + .5 if kind == 'v' else y}\nwalls\n" + "\n".join(art) + "\n")


def drive(jobs):
    """Runs (maze file, corridor cm, robot number, share of echoes missed). One table row per answer of the network:
    run, echoes missed, true place, network's answer, 3 smoothed distances, 24 readings."""
    def one(numbered):
        i, (path, cell, robot, missed) = numbered
        maze = sim.load_maze(path, cell)
        ground = survey(maze)
        r = sim.run({"id": f"ml{i}", "name": str(path), "maze": path, "cell": cell,
                     "settings": {**sim.variant(robot), "sonarDrop": missed, "places": 1, "limit": 40, "gyro": 0}})
        return [[i, missed, true_place(ground, maze["cell"], *p[:3]), *p[3:]] for p in r["result"]["places"]]
    sim.build()
    with ThreadPoolExecutor(4) as pool:
        return np.array([row for rows in pool.map(one, enumerate(jobs)) for row in rows], dtype=np.float32)


def collect():
    (OUT / "mazes").mkdir(parents=True, exist_ok=True)
    for name, seed, count in (("train", 1, 420), ("check", 2, 100)):
        rng, jobs = random.Random(seed), []
        for n in range(count):
            path = OUT / "mazes" / f"{name}{n}.txt"
            random_maze(rng, path)
            jobs.append((path, rng.uniform(40, 80), seed * 10000 + n, rng.choice([0, 0, .03, .1])))
        rows = drive(jobs)
        np.save(OUT / f"{name}.npy", rows)
        print(f"{name}: {len(rows)} answers from {count} runs;", ", ".join(f"{p} {np.mean(rows[:, 2] == i):.0%}" for i, p in enumerate(PLACES)))


# --- The rules it has to beat ------------------------------------------------
def split(rows):
    return rows[:, 2].astype(int), rows[:, 4:7], rows[:, 7:].reshape(-1, READS, 3)  # place, smoothed, readings


def rules_now(rows):
    """The limits followWall() and isExitFound() use, without the time or distance they wait to be sure.
    They have no rule for a dead end as such: 15 cm ahead is where the robot brakes."""
    _, smooth, reads = split(rows)
    now = reads[:, -1]
    far = (smooth > 50) & (now > 50)
    dead = (smooth[:, 0] < 15) & (smooth[:, 1] < 30) & (smooth[:, 2] < 30)
    return np.select([(now > 100).all(1), far[:, 1] & far[:, 2], far[:, 1], far[:, 2], dead], [OUTSIDE, JUNCTION, LEFT, RIGHT, DEAD_END], CORRIDOR)


SMOOTHERS = {"newest": lambda s, r: r[:, -1], "smoothed": lambda s, r: s, "middle of 3": lambda s, r: np.median(r[:, -3:], axis=1),
             "middle of 8": lambda s, r: np.median(r, axis=1), "nearest of 4": lambda s, r: r[:, -4:].min(1)}


def limits(d, side_far, front_near, all_far):
    left, right = d[:, 1] > side_far, d[:, 2] > side_far
    return np.select([(d > all_far).all(1), left & right, left, right, d[:, 0] < front_near], [OUTSIDE, JUNCTION, LEFT, RIGHT, DEAD_END], CORRIDOR)


def rules_tuned(rows, tuning):
    """The same kind of rule, with the smoothing and the three limits that suit the training data best."""
    return limits(SMOOTHERS[tuning[0]](*split(rows)[1:]), *tuning[1:])


def tune(rows):
    rows = rows[np.random.default_rng(0).permutation(len(rows))[:20000]]
    true, smooth, reads = split(rows)
    options = []
    for name, smoother in SMOOTHERS.items():
        d = smoother(smooth, reads)
        options += [(macro_f1(table(true, limits(d, s, f, a))), [name, s, f, a])
                    for s in range(30, 71, 5) for f in range(15, 86, 10) for a in (80, 100, 120, 150, 180)]
    return max(options)[1]


# --- Scores --------------------------------------------------------------------
def table(true, said):
    return np.bincount(np.asarray(true, int) * 6 + np.asarray(said, int), minlength=36).reshape(6, 6)  # [true][said]


def macro_f1(t):
    """0 to 1, the mean over the six places, so that rare places count as much as corridors."""
    return float(np.mean(2 * np.diag(t) / np.maximum(1, t.sum(0) + t.sum(1))))


def no_dead_ends(t):
    """The same score over the other five places, leaving out the readings taken in dead ends."""
    t = t.copy()
    t[DEAD_END] = 0
    return macro_f1(t) * 6 / 5  # the dead end itself now scores 0


# --- Training --------------------------------------------------------------------
def forward(net, x):
    hidden = np.maximum(0, x @ net[0][:, :-1].T + net[0][:, -1])
    return hidden, hidden @ net[1][:, :-1].T + net[1][:, -1]


def answer(net, reads):
    return forward(net, reads.reshape(len(reads), -1))[1].argmax(1)


def fit(x, y, weight, check, seed=0, rounds=30, batch=512):
    rng = np.random.default_rng(seed)
    net = [np.c_[rng.normal(0, math.sqrt(2 / n), (m, n)), np.zeros(m)] for n, m in ((READS * 3, HIDDEN), (HIDDEN, 6))]
    m1, m2, step, best = [0, 0], [0, 0], 0, (-1, None)
    for r in range(rounds):
        rate = .003 * (1 - r / rounds) + .0001
        order = rng.permutation(len(x))
        for at in range(0, len(x), batch):
            pick = order[at:at + batch]
            hidden, score = forward(net, x[pick])
            p = np.exp(score - score.max(1, keepdims=True))
            p /= p.sum(1, keepdims=True)
            p[np.arange(len(pick)), y[pick]] -= 1
            p *= weight[y[pick], None] / len(pick)
            back = p @ net[1][:, :-1] * (hidden > 0)
            step += 1
            for i, (error, came_in) in enumerate(((back, x[pick]), (p, hidden))):  # Adam
                g = np.c_[error.T @ came_in, error.sum(0)]
                m1[i], m2[i] = .9 * m1[i] + .1 * g, .999 * m2[i] + .001 * g * g
                net[i] = net[i] - rate * (m1[i] / (1 - .9 ** step)) / (np.sqrt(m2[i] / (1 - .999 ** step)) + 1e-8)
        f1 = macro_f1(table(check[1], forward(net, check[0])[1].argmax(1)))
        best = max(best, (f1, net[:]), key=lambda b: b[0])
    return best


def inputs(reads):
    return reads.reshape(len(reads), -1) / 100 - 1


def train():
    rows, check = np.load(OUT / "train.npy"), np.load(OUT / "check.npy")
    y, _, reads = split(rows)
    # Every drive also counts as its mirror image
    x = inputs(np.concatenate([reads, reads[:, :, [0, 2, 1]]]))
    y = np.concatenate([y, np.array([CORRIDOR, RIGHT, LEFT, JUNCTION, DEAD_END, OUTSIDE])[y]])
    check_y, _, check_reads = split(check)
    share = np.bincount(y, minlength=6) / len(y)
    tries = []
    for power in (.5, 1):  # how much more a rare place counts than a common one
        f1, net = fit(x, y, share ** -power / np.sum(share ** (1 - power)), (inputs(check_reads), check_y))
        print(f"rare places weighted {power}: {f1:.3f} on the check mazes")
        tries.append((f1, net))
    net = max(tries, key=lambda t: t[0])[1]
    first = net[0].copy()  # take plain centimeters, not cm / 100 - 1
    first[:, -1] -= first[:, :-1].sum(1)
    first[:, :-1] /= 100
    net = [np.array([[float(f"{v:.6e}") for v in line] for line in layer]) for layer in (first, net[1])]
    np.savez(OUT / "net.npz", *net)
    tuning = tune(rows)
    (OUT / "tuning.json").write_text(json.dumps(tuning))
    print(f"check mazes: network {macro_f1(table(check_y, answer(net, check_reads))):.3f}, "
          f"rules now {macro_f1(table(check_y, rules_now(check))):.3f}, tuned {macro_f1(table(check_y, rules_tuned(check, tuning))):.3f} {tuning}")

    def layer(name, size, w):
        return f"const float {name}[{size}] = {{\n" + "".join("  {" + ", ".join(f"{v:.6e}f" for v in line) + "},\n" for line in w) + "};\n"
    (SKETCH / "PlaceWeights.h").write_text(
        "// Generated by ml/train.py: don't edit. One row per hidden value or place, its bias last.\n"
        + layer("PLACE_W1", "PLACE_HIDDEN][PLACE_READS * 3 + 1", net[0]) + layer("PLACE_W2", "NUM_PLACES][PLACE_HIDDEN + 1", net[1]))

    # Readings to try on the board, with the answers worked out here. Leave out near ties: the board has less precision.
    score = np.sort(forward(net, check_reads.reshape(len(check), -1))[1], axis=1)
    said = answer(net, check_reads)
    clear = np.flatnonzero(score[:, -1] - score[:, -2] > .01)
    rng = np.random.default_rng(0)
    pick = np.concatenate([rng.choice(clear[said[clear] == p], 40, replace=False) for p in range(6)])
    (HERE / "BoardCheck" / "cases.h").write_text(
        "// Generated by ml/train.py: don't edit. Readings from the check mazes and the network's answers, worked out in numpy.\n"
        "const struct { uint8_t reads[PLACE_READS][3]; uint8_t place; } CASES[] = {\n"
        + "".join("  {{" + ", ".join("{%d, %d, %d}" % tuple(r) for r in check_reads[i].astype(int)) + "}, %d},\n" % said[i] for i in pick) + "};\n")


# --- The exam ----------------------------------------------------------------------
def score():
    net = list(np.load(OUT / "net.npz").values())
    tuning = json.loads((OUT / "tuning.json").read_text())
    mazes = [p for p in sorted((sim.HERE / "mazes").glob("*.txt")) if not p.stem.startswith("line")]
    jobs = [(m, cell, missed) for missed in (0, .1) for m in mazes for cell in (40, 50, 60, 70, 80) for _ in range(4)]
    rows = drive([(m, cell, 40000 + n, missed) for n, (m, cell, missed) in enumerate(jobs)])  # a new robot for every run
    np.save(OUT / "exam.npy", rows)
    true, _, reads = split(rows)
    answers = {"rules now": rules_now(rows), "rules tuned": rules_tuned(rows, tuning), "network": answer(net, reads)}
    print("The sketch gave the same answers as numpy:", f"{np.mean(answers['network'] == rows[:, 3]):.4%}", f"\nTuned rules: {tuning}")
    rng = np.random.default_rng(0)
    for missed in (0, .1):
        mine = np.isclose(rows[:, 1], missed)
        runs = np.unique(rows[mine, 0])
        print(f"\n{missed:.0%} of echoes missed: {mine.sum()} answers, {len(runs)} runs\n{'':12} macro-F1   without dead ends   share of each place it got right")
        tables = {}
        for name, said in answers.items():
            t = tables[name] = np.array([table(true[k], said[k]) for k in (rows[:, 0] == r for r in runs)])
            total = t.sum(0)
            print(f"{name:12} {macro_f1(total):.3f}      {no_dead_ends(total):.3f}               " + "  ".join(f"{p} {total[i, i] / max(1, total[i].sum()):.0%}" for i, p in enumerate(PLACES)))
        again = [rng.integers(0, len(runs), len(runs)) for _ in range(1000)]  # whole runs, drawn again
        for rival in ("rules now", "rules tuned"):
            gain = np.percentile([macro_f1(tables["network"][a].sum(0)) - macro_f1(tables[rival][a].sum(0)) for a in again], [2.5, 97.5])
            print(f"network minus {rival}: {macro_f1(tables['network'].sum(0)) - macro_f1(tables[rival].sum(0)):+.3f} (95% range {gain[0]:+.3f} to {gain[1]:+.3f})")
        wrong = tables["network"].sum(0)
        print("the network's mistakes, true > said:", ", ".join(f"{PLACES[i]} > {PLACES[j]} {wrong[i, j]}" for i, j in
              sorted(((i, j) for i in range(6) for j in range(6) if i != j), key=lambda c: -wrong[c])[:5]))


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in ("collect", "train", "score"):
        sys.exit(__doc__)
    check_true_place()
    {"collect": collect, "train": train, "score": score}[sys.argv[1]]()
