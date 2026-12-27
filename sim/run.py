#!/usr/bin/env python3
"""Drives the real MazeRobot.ino around virtual mazes and reports what it gets wrong.

  sim/run.py                          every scenario
  sim/run.py gyro=0                   every scenario with other settings: here without the gyro, so turns are timed
  sim/run.py my_maze.txt              your own maze (sim/mazes/full.txt explains the format)
  sim/run.py my_maze.txt cell=45 speed=300    ...with other settings (listed in sim.cpp)

Writes sim/out/replay.html: open it in a browser to watch the runs.
Needs only Python 3 and a C++ compiler.
"""
import json, math, random, re, subprocess, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE / "out"
STATES = ["line following", "wall following", "turning", "backing up", "switching to wall mode", "error", "exit found"]
ERROR, EXIT = 5, 6
VARIANTS = 12


# --- Mazes -----------------------------------------------------------------
def point(text, scale):
    x, y = text.split(",")
    return float(x) * scale, float(y) * scale


def rounded(points, radius):
    """The points of a line whose corners are rounded to this radius."""
    out, used = [points[0]], 0  # used: how much of the stretch before b the previous bend took
    for a, b, c in zip(points, points[1:], points[2:]):
        into, away = math.atan2(b[1] - a[1], b[0] - a[0]), math.atan2(c[1] - b[1], c[0] - b[0])
        bend = math.remainder(away - into, 2 * math.pi)
        cut = radius * math.tan(abs(bend) / 2)
        if used + cut > math.dist(a, b) or cut > math.dist(b, c):
            raise ValueError(f"no room for a {radius / 10:.0f} cm bend at {b}")
        used = cut
        side = math.copysign(1, bend)
        x, y = b[0] - cut * math.cos(into), b[1] - cut * math.sin(into)
        cx, cy = x - side * radius * math.sin(into), y + side * radius * math.cos(into)
        steps = max(1, round(abs(bend) / math.radians(5))) if radius else 0
        for i in range(steps + 1):
            th = into + (bend * i / steps if steps else 0)
            out.append((cx + side * radius * math.sin(th), cy - side * radius * math.cos(th)))
    return out + [points[-1]]


def load_maze(path, cell=None):
    """Reads a maze file into millimeters."""
    maze = {"walls": [], "tape": [], "goals": [], "vias": [], "exit": None, "start": None}
    scale = None
    lines = Path(path).read_text().splitlines()
    for number, line in enumerate(lines):
        words = line.split()
        if not words or words[0].startswith("#"):
            continue
        key, rest = words[0], words[1:]
        if key not in ("cell", "walls") and not scale:
            raise ValueError(f"{path}: the cell line must come first")
        if key == "cell":
            maze["cell"] = scale = float(cell or rest[0]) * 10
        elif key == "start":
            maze["start"] = (*point(rest[0], scale), float(rest[1]))
        elif key == "tape":
            maze["tape"].append(rounded([point(p, scale) for p in rest[1:]], float(rest[0]) * 10))
        elif key in ("goal", "via"):
            maze[key + "s"].append(point(rest[0], scale))
        elif key == "exit":
            maze["exit"] = point(rest[0], scale)
        elif key == "walls":
            art = [row.rstrip() for row in lines[number + 1:] if row.strip()]
            for r, row in enumerate(art):
                y = (len(art) - 1 - r) / 2  # corner rows are whole numbers, wall rows halves
                stray = r"-" if r % 2 else r"\|"
                if re.search(stray, row) or any(row[c] == "|" for c in range(len(row)) if c % 3) or \
                        any(row[c] == "-" for c in range(0, len(row), 3)):
                    raise ValueError(f"{path}: this row of the drawing is out of line: {row}")
                for c in range(len(row) // 3 + 1):
                    if r % 2 == 0 and row[3 * c + 1:3 * c + 3] == "--":
                        maze["walls"].append([(c * scale, y * scale), ((c + 1) * scale, y * scale)])
                    if r % 2 == 1 and row[3 * c:3 * c + 1] == "|":
                        maze["walls"].append([(c * scale, (y - .5) * scale), (c * scale, (y + .5) * scale)])
            break
        else:
            raise ValueError(f"{path}, line {number + 1}: unknown word '{key}'")
    if not maze["start"]:
        raise ValueError(f"{path}: no start line")
    return maze


# --- Running ---------------------------------------------------------------
def build():
    OUT.mkdir(exist_ok=True)
    subprocess.run(["c++", "-std=c++17", "-O2", "-Wall", f"-I{HERE.parent / 'test/stubs'}",
                    str(HERE / "sim.cpp"), "-o", str(OUT / "sim")], check=True)
    check = subprocess.run([OUT / "sim", "--check"], capture_output=True, text=True)
    if check.returncode:
        sys.exit(check.stdout)


def variant(n):
    """One robot built a little differently, the same every time for the same n. The ranges are guesses."""
    r = random.Random(n)
    turn, speed = r.uniform(.75, 1.25), r.uniform(.85, 1.15)
    return {"seed": n, "turnGain": turn, "leftGain": speed * r.uniform(.95, 1.05), "rightGain": speed * r.uniform(.95, 1.05),
            "lag": r.uniform(.05, .15), "startPwm": r.uniform(40, 80), "beam": r.uniform(10, 20), "steep": r.uniform(20, 45),
            "sonarNoise": 1, "startOffset": r.uniform(-3, 3), "startAngle": r.uniform(-2, 2),
            "gyroRest": r.uniform(-20, 20), "gyroScale": r.uniform(.97, 1.03)}


def run(job):
    maze = load_maze(job["maze"], job["cell"])
    text = [f"start {maze['start'][0]} {maze['start'][1]} {maze['start'][2]}"]
    text += [f"wall {a[0]} {a[1]} {b[0]} {b[1]}" for a, b in maze["walls"]]
    text += [f"tape {a[0]} {a[1]} {b[0]} {b[1]}" for line in maze["tape"] for a, b in zip(line, line[1:])]
    text += [f"goal {x} {y} 60" for x, y in maze["goals"]]
    text += [f"via {x} {y} {maze['cell'] / 2}" for x, y in maze["vias"]]
    text += [f"{k} {v}" for k, v in job["settings"].items()]
    out = OUT / f"run{job['id']}.json"
    done = subprocess.run([OUT / "sim", out], input="\n".join(text), capture_output=True, text=True,
                          env={"SERIAL": "1"}, timeout=120)
    if done.returncode:
        raise RuntimeError(f"{job['name']}: {done.stderr}")
    result = json.loads(out.read_text())
    out.unlink()
    said = re.search(r"^ERROR: (.*)$", done.stdout, re.M)
    result["error"] = said.group(1) if said else ""
    return {**job, "maze": maze, "result": result, "problem": judge(maze, result, job.get("expect"))}


def judge(maze, r, expect):
    """What went wrong, in words, or '' if nothing did. Goes by where the robot really is."""
    if not r["calibrated"]:
        return "IR calibration failed: the start must be on the tape, facing along it"
    if r["longestPushMs"] > 1000:
        return f"pushed against a wall for {r['longestPushMs'] / 1000:.1f} s"
    if expect:  # a fault: it must stop with this error, in time, with the motors off
        message, seconds = expect
        if r["state"] != ERROR:
            return f"did not stop: still {STATES[r['state']]} after {r['endedAt']:.0f} s"
        if message not in r["error"]:
            return f"stopped with the wrong error: {r['error']}"
        if r["endedAt"] > seconds:
            return f"took {r['endedAt']:.1f} s to stop"
        return "" if r["motorsOff"] else "left the motors on"
    problems = []
    if r["goalAt"] < 0 and maze["goals"] and not maze["walls"]:
        problems.append(f"lost the tape and never found it ({r['endedAt']:.0f} s)")
    elif r["longestLostMs"] > 1600:  # a search takes 0.6 s of that, for the rest it only drives straight on
        problems.append(f"lost the tape for {r['longestLostMs'] / 1000:.1f} s, then met it again by luck")
    if r["touches"]:
        n, (t, state) = len(r["touches"]), r["touches"][0]
        problems.append(f"hit a wall {'once,' if n == 1 else f'{n} times, first'} at {t:.1f} s while {STATES[state]}")
    if r["state"] == ERROR:
        problems.append(f"stopped at {r['endedAt']:.1f} s: {r['error']}")
    elif r["state"] == EXIT:
        ends = [p for wall in maze["walls"] for p in wall]
        if ends and all(min(p[i] for p in ends) < r["xy"[i]] < max(p[i] for p in ends) for i in (0, 1)):
            problems.append(f"at {r['endedAt']:.1f} s thought it was out, but was still inside the maze")
        elif not maze["exit"] or math.dist((r["x"], r["y"]), maze["exit"]) > 1000:  # it drives on a little to be sure
            problems.append(f"at {r['endedAt']:.1f} s came out in the wrong place and stopped there")
    elif r["goalAt"] < 0 and not problems:
        problems.append(f"never got there: still {STATES[r['state']]} after {r['endedAt']:.0f} s")
    return "; ".join(problems)


# --- Scenarios -------------------------------------------------------------
def scenarios():
    jobs = []

    def add(group, name, maze, cell=None, expect=None, variants=True, **settings):
        base = {"group": group, "name": name, "maze": HERE / "mazes" / f"{maze}.txt", "cell": cell, "expect": expect}
        jobs.append({**base, "variant": 0, "settings": settings})
        if variants:
            jobs.extend({**base, "variant": n, "settings": {**settings, **variant(n)}} for n in range(1, VARIANTS + 1))

    add("Line maze", "Straights and 40 cm bends", "line")
    add("Line maze", "20 cm bends", "line-tight")
    add("Line maze", "Square corners", "line-square")
    add("Line maze", "5 cm gap in the tape", "line-gap")
    add("Line maze", "Tape ends in a T", "line-tee")
    for cell in (60, 40):
        for name, maze in [("Corridor to the exit", "corridor"), ("Left corner", "corner-left"),
                           ("Right corner", "corner-right"), ("T-junction", "t-junction"), ("Four-way", "four-way"),
                           ("Dead end and back", "dead-end"), ("Way out is a side opening", "side-opening"),
                           ("Side opening on the right", "side-opening-right"),
                           ("Side opening is a dead end", "side-dead-end"),
                           ("Four-way with long arms", "big-crossing"), ("Full run: line, then maze", "full")]:
            add(f"Wall maze, {cell} cm corridors", name, maze, cell)
    add("Faults", "3 in 100 ultrasonic echoes missed", "corridor", variants=False, sonarDrop=.03)
    jobs.extend({**jobs[-1], "variant": n, "settings": {"sonarDrop": .03, "seed": n}} for n in range(2, VARIANTS + 2))
    add("Faults", "Low battery", "corridor", expect=("Battery", 1), variants=False, battery=6.5)
    add("Faults", "Left wheels jam", "line", expect=("Stuck", 12), variants=False, jamLeftAt=2)
    add("Faults", "Motor direction chip stops answering", "full", expect=("MCP23008", 60), variants=False, expanderFailAt=2)
    add("Faults", "Front ultrasonic dead at a corner", "corner-left", variants=False, deadSonar=0)
    add("Faults", "Gyro stops answering", "full", variants=False, gyroFailAt=2)
    return jobs


def write_replay(runs):
    """One HTML file with every standard run, plus the first failing variant where the standard robot managed it."""
    shown = []
    for r in runs:
        same = [v for v in runs if (v["group"], v["name"]) == (r["group"], r["name"])]
        failing = [v for v in same if v["variant"] and v["problem"]]
        if r["variant"] and (same[0]["problem"] or r is not failing[0] if failing else True):
            continue
        maze, res = r["maze"], r["result"]
        ends = [p for line in maze["walls"] + maze["tape"] for p in line] + [maze["start"][:2]]
        box = [f(p[i] for p in ends) + m for f, m in ((min, -250), (max, 250)) for i in (0, 1)]
        gone = next((i for i, s in enumerate(res["samples"])
                     if not (box[0] < s[1] < box[2] and box[1] < s[2] < box[3])), len(res["samples"]))
        others = [v for v in same if v["variant"]]
        shown.append({
            "group": r["group"], "name": r["name"] + (f" (robot variant {r['variant']})" if r["variant"] else ""),
            "problem": r["problem"], "variant": r["variant"], "settings": r["settings"],
            "others": f"{sum(not v['problem'] for v in others)} of {len(others)}" if others and not r["variant"] else "",
            "walls": maze["walls"], "tape": maze["tape"], "exit": maze["exit"], "goals": maze["goals"], "box": box,
            "body": res["body"], "sonar": res["sonar"], "states": res["states"], "touches": res["touches"],
            "error": res["error"], "samples": res["samples"][:gone + 20]})
    page = (HERE / "replay.html").read_text()
    data = json.dumps({"states": STATES, "runs": shown}, separators=(",", ":")).replace("</", "<\\/")
    (OUT / "replay.html").write_text(page.replace("/*DATA*/null", data))


def main(args):
    own_maze = args and ("=" not in args[0] or Path(args[0]).is_file())
    settings = {k: float(v) for k, v in (a.split("=") for a in (args[1:] if own_maze else args))}
    if own_maze:
        cell = settings.pop("cell", None)
        jobs = [{"group": "Your maze", "name": Path(args[0]).stem, "maze": args[0], "cell": cell, "variant": 0,
                 "settings": settings}]
    else:
        jobs = scenarios()
        for job in jobs:
            job["settings"].update(settings)
    for i, job in enumerate(jobs):
        job["id"] = i
    build()
    with ThreadPoolExecutor() as pool:
        runs = list(pool.map(run, jobs))

    write_replay(runs)
    group, failed = None, 0
    for r in (r for r in runs if r["variant"] == 0):
        others = [v for v in runs if v["variant"] and (v["group"], v["name"]) == (r["group"], r["name"])]
        r["others"] = f"{sum(not v['problem'] for v in others)} of {len(others)}" if others else ""
        if r["group"] != group:
            group = r["group"]
            print(f"\n{group}")
        print(f"  {'FAIL' if r['problem'] else 'ok  '}  {r['name']:<38}{r['others']:<10}{r['problem']}")
        failed += bool(r["problem"])
    print(f"\n{failed} of {sum(r['variant'] == 0 for r in runs)} scenarios failed."
          + (f" '9 of {VARIANTS}' = how many slightly different robots managed it." if not own_maze else "")
          + f"\nWatch the runs: open {OUT / 'replay.html'}")
    return runs, failed


if __name__ == "__main__":
    try:
        sys.exit(bool(main(sys.argv[1:])[1]))
    except (ValueError, OSError, RuntimeError) as problem:
        sys.exit(f"{problem}")
