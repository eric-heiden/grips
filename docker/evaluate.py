#!/usr/bin/env python3
"""Summaries of the replication runs.

  evaluate.py table <out dir> [maps]     Table I with the authors' metrics and rules, next to the paper's numbers
  evaluate.py own <out dir> [maps]       independent check: length, curvature, collisions from the saved states
  evaluate.py params <csv dir>           Table II trends
  evaluate.py demo <out dir>             short table and PASS/FAIL lines
"""
import csv
import gzip
import json
import math
import pathlib
import sys

import numpy as np

METHODS = ["Before", "GRIPS", "BSpline", "SimplifyMax", "Shortcut", "AnytimePS"]
KEYS = {"Before": ("pathLength", "curvature", "planningTime", "pathCollides"),
        "GRIPS": ("ourSmoothingPathLength", "ourSmoothingCurvature", "ourSmoothingTime", "ourSmoothingCollides")}
for index, method in enumerate(METHODS[2:], 1):
    KEYS[method] = tuple("omplSmoothing%d%s" % (index, name) for name in ("PathLength", "Curvature", "Time", "Collides"))

# Table I of the paper: (mean, std) of length and curvature, mean T, C; columns in the order of METHODS
PAPER = {
    "posq_corridor50": ([(69.15, 22.36), (57.03, 4.14), (63.89, 13.09), (60.28, 7.05), (66.17, 14.07), (67.31, 18.87)],
                        [(1.80, .90), (.26, .23), (1.40, .67), (1.47, .74), (1.70, .85), (1.80, .96)],
                        [1.50, 1.51, 1.51, 1.51, 1.50, 1.50], [24, 10, 30, 32, 32, 24]),
    "posq_corridor150": ([(265.89, 75.93), (206.85, 14.76), (234.56, 48.76), (208.48, 11.54), (252.41, 59.32), (265.89, 75.93)],
                         [(2.35, 1.22), (.61, .92), (1.37, .41), (1.24, .47), (2.33, 1.30), (2.32, 1.25)],
                         [1.47, 1.49, 1.48, 1.48, 1.47, 1.47], [37, 21, 49, 54, 46, 38]),
    "posq_random50": ([(69.58, 9.20), (64.21, 4.30), (66.47, 6.39), (65.49, 5.42), (68.22, 7.30), (69.58, 9.20)],
                      [(1.65, .85), (.68, .24), (1.03, .62), (.93, .55), (1.41, .88), (1.62, .86)],
                      [3.73, 3.74, 3.74, 3.76, 3.73, 3.73], [36, 31, 65, 67, 50, 39]),
    "rs_corridor50": ([(69.10, 14.39), (56.78, 4.96), (67.24, 12.51), (58.68, 5.95), (65.23, 10.21), (63.95, 8.51)],
                      [(1.80, 1.83), (.12, .14), (1.98, 2.11), (.75, 1.13), (1.31, 1.60), (1.39, 1.60)],
                      [.05] * 6, [7, 0, 9, 5, 6, 5]),
    "rs_corridor150": ([(233.36, 26.62), (209.17, 11.47), (223.85, 20.38), (215.00, 13.71), (223.92, 19.15), (221.81, 16.95)],
                       [(1.05, 1.04), (.40, .70), (.99, 1.34), (1.03, 1.04), (1.03, .91), (.83, .88)],
                       [.08, .09, .08, .08, .08, .08], [47, 12, 43, 56, 41, 35]),
    "rs_random50": ([(74.95, 10.79), (63.89, 3.88), (72.74, 9.38), (67.53, 6.18), (71.63, 7.87), (70.08, 6.94)],
                    [(2.54, 2.01), (.63, 1.21), (2.37, 2.30), (1.88, 1.69), (2.53, 1.88), (1.51, 1.86)],
                    [.11] * 6, [39, 28, 58, 57, 43, 46]),
    "dubins_corridor50": ([(68.26, 15.70), (58.85, 5.72), (79.28, 32.75), (61.59, 6.57), (64.05, 9.10), (63.31, 7.91)],
                          [(.66, .04), (.36, .30), (.66, .03), (.64, .06), (.66, .03), (.65, .04)],
                          [.05, .06, .05, .05, .05, .05], [29, 10, 63, 27, 33, 33]),
    "dubins_corridor150": ([(223.97, 29.12), (205.91, 10.98), (220.05, 25.17), (215.05, 15.89), (213.06, 14.44), (214.48, 14.56)],
                           [(.61, .14), (.54, .21), (.65, .06), (.53, .21), (.56, .18), (.55, .19)],
                           [.10, .12, .10, .10, .10, .10], [58, 21, 71, 51, 61, 53]),
    "dubins_random50": ([(68.93, 6.65), (63.74, 2.14), (69.56, 7.12), (65.10, 3.28), (68.09, 5.54), (66.33, 4.30)],
                        [(.66, .01), (.60, .16), (.67, .0), (.64, .09), (.67, .0), (.66, .01)],
                        [.01] * 6, [54, 39, 91, 45, 66, 62]),
}
CURVATURE_LIMIT = {"rs": 1 / 3.5, "dubins": 1 / 1.5}


def finished_seeds(folder, maps):
    seeds = sorted(int(f.stem) for f in folder.glob("*.rc") if f.read_text().split()[0] == "0")
    return seeds[:maps]


def load_runs(folder, maps):
    runs = {}
    for seed in finished_seeds(folder, maps):
        with (folder / ("%d.json" % seed)).open() as stream:
            runs[seed] = json.load(stream)["runs"][0]["runs"]
    return runs


def summarize(runs):
    """Authors' rules: smoothed paths count only when exact and collision-free (value >= 0)."""
    flat = [r for one in runs.values() for r in one if r["pathFound"]]
    out = {}
    for name in METHODS:
        length, curv, time, collides = KEYS[name]
        used = [r for r in flat if r[length] >= 0]
        collided = [r for r in flat if r[collides] and (name != "AnytimePS" or r["omplSmoothing4Found"])]
        out[name] = {"n": len(used), "C": len(collided)}
        for label, key in (("l", length), ("k", curv), ("T", time)):
            values = np.array([r[key] for r in used]) if used else np.array([np.nan])
            out[name][label] = (float(values.mean()), float(values.std()))
    counts = {"paths": sum(len(one) for one in runs.values()), "found": len(flat),
              "inexact": sum(not r["exactGoalPath"] for r in flat),
              "anytime_missing": sum(not r["omplSmoothing4Found"] for r in flat)}
    return out, counts


def row_folders(root):
    order = {name: i for i, name in enumerate(PAPER)}
    return sorted((f for f in root.iterdir() if f.name in order), key=lambda f: order[f.name])


def table(root, maps):
    ordering = {"l": 0, "k": 0, "C": 0}
    extra_time, agree, cells = [], 0, 0
    rows = row_folders(root)
    for folder in rows:
        runs = load_runs(folder, maps)
        if not runs:
            continue
        ours, counts = summarize(runs)
        paper = PAPER[folder.name]
        replaced = sum(f.read_text().split()[0] != "0" for f in folder.glob("*.rc"))
        print("\n== %s: %d maps, %s, maps replaced %d" % (folder.name, len(runs), counts, replaced))
        print("%-10s" % "" + "".join("%25s" % m for m in METHODS))
        for k, label in enumerate(("l", "k")):
            print("%-10s" % (label + " paper") + "".join("%16.2f +- %5.2f" % v for v in paper[k]))
            print("%-10s" % (label + " ours") + "".join("%16.2f +- %5.2f" % ours[m][label] for m in METHODS))
        print("%-10s" % "T paper" + "".join("%25.2f" % v for v in paper[2]))
        print("%-10s" % "T ours" + "".join("%16.3f +- %5.2f" % ours[m]["T"] for m in METHODS))
        print("%-10s" % "C paper" + "".join("%25d" % v for v in paper[3]))
        print("%-10s" % "C ours" + "".join("%25d" % ours[m]["C"] for m in METHODS))
        print("%-10s" % "n ours" + "".join("%25d" % ours[m]["n"] for m in METHODS))
        best = {label: ours["GRIPS"][label][0] <= min(ours[m][label][0] for m in METHODS) for label in ("l", "k")}
        best["C"] = ours["GRIPS"]["C"] <= min(ours[m]["C"] for m in METHODS)
        for label, value in best.items():
            ordering[label] += value
        paired = [r["ourSmoothingTime"] - r["planningTime"] for one in runs.values() for r in one if r["ourSmoothingTime"] >= 0]
        extra = ours["GRIPS"]["T"][0] - ours["Before"]["T"][0]
        extra_time.append(extra)
        notes = []
        for m, method in enumerate(METHODS[:2]):
            for k, label in enumerate(("l", "k")):
                tol = 2 * math.sqrt((paper[k][m][1] ** 2 + ours[method][label][1] ** 2) / 20)
                ok = abs(ours[method][label][0] - paper[k][m][0]) <= tol
                notes.append("%s %s %s (diff %+.2f, tol %.2f)" % (method, label, "ok" if ok else "NO",
                                                                ours[method][label][0] - paper[k][m][0], tol))
                agree += ok
                cells += 1
            scaled = ours[method]["C"] * 120. / counts["found"]
            p = (scaled + paper[3][m]) / 240.
            tol = max(6., 2 * math.sqrt(240 * p * (1 - p)))
            ok = abs(scaled - paper[3][m]) <= tol
            notes.append("%s C %s (diff %+.1f, tol %.1f)" % (method, "ok" if ok else "NO", scaled - paper[3][m], tol))
            agree += ok
            cells += 1
        print("GRIPS best: %s; T(GRIPS)-T(Before) of the means %+.3f s, of the same paths %.4f s" % (best, extra, np.mean(paired)))
        print("agreement: " + "; ".join(notes))
    print("\nC1 length lowest in %d, C2 curvature lowest in %d, C3 collisions lowest in %d of %d rows; "
          "C4 largest extra time %.3f s; C5 %d of %d cells agree (%.0f %%)"
          % (ordering["l"], ordering["k"], ordering["C"], len(rows), max(extra_time), agree, cells, 100. * agree / cells))


def read_paths(file):
    paths = {}
    with gzip.open(str(file), "rt") as stream:
        current = None
        for line in stream:
            if line[0] == "#":
                _, planner, method, kind, _ = line.split()
                current = paths.setdefault((planner, method), {}).setdefault(kind, [])
            else:
                current.append([float(v) for v in line.split()])
    return {key: {kind: np.array(rows) for kind, rows in value.items()} for key, value in paths.items()}


def read_grid(file):
    lines = file.read_text().split("\n")
    head = [float(v) for v in lines[0].split()]
    grid = np.array([[c == "1" for c in line] for line in lines[1:] if line])
    return head, grid


def hits_obstacle(xy, grid):
    """True if the polyline enters an occupied unit cell [x,x+1) x [y,y+1); sampled every 5 cm."""
    step = np.hypot(*np.diff(xy, axis=0).T)
    points = [xy]
    for i in np.nonzero(step > 0.05)[0]:
        t = np.linspace(0, 1, int(step[i] / 0.05) + 2)[1:-1, None]
        points.append(xy[i] * (1 - t) + xy[i + 1] * t)
    p = np.floor(np.vstack(points)).astype(int)
    if (p < 0).any() or (p[:, 0] >= grid.shape[1]).any() or (p[:, 1] >= grid.shape[0]).any():
        return True
    return bool(grid[p[:, 1], p[:, 0]].any())


def posq_steer(start, end):
    """Own integration of the POSQ controller (gains of POSQ.hpp, step 0.1 s, wheel base cancels out)."""
    x, y, th = start
    states, old_beta, v, w = [(x, y, th)], 0., 0., 0.
    for _ in range(20000):
        dx, dy = end[0] - x, end[1] - y
        rho = math.hypot(dx, dy)
        if rho < 0.1:
            break
        alpha = (math.atan2(dy, dx) - th + math.pi) % (2 * math.pi) - math.pi
        beta = (end[2] - th - alpha + math.pi) % (2 * math.pi) - math.pi
        if abs(old_beta - beta) > math.pi:
            beta = old_beta
        old_beta = beta
        v, w = 1.2 * math.tanh(rho), 3. * alpha - beta
        x += 0.1 * v * math.cos(th + 0.05 * w)
        y += 0.1 * v * math.sin(th + 0.05 * w)
        th = (th + 0.1 * w + math.pi) % (2 * math.pi) - math.pi
        states.append((x, y, th))
    return states


def posq_fine(nodes):
    rows = []
    for i in range(len(nodes) - 1):
        rows += [(*s, i) for s in posq_steer(nodes[i], nodes[i + 1])]
    rows.append((*nodes[-1], len(nodes) - 2))
    return np.array(rows)


def own_metrics(fine, grid):
    xy, yaw, seg = fine[:, :2], fine[:, 2], fine[:, 3]
    delta = np.diff(xy, axis=0)
    chord = np.hypot(delta[:, 0], delta[:, 1])
    turn = np.abs((np.diff(yaw) + np.pi) % (2 * np.pi) - np.pi)
    # arc length per sample: median chord of the segment, so that a cusp between two samples does not count as curvature
    arc = np.empty_like(chord)
    owner = seg[1:]
    for s in np.unique(owner):
        arc[owner == s] = np.median(chord[owner == s])
    valid = arc > 0.01
    curvature = float((turn[valid] / arc[valid]).max()) if valid.any() else 0.
    middle = yaw[:-1]
    forward = delta[:, 0] * np.cos(middle) + delta[:, 1] * np.sin(middle)
    sign = np.sign(forward[np.abs(forward) > 0.02])
    return {"l": float(chord.sum()), "k": curvature, "cusps": int((np.diff(sign) != 0).sum()), "C": hits_obstacle(xy, grid)}


def own(root, maps):
    for folder in row_folders(root):
        steer = folder.name.split("_")[0]
        records, length_error, agreement, moved, headings = [], [], [], 0, {m: [] for m in METHODS}
        for seed, runs in load_runs(folder, maps).items():
            head, grid = read_grid(folder / ("%d.grid" % seed))
            paths = read_paths(folder / ("%d.paths.gz" % seed))
            start, goal = np.array(head[2:4]), np.array(head[4:6])
            for run in runs:
                if not run["pathFound"]:
                    continue
                record = {"exact": run["exactGoalPath"], "curvature": {m: run[KEYS[m][1]] for m in METHODS}}
                for m in METHODS:
                    data = paths.get((run["planner"], m), {})
                    if len(data.get("fine", ())) < 2:
                        continue
                    fine = posq_fine(data["nodes"]) if steer == "posq" else data["fine"]
                    record[m] = own_metrics(fine, grid)
                    points = data["points"]
                    if run[KEYS[m][0]] > 0:
                        length = np.hypot(*np.diff(points, axis=0).T).sum()
                        length_error.append(abs(length - run[KEYS[m][0]]) / run[KEYS[m][0]])
                    agreement.append((m, bool(run[KEYS[m][3]]), record[m]["C"]))
                    nodes = data["nodes"]
                    if run["exactGoalPath"]:
                        moved += int(m == "GRIPS" and max(np.hypot(*(nodes[0, :2] - start)), np.hypot(*(nodes[-1, :2] - goal))) > 1e-3)
                        wrap = np.abs((nodes[[0, -1], 2] + np.pi) % (2 * np.pi) - np.pi)
                        headings[m].append(np.degrees(wrap))
                records.append(record)
        if not records:
            continue
        print("\n== %s: %d paths; authors' length recomputed from their points: largest relative error %.1e; "
              "GRIPS paths with moved start or goal position: %d" % (folder.name, len(records), max(length_error), moved))
        print("%-12s %5s %17s %17s %11s %9s %9s | %s" % ("own metrics", "C", "l (free, exact)", "kappa (free,ex.)", "over limit",
                                                       "cusp path", "C agree", "median start/goal heading change [deg]"))
        for m in METHODS:
            have = [r for r in records if m in r]
            free = [r for r in have if r["exact"] and not r[m]["C"]]
            length = np.array([r[m]["l"] for r in free])
            curv = np.array([r[m]["k"] for r in free])
            limit = CURVATURE_LIMIT.get(steer)
            over = "-" if limit is None else "%d/%d" % ((curv > 1.02 * limit).sum(), len(curv))
            same = [a == b for name, a, b in agreement if name == m]
            print("%-12s %5d %9.2f +-%6.2f %9.3f +-%6.3f %11s %9d %8.1f%% | %5.1f %5.1f"
                  % (m, sum(r[m]["C"] for r in have), length.mean(), length.std(), curv.mean(), curv.std(), over,
                     sum(r[m]["cusps"] > 0 for r in free), 100. * np.mean(same), *np.median(np.array(headings[m]), axis=0)))
        print("same paths (exact, both free by the own test): GRIPS against")
        for m in METHODS:
            if m == "GRIPS":
                continue
            both = [r for r in records if r["exact"] and m in r and "GRIPS" in r and not r[m]["C"] and not r["GRIPS"]["C"]]
            if both:
                dl = np.array([r["GRIPS"]["l"] - r[m]["l"] for r in both])
                dk = np.array([r["GRIPS"]["k"] - r[m]["k"] for r in both])
                print("   %-12s n %3d  length %+6.2f m (shorter in %3.0f %%)  curvature %+6.3f (lower in %3.0f %%)"
                      % (m, len(both), dl.mean(), 100 * (dl < 0).mean(), dk.mean(), 100 * (dk < 0).mean()))
        if steer == "rs":
            for m in METHODS:
                have = [r for r in records if m in r and r["curvature"][m] >= 0]
                high = [r for r in have if r["curvature"][m] > 0.35]
                print("   authors' curvature > 0.35: %-12s %3d of %3d paths, of which with a cusp %3d, own curvature over 1/3.5: %d"
                      % (m, len(high), len(have), sum(r[m]["cusps"] > 0 for r in high),
                         sum(r[m]["k"] > 1.02 / 3.5 for r in high)))


def params(folder):
    rows = []
    for file in sorted(folder.glob("*.csv")):
        with file.open() as stream:
            rows += [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
    seeds = sorted({r["seed"] for r in rows})
    print("Table II: %d maps, %d rows, colliding results %d" % (len(seeds), len(rows), sum(r["collides"] for r in rows)))
    holds = 0
    for name, levels in (("eta", (.25, .5, .75)), ("gamma", (.5, .8, .95)), ("K", (3, 5, 10))):
        for metric in ("length", "obstacle_mean", "curvature", "nodes", "ms"):
            values = [np.mean([r[metric] for r in rows if abs(r[name] - v) < 1e-9]) for v in levels]
            low = {s: np.mean([r[metric] for r in rows if r["seed"] == s and abs(r[name] - levels[0]) < 1e-9]) for s in seeds}
            high = {s: np.mean([r[metric] for r in rows if r["seed"] == s and abs(r[name] - levels[-1]) < 1e-9]) for s in seeds}
            up = sum(high[s] > low[s] for s in seeds)
            text = ""
            if metric in ("length", "obstacle_mean"):
                holds += values[-1] > values[0]
                text = "RISES" if values[-1] > values[0] else "does not rise"
            print("  %-6s %-14s %s  higher at the largest value on %d of %d maps %s"
                  % (name, metric, " ".join("%8.3f" % v for v in values), up, len(seeds), text))
    print("C6: %d of 6 directions hold" % holds)


def demo(root):
    good = True

    def check(text, value):
        nonlocal good
        good = good and value
        print("[demo] %-74s %s" % (text, "PASS" if value else "FAIL"))

    for folder in row_folders(root):
        ours, counts = summarize(load_runs(folder, 1000))
        print("[demo] %s: %s" % (folder.name, counts))
        print("[demo] %-12s %8s %8s %8s %4s" % ("", "l [m]", "kappa", "T [s]", "C"))
        for m in METHODS:
            print("[demo] %-12s %8.2f %8.3f %8.3f %4d" % (m, ours[m]["l"][0], ours[m]["k"][0], ours[m]["T"][0], ours[m]["C"]))
        check("%s: GRIPS shorter than before" % folder.name, ours["GRIPS"]["l"][0] < ours["Before"]["l"][0])
        check("%s: GRIPS lower maximum curvature than before" % folder.name, ours["GRIPS"]["k"][0] < ours["Before"]["k"][0])
        check("%s: GRIPS no more collisions than before" % folder.name, ours["GRIPS"]["C"] <= ours["Before"]["C"])
        others = METHODS[2:]
        check("%s: GRIPS shortest of the five smoothers" % folder.name,
              ours["GRIPS"]["l"][0] <= min(ours[m]["l"][0] for m in others))
    print("[demo] RESULT: %s" % ("PASS" if good else "FAIL"))
    return 0 if good else 1


def main():
    command, root = sys.argv[1], pathlib.Path(sys.argv[2])
    maps = int(sys.argv[3]) if len(sys.argv) > 3 else 20
    if command == "table":
        table(root, maps)
    elif command == "own":
        own(root, maps)
    elif command == "params":
        params(root)
    elif command == "demo":
        return demo(root)
    return 0


if __name__ == "__main__":
    sys.exit(main())
