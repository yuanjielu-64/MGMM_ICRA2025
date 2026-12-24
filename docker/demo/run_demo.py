"""Headless comparison of Multi-Goal Motion Memory (MGMM) with its baseline DROMOS.

MGMM is planner "Dromos" of this repository. The baseline of the paper is planner "Juve" of the
authors' separate repository DROMOS_ICRA2025. The commands are those of the two GenerateResults.py
files. Both planners run one after the other on each problem. Two workers with their own folders share
the cells, because the LKH solver reads and writes fixed file names.

Environment: CAR, SNAKE, RRT, JUVE = problems per cell; OUT_DIR = folder for the raw rows (CSV).
"""
import csv
import os
import shutil
import statistics
import subprocess
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = {"mgmm": Path("/opt/mgmm"), "dromos": Path("/opt/dromos")}
SCENES = ("Random", "Curves", "Maze", "Storage")
GRIDS = (2, 3, 4)
HARD_LIMIT = 60  # seconds for one process; the planners stop by themselves after 5 s and 10 s

# Values printed in Fig. 4 (run time, s) and Fig. 5 (distance, m) for 4, 9 and 16 goals.
FIG4 = {
    ("car", "MGMM"): {"Random": (.04, .06, .16), "Curves": (.05, .12, .26),
                      "Maze": (.06, .08, .22), "Storage": (.10, .12, .34)},
    ("car", "DROMOS"): {"Random": (1.11, 1.18, 1.20), "Curves": (1.10, 1.20, 1.24),
                        "Maze": (1.14, 1.18, 1.30), "Storage": (1.17, 1.23, 1.31)},
    ("snake", "MGMM"): {"Random": (.03, .05, .14), "Curves": (.04, .08, .22),
                        "Maze": (.04, .06, .30), "Storage": (.08, .09, .26)},
    ("snake", "DROMOS"): {"Random": (1.07, 1.08, 1.18), "Curves": (1.00, 1.10, 1.19),
                          "Maze": (1.08, 1.11, 1.22), "Storage": (1.11, 1.16, 1.26)},
}
FIG5 = {
    ("car", "MGMM"): {"Random": (104, 139, 174), "Curves": (91, 222, 231),
                      "Maze": (116, 148, 250), "Storage": (161, 198, 303)},
    ("car", "DROMOS"): {"Random": (95, 152, 205), "Curves": (91, 197, 243),
                        "Maze": (103, 155, 268), "Storage": (134, 180, 312)},
    ("snake", "MGMM"): {"Random": (85, 123, 163), "Curves": (80, 172, 207),
                        "Maze": (86, 121, 255), "Storage": (129, 168, 263)},
    ("snake", "DROMOS"): {"Random": (90, 146, 200), "Curves": (89, 183, 229),
                          "Maze": (93, 139, 256), "Storage": (119, 165, 295)},
}
# label: (repository, value of UseMP)
PLANNERS = {"MGMM": ("mgmm", "Dromos"), "DROMOS": ("dromos", "Juve"),
            "SeqRRT": ("dromos", "RRT"), "Juve-here": ("mgmm", "Juve")}
FIELDS = ("robot", "planner", "scene", "goals", "instance", "exit", "solved",
          "reported_s", "solve_s", "roadmap_s", "process_s", "distance_m")


def make_folder(base, repo, robot):
    """Working folder with links to the repository, own LKH files and own robot parameters."""
    src = ROOT[repo]
    work = base / f"{repo}_{robot}"
    (work / "data").mkdir(parents=True)
    for entry in (src / "data").iterdir():
        if entry.name not in ("Results", "ParamsCar.txt"):
            (work / "data" / entry.name).symlink_to(entry)
    (work / "gdata").symlink_to(src / "gdata")
    shutil.copytree(src / "LKHs", work / "LKHs")
    text = (src / "data" / "ParamsCar.txt").read_text()
    if robot == "snake":  # README, step 6
        for old, new in (("CarBodyLength 2.00", "CarBodyLength 0.66"), ("CarBodyWidth  0.9", "CarBodyWidth  0.5"),
                         ("CarNrTrailers 0", "CarNrTrailers 3")):
            if old not in text:
                raise RuntimeError(f"ParamsCar.txt has no line '{old}'")
            text = text.replace(old, new)
    (work / "data" / "ParamsCar.txt").write_text(text)
    return work


def run_one(folders, robot, label, scene, grid, idx):
    repo, use_mp = PLANNERS[label]
    work = folders[(repo, robot)]
    stats = work / "stats.txt"
    if stats.exists():
        stats.unlink()
    instance = f"data/Instances/{scene}CarNrGrids{grid}/{idx}.txt"
    params = f"data/ParamsScene{scene}ForCar.txt"
    cmd = [str(ROOT[repo] / "bin" / "Runner"), "RunPlanner"]
    if repo == "mgmm":
        cmd += [params, "ParamsExtraFile", instance, "MGMMPredictLabel", "data/PredictLabel/", "UseMP", use_mp,
                "UseMap", scene, "PlannerStatsFile", "stats.txt", "UseGrid", str(grid), "UseObstacle", str(idx),
                "TopNumber", "5"]
    else:  # the baseline names the obstacle file in line 8 of a copy of the scene file
        lines = (work / params).read_text().splitlines()
        lines[7] = f"   ObstaclesPolygonsFile data/Obstacles/{scene}_{grid}/{idx}.txt"
        (work / "scene.txt").write_text("\n".join(lines) + "\n")
        cmd += ["scene.txt", "ParamsExtraFile", instance, "UseMP", use_mp, "UseMap", scene,
                "PlannerStatsFile", "stats.txt"]
    start = time.monotonic()
    try:
        proc = subprocess.run(cmd, cwd=work, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                              timeout=HARD_LIMIT, check=False)
        code, text = proc.returncode, proc.stdout.decode(errors="replace")
    except subprocess.TimeoutExpired:
        code, text = "timeout", ""
    row = dict.fromkeys(FIELDS, "")
    row.update(robot=robot, planner=label, scene=scene, goals=grid * grid, instance=idx, exit=code,
               process_s=time.monotonic() - start, solved=0)
    if stats.exists() and stats.read_text().strip():
        v = stats.read_text().split()
        flag = [t for t in text.splitlines() if t.startswith("[solved")]
        row["solved"] = int(bool(flag) and flag[-1].split("=")[1].strip(" ]") == "1")
        if repo == "mgmm":
            row.update(reported_s=float(v[0]), solve_s=float(v[1]), roadmap_s=float(v[2]), distance_m=float(v[8]))
        else:
            row.update(reported_s=float(v[2]), roadmap_s=float(v[3]), solve_s=float(v[4]), distance_m=float(v[5]))
    return row


def run_cell(base, job):
    robot, scene, grid, counts = job
    folders = {}
    cell = Path(tempfile.mkdtemp(dir=base))
    for repo in ROOT:
        folders[(repo, robot)] = make_folder(cell, repo, robot)
    rows = []
    for idx in range(max(counts.values())):
        order = [p for p, n in counts.items() if idx < n]
        if idx % 2:
            order.reverse()
        rows += [run_one(folders, robot, p, scene, grid, idx) for p in order]
    shutil.rmtree(cell)
    print(f"[demo] done {robot} {scene} {grid * grid} goals", flush=True)
    return rows


def middle(rows, key, value):
    """The paper's statistic: sort by run time, drop the lower and upper 25 %, take the mean."""
    rows = sorted(rows, key=lambda r: r[key])
    q = len(rows) // 4
    rows = rows[q:len(rows) - q]
    return statistics.mean(r[value] for r in rows) if rows else float("nan")


def summarise(rows, robot):
    out = {}
    print(f"\n{robot}: middle 50 % by run time; paper values in brackets")
    print("scene   goals planner    rows solved  time as reported [s]  whole process [s]  distance [m]")
    for scene in SCENES:
        for g, grid in enumerate(GRIDS):
            for label in PLANNERS:
                every = [r for r in rows if (r["robot"], r["planner"], r["scene"], r["goals"])
                         == (robot, label, scene, grid * grid)]
                if not every:
                    continue
                have = [r for r in every if r["reported_s"] != ""]
                cell = {"n": len(every), "solved": sum(r["solved"] for r in every),
                        "time": middle(have, "reported_s", "reported_s"), "solve": middle(have, "reported_s", "solve_s"),
                        "process": middle(have, "process_s", "process_s"),
                        "dist": middle(have, "reported_s", "distance_m")}
                out[(label, scene, grid)] = cell
                t4 = FIG4.get((robot, label), {}).get(scene)
                d5 = FIG5.get((robot, label), {}).get(scene)
                print(f"{scene:8}{grid * grid:4}  {label:10}{len(have):4}/{len(every):<4}{cell['solved']:4}"
                      f"  {cell['time']:8.3f} ({t4[g] if t4 else '-':>5})      {cell['process']:8.3f}"
                      f"       {cell['dist']:7.1f} ({d5[g] if d5 else '-'})")
    return out


def check(cells, robot, need):
    """Distances against Fig. 5 and run time ratios against Fig. 4."""
    dist = {"MGMM": 0, "DROMOS": 0}
    above, half, outer = 0, 0, 0
    print(f"\n{robot}: DROMOS / MGMM   as reported (paper)   DROMOS solve_s / MGMM reported   whole process")
    for scene in SCENES:
        for g, grid in enumerate(GRIDS):
            m, d = cells[("MGMM", scene, grid)], cells[("DROMOS", scene, grid)]
            for label, cell in (("MGMM", m), ("DROMOS", d)):
                ref = FIG5[(robot, label)][scene][g]
                dist[label] += abs(cell["dist"] - ref) <= 0.15 * ref
            paper = FIG4[(robot, "DROMOS")][scene][g] / FIG4[(robot, "MGMM")][scene][g]
            ratio, proc = d["time"] / m["time"], d["process"] / m["process"]
            above += ratio > 1
            half += ratio >= 0.5 * paper
            outer += proc > 1
            print(f"{scene:8}{grid * grid:4}            {ratio:6.1f} ({paper:5.1f})        "
                  f"     {d['solve'] / m['time']:6.1f}                       {proc:6.2f}")
    print(f"[demo] {robot}: distance within 15 %: MGMM {dist['MGMM']}/12, DROMOS {dist['DROMOS']}/12; "
          f"ratio above 1: {above}/12, at least half of the paper's: {half}/12; whole process faster: {outer}/12")
    return min(dist.values()) >= need, above == 12 and half >= need, outer >= need


def main():
    n = {k: int(os.environ.get(k, d)) for k, d in (("CAR", "10"), ("SNAKE", "0"), ("RRT", "0"), ("JUVE", "0"))}
    jobs = [("car", s, g, {"MGMM": n["CAR"], "DROMOS": n["CAR"], "SeqRRT": n["RRT"], "Juve-here": n["JUVE"]})
            for s in SCENES for g in GRIDS]
    if n["SNAKE"]:
        jobs += [("snake", s, g, {"MGMM": n["SNAKE"], "DROMOS": n["SNAKE"]}) for s in SCENES for g in GRIDS]
    start = time.monotonic()
    with tempfile.TemporaryDirectory() as base, ThreadPoolExecutor(2) as pool:
        rows = [r for part in pool.map(lambda job: run_cell(base, job), jobs) for r in part]
    out_dir = Path(os.environ.get("OUT_DIR") or tempfile.mkdtemp())
    with open(out_dir / "runs.csv", "w", newline="") as handle:
        writer = csv.DictWriter(handle, FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    print(f"[demo] {len(rows)} planner runs in {(time.monotonic() - start) / 60:.1f} min, rows in {out_dir}/runs.csv")

    results = {}
    cells = summarise(rows, "car")
    share = {}
    for label in ("MGMM", "DROMOS"):
        mine = [c for k, c in cells.items() if k[0] == label]
        share[label] = sum(c["solved"] for c in mine) / sum(c["n"] for c in mine)
    print(f"\n[demo] car solved: MGMM {share['MGMM']:.1%}, DROMOS {share['DROMOS']:.1%}")
    results["A"] = share["MGMM"] >= 0.95 and share["MGMM"] >= share["DROMOS"]
    results["B"], results["C"], results["D"] = check(cells, "car", 10)
    if n["SNAKE"]:
        dist, ratio, _ = check(summarise(rows, "snake"), "snake", 9)
        results["E"] = dist and ratio
    text = ", ".join(f"{k} {'ok' if v else 'FAIL'}" for k, v in results.items())
    print(f"[demo] {text}{'' if n['SNAKE'] else ', E (snake) not run'}")
    print(f"[demo] RESULT: {'PASS' if all(results.values()) else 'FAIL'}")
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
