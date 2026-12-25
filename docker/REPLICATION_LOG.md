---
venue: ICRA
year: 2025
repo: yuanjielu-64__MGMM_ICRA2025
url: https://github.com/yuanjielu-64/MGMM_ICRA2025
commit: 107a309
paper: Multi-Goal Motion Memory
languages: C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.py
base_image: ubuntu:20.04
gpu_required: "no"
data: "bundled (problems, obstacles, path library, predicted labels, result rows of the authors); baseline downloaded from the authors' repository DROMOS_ICRA2025"
demo: "MGMM and the authors' DROMOS baseline run in turn on the same problems; run time and distance compared with Figs. 4 and 5"
run_command: "docker build -t mgmm:demo . && docker run --rm --cpus=2 mgmm:demo"
result: success
result_detail: "100 car and 50 snake problems in each of the 12 cells of Figs. 4 and 5: MGMM solves 98.8 % of the car problems (DROMOS 93.0 %), distances within 15 % of Fig. 5 in 24 of 24 cells for both planners, DROMOS/MGMM run time ratio 3.8 to 32 for the car (paper 3.9 to 28) and 3.3 to 34 for the snake (paper 4.1 to 36). With one outer clock for both, MGMM is also faster in all cells, by 1.4 to 8.2 (car) and 1.2 to 8.6 (snake); the baseline program adds its roadmap time to a clock that already contains it. The network is not released, only its predictions. [demo] RESULT: PASS (A to E ok)"
fixes: "treelite 3.0.0 instead of the README's current version, which has no c_api_runtime.h; lib_lightgbm.so added (needed by CMakeLists, not in the README); CMake 3.20.2 from pip; OpenMP when linking; baseline taken from the authors' second repository; no upstream file edited"
image_size: 1.06 GB
build_minutes: 4
work_minutes: 60
date: "2026-12-24"
---

## Summary

Success. The released planner, path library and predicted labels reproduce the car and snake results of Figs. 4 and 5: run times
close to the paper's, distances within 15 % in every cell, and MGMM faster than DROMOS in every cell.

Three points to know:

- **The size of the speed-up depends on the clock.** The baseline program adds the time of its roadmap to a clock that already
  contains it, so its reported time is about 2.6 times its own search clock (1.11 s and 0.42 s in the authors' rows for Random, 4 goals).
  MGMM's clock starts after its input files are read. With the same outer clock for both, the whole MGMM process is 1.4 to 8.2 times
  faster for the car and 1.2 to 8.6 times for the snake (3.8 to 32 and 3.3 to 34 with the clocks of the programs). MGMM is faster in all 24 cells either way.
- **The network is not released**, only its predictions for the test problems. Its inference time is in neither result.
- **The baseline is in another repository.** Planner `Juve` of this repository, which the README calls the baselines, solved
  0 of 60 problems in our runs (see "Other observations"). The results of the paper come from `Juve` in `yuanjielu-64/DROMOS_ICRA2025`.

## Repository

- C++ planner by the group of E. Plaku, with PQP and Triangle inside; `GenerateResults.py` calls it once per problem.
- `UseMP Dromos` is the paper's method (MGMM). `data/Results/` has the authors' rows for the car (4740 rows, 12 cells).
- Paths to choose from are in `data/path`, predictions (five path numbers and lengths per goal pair) in `data/PredictLabel`.
- `model/*.so` (treelite) are never loaded: `LoadingModel()` has no caller, and `Decomposition::Predictions()` is commented out.
- One branch, no issues, no releases (24 December 2026).
- Licences: `LICENSE` is MIT, but most source headers say "All Rights Reserved ... should not be distributed or used without
  written permission". LKH (a binary in the repository) is free for academic and non-commercial use only. Our files do not contain it.

## Steps

1. Read the paper (arXiv v1, text and the page image with Figs. 4 and 5), both repositories and their histories.
2. Checked the paper's statistic (sort by run time, drop the lower and upper 25 %, mean) on the authors' own rows. It gives the bars of
   Fig. 4 and Fig. 5 almost exactly for DROMOS (for example 1.11 s and 95 m for Random, 4 goals) and closely for MGMM (0.039 s, 105 m; paper
   0.04 s, 104 m; largest difference Maze, 16 goals: 0.31 s against 0.22 s).
3. Wrote the pass criterion before the first run. Subset: problems 0-99 of each car cell and 0-49 of each snake cell (the paper has 400).
   - A: MGMM solves at least 95 % of the car runs, and at least as many as DROMOS.
   - B: car distances within 15 % of Fig. 5 in at least 10 of 12 cells, for both planners.
   - C: run time ratio DROMOS/MGMM with the clocks of the authors' programs above 1 in all 12 car cells, and at least half of Fig. 4 in 10.
   - D: with the same outer clock for both, MGMM faster in at least 10 of 12 car cells.
   - E: snake: distances as in B and ratios as in C, with 9 of 12 cells.
   - Only reported: SequentialRRT, planner `Juve` of this repository, absolute times.
4. Build problems:
   - `CMakeLists.txt` needs `treelite/c_api_runtime.h` and `libtreelite_runtime.so`. Version 4 removed them, so the README's plain
     `git clone` no longer works. Used 3.0.0, with the headers of the commit that the `treelite` entry of both repositories points to.
   - It also needs `/usr/local/lib/lib_lightgbm.so`, which the README does not mention. Taken from the pip package 3.3.5.
   - The treelite library of the pip package needs OpenMP: `undefined reference to GOMP_parallel`. Added `-fopenmp` and its libgomp.
5. A test of the script with 1 or 2 problems per cell (FAIL, as expected with so few: B, C and D). Nothing in the criterion or in the code
   changed after it.
6. Full run, then the default short demo as a second run. Seeds come from `/dev/urandom`, so every run differs.

Both planners ran in turn on each problem, with the order reversed every second time. Two workers, each with its own folder, shared
`--cpus=2`. The computer was busy with other work, so absolute times are only indicative.

## Result

Full run, 3780 planner runs in 20.6 minutes. Times in seconds, paper in brackets.

| Car | MGMM time | DROMOS time | Ratio as reported | Ratio, outer clock | MGMM distance [m] | DROMOS distance [m] | Solved MGMM / DROMOS |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Random 4 | 0.042 (0.04) | 1.35 (1.11) | 32.0 (27.8) | 8.2 | 100 (104) | 97 (95) | 100 / 99 |
| Random 9 | 0.062 (0.06) | 1.36 (1.18) | 21.8 (19.7) | 6.3 | 136 (139) | 151 (152) | 100 / 100 |
| Random 16 | 0.193 (0.16) | 1.45 (1.20) | 7.5 (7.5) | 2.5 | 175 (174) | 208 (205) | 100 / 100 |
| Curves 4 | 0.054 (0.05) | 1.37 (1.10) | 25.4 (22.0) | 7.2 | 89 (91) | 94 (91) | 100 / 100 |
| Curves 9 | 0.123 (0.12) | 1.58 (1.20) | 12.9 (10.0) | 4.1 | 203 (222) | 201 (197) | 99 / 91 |
| Curves 16 | 0.328 (0.26) | 1.65 (1.24) | 5.0 (4.8) | 1.8 | 223 (231) | 239 (243) | 98 / 98 |
| Maze 4 | 0.083 (0.06) | 1.73 (1.14) | 20.8 (19.0) | 6.2 | 116 (116) | 107 (103) | 100 / 96 |
| Maze 9 | 0.105 (0.08) | 1.72 (1.18) | 16.4 (14.7) | 5.0 | 142 (148) | 156 (155) | 98 / 93 |
| Maze 16 | 0.375 (0.22) | 1.74 (1.30) | 4.6 (5.9) | 1.6 | 248 (250) | 265 (268) | 97 / 93 |
| Storage 4 | 0.150 (0.10) | 1.57 (1.17) | 10.4 (11.7) | 3.4 | 166 (161) | 137 (134) | 98 / 81 |
| Storage 9 | 0.123 (0.12) | 1.52 (1.23) | 12.4 (10.2) | 3.9 | 194 (198) | 179 (180) | 99 / 86 |
| Storage 16 | 0.429 (0.34) | 1.64 (1.31) | 3.8 (3.9) | 1.4 | 317 (303) | 314 (312) | 97 / 79 |

| Snake | MGMM time | DROMOS time | Ratio as reported | Ratio, outer clock | MGMM distance [m] | DROMOS distance [m] |
| --- | --- | --- | --- | --- | --- | --- |
| Random 4 | 0.038 (0.03) | 1.31 (1.07) | 34.4 (35.7) | 8.6 | 86 (85) | 90 (90) |
| Random 9 | 0.059 (0.05) | 1.33 (1.08) | 22.5 (21.6) | 6.3 | 124 (123) | 145 (146) |
| Random 16 | 0.186 (0.14) | 1.47 (1.18) | 7.9 (8.4) | 2.6 | 163 (163) | 203 (200) |
| Curves 4 | 0.046 (0.04) | 1.30 (1.00) | 28.2 (25.0) | 7.7 | 81 (80) | 89 (89) |
| Curves 9 | 0.099 (0.08) | 1.36 (1.10) | 13.7 (13.8) | 4.3 | 173 (172) | 180 (183) |
| Curves 16 | 0.272 (0.22) | 1.31 (1.19) | 4.8 (5.4) | 1.7 | 213 (207) | 227 (229) |
| Maze 4 | 0.044 (0.04) | 1.14 (1.08) | 25.9 (27.0) | 6.9 | 86 (86) | 95 (93) |
| Maze 9 | 0.067 (0.06) | 1.15 (1.11) | 17.2 (18.5) | 5.1 | 123 (121) | 137 (139) |
| Maze 16 | 0.355 (0.30) | 1.19 (1.22) | 3.3 (4.1) | 1.2 | 256 (255) | 261 (256) |
| Storage 4 | 0.093 (0.08) | 1.06 (1.11) | 11.3 (13.9) | 3.6 | 131 (129) | 120 (119) |
| Storage 9 | 0.078 (0.09) | 1.05 (1.16) | 13.4 (12.9) | 4.1 | 161 (168) | 165 (165) |
| Storage 16 | 0.282 (0.26) | 1.14 (1.26) | 4.0 (4.8) | 1.4 | 271 (263) | 294 (295) |

Both planners solved 599 of 600 snake problems; both crash on the same one (Random, 16 goals, problem 5).

```
[demo] 3780 planner runs in 20.6 min, rows in /out/runs.csv
[demo] car solved: MGMM 98.8%, DROMOS 93.0%
[demo] car: distance within 15 %: MGMM 12/12, DROMOS 12/12; ratio above 1: 12/12, at least half of the paper's: 12/12; whole process faster: 12/12
[demo] snake: distance within 15 %: MGMM 12/12, DROMOS 12/12; ratio above 1: 12/12, at least half of the paper's: 12/12; whole process faster: 12/12
[demo] A ok, B ok, C ok, D ok, E ok
[demo] RESULT: PASS
```

Second run (default demo, 10 car problems per cell, 0.9 minutes): MGMM solves 99.2 %, DROMOS 92.5 %, distances within 15 % in 11 and 12 of 12
cells, A to D ok, `[demo] RESULT: PASS`.

### The two clocks

- DROMOS (`RunPlanner.cpp` in DROMOS_ICRA2025): the clock starts before the files are read and stops at the solution. The program then adds
  `TimeAddRegions` and `TimeConnectRegions`, which are already inside. `DecompositionPRM::Construct` also adds
  `TimeConnectRegions` twice, the second time from a clock that was not restarted, so connecting the roadmap counts three times
  (the roadmap is made in one batch of 3000 points).
  In our runs the reported time was longer than the whole process in 1715 of 1715 solved runs, 2.6 times the program's own search clock on average.
- `Timer` is a wall clock (`CLOCK_MONOTONIC`), not CPU time, and the program has one thread.
- The authors' own rows show the same: column 5 (all included) averages 0.41 to 0.52 s, column 3 (plotted in Fig. 4) 1.10 to 1.27 s.
- MGMM (`RunPlanner.cpp` here): roadmap plus search, without reading the obstacles, labels and paths. The paper says that the run time
  "includes everything from reading the input files".

### Other observations

- All 84 car failures of DROMOS are crashes. For Storage with 4 goals, 17 problems that had crashed
  were run once more: 5 were solved, and in the 12 that crashed again the roadmap of 3000 points had not connected all goals. The authors' rows also have fewer lines for DROMOS (294 of 401 for Storage, 16 goals),
  all of them solved.
- SequentialRRT (planner `RRT` there, 10 car problems per cell): slower than both in every cell (1.8 to 7.8 s as reported) and with paths 1.3 to 2.0 times as long as those of DROMOS;
  109 of 120 solved. The paper marks Maze 16 and all Storage cells as failures (X); the authors' rows and ours solve most of these.
- Planner `Juve` of this repository: 0 of 60 solved in 5 s, and 0 of 5 with a limit of 30 s. Its "follow" step is switched off, so no new
  lead path is made, but `Juve::SetupVertex` (line 214 of `Juve.cpp`) still rejects every state far from the first one. In a test copy without this
  check, 21 of 24 problems were solved in 5 s (the same 24 were 0 of 24 before), with paths longer than those of MGMM and DROMOS.
- README build: treelite 3.9.1 also works, with a `make` after the `cmake ..` of the README, and with `lib_lightgbm.so` in `/usr/local/lib`
  (checked in the image; the planner then builds without `-fopenmp`).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/yuanjielu-64__MGMM_ICRA2025.git
cd yuanjielu-64__MGMM_ICRA2025
docker build -t osrr/yuanjielu-64__mgmm_icra2025:demo .
docker run --rm --cpus=2 osrr/yuanjielu-64__mgmm_icra2025:demo
```

Full comparison (about 20 minutes), with the rows of all runs in `<out>`, a folder that user 1000 can write:

```
docker run --rm --cpus=2 -e CAR=100 -e SNAKE=50 -e RRT=10 -e JUVE=5 \
  -e OUT_DIR=/out -v <out>:/out osrr/yuanjielu-64__mgmm_icra2025:demo
```

## Limitations / notes

- 100 (car) and 50 (snake) of the 400 problems per cell. Builds with 2 jobs, runs with `--cpus=2`.
- The time limits are those of the programs: 5 s for MGMM, 10 s for DROMOS. The paper says 10 s for all.
- The predictions were used as released. Their quality, the network and its training were not checked.
- The planner's own report of a solution was used. The trajectories were not checked again for collisions.
- The window program (`GRunMP`) was not run.

## Reviewer note (2026-12-24)

- Solved counts, times, distances and ratios were recomputed from the rows of the 3780 runs with a separate script: same values up to rounding.
- The clocks were read in the source of DROMOS_ICRA2025 (`RunPlanner.cpp:58-93`, `DecompositionPRM.cpp:41-45, 84`). In 1715 of 1715 solved runs
  the reported time is longer than the whole process.
- Success refers to the released planner with the released predictions: Figs. 4 and 5 are reproduced with the authors' own clocks.
  The network could not be checked, and the size of the speed-up depends on the clock.
