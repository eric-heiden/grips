---
venue: ICRA
year: 2018
repo: eric-heiden__grips
url: https://github.com/eric-heiden/grips
commit: fe5d9f3
paper: Gradient-Informed Path Smoothing for Wheeled Mobile Robots
languages: C++
ros: none
upstream_docker: none
replication_files: docker/Dockerfile, docker/Dockerfile.dockerignore, docker/patch_sources.py, docker/driver/bench_driver.cpp, docker/driver/path_dump.hpp, docker/run_rows.sh, docker/run_demo.sh, docker/evaluate.py
base_image: ubuntu:18.04
gpu_required: "no"
data: synthetic (maps from the repository's own generators, fixed seeds)
demo: "Table I benchmark on 5 corridor maps for Dubins and Reeds-Shepp steering: 6 planners, GRIPS and 4 baselines, with PASS/FAIL checks (about 15 s)"
run_command: docker build -t osrr/eric-heiden__grips:demo . && docker run --rm --init osrr/eric-heiden__grips:demo
result: partial
result_detail: "9 of 12 rows of Table I run at full size (20 maps x 6 planners each): GRIPS has the shortest paths in 9/9 rows, the lowest maximum curvature in 8/9 and the fewest collisions in 8/9 (paper 9, 8, 9); 49 of 54 compared values agree within tolerance; Table II reproduced exactly (all 27 rows, except the times); clothoid rows not run (code not released)"
fixes: "OMPL 1.3.1 built from source (Ubuntu 18.04 has 1.2.1); Qt programs save an image and exit instead of opening a window; compiled with -O2 (upstream sets no build type); own driver with arguments and fixed seeds"
image_size: 750 MB
build_minutes: 7
work_minutes: 240
date: "2026-12-31"
---

## Summary

GRIPS smooths a path found by any planner for a wheeled robot. It moves the vertices away from obstacles along the gradient of the distance field, then removes vertices by short-cutting. The code builds and runs on a CPU, and the paper's main results hold on new random maps.

- **Table II is reproduced exactly.** The authors' `grips_params` program (patched only to exit without a window) prints the same length, curvature, vertex count and obstacle distance as the paper in all 27 rows. Times differ by at most 2 ms.
- **Table I holds in its ordering** for the 9 rows that can be run. The maps are random and the authors' seeds are unknown, so the values are compared statistically.
- **The label is `partial`** because the three clothoid rows need the G1 steering code, which is not released.
- **The comparison favours GRIPS in one respect.** GRIPS discards the start and goal headings that the planners and the baselines must respect (see Limitations).

## Repository

MIT licence. `PostSmoothing.cpp` is the method, `planners/` wraps OMPL and Theta*, `steer_functions/` has POSQ, Reeds-Shepp and Dubins, and `gui/PathEvaluation.cpp` runs the comparison. `mainBenchmark.cpp` is written for one configuration (Dubins, 50x50 corridor); the others are commented lines.

The optimizing planners stop at the first path because the cost threshold is set to 100000 (`AbstractPlanner.hpp`). The 30 s limit only matters when no exact path is found. The AnytimePS column comes from `AbstractPlanner::anytimePathShortening`, not from `OMPLAnytimePathShortening.hpp`.

## Steps

1. The criterion was written before the first build (`criterion.txt`, claims C1 to C7). Two later amendments are time-stamped in it; neither changes the label.
2. Image: Ubuntu 18.04, OMPL 1.3.1 from source, Qt 5. `docker/patch_sources.py` patches the copy inside the image: exit after saving a PNG, write every path to a file, print one uninitialised variable, add the driver. No algorithm, metric or parameter is changed.
3. `osrr_bench` repeats the loop of `mainBenchmark.cpp` for one map, with the map seed also used for OMPL. Map seeds are 1001 to 1020. No run threw an exception or was replaced (180 of 180).
4. The six Reeds-Shepp and Dubins rows took 23 minutes. The three POSQ rows took 3 hours, in containers of at most 58 minutes; a map cut by that limit was run again from the start.
5. The upstream `benchmark` program was also run once, patched only to exit, with its own time-based seeds (Dubins 50x50 corridor): length 68.29 -> 57.95, curvature 0.66 -> 0.45, collisions 23 -> 8.
6. The first version of the independent check was wrong for POSQ: it relied on the upstream `distance()`, which is defective (see below). It was replaced by an own integration of the POSQ controller, which follows the authors' points within 0.012 m on the 180 paths compared.

## Result

Authors' metrics, mean values, paper / ours. "Best other" is the best of the four baselines in our runs. C is the number of colliding paths.

| Row | l before | l GRIPS | l best other | curvature before | curvature GRIPS | C before | C GRIPS |
|---|---|---|---|---|---|---|---|
| POSQ, corridor 50 | 69.15 / 71.22 | 57.03 / 59.94 | 62.50 | 1.80 / 2.57 | 0.26 / 0.36 | 24 / 25 | 10 / 9 |
| POSQ, corridor 150 | 265.89 / 229.65 | 206.85 / 211.93 | 223.87 | 2.35 / 2.58 | 0.61 / 0.61 | 37 / 38 | 21 / 19 |
| POSQ, random 50 | 69.58 / 70.20 | 64.21 / 64.96 | 68.06 | 1.65 / 2.52 | 0.68 / 0.78 | 36 / 24 | 31 / 20 |
| Reeds-Shepp, corridor 50 | 69.10 / 72.91 | 56.78 / 59.97 | 62.79 | 1.80 / 1.79 | 0.12 / 0.22 | 7 / 9 | 0 / 2 |
| Reeds-Shepp, corridor 150 | 233.36 / 230.02 | 209.17 / 207.65 | 210.19 | 1.05 / 1.36 | 0.40 / 0.47 | 47 / 51 | 12 / 16 |
| Reeds-Shepp, random 50 | 74.95 / 79.40 | 63.89 / 66.28 | 70.53 | 2.54 / 2.38 | 0.63 / 0.61 | 39 / 33 | 28 / 30 |
| Dubins, corridor 50 | 68.26 / 71.78 | 58.85 / 60.40 | 63.97 | 0.66 / 0.66 | 0.36 / 0.52 | 29 / 26 | 10 / 6 |
| Dubins, corridor 150 | 223.97 / 230.53 | 205.91 / 204.35 | 215.26 | 0.61 / 0.62 | 0.54 / 0.61 | 58 / 67 | 21 / 30 |
| Dubins, random 50 | 68.93 / 74.87 | 63.74 / 64.91 | 66.58 | 0.66 / 0.67 | 0.60 / 0.63 | 54 / 37 | 39 / 38 |

| Claim | Needed | Observed | Holds |
|---|---|---|---|
| C1 GRIPS shortest | 8 of 9 rows | 9 | yes |
| C2 GRIPS lowest maximum curvature | 7 of 9 | 8; not in Dubins corridor 150 (0.61, SimplifyMax 0.50), the paper's own exception | yes |
| C3 GRIPS fewest collisions | 8 of 9 | 8; not in Dubins random 50 (38, before smoothing 37) | yes |
| C4 added time at most 0.05 s | 9 of 9 | yes; 0.5 to 24 ms on the same paths | yes |
| C5 values agree with the paper | 75 % of 54 | 49 (91 %) | yes |
| C6 Table II trends on 20 maps | 6 directions | 6; and the paper's own map is reproduced exactly | yes |
| C7 Figs. 2 and 3 | visual | Fig. 2 matches; Fig. 3 same scene and effect, but our Theta* path is not the same as the paper's | yes |

The five values outside the tolerance are the GRIPS length for POSQ and Reeds-Shepp in corridor 50 (2.9 and 3.2 m longer), the GRIPS curvature for Reeds-Shepp in corridor 50 (0.22 against 0.12), and the curvature before smoothing for POSQ in corridor 50 and random 50.

**Failed planners.** With POSQ, 131 of the 347 paths found stopped at the 30 s limit with only an approximate path (25, 55 and 51 per row). The paper's mean times (1.5 to 3.7 s) suggest fewer timeouts, or that they were left out; ours are 6.5 to 15.0 s with them and 0.3 to 1.3 s without. The machine was shared (load about 3), so absolute times are not comparable. On random maps Theta* found no path on 12 of 20 maps with every steer function; PRM failed once with POSQ and once with Dubins.

**Independent check** (`evaluate.py own`; own script on the saved vertices and grids):

- Lengths recomputed from the authors' points agree to 2e-6. Collision flags agree in 94 to 100 % of the paths for POSQ and 81 to 100 % for the other two. The differences probably come from the authors' coarse sampling of the baselines (about 2 m between points on 150x150 maps) and their 0.05 margin.
- On the same collision-free paths, GRIPS is shorter than every baseline on average in all 9 rows. The gain over SimplifyMax, the best baseline in most rows, is 2 to 4 m on 50x50 maps.
- GRIPS paths respect the turning radius in every Dubins and Reeds-Shepp row (0 violations). B-spline violates it for Reeds-Shepp (29 of 105, 4 of 56 and 40 of 74 paths).
- Reeds-Shepp curvatures above 1/3.5 = 0.286 in Table I are mostly an artefact: the metric puts a circle through three points, also across a change of driving direction. All but one of the paths concerned have such a cusp, and most respect the radius. So for Reeds-Shepp the "curvature" column mostly counts reversals, which GRIPS does remove (82 -> 2 collision-free paths with a cusp in corridor 50).

The same seed gave identical paths in 5 of 6 repeated maps; in the sixth, PRM differed, probably because it is multi-threaded.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/eric-heiden__grips.git
cd eric-heiden__grips
docker build -t osrr/eric-heiden__grips:demo .
docker run --rm --init osrr/eric-heiden__grips:demo
mkdir -p out && chmod 777 out
docker run --rm --init -v "$PWD/out:/out" -e OUT_DIR=/out osrr/eric-heiden__grips:demo run_rows.sh "rs dubins posq" "corridor50 corridor150 random50" 20
docker run --rm --init -v "$PWD/out:/out" osrr/eric-heiden__grips:demo evaluate.py table /out
docker run --rm --init -v "$PWD/out:/out" osrr/eric-heiden__grips:demo evaluate.py own /out
docker run --rm --init -e GRIPS_OFFSCREEN_PNG=/tmp/t2.png osrr/eric-heiden__grips:demo grips_params
```

## Limitations / notes

Not run: the clothoid rows, Figs. 4, 6 and 7, `visual_compare`, and more than 20 maps per row.

**Seen in a run**

- `base/PlannerUtils.hpp:157` and `:183`, `updateAngles`: GRIPS replaces the start and goal headings by the direction of the first and last segment. The planners and baselines keep the required heading (0). The median change per row is 39 to 72 degrees at the start and 0 to 80 at the goal. Part of the advantage in length and curvature therefore comes from an easier problem; how much was not measured.
- `steer_functions/POSQ/POSQ.hpp:480`: `distance` is only added up in the last integration step, so a 60 m POSQ path has a "length" of about 0.02 in OMPL. Nearest neighbours, range and path cost are therefore meaningless for POSQ in all OMPL planners and baselines. This may explain the many timeouts; it was not tested.
- `planners/ThetaStar.cpp:200`: Theta* truncates the start to whole cells. On random maps, all 8 Theta* paths per row do not begin at the given start. The 12 maps without a path are probably the same defect.
- `gui/PathEvaluation.cpp:299` and `:319`: collisions are tested differently per column: "Before" with distance <= 0 every 0.1 m, GRIPS with <= 0.05 every 0.1 m, baselines with <= 0.05 at OMPL's coarser points.
- Length and curvature are averaged only over the collision-free exact paths of each method, so the columns of Table I average different sets of paths (for example 47 GRIPS and 16 SimplifyMax paths for POSQ corridor 150). The paired comparison above avoids this.

**Found by reading only**

- `planners/OMPLPlanner.hpp:139`: `RRTsharpPlanner` is defined as `RRTstar`, so the "RRT#" results of this code are a second RRT* run.
- `planners/AbstractPlanner.hpp:121`, `anytimePathShortening`: the timer is never started, so the time of AnytimePS is that of the planner alone (Table I shows the same times as "Before").
- `planners/ThetaStar.h:42`: `USE_GRANDPARENT` is never initialised (it was 0 in all 324 Theta* calls of the 9 rows).
- `base/Environment.cpp:86`: writes one element past the grid. `base/Environment.h:116`: rows are addressed with `width` instead of `width+1`, so the last column is the first of the next row.
- `PostSmoothing.h:77`: `smooth(path)` has no return statement; newer compilers may turn this into a crash at -O2.
- `mainBenchmark.cpp`: after an exception the map is repeated, but the planners already counted stay in the statistics.

The raw data (paths, grids, logs, 113 MB) are kept by us and are not in the repository.

## Reviewer note (2026-12-31)

- Lengths, curvatures, collision counts and paired differences of the nine Table I rows were recomputed from the per-map JSON files with a separate script and agree. The heading,
  POSQ length, whole-cell start, "RRT#" and AnytimePS timer findings were confirmed in the source.
- Leaving out the approximate (timed-out) POSQ paths changes "Before" to 73.36 / 260.84 / 83.04 m and curvature 2.50 / 2.85 / 2.73 (corridor 50, corridor 150, random 50); the
  collision counts stay the same. The longer lengths are expected, because approximate paths stop before the goal. No ordering changes.

## Test of this branch (2027-01-01)

Repeated on a second computer (CPU only, 3 cores), with the image of this branch. In this branch the Dockerfile is `docker/Dockerfile`; the commands are in
its first lines. All numbers in this section come from these runs. The summary was computed with a second script from the saved per-map JSON files, and the paper values were read from the PDF again.

- **Demo**: `PASS`, all 8 checks.
- **Table II**: all 27 rows equal to the paper at the printed precision (length, curvature, vertices, obstacle distance mean and deviation). Times are 2 to 7 ms shorter.
- **Table I**, same seeds, 20 maps per row, the six Reeds-Shepp and Dubins rows and POSQ corridor 50. POSQ corridor 150 and random 50 were not repeated.

| Row | l before | l GRIPS | l SimplifyMax | curvature before | curvature GRIPS | C before | C GRIPS |
|---|---|---|---|---|---|---|---|
| POSQ, corridor 50 | 71.80 | 60.07 | 62.31 | 2.59 | 0.37 | 25 | 8 |
| Reeds-Shepp, corridor 50 | 73.15 | 60.11 | 62.94 | 1.81 | 0.22 | 9 | 2 |
| Reeds-Shepp, corridor 150 | 230.81 | 207.97 | 210.29 | 1.39 | 0.47 | 53 | 15 |
| Reeds-Shepp, random 50 | 80.02 | 66.07 | 70.80 | 2.51 | 0.55 | 32 | 32 |
| Dubins, corridor 50 | 71.95 | 60.45 | 64.10 | 0.66 | 0.52 | 24 | 4 |
| Dubins, corridor 150 | 231.68 | 205.19 | 217.64 | 0.62 | 0.61 | 64 | 31 |
| Dubins, random 50 | 73.68 | 65.10 | 66.80 | 0.67 | 0.63 | 34 | 40 |

GRIPS is the shortest in 7 of 7 rows, has the lowest curvature in 6 of 7 (not Dubins corridor 150) and the fewest collisions in 6 of 7 (not Dubins random 50; in
Reeds-Shepp random 50 it is equal to "before"). 37 of 42 values are inside the tolerance. Outside: GRIPS length in POSQ and Reeds-Shepp corridor 50, GRIPS curvature in
Reeds-Shepp corridor 50, curvature before smoothing in POSQ corridor 50, and collisions before smoothing in Dubins random 50 (34 of 107 paths, paper 54 of 120).
In POSQ corridor 50, 24 of 120 paths stopped at the 30 s limit with an approximate path.

**End headings (measured in a separate copy).** `updateAngles` was changed there to leave the first and the last heading as they are. Same maps and seeds, corridor 50; only
planner paths that are identical in both runs are compared (115 and 110 of 120). Mean over the paths where GRIPS (both versions) and SimplifyMax are collision-free (92 each):

| | SimplifyMax | GRIPS, released | GRIPS, end headings kept |
|---|---|---|---|
| Reeds-Shepp, length | 62.58 | 60.10 | 63.60 |
| Reeds-Shepp, maximum curvature | 0.99 | 0.21 | 1.15 |
| Reeds-Shepp, GRIPS shorter than SimplifyMax | | 91 % | 34 % |
| Dubins, length | 63.56 | 60.30 | 62.29 |
| Dubins, maximum curvature | 0.64 | 0.50 | 0.67 |
| Dubins, GRIPS shorter than SimplifyMax | | 91 % | 47 % |

With kept headings GRIPS is still shorter on average than "before", B-spline, Shortcut and AnytimePS for both steer functions. Collisions of GRIPS on the identical planner paths: 2 and 3 released, 3 and 8 kept (Reeds-Shepp, Dubins). This variant
is ours. GRIPS was not designed or tuned for it. In a control run with the unchanged function GRIPS gave the same means as in the first run.

**POSQ distance (measured in a separate copy).** For straight goals at 1, 5, 10, 20 and 40 m, `POSQStateSpace::distance` returns 0.011 to 0.012. With `distance += std::abs(dSm);` after the
computation of `dSm` in the loop of `POSQ::steer`, it returns the length of the integrated points (0.92, 4.91, 9.92, 19.91, 39.92). On the 11 maps of corridor 50 that finished in both versions, the
approximate paths went from 9 of 66 to 0 of 66 and the mean planning time from 4.69 s to 0.14 s; GRIPS length 60.43 and 61.02 m. But 9 of 23 maps then ended with a
segmentation fault inside OMPL. In the three that were examined it was in `RRTstar::solve`, started by SORRT* (two directly, one from AnytimePS). The cause is not known, so the line alone is not a complete fix.

**Notes on the text above**

- The timeouts of POSQ were "not tested" there. The test above shows that they depend on the distance.
- Theta* loses the decimals of the start in `planners/ThetaStar.cpp:200` and `:202`. Here too, the 8 paths found per random row begin 0.25 to 1.26 m from the start, and 12 of 20 maps have no Theta* path.
- The time of AnytimePS is equal to the planning time in every path of the seven rows.
