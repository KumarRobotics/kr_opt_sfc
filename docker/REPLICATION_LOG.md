---
venue: RAL
year: 2025
repo: KumarRobotics__kr_opt_sfc
url: https://github.com/KumarRobotics/kr_opt_sfc
commit: c977e73
paper: Towards Optimizing a Convex Cover of Collision-Free Space for Trajectory Generation
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: "Dockerfile not run: it prepares a workspace for interactive use (two dependencies cloned without a commit). In that workspace `catkin build` finishes opt_sfc and stops in star_filter"
replication_files: docker/ (Dockerfile, demo.sh, check.py, cover_bench.cpp, rils.cpp, bench.cmake, make_clouds.py, record_map.py, sfc_headless.launch, stub/, three patches)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "bundled (dataset_10.h5; maze images and point clouds of kr_param_map); random maps generated"
demo: "the authors' node on its default 10 trials, then 10 random maps with GCOPTER trajectories; all corridors checked by independent code"
run_command: "docker build -f docker/Dockerfile -t osrr/kumarrobotics__kr_opt_sfc:demo . && docker run --rm --init osrr/kumarrobotics__kr_opt_sfc:demo"
result: partial
result_detail: "Fig. 6 holds (90 of 100 trials reach 90 % of both volumes within 10 iterations). No Table I row holds in full; Fig. 8 holds except path length; IRIS, Fig. 7 and Fig. 10 not run"
fixes: "one-line patch for star_filter/src/single.cpp; kr_param_map and GCOPTER pinned; own driver for trajectory cost and baseline, which the repository does not contain"
image_size: 4.3 GB
build_minutes: 6
work_minutes: 97
date: "2026-12-31"
---

## Summary
The released optimizer builds after a one-line patch in the other package of the repository, and its default example runs. On our maps it grows the
corridors as Fig. 6 says. Table I was run with 1000 trials per map type, but no "Ours" row is within our tolerances in all three quantities. The
paper does not give the map settings, the upsample threshold or the trajectory weights of Table I, so this is not evidence that the table is wrong.

## Repository
`opt_sfc` is this paper; `star_filter` (WAFR 2026) was only compiled. The released code has no trajectory cost J, no IRIS or RILS and no benchmark
output except HDF5. The control-effort heuristic of Fig. 7 cannot be selected: `obj_type` is read (`sfc_cover_opt.hpp:65`) but never used, and
`costDistanceContorl` (`sfc_utils_opt.hpp:709`) is never called.

## Steps
1. Criterion written before the first build. Table I row: J and vol(P) within 25 %, J1 within 10 %. Fig. 6: most trials reach 90 % of both volumes by
   iteration 10. Fig. 8: mean time, J1, vol(P), overlap and J all fall with smaller l and with larger alpha. Independent check: each violation rate <= 1 %.
   Success would need all of these and the baselines.
2. First build failed: `single.cpp:162:9: error: 'corridor' was not declared in this scope`. Fixed by `docker/star_filter_corridor_member.patch`.
3. Pinned kr_param_map f9750d4 (BSD-3) and GCOPTER 9b72b7d (MIT), both from August 2025, when opt_sfc was last changed. DecompUtil b0836c7 (BSD-3).
4. The first demo failed our check. Two causes, both noted in a dated amendment: (a) the map generator does not repeat a map for the same seed, so our
   regenerated map was not the node's (we now record the node's cloud); (b) the optimizer only receives the outer layer of the inflated voxels, so an
   inner voxel centre can lie inside a polytope. The demo tests the outer layer; the criterion still counts all voxels.
5. Campaign: `cover_bench` calls the authors' headers unchanged (only the RViz class is replaced by a stub). J is the integral of squared jerk of a GCOPTER
   trajectory with the parameters of `sfc.yaml`; the choice of these parameters is ours. RILS is our own run of DecompUtil on the RRT* route.
6. After the campaign the demo was allowed one bad trial in ten, because about 0.5 % of the corridors miss a waypoint. No effect on the results below.

## Result
Table I, "Ours", 1000 accepted trials per type (maximum 10 iterations, l = 2 m, alpha = 3.5, both from the repository). Medians in brackets.

| Map | J paper | J here | vol(P) paper | here | J1 paper | here | Time paper | here (ms) | Row |
|---|---|---|---|---|---|---|---|---|---|
| Obstacle | 23.83 | 223.0 (26.3) | 84.79 | 89.9 | 19.66 | 17.67 | 24.76 | 35.5 | fails: J, J1 (-10.1 %) |
| Maze | 33.02 | 31.76 (31.3) | 121.79 | 189.5 | 19.56 | 17.07 | 30.46 | 25.8 | fails: vol(P), J1 |
| Real | 16.45 | 33.28 (19.9) | 178.72 | 618.7 | 14.04 | 24.14 | 19.32 | 33.6 | fails: all |

- The obstacle mean of J comes from three trials (J = 187254, 4797, 3951) where GCOPTER returned a trajectory far above the speed limit. Over the 994
  trials that respect speed and corridor the mean is 26.90 (an analysis added afterwards; it does not change the verdict). Same for real maps: 21.77 (996).
  One obstacle and one real trial gave no trajectory.
- Our RILS run (paper in brackets), J mean / median: obstacle 39.39 / 28.0 (45.76), maze 32.00 / 31.9 (33.48), real 14.11 / 13.9 (28.28). Trial by trial the
  authors' method has the lower J in 58.9 % (obstacle), 59.5 % (maze) and 23.1 % (real). So the large advantage of Table I was not seen, and on our real
  maps RILS was cheaper. RILS got the route without upsampling (3.7 polytopes against 8.5 on real maps), and its trajectories left the corridor by more
  than 1 cm in 11.5 %, 2.7 % and 17.6 % of the trials, so the comparison is not strict.
- **Fig. 6 holds.** Both volumes reach 90 % of the maximum within 10 iterations in 8 of the first 10 trials and in 90 of 100. Mean normalized vol(P) at iterations
  1, 5, 10, 20: 0.33, 0.90, 0.97, 0.99.
- **Fig. 8 does not hold in full** (200 trials, same routes):

| l, alpha | Time (ms) | M | J1 | vol(P) | Overlap | J mean (median) |
|---|---|---|---|---|---|---|
| 2, 2 | 53.0 | 10.9 | 17.37 | 154.0 | 67.3 | 119.1 (24.4) |
| 2, 3 | 37.9 | 7.1 | 17.60 | 98.4 | 27.7 | 73.4 (25.0) |
| 1.5, 2 | 42.2 | 10.9 | 17.32 | 127.2 | 49.2 | 110.2 (24.5) |
| 1.5, 3 | 30.0 | 7.1 | 17.62 | 85.7 | 20.7 | 46.5 (25.1) |

  Time, vol(P) and overlap fall as in the paper. J1 rises by 0.2 to 0.3 m with larger alpha. The means of J fall but are set by a few bad trajectories; the
  medians rise slightly with alpha.
- Independent check of the Table I corridors (obstacle / maze / real): an inflated voxel centre inside a polytope in 5.3 / 11.6 / 13.9 % of the corridors, at most
  5.2 cm deep (**above 1 %, fails**); a waypoint outside its polytope 0.4 / 0.4 / 0.5 %; no missing overlap; volumes agree within 1 %; trajectory
  outside the corridor by more than 1 cm 0.4 / 0.1 / 0.2 %; over the speed limit 0.3 / 0.0 / 0.2 %. No outer-layer point was inside any polytope.
- `dataset_10.h5`: no violation in its 10 corridors against the part of map 1000 that repeats (cylinders, gates, ellipsoids). Several start and goal points are the
  same as in our run; routes and corridors differ, because the planner is limited by time and not seeded.

Default `docker run`, last lines:
```
[h5] 10 trials, 0 with a violation
[check] /tmp/tmp.9Fz0ijdkUU/bench.jsonl {'done': 10, 'attempts': 10, 'nopath': 0, 'invalid': 0}
[check] ours iters=10 l=2 alpha=3.5: n=10/10 polys=69
    J mean 29.92 median 30.07 se 2.53 (n=10) | vol(P) 92.58 | overlap 21.59 | J1 19.25 | M 6.90 | time 40.21 ms
[check] rils iters=0 l=2 alpha=0: n=10/10 polys=54
    J mean 29.52 median 30.55 se 3.43 (n=10) | vol(P) 37.55 | overlap 3.59 | J1 21.50 | M 5.40 | time 17.27 ms
[check] corridors OK
[demo] RESULT: PASS
```

## How to reproduce
```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/KumarRobotics__kr_opt_sfc.git
cd KumarRobotics__kr_opt_sfc
docker build -f docker/Dockerfile -t osrr/kumarrobotics__kr_opt_sfc:demo .
docker run --rm --init osrr/kumarrobotics__kr_opt_sfc:demo
# Table I, obstacle row (writes about 3 GB of maps to <out>)
docker run --rm --init -v <out>:/out osrr/kumarrobotics__kr_opt_sfc:demo bash -c \
 "/opt/bench/build/cover_bench obstacle 1000 2 /out/o.jsonl /out 5 1 10,2.0,3.5,0 > /out/o.log; python3 /opt/bench/check.py bench /out/o.jsonl"
```
Mazes and real maps: `cover_bench clouds 1000 5 <file> x 5 1 10,2.0,3.5,0 -- /opt/clouds/maze*.bin` (or `real_*.bin`). `<out>` must be writable by the container user.

## Limitations / notes
Defects, found by reading unless a measurement is given:
- `star_filter/src/single.cpp:162`: undeclared `corridor`; the documented workspace build stops there (seen), after opt_sfc is finished.
- kr_param_map `map_basics.hpp:164` (f9750d4; line 177 at HEAD): `std::random_device` ignores the map seed; two maps with seed 1000 differ (seen).
- `sfc_utils_opt.hpp:551`: `i > 0` leaves the first inner waypoint out of the ellipsoid penalty.
- `sfc_utils_opt.hpp:565`: the gradient has a factor 2 and lacks the division by the norm for the cost of line 559 (norm - 1); same in line 803.
- `sfc_utils_opt.hpp:659-664`: when L-BFGS fails, the penalized cost is returned as the length and the waypoints stay old, with no message. In 204 of 1000 obstacle trials the
  returned value differs from the length of the final waypoints by more than 0.1 m, which fits this; the mean length is the same (17.67 m).
- `sfc_cover_opt.hpp:128`: a segment is split only above 1.5 x `progress`, not above alpha as in the paper.
- `sfc.cpp`: `Seed` does not make a run repeatable: OMPL is not seeded and stops after 0.2 s.

Not checked or different from the paper: maze maps are 20 x 10 x 5 m (the bundled images); the "real" set is our choice, all six bundled clouds in equal shares, two of them over
55 m wide, which explains long paths and large volumes; seed 1000 maps of the launch file are 3 m high, ours 5 m. Times are indicative: i7-7700T, two CPUs per container, load
about 2 to 3. IRIS (no code from the authors), Fig. 7 and Fig. 10 were not run. We did not fix the gradient or test its effect.

## Reviewer note (2026-12-31)
- J, path length and win rates were recomputed from the raw records with a separate script (quadrature of the stored polynomials): all Table I and Fig. 8 values above
  agree, and sampled polytope volumes agree within 1e-7. Fig. 6 recount: 90 of 100 trials and 8 of the first 10, as above.
- the path lengths above are the optimizer's returned value; the length of the final waypoints gives 17.67 / 17.07 / 23.87 m, with the same verdicts. In Fig. 8, 6 and 2 of the 200
  trials with alpha = 2 (l = 2 and 1.5) gave no trajectory, so the J means there cover slightly different trials.
- the first-waypoint, gradient and silent-failure findings were confirmed by reading `sfc_utils_opt.hpp`; their effect was not measured then (see the next section).

## Test of this branch
31 December 2026, second computer (i7-11700KF, 2 CPUs and 24 GB per container, load of the computer 4 to 14, mostly about 5). Built from upstream `main` (c977e73),
which had not changed since the first test. All numbers in this section come from new runs on this computer.

### Corrections to the text above
- `sfc_utils_opt.hpp:565`: the factor 2 is probably intended. The ellipsoid step (line 208, where the version with the plain norm is commented out) and `distMax` use the
  **squared** norm, and for the squared norm the gradient is right. So the line that does not fit is the cost in line 559. The paper (h0, Sec. IV) has the plain norm.
- The cause of the failed L-BFGS runs is another one, see "Penalty" below.
- `catkin build` of the documented workspace finishes `opt_sfc` and stops only in `star_filter`, so the documented `roslaunch opt_sfc sfc.launch` is still possible.

### Table I, Fig. 6 and Fig. 8 again
1000 trials per map type, same settings as above.

| Map | J mean | J median | vol(P) | J1 | Time (ms) | RILS: J mean / median | RILS has the lower J |
|---|---|---|---|---|---|---|---|
| Obstacle | 37.48 | 26.21 | 90.91 | 17.68 | 24.3 | 144.89 / 27.55 | 40.7 % |
| Maze | 32.14 | 31.57 | 192.92 | 17.19 | 15.8 | 34.07 / 32.41 | 38.8 % |
| Real | 24.78 | 20.19 | 612.49 | 24.04 | 25.7 | 14.16 / 13.86 | 76.2 % |

- The same corridor code, called twice on the same 1000 obstacle routes, gave means of J of 37.48 and 81.50, and medians of 26.21 and 26.22. The optimizer is not repeatable, because the
  linear program of GCOPTER (`sdlp.hpp:691`) shuffles its input with one static generator, also from parallel threads. A few bad trajectories dominate the mean.
- Fig. 6: both volumes reach 90 % of their maximum within 10 iterations in 89 of 100 trials (polytopes 94, ellipsoids 90). Mean normalized vol(P) at iterations 1, 5, 10, 20:
  0.32, 0.89, 0.97, 1.00.
- Fig. 8 (200 trials): time 31.9 / 23.8 / 26.1 / 18.8 ms, vol(P) 176 / 111 / 144 / 97, overlap 79 / 32 / 57 / 24, J1 18.21 / 18.43 / 18.17 / 18.39, median of J 25.8 / 26.9 / 25.9 / 26.2
  for (l, alpha) = (2, 2) / (2, 3) / (1.5, 2) / (1.5, 3). As before, time and volumes fall as in the paper, J1 does not.

### Penalty of the ellipsoids (`sfc_utils_opt.hpp`)
`cover_switches.patch` puts switches into a copy of the header; `cover_bench` runs the released code and the copies on the same routes.
- **Gradient.** Central differences at the starting point of the waypoint step, 200 obstacle and 200 maze trials: in all 1481 calls with an active penalty the released gradient has a relative
  error above 0.1 % (median 144 % and 216 %). With the squared norm in line 559, or with the gradient of the plain norm in line 565, the largest error is 1e-7.
- **Jump.** The paper adds rho/2 (g + y)^2 also inside the ellipsoid, where g = 0 (Eq. 8 and 12b). The code adds it only outside, so with y > 0 the cost jumps by rho y^2 / 2 at the surface, and the
  line search cannot pass this step (code -1009, too many line search steps). The same in the ellipsoid step (line 212). `(c + 2 y) c` instead of `(c + y)^2` removes the jump and keeps the gradient.
- **First inner waypoint** (line 551): `costDistanceContorl` (line 789) and the update of y include it.

Results on the same 1000 routes per map type (obstacle / maze / real). "Change" is the median of the change per trial against the released code:

| Copy | Waypoint step failed (% of calls) | Ellipsoid step failed | Change of J (%) | Change of path length (%) | Change of vol(P) (%) |
|---|---|---|---|---|---|
| released (0) | 26.1 / 25.5 / 26.0 | 17.3 / 12.9 / 10.4 | the same code again: -0.03 / +0.02 / -0.03 | 0.00 / +0.02 / 0.00 | -0.06 / -0.01 / 0.00 |
| first waypoint (1) | 26.2 / 26.1 / 26.6 | 16.0 / 11.2 / 9.8 | +0.35 / +0.15 / +0.10 | +0.49 / +0.40 / +0.08 | +0.48 / +0.14 / +0.02 |
| squared norm in the cost (2) | 29.5 / 29.7 / 27.9 | 17.0 / 12.2 / 10.2 | -0.01 / +0.03 / -0.05 | +0.11 / +0.09 / +0.03 | +0.08 / +0.04 / 0.00 |
| gradient of the plain norm (4) | 28.6 / 30.2 / 28.5 | 17.9 / 13.3 / 10.5 | -0.15 / -0.03 / -0.05 | -0.13 / -0.05 / -0.03 | -0.22 / -0.09 / -0.01 |
| 1 and 2 (3) | 29.7 / 28.6 / 29.6 | 15.8 / 11.3 / 9.8 | +0.40 / +0.17 / +0.06 | +0.68 / +0.55 / +0.19 | +0.55 / +0.13 / +0.02 |
| no jump, waypoint step (8) | 1.1 / 0.7 / 0.8 | 16.8 / 12.6 / 9.7 | -0.19 / 0.00 / +0.01 | -0.10 / -0.04 / -0.02 | +0.11 / +0.04 / +0.02 |
| no jump, both steps (24) | 1.2 / 0.9 / 0.7 | 0 / 0 / 0 | -0.19 / -0.03 / -0.06 | -0.10 / -0.08 / -0.02 | +0.42 / +0.04 / +0.04 |
| all: 1, 2, no jump (27) | 0.01 / 0.01 / 0.08 | 0 / 0 / 0 | +0.32 / +0.16 / +0.19 | +0.52 / +0.38 / +0.09 | +1.41 / +0.27 / +0.08 |

- So neither the gradient nor the first waypoint reduces the failures; the jump causes them. Without it both steps practically always end normally.
- **The corridors hardly change**: with everything corrected the volume grows by 0.1 to 1.4 %, the path is 0.1 to 0.5 % longer, J is 0.2 to 0.3 % higher, and the time is the same.
- When the waypoint step fails in the last iteration (34 to 40 % of the trials), the released code returns the penalised cost and keeps the old waypoints. In 17.5 to 19.8 % of the trials the returned
  length differs from the length of the final waypoints by more than 0.1 m; with everything corrected in 0 %.
- A waypoint outside its polytope: 0.2 to 0.5 % of the corridors released (two runs per map type), 0.2 / 0.1 / 0 % corrected (too few to be sure).

### Obstacle voxels inside the corridors
- The optimizer gets only the outer layer of the inflated voxels, and separates their centres. A wedge thinner than a voxel can pass between two centres, and nothing stops it behind them.
- An inflated voxel centre is inside in 4.7 / 9.1 / 14.8 % of the corridors, a centre of the real obstacle (before the inflation of 0.2 m) in 1.8 / 3.4 / 12.9 %. The depth is at most 5 cm.
- The trajectory passes through a cell of the real obstacle in 0.1 / 1.0 / 12.2 % of the trials. **On the real maps the initial route already does this in 11.7 % of the trials** (113 of the
  123 trajectories): `shortcutPath` checks 20 points for a segment of any length, and OMPL checks every 1 % of the size of the map. In the mazes only 1 of 1000 routes crosses the real obstacle.
  Two of our real maps are over 55 m wide, which makes this worse than on a map of 20 m.
- With a check every 5 cm in both places (`suggested_fixes.patch`; 300 trials, same seed, but other routes because the planner is limited by time): on the real maps 40 of 300 routes and 43 of 300
  trajectories cross the real obstacle with the released check, and 0 of 300 and 0 of 300 with the finer one. In the mazes: 0 and 4 of 300 released, 0 and 0 with the patch.
  The patch also contains the corrected penalty, but on the real maps the penalty alone changes nothing (12.5 % of the trajectories). About the same number of starts gives a route (300 of 1044 and 300 of 1007).

### The patch and the branch
- `suggested_fixes.patch` (not applied in the image) has the missing member of `star_filter`, the three changes of the penalty and the finer check of the route. We applied it to a clone of upstream:
  `catkin build` finishes all packages. On 200 new obstacle routes (same routes for all) the patched code agrees with copy 27: vol(P) 92.96 and 92.94 (released 90.36), J median 25.7 and 25.4 (25.3),
  and the returned length is always the length of the waypoints (released: differs in 12 % of the trials).
- We did not test the patch on a robot or with other parameters, and nothing of `star_filter` except that it compiles.
- Last test, from a fresh clone of this branch (after it, only this log was changed): the build took 4 minutes with the base image present, the demo 19 seconds, load about 1.5. `RESULT: PASS`: 10 of 10 trials of
  the node and 10 of 10 of the benchmark without a violation. In the copy of the released code 21 % of the waypoint steps failed, with the corrected penalty none.
- Differences from the files of the first test: `cover_call.hpp`, `cover_fixed.cpp`, `cover_switches.patch` and `suggested_fixes.patch` are new; `check.py` also counts voxels of the real obstacle and L-BFGS
  failures, and compares trial by trial; `demo.sh` runs two copies more. The criteria of the demo did not change.
- To repeat the comparison (columns `fix0` to `fix27` are the switches; `fix0` is the released code, and about 4 MB of maps per trial are written to `<out>`):
```
docker build -f docker/Dockerfile -t opt-sfc-demo .
docker run --rm --init -v <out>:/out opt-sfc-demo bash -c "/opt/bench/build/cover_bench obstacle 200 2 /out/o.jsonl /out 5 1 \
  10,2.0,3.5,0 10,2.0,3.5,0,0 10,2.0,3.5,0,1 10,2.0,3.5,0,2 10,2.0,3.5,0,8 10,2.0,3.5,0,27 > /out/o.log; python3 /opt/bench/check.py bench /out/o.jsonl"
```
