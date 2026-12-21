---
venue: RAL
year: 2021
repo: ZJU-FAST-Lab__ego-planner
url: https://github.com/ZJU-FAST-Lab/ego-planner
commit: bfda512
paper: "EGO-Planner: An ESDF-Free Gradient-Based Local Planner for Quadrotors"
languages: C++, C, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/monitor.py, docker/launch/ego_headless.launch, docker/launch/simulator_headless.xml
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: synthetic (the repo's own simulator maps - mockamap Perlin map seed 127 and random_forest pillar/ring maps generated at run time)
demo: headless run_in_sim.launch - CPU quadrotor simulator + EGO-Planner, a goal 36 m across the 40 x 40 m map sent as the README's RViz 2D Nav Goal, 3 scenarios (mockamap, forest 200 pillars + 200 rings, forest 800 pillars); flight time, length, energy, clearance to the ground-truth cloud and per-replan planning time reported
run_command: docker build --progress=plain -t osrr/zju-fast-lab__ego-planner:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/zju-fast-lab__ego-planner:demo
result: partial
result_detail: "3 runs x 3 scenarios: 9/9 flights reached the goal, min clearance 0.11 m, no emergency stop; mean 23.11 s / 38.19 m per flight (paper Table III EGO-Planner 24.38 s / 42.24 m, on maps not released); planning time 0.251 ms mean over 261 replans, max 1.7 ms (paper 0.81 ms); [demo] RESULT: PASS x3; Fast-Planner/EWOK baselines and Tables I-II not runnable from this repo"
fixes: "none to the code; ROS apt source moved from the retired snapshots.ros.org (403) to packages.ros.org with the current ros.key; RViz 2D Nav Goal replaced by a /move_base_simple/goal publisher; headless launch copies with a map_type argument enabling the upstream (commented-out) random_forest generator; goal moved 0.5 m in y when it falls within 0.6 m of an obstacle (mockamap: (18, -0.5))"
image_size: 5.0 GB
build_minutes: 2
work_minutes: 40
date: "2026-12-21"
---

## Summary

EGO-Planner builds unchanged on ROS Noetic (one of the three platforms the README lists) with
`libarmadillo-dev` and runs CPU-only: the bundled simulator's `pcl_render_node` publishes a point cloud
without the optional CUDA depth renderer (`ENABLE_CUDA false` upstream, `local_sensing/CMakeLists.txt:8`),
so the GPU was not used. A headless script replaces the README's RViz workflow: it launches
`run_in_sim.launch` without RViz, sends the "2D Nav Goal" as a `/move_base_simple/goal` message 36 m
from the start, waits until the drone stops at the goal and measures the flight against the
ground-truth obstacle cloud. In three runs of three scenarios all 9 flights reached the goal without
collision. The mean planning time per replan was 0.25 ms (paper: 0.81 ms; "around 1 ms" in the README),
and flight time and length per flight were close to the paper's EGO-Planner row of Table III.
The result is `partial` because the paper's Table III maps, start/goal and obstacle densities are not
released (our scenarios are the repo's own simulator maps), the Fast-Planner and EWOK baselines of
Table III and the optimiser/ESDF variants of Tables I and II are not in this repository, and our energy
figure (a jerk integral from finite differences of the commanded acceleration) is not the paper's metric
and is about 1.9x the paper's value.

## Repository

- `src/planner/plan_manage`: FSM (`ego_replan_fsm.cpp`), `planner_manager.cpp` (`reboundReplan`, prints
  `total time:<s>,optimize:<s>,refine:<s>` after every successful replan, line 267), trajectory server,
  launch files (`run_in_sim.launch`, `simple_run.launch`, `advanced_param.xml`, `simulator.xml`).
- `src/planner/bspline_opt` (rebound optimisation and refinement with LBFGS-Lite), `path_searching` (A*),
  `plan_env` (occupancy grid, 0.1 m, inflation 0.099 m), `traj_utils`.
- `src/uav_simulator`: SO(3) quadrotor + controller, `mockamap` (default Perlin-noise map, seed 127),
  `map_generator/random_forest` (pillars and rings; commented out with CDATA in `simulator.xml`, seeded from
  `std::random_device`, so each run gives a new map), `local_sensing`, `waypoint_generator`, RViz plugins.
- `modified_realsense2_camera.zip`: the modified RealSense driver for the real drone (hardware; not used).
- No tests, no recorded data, no evaluation scripts.

## Steps

1. Paper from arXiv 2008.08835, text extracted with `pdftotext`. Target: Table III ("Planners Comparison",
   each planner run ten times over different obstacle densities "from the same starts to ends"), EGO-Planner
   row: t = 24.38 s, length 42.24 m, energy 196.64, t_plan = 0.81 ms (no ESDF). Tables I and II compare
   BB / T-NEWTON / L-BFGS and ESDF-based variants, none of which is in the repo; Fast-Planner and EWOK
   (Table III baselines) are separate repositories. The paper does not give the maps, densities, start or
   goal of Table III, nor the CPU.
2. Pass criterion, fixed in `docker/run_demo.sh` before the first run: every trial reaches the goal
   (within 0.5 m, speed < 0.1 m/s) with a minimum clearance of the flown path to the ground-truth cloud of at
   least 0.1 m (one map voxel), and the mean planning time over all replans is at most 1.62 ms (2x the
   paper's 0.81 ms). Flight time, length and energy are reported beside Table III but not part of the
   criterion, since the maps differ.
3. Dockerfile on `osrf/ros:noetic-desktop-full`. First build failed at `apt-get update`:
   `E: Failed to fetch http://snapshots.ros.org/noetic/final/ubuntu/dists/focal/InRelease 403 Forbidden`
   (first build log). Fixed by removing the snapshots list and adding packages.ros.org with the current
   `ros.key`. Second build: `catkin_make -DCMAKE_BUILD_TYPE=Release -j3` succeeded in under 2 minutes with
   only CMake policy warnings. No `-march=native` in the CMake files.
4. Headless launch: `docker/launch/ego_headless.launch` is `run_in_sim.launch` (flight_type 1, max_vel 2.0,
   max_acc 3.0, planning horizon 7.5 m, map 40 x 40 x 3 m) with the simulator include pointed to
   `docker/launch/simulator_headless.xml`, which is `simulator.xml` with `if=` conditions so either mockamap
   (upstream default) or the random_forest generator (upstream parameters; `p_num`/`c_num` as arguments)
   runs. `docker/monitor.py` waits for odometry and the global cloud, sends the goal (18, 0, 1) from the
   start (-18, 0, 0), records `/visual_slam/odom` and `/planning/pos_cmd`, and parses the `total time:` lines.
   If the goal lies within 0.6 m of an obstacle it is moved in 0.5 m steps along y (mockamap: (18, -0.5)).
5. Pre-check (mockamap only): PASS, 23.34 s, 39.05 m, 28 replans at 0.366 ms mean.
6. Full demo three times (runs 1 and 2, and run 3 after a cosmetic change in `monitor.py` (file read with a
   context manager) and rebuild), every container with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`.
   No "emergency stop", "drone is in obstacle" or "Solver error" message in any launch log (grep count 0).

## Result

Run 3 (demo output, final image):

```
[demo] t1_mockamap: map 575999 points, start (-18.0, 0.0), goal sent (18.0, -0.5, 1.0)
[trial] t1_mockamap PASS reached=True time=22.02 s length=37.73 m energy=469.3 vmax=2.37 m/s min_clearance=0.16 m collision=False plan_time: n=35 mean=0.412 median=0.300 max=1.400 ms
[demo] t2_forest_200_200: map 309891 points, start (-18.0, 0.0), goal sent (18.0, 0.0, 1.0)
[trial] t2_forest_200_200 PASS reached=True time=22.35 s length=36.39 m energy=217.8 vmax=2.31 m/s min_clearance=0.25 m collision=False plan_time: n=25 mean=0.147 median=0.099 max=0.477 ms
[demo] t3_forest_800_0: map 540452 points, start (-18.0, 0.0), goal sent (18.0, 0.0, 1.0)
[trial] t3_forest_800_0 PASS reached=True time=24.05 s length=40.17 m energy=414.0 vmax=2.38 m/s min_clearance=0.26 m collision=False plan_time: n=27 mean=0.189 median=0.115 max=1.100 ms
[demo] mean over 3 trials: time=22.81 s length=38.10 m energy=367.0 (paper Table III EGO-Planner: 24.38 s, 42.24 m, 196.64)
[demo] planning time over all 87 replans: mean 0.267 ms (paper Table III: 0.81 ms; threshold 1.62 ms)
[demo] RESULT: PASS (3/3 trials reached the goal collision-free, mean t_plan 0.267 ms)
```

All runs (from the `trials.txt` file of each run):

| Run | Scenario | Time (s) | Length (m) | Energy | Min clearance (m) | Replans | t_plan mean / max (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 1 | mockamap | 24.85 | 40.57 | 748.3 | 0.16 | 31 | 0.370 / 1.600 |
| 1 | forest 200+200 | 22.21 | 37.01 | 243.2 | 0.21 | 25 | 0.159 / 0.900 |
| 1 | forest 800 | 23.75 | 38.06 | 331.2 | 0.11 | 28 | 0.195 / 1.400 |
| 2 | mockamap | 23.14 | 38.51 | 383.3 | 0.12 | 40 | 0.303 / 1.700 |
| 2 | forest 200+200 | 22.75 | 37.51 | 313.8 | 0.18 | 25 | 0.180 / 0.630 |
| 2 | forest 800 | 22.85 | 37.75 | 206.6 | 0.30 | 25 | 0.188 / 0.516 |
| 3 | mockamap | 22.02 | 37.73 | 469.3 | 0.16 | 35 | 0.412 / 1.400 |
| 3 | forest 200+200 | 22.35 | 36.39 | 217.8 | 0.25 | 25 | 0.147 / 0.477 |
| 3 | forest 800 | 24.05 | 40.17 | 414.0 | 0.26 | 27 | 0.189 / 1.100 |

Paper vs ours (Table III, EGO-Planner row; ours = mean of the 9 flights of runs 1-3):

| Metric | Paper (Table III) | Ours | Note |
| --- | --- | --- | --- |
| Flight time t (s) | 24.38 | 23.11 | different maps and start/goal |
| Length (m) | 42.24 | 38.19 | our start-goal distance is 36 m; paper's not stated |
| Energy | 196.64 | 369.7 | our metric: sum of squared jerk from finite differences of the commanded acceleration; not comparable |
| t_ESDF (ms) | / | / | no ESDF |
| t_plan (ms) | 0.81 | 0.251 (261 replans, max 1.70) | i7-11700KF, 3 CPUs; paper's CPU not stated |
| Collisions | - | 0 / 9 (min clearance 0.11 m) | |

Run 1 and run 2 each printed `[demo] RESULT: PASS (3/3 trials ...)` with mean t_plan 0.249 ms and
0.237 ms.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJU-FAST-Lab__ego-planner.git
cd ZJU-FAST-Lab__ego-planner
docker build --progress=plain -t osrr/zju-fast-lab__ego-planner:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
    osrr/zju-fast-lab__ego-planner:demo
# keep the logs, trajectories (CSV) and planning times:
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e OUT=/out -v <dir>:/out \
    osrr/zju-fast-lab__ego-planner:demo
# other scenarios: -e SCENARIOS="mockamap forest:400:100" -e GOAL_X=18 -e GOAL_Y=0 -e TIMEOUT=120
```

## Limitations / notes

- Only the EGO-Planner part of Table III could be run; Fast-Planner and EWOK (the ESDF baselines that are the
  point of the comparison) live in other repositories, and Tables I/II need solver and ESDF variants that are
  not in this code. Fig. 7's density sweep cannot be matched because the densities are not given numerically
  in the text; our forest densities (200 pillars + 200 rings, and 800 pillars on 1600 m2, i.e. 0.125 and
  0.5 pillars/m2) are our choice.
- The random_forest maps are seeded from `std::random_device`, so forest trials differ between runs; mockamap
  is deterministic (seed 127) but the flights still vary slightly (timing-coupled simulation).
- Planning time is the planner's own `total time` print (init + rebound optimisation + refinement) per
  successful replan; it is lower than the paper's, which may reflect a faster CPU (not confirmed: the paper
  does not name its CPU).
- The odometry speed exceeds max_vel 2.0 m/s by up to 0.6 m/s (vmax column of the trial lines), presumably
  controller tracking overshoot in the simulator; not investigated.
- The collision threshold (0.1 m clearance from the 0.1 m point cloud of obstacle voxels) treats the drone
  as a point, as the planner does (inflation 0.099 m). The closest approach was 0.11 m (run 1, forest 800).
- GPU: not needed. The optional CUDA depth renderer (`ENABLE_CUDA true` plus a `-gencode` edit in
  `local_sensing/CMakeLists.txt`) was not built, since that would require editing an upstream file; the CPU
  path is the upstream default.
- Builds used `catkin_make -j3`; every container ran with `--cpus=3`.

## Reviewer note (2026-12-21)

Checked: the demo output of runs 1–3 each prints `[demo] RESULT: PASS (3/3 trials reached the goal collision-free …)`, with mean flight time 23.60 / 22.91 / 22.81 s, length 38.55 / 37.92 / 38.10 m and mean planning time 0.249 / 0.237 / 0.267 ms over 84 / 90 / 87 replans (261 in total; the overall means of 23.11 s and 38.19 m in the result line follow from these).

The result stays `partial`: the planner works as described and is fast, but the Table III maps, densities and start/goal are not released, so the flights run on the repo's own simulator maps with forest densities chosen by the agent and regenerated each run. The comparison is indicative only. The energy metric is our own and not comparable. The Fast-Planner and EWOK baselines and Tables I–II are not runnable from this repo.
