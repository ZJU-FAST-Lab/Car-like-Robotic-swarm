---
venue: IROS
year: 2023
repo: ZJU-FAST-Lab__Car-like-Robotic-swarm
url: https://github.com/ZJU-FAST-Lab/Car-like-Robotic-swarm
commit: eabbf7c
paper: Decentralized Planning for Car-Like Robotic Swarm in Cluttered Environments
languages: C++ (+ one Python node)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_batch.sh, docker/ablation.patch, docker/carswarm/ (scenes.py, make_launch.py, sim_clock.py, random_map.py, run_trial.py, evaluate.py)
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "synthetic: the released map (23 obstacles) and our own random fields of 48 boxes, as the CARLA scene of the paper is not released"
demo: "swarm.launch scene without RViz (8 cars, 6 m/s), goal trigger from a script, independent check of the full car rectangles against each other and the obstacles; PASS/FAIL"
run_command: "docker build -t osrr/zju-fast-lab__car-like-robotic-swarm:demo . && docker run --rm osrr/zju-fast-lab__car-like-robotic-swarm:demo"
result: partial
result_detail: "Released scene, 8 cars at 6 m/s: 9 of 10 trials collision-free (paper, case II in CARLA: 10/10), demo PASS; on our random fields of 48 boxes 9/10, 8/10 and 3/10 for cases I, II, III at 6 m/s (paper 10/10/10) and 5/10 for case III at 8 m/s (paper 10/10), where the ablation shows no clear benefit (no TG 5, no SP 4, neither 4; paper 4, 8, 3), so the planned criterion FAILS; case III on the released map, added afterwards: 10/10; planning averages 33 ms (paper 24 ms) on a shared 2-CPU container"
fixes: "libompl-dev and libgoogle-glog-dev added; messages generated before the build (missing dependency); headless launch file made from the upstream ones; RViz click replaced by a script; simulated time at 0.25x real time for 2 CPUs; search speed limit set together with the optimizer limit; switches for the ablation in a second binary; packages.ros.org instead of snapshots.ros.org"
image_size: 4.71 GB
build_minutes: 5
work_minutes: 90
date: "2026-12-23"
---

## Summary

The planner builds on ROS Noetic and runs headless without changes to its source. In the scene of its own launch file, 8 cars cross at 6 m/s and 9 of 10 trials are free of collisions, close to the paper's 10 of 10 for the same layout in CARLA.

The result is **partial**, because the criterion written before the first run has three parts and two of them fail:

- On our random fields of 48 boxes, the case with cars from four sides (case III) is collision-free in only 3 of 10 trials at 6 m/s and 5 of 10 at 8 m/s. The paper has 10 of 10 for both.
- In that case at 8 m/s, removing topology guidance, speed planning or both makes no clear difference (5, 4 and 4 of 10, against 5 for the full method).

The obstacle field matters: case III on the released map, run afterwards, is collision-free in 10 of 10 trials. The paper's CARLA scene is not released, so we cannot tell whether our fields are harder than it.

## Repository

- One branch, one commit, 17 issues (all read). Packages: `traj_planner`, `mapping`, `swarm_bridge` and the simulators.
- The README says that the CARLA map was replaced by a simple environment and the MPC controller removed. The simulator puts each car exactly on its planned trajectory, so tracking errors do not exist here.
- `swarm.launch` is the paper's case II (4 + 4 cars from two sides) with 23 obstacles instead of 48, at 6 m/s.

What can be compared:

| Paper | In the released code | Here |
| --- | --- | --- |
| Table I, planning times | the planner prints all of them except `t_opt` of the older strategy | compared, indicative only |
| Fig. 10, full method, cases I to III | case II only, on another map | compared on the released map and on our fields |
| Fig. 10, ablations | no switches | small patch, second binary; case III at 8 m/s only |
| Fig. 10 at 10 m/s, other ablation cells | - | not run |
| Real cars | - | not testable |

## Steps

1. Read the paper (arXiv 2210.05863v2); Table I and Fig. 10 were read from the page image.
2. **Metric and criterion, written before the first run** and not changed afterwards. A trial is collision-free if no two car rectangles (4.80 m x 2.10 m) overlap and no obstacle point is inside a car, checked every 0.02 s from the trigger to the end. "Arrived" means within 1.0 m of the goal at less than 0.3 m/s within 90 s. Ten trials per batch.
   - C1, released scene at 6 m/s (trial 0 with the released goals, trials 1-9 with goals permuted within each side): at least 9/10 collision-free and all arrived.
   - C2, 48 random boxes, cases I, II and III at 6 m/s: at least 8/10 collision-free in each.
   - C3, case III at 8 m/s: at least 8/10 with the full method, and at least 3 trials more than without TG and SP.
   - PASS needs all three. Planning times and dynamic limits are reported only.
3. Build. Issues 4, 6 and 17 describe the two problems: `ompl` and `glog` are not named in the README, and `kinematics_simulator` does not declare that it needs its generated message headers. A clean `catkin_make -DCMAKE_BUILD_TYPE=Release` stops at `kinematics_simulator/MincoTraj.h` every time (3 of 3 runs with `-j2`, 1 of 1 with `-j1`). The Dockerfile installs the libraries and generates the messages first. One line at the end of its `CMakeLists.txt`, similar to the one proposed in issue 4, is also enough: with `add_dependencies(kinematics_simulator_node ${${PROJECT_NAME}_EXPORTED_TARGETS})`, a clean `-j2` build ends without errors.
4. Headless run. `make_launch.py` writes a launch file from the upstream ones without RViz. A dump of both (`roslaunch --dump-params`) shows the same value for every parameter of the planners, the lidar and the car simulators; the parameters of the map generator are left out, because its script reads them from another namespace and uses its defaults in both cases. The repository has no second set of parameters for denser scenes. The planners ignore the position of the click and use their goal parameters, so an empty goal message is enough.
5. Simulated time. The container has 2 CPUs and the paper used an 8-core i7-10700, so `/clock` runs at 0.25x real time. This was fixed after one smoke test (trial 50, not in the batches). All timers of the nodes use ROS time and the real clock is only used to print durations. One limit changes its meaning: the 1000 ms limit of the path search is also in ROS time, so it allows 4 s of real time. It was reached at most once per batch in the batches checked.
6. The evaluation uses only the recorded poses. The car rectangle and its centre (1.3864 m in front of the rear axle) are the ones of the planner without its safety margins. Its distance functions agree with `shapely` on 3000 random pairs of rectangles.
7. The batches: 80 trials with the first image. The final image differs only in the extra options of step 8; the full method runs the unmodified binary in both.
8. Two exploratory batches after the results were known, without a criterion: case III on the released map (starts moved by up to 0.5 m), and guidance over the paper's 6 m instead of the 20 nodes in the code.

## Result

Default demo with the final image:

```
trial                     free  car-car  car-obs arrived  time_s   len_m   vmax    acc  acc99    cur  cur99   jump  over   rtf
released_full_v6_t00       yes    0.864    0.439     8/8   29.24   102.1   6.04   4.37   3.23  0.389  0.291  0.103     0  0.25
[demo] RESULT: PASS
```

Collision-free trials out of 10:

| Batch | Paper, Fig. 10 | Here | Here, also all arrived | Criterion |
| --- | --- | --- | --- | --- |
| Released map, case II layout, 6 m/s | 10 (CARLA) | 9 | 9 | C1 PASS |
| 48 random boxes, case I, 6 m/s | 10 | 9 | 8 | C2, this case met |
| 48 random boxes, case II, 6 m/s | 10 | 8 | 8 | C2, this case met |
| 48 random boxes, case III, 6 m/s | 10 | **3** | 2 | **C2 FAIL** |
| 48 random boxes, case III, 8 m/s, full | 10 | **5** | 4 | **C3 FAIL** |
| same, without TG | 4 | 5 | 5 | reported |
| same, without SP | 8 | 4 | 3 | reported |
| same, without both | 3 | 4 | 4 | C3 needs full - this >= 3; it is 1 |
| Exploratory: released map, case III, 6 m/s | 10 (CARLA) | 10 | 10 | - |
| Exploratory: 48 boxes, case III, 8 m/s, guidance over 6 m | 10 | 4 | 4 | - |

With 10 trials per cell, differences of one or two trials mean nothing. The paper's 10 against 3 is a clear difference; our 5 against 4 is not.

Planning times in ms, average (maximum). The host was shared with other jobs and the CPU limit pauses the container at times, so the maxima in particular are not the planner's own:

| | Path search | Speed search | Optimization | Total |
| --- | --- | --- | --- | --- |
| Paper, Table I | 7.4 (25.8) | 0.30 (4.0) | 16.3 (47.4) | about 24, text: < 30 (< 100) |
| Released map, 10 trials | 9.1 (122.6) | 0.41 (59.5) | 24.0 (467.9) | 33.5 (482.0) |
| Released map, trial 0 at 0.1x real time | 6.9 (46.5) | 0.17 (1.6) | 24.9 (196.2) | 32.0 (206.0) |
| 48 boxes, case III, 6 m/s | 141.8 (4051) | 0.37 (80.9) | 28.5 (1088) | 170.7 (4053) |

- On the released map the averages have the same order as in the paper, and the median total is 22 ms. The driving corridors take another 12 ms on average on the released map; neither the paper's table nor our total includes them.
- In case III on the 48-box fields the average path search is much longer than in the paper.

Limits (released map): the maximum speed is 6.04 m/s for a limit of 6. The 99th percentile of the tangential acceleration is 3.0 m/s2 for a limit of 3, with peaks up to 4.9. The 99th percentile of the curvature is at most 0.295 1/m for a limit of 0.3, with peaks up to 0.62. The limits are penalties in the optimizer, not hard constraints.

### Why cars collide

Confirmed in the logs and the code:

- **There is no fallback when planning fails.** If the path or speed search finds nothing, `replan_fsm.cpp` waits and tries again while the car keeps driving on its old trajectory; there is no braking. In the only failure on the released map (trial 7), cars 3 and 7 drive towards each other along x = 35 m. Both have 8 failed speed searches in a row in the last 2.3 s and then meet head-on. In case II trials 0 and 4, cars reach an obstacle after 6 failed speed searches (then one last-moment plan) and after 5 failed path searches.
- **The optimizer's result is not checked.** `OptimizeTrajectory` reports success whatever the final cost is; a test for a cost above 50000 is commented out (`traj_optimizer.cpp:149`), and the new trajectory is checked for collisions only after it has been sent (every 0.01 s, first two thirds of the trajectory). A predicted collision then starts another planning, while the car follows the trajectory it has. The commented limit alone would not catch most of these cases. In many of the other collisions every replanning in the last 2 s counts as a success, with final costs of 10,000 to 100,000 (3,000 to 4,000 in a free stretch). Issue 15 reports the same kind of collision.

Observed, cause not proved:

- In case III at 8 m/s the path search fails in 259 of 2779 attempts with topology guidance and in 15 of 1566 without it. In the code the guidance acts on the first 20 nodes (the author confirms this number in issue 14). The steps between nodes are 0.45 or 0.9 m long (0.3 or 0.6 m for the first), so this is about 9 to 18 m, while the paper gives S = 6 m. The distance condition D = 1.5 m is not in the code under any name. Does the longer range cause the failures? Shortening it to 7 nodes did not improve the collision count (4/10).
- Some cars stop for good because the path search fails every time (for example case I, trial 5, car 3).
- Are our fields harder than the CARLA scene? They have the paper's number of obstacles and area, but box size (2.5 m), spacing (at least 7 m between centres) and placement are our estimates from Fig. 9.

In the last exploratory batch the planner of car 0 crashed during trial 6 (`std::out_of_range`, index 3998 of a vector of 3952), so that trial is less reliable. The S-T graph lookups with `.at()` in `KinoAstar::searchTime` are a likely place; this was not confirmed. No node died in the 80 planned trials. The planners print `boost::lock_error` when they are shut down, after the trial has ended.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJU-FAST-Lab__Car-like-Robotic-swarm.git
cd ZJU-FAST-Lab__Car-like-Robotic-swarm
docker build -t osrr/zju-fast-lab__car-like-robotic-swarm:demo .
# demo, about 3 minutes
docker run --rm osrr/zju-fast-lab__car-like-robotic-swarm:demo
# one batch of 10 trials, about 23 minutes; <out> must be writable for user id 1000
docker run --rm -v <out>:/out \
  osrr/zju-fast-lab__car-like-robotic-swarm:demo /ws/docker/run_batch.sh case3 full 8 0 9
```

Scenes: `released`, `case1`, `case2`, `case3`, `case3r`. Planners: `full`, `no_tg`, `no_sp`, `none`, `tg6`. The seeds are fixed in `docker/carswarm/scenes.py`, but runs differ because the nodes are asynchronous.

## Limitations / notes

- Containers ran with `--cpus=2` and builds with 2 jobs, one container at a time, without GPU.
- With simulated time at 0.25x, a planning of 100 ms uses only 25 ms of the 100 ms budget. This favours the planner compared with a real-time run on the same 2 CPUs. It was not run in real time.
- The simulated lidar sees only the obstacles, not the other cars, so the removal of other cars from the point cloud is not tested.
- Ablation: "no TG" skips the guidance test, and "no SP" takes the bang-bang profile even if it collides. Both are our reading of the paper's text.
- The maximum speed of the path and speed search is a constant (6.0) in `advanced_param.xml`. For 8 m/s it was set together with the optimizer's limit.
- `replan_fsm.cpp` has a misplaced bracket in the "reach end" test (`abs(cur_yaw_ - end_pt_(2) < 0.15 && ...)`). Position and speed are checked as intended; only the yaw test is one-sided, so a yaw error below -0.15 rad is accepted. This happens for 30 of the 80 cars on the released map (error up to 0.26 rad), when they are already within 0.5 m of the goal and slower than 0.2 m/s. We see no effect on the collision counts.

## Reviewer note (2026-12-23)

- **Collisions counted again** from the recorded poses with a separate script (own overlap test of the car rectangles, every 0.02 s for case III at 6 m/s and every 0.04 s for the other batches): the same number of collision-free trials in all ten batches (9, 9, 8, 3, 5, 5, 4, 4, 10 and 4 of 10).
- **The result of case III at 6 m/s depends little on the margin.** Two of its seven failures are touches of 1 to 2 cm (trials 1 and 5). Without them it would be 5/10, still below the limit of 8/10. The other five overlap by 0.16 to 1.3 m.
- The boxes of the random fields are at least 10 m from every start and goal, so no trial is impossible from the beginning.
- **Read in the source:** the cost test in `traj_optimizer.cpp` is commented out, and after a failed search `replan_fsm.cpp` waits and tries again without sending a new or a braking trajectory. The state `EMERGENCY_STOP` appears only in the enum and in the list of state names.
- The criterion file dates from before the first run (06:19, first trial 06:32); the lines added later are marked as such.
- In trial 9 of case III (6 m/s) one car jumps by 3.6 m between two samples. The cause was not looked for; the trial counts as collision-free, but two cars did not arrive.
- The result stays **partial**: the released scene agrees with the paper, the harder case on our own fields does not, and the paper's CARLA scene is not available to tell why.
