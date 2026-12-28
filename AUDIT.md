# Audit and baseline report

Date: 2026-12-25

This report records what was wrong with the original project, what was changed, and what the first verified baseline actually proves.

## Scope

The audit covered the copied project at `robotics/f1tenth-autonomy`:

- `sim_ws`: F1TENTH Gym, the ROS 2 gym bridge, and `my_racing_controller`.
- `ros2_ws`: the older custom Nürburgring simulator, Nav2/AMCL launch, and Stanley controller.
- The standalone prototype scripts under `experiments/`.

The original `/home/gaurav/sim_ws` and `/home/gaurav/ros2_ws` workspaces were not modified.

## Root causes found

### 1. The old Nürburgring stack used two different worlds

`my_autonomous_driving/simulator_node.py` generates a small synthetic oval with a chicane. It does not load the Nürburgring map. The Nav2/AMCL launch in the same package loads `Nuerburgring_map.yaml` and publishes the Nürburgring map.

That means AMCL was localizing on the Nürburgring map while the LiDAR was observing a different synthetic track. The resulting mismatch explains the reported localization drift, violent rotations, LiDAR-to-map disagreement, and wall escapes. This is a fundamental world-consistency bug, not a tuning problem.

The old controller also scaled the Nürburgring raceline by `0.02` to make it fit the small synthetic world. The map, raceline, LiDAR, and AMCL therefore did not share a coordinate system.

### 2. There was no usable F1TENTH raceline

`levine_raceline.csv` was empty. `goal_path.csv` contained seven points along a diagonal and was not a track-following path. The Nürburgring raceline existed only in the old custom stack.

### 3. The ROS topic contract was inconsistent

The bridge's `ego_namespace` is applied to odometry and the new collision topic, but the scan and drive topics remain global:

| Interface | Topic |
|---|---|
| Lookout / LiDAR | `/scan` |
| Drive command | `/drive` |
| Ego odometry | `/ego_racecar/odom` |
| Ego collision | `/ego_racecar/collision` |
| Tracked path | `/tracked_path` |
| Frames | `map`, `ego_racecar/base_link`, `ego_racecar/laser` |

The old controller expected `/amcl_pose`, while the handoff described a fallback to odometry. The first version of the new controller used `/ego_racecar/drive`, which was also wrong: the bridge listens on `/drive`. The car did not move until the command topic was corrected.

### 4. The Python environment was ambiguous

On this machine:

- `python3` resolves to Conda Python 3.14.
- ROS 2 Jazzy and the simulation dependencies are installed for `/usr/bin/python3` 3.12.
- The default `~/.ros` log directory is outside the workspace-write policy and is not writable by this session.

`env.sh` puts `/usr/bin` ahead of Conda, sources ROS 2, uses `/usr/bin/python3`, sets a project-local `ROS_HOME`, sets `ROS_DOMAIN_ID=42`, and puts the copied `f1tenth_gym` source ahead of the original editable install in `PYTHONPATH`.

### 5. The old controller had no stopping or measurement contract

The old pure-pursuit node had no parameter file, no closed-loop stop condition, no lap timing, no collision signal, and no objective metrics.

### 6. The repository was not a repository

There was no Git metadata, top-level README, license, analysis script, or test for the new behavior. The ROS package tests were unmodified templates.

## Changes made

### New F1TENTH baseline

- Replaced `my_racing_controller/pure_pursuit_node.py` with a parameterized controller that:
  - follows a closed raceline using `/ego_racecar/odom`;
  - uses speed-dependent lookahead;
  - takes speed targets from the raceline profile with a configurable scale;
  - detects one complete lap and commands zero speed;
  - publishes `/tracked_path` for visualization;
  - logs lap time and speed.
- Added `my_racing_controller/launch/nurburgring.launch.py` to start the bridge and controller headlessly, with an optional `use_rviz:=true` path for map server, robot model, and RViz.
- Added `scripts/run_baseline_viz.sh` and the RViz configuration `config/nurburgring.rviz`.
- Added `my_racing_controller/maps/Nuerburgring_map.yaml` and the map image from the old stack.
- Converted the semicolon-separated Nürburgring raceline into a clean `x,y,psi,kappa,vx` CSV.
- Added `env.sh` and `scripts/run_baseline.sh`.
- Added `scripts/analyze_bag.py` and `scripts/plot_trajectory.py`.
- Added tests that validate the raceline length, map/raceline consistency, and steering direction.
- Added a `COLCON_IGNORE` marker to `f1tenth_gym` so a normal full `colcon build` does not try to build the Python simulator library as a ROS package.
- Fixed package metadata placeholders and lint/docstring failures.

### LiDAR safety layer

- Added `safety_node` and pure `safety_logic` functions.
- The node reads `/scan`, evaluates a ±12 degree forward sector, and publishes `/safety/speed_limit` and `/safety/front_clearance`.
- Default thresholds are 1.50 m for slowing and 0.60 m for stopping, with a 0.40 to 4.00 m/s speed limit range.
- The controller caps its requested speed and can require fresh safety messages, stopping if they disappear.
- Added `run_safety.sh`, `run_safety_viz.sh`, and the static-obstacle test scripts.
- Added an obstacle test map and its generation script. The map is derived from the GPL Nürburgring map.
- Extended `analyze_bag.py` to report safety interventions, stops, and front clearance.

### Bridge patch

The upstream bridge did not publish collision state. A small local patch, `patches/0001-publish-ego-collision.patch`, adds:

- `std_msgs/Bool` publisher on `/ego_racecar/collision`;
- collision state copied from the simulation observation.

A second small patch, `patches/0002-bridge-clean-shutdown.patch`, handles Ctrl+C cleanly so shutdown does not produce misleading tracebacks.

The patches are separated so they can be proposed upstream once the project's use of them is stable.

### What remains intentionally untouched

- `ros2_ws` is still present as an archive of the older custom stack. It is not part of the F1TENTH baseline and should not be used for evidence of Nürburgring autonomy until its simulator and map are made consistent or removed.
- Upstream `f1tenth_gym` and `f1tenth_gym_ros` are third-party code. The local bridge changes are the separated collision and clean-shutdown patches.

## Baseline results

### Verification run

Command:

```bash
bash scripts/run_baseline.sh
```

The controller completed the Nürburgring lap and commanded zero speed at waypoint 2168. The bag analysis reported:

| Metric | Value |
|---|---:|
| Lap time | **116.5 s** |
| Collision samples | **0** |
| Collision seen | **false** |
| Distance traveled | **434.6 m** |
| Raceline length | **433.9 m** |
| Max speed | **4.0 m/s** |
| Mean speed | **3.6 m/s** |
| Max cross-track error | **0.135 m** |
| Mean cross-track error | **0.056 m** |
| P95 cross-track error | **0.098 m** |
| Odometry rate | **250 Hz** |
| Lap detected | **true** |

The baseline was run twice. The first run, before the final refactor, completed in 116.5 s with a maximum cross-track error of 0.130 m. The final run completed in 116.5 s with a maximum cross-track error of 0.135 m. Both had zero collision samples. The final run used the project's compact Nürburgring occupancy map, its matching raceline, and the F1TENTH vehicle model. No AMCL or Nav2 is active in this baseline; the controller uses simulation odometry, which is ground truth in this setup. That is intentional for the first closed-loop milestone.

The recorded trajectory is at `results/baseline_analysis/trajectory.png`. The JSON summary is at `results/baseline_analysis/metrics.json`. The first verification run is preserved as `results/baseline_analysis/metrics_run1.json`.

### What the result proves

- The map, raceline, F1TENTH simulator, bridge, and controller now share one coordinate system.
- The closed loop can complete a lap without collisions at a conservative speed.
- The command and odometry topics are correct.
- The controller has a working lap gate and stop condition.
- The project can be reproduced with a clean build and the local environment script.

### What it does not prove

- It does not prove localization from LiDAR, map, or AMCL.
- It does not prove safety under sensor noise, latency, or dynamic obstacles.
- It does not prove competitive lap times.
- It is one controller with one deterministic run, not yet a multi-controller or multi-seed benchmark.

### LiDAR safety results

Two safety runs were recorded. The clean-lap run compared the safety node against the baseline. The obstacle run used a test map with a 0.8 m obstacle at the 100 m point of the raceline.

| Run | Lap time | Collisions | Safety interventions | Min front clearance | Min speed limit |
|---|---:|---:|---:|---:|---:|
| Baseline, safety off | 116.5 s | 0 | 0 | n/a | n/a |
| Safety on, clean track | 117.1 s | 0 | 394 samples (6.4%) | 1.13 m | 2.52 m/s |
| Safety on, static obstacle | no lap | 0 | 628 samples | 0.49 m | 0.0 m/s |

The clean safety lap finished 0.6 s (0.5%) slower than the baseline. It did not issue a STOP. The obstacle test stopped at 29.6 s and stayed stopped; it did not complete the lap, as expected.

Safety outputs are in `results/safety_clean_analysis/` and `results/safety_obstacle_analysis/`.

### What the safety layer does not prove

- It does not prove collision avoidance under sensor noise, latency, or moving obstacles.
- It uses a fixed forward cone and fixed distances, so it is not a complete safety case.
- It does not compute a speed-dependent stopping distance or time to collision yet.

## Current test status

```bash
cd sim_ws
source ../env.sh
colcon test --packages-select my_racing_controller
colcon test-result --verbose
```

The package test suite reports **9 passed, 1 skipped**. The skipped test is the default `ament_copyright` template test, which is skipped because the package does not yet have per-file copyright headers. The implemented tests cover:

- raceline shape and length;
- map/free-space consistency for all raceline points;
- steering direction for straight, left, and right targets;
- front-sector selection and speed-limit mapping for the safety layer;
- flake8 lint;
- PEP 257 docstring checks.

## Remaining risks

- The bridge emits FastRTPS shared-memory warnings in this sandbox (`/dev/shm` access is restricted) and falls back to UDP. The run still functions; this is an environment limitation, not a control failure.
- Gym 0.26.2 and NumPy 1.26.4 are older than current releases and emit warnings. They are required by the current F1TENTH Gym version.
- `run_baseline.sh` currently assumes a prebuilt workspace. A fresh clone needs one `colcon build` first.
- The bridge's upstream parameter declarations produce deprecation warnings on ROS 2 Jazzy. This is a good future upstream cleanup.
- The custom stack under `ros2_ws` is still an architecturally inconsistent archive. Keep it out of the active path until it is rebuilt or removed.
- The safety layer uses fixed thresholds and a forward cone. It is not a substitute for a speed-dependent safety case or dynamic-obstacle handling.

## Recommended next steps

1. Upgrade the safety layer with speed-dependent stopping distance, time-to-collision, and moving-obstacle tests.
2. Publish simulated time and lap status, then compare controllers over multiple seeds with fixed metrics.
3. Add a second controller (Stanley or MPC) and compare lap time, collisions, cross-track error, and latency.
4. Add AMCL and a localization pipeline after the odometry baseline stays clean.
5. Add a short demo video and a CI workflow.
6. Propose the collision and clean-shutdown patches upstream, then open a small Nav2 or F1TENTH issue and PR.
7. Keep the repository active with issues, pull requests, and additional benchmarks.
