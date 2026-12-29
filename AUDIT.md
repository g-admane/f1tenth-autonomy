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
- The node reads `/scan` and `/ego_racecar/odom`, evaluates a ±12 degree forward sector, and computes a stopping distance and time to collision from the current speed.
- Defaults: maximum deceleration 9.51 m/s², reaction time 0.05 s, minimum stop distance 0.60 m, slow-zone gap 0.60 m, TTC stop threshold 0.15 s, TTC slow threshold 0.40 s, speed range 0.40 to 4.00 m/s.
- Added an optional map filter: predict the LiDAR scan from the original track map, pair scan and odom by header timestamp, and treat only ranges shorter than the prediction as unmapped obstacles. Residual threshold 0.20 m, minimum three adjacent beams.
- The node publishes `/safety/speed_limit`, `/safety/front_clearance`, `/safety/unknown_clearance`, `/safety/stop_distance`, and `/safety/time_to_collision`.
- The controller caps its requested speed and can require fresh safety messages, stopping if they disappear.
- The earlier fixed-threshold and adaptive front-cone versions are preserved as ablations. The map filter can be disabled with `use_map_filter:=false`.
- Added `run_safety.sh`, `run_safety_viz.sh`, `run_safety_front_cone.sh`, `run_safety_front_cone_viz.sh`, and the static-obstacle test scripts.
- Added a two-agent launch mode with an opponent Pure Pursuit controller, plus the moving-opponent test scripts and RViz odometry arrow.
- Added a localization-error injection node that biases only the safety odometry, plus an offline pose-error sweep and heatmap.
- Added an obstacle test map and its generation script. The map is derived from the GPL Nürburgring map.
- Extended `analyze_bag.py` to report safety interventions, stops, front clearance, TTC, and stopping-distance range.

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

Six safety-map runs were recorded: fixed, adaptive front-cone, and map-aware policies, each on the clean track and on the static-obstacle test map. The obstacle is a 0.8 m square at the 100 m point of the raceline. The simulator loads the obstacle map; the safety node uses the original map as its prior. A seventh run used a cooperative moving opponent, an eighth used a braking opponent, and a ninth used a lateral cut-in opponent.

| Run | Lap time | Collisions | Safety interventions | Min raw front clearance | Min unknown clearance | Min TTC |
|---|---:|---:|---:|---:|---:|---:|
| Baseline, safety off | 116.5 s | 0 | 0 | n/a | n/a | n/a |
| Fixed thresholds, clean | 117.1 s | 0 | 394 samples (6.4%) | 1.13 m | n/a | n/a |
| Adaptive front-cone, clean | 117.0 s | 0 | 216 samples (3.5%) | 1.14 m | n/a | 0.34 s |
| Map-aware, clean | 116.5 s | 0 | 0 | 1.14 m | n/a | n/a |
| Fixed thresholds, obstacle | no lap | 0 | 628 samples | 0.49 m | n/a | n/a |
| Adaptive front-cone, obstacle | no lap | 0 | 428 samples | 0.48 m | n/a | 0.31 s |
| Map-aware, obstacle | no lap | 0 | 308 samples | 0.48 m | 0.48 m | 0.32 s |
| Map-aware, moving opponent | no lap | 0 | 1860 samples | 0.80 m | 0.80 m | 0.33 s |
| Map-aware, braking opponent | no lap | 0 | 3035 samples | 0.49 m | 0.49 m | 0.33 s |
| Map-aware, cut-in opponent | no lap | 0 | 1691 samples | 0.65 m | 0.65 m | 0.32 s |

The map-aware clean lap matched the baseline at 116.5 s and issued zero safety interventions because no unmapped objects were present. The front-cone versions intervened on track walls; that is exactly the false-positive problem the map prior removes.

The adaptive front-cone clean lap cost about 0.5 s and cut interventions by about 45% versus fixed thresholds. The map-aware clean lap removed those interventions entirely. Its stopping-distance floor is 0.60 m and the speed-dependent maximum is 1.04 m at full speed.

The map-aware obstacle test stopped at 29.4 s with 0.48 m clearance and no collision. The car did not complete the lap because the obstacle remains in the path.

The moving-opponent test used a second F1TENTH agent following the same raceline at 30% speed, starting at the 40 m point. The ego caught it at 25.1 s. The safety layer slowed the ego from 4.0 m/s to about 2.2 m/s and kept a minimum center distance of 1.09 m, a minimum front clearance of 0.80 m, and a minimum TTC of 0.33 s. There was no collision. The ego did not complete the lap because it stayed behind the opponent. This proves detection and following, not a moving-object stop: the opponent kept moving, so the safety limit converged to a following speed instead of zero.

The braking-opponent test used the same two-agent setup, but the opponent braked at 18.0 s and held position. The ego first intervened at 20.8 s and stopped at 21.1 s. Its minimum front clearance was 0.49 m, its minimum center-to-center distance to the opponent was 0.78 m, and its minimum TTC was 0.33 s. There was no collision. The ego remained stopped for the rest of the recording. This is the non-cooperative moving-object stop proof: when the moving object stopped, the ego stopped instead of following it.

The cut-in test used an offset raceline that is 0.35 m to the right from 35 m to 40 m and merges back to the main line by 45 m. The opponent follows a 1.2 m/s cut-in path. The ego first intervened at 12.8 s, slowed below 1.0 m/s, and followed with a minimum front clearance of 0.65 m and a minimum center-to-center distance of 0.94 m. There was no collision. It did not complete the lap because it stayed behind the merge. The cut-in test proves that an unmapped car entering laterally is detected. It does not prove a moving-object stop because the opponent kept moving; the braking test supplies that result.

Safety outputs are in `results/safety_clean_analysis/`, `results/safety_obstacle_analysis/`, `results/moving_obstacle_analysis/`, `results/braking_opponent_analysis/`, `results/cutin_opponent_analysis/`, `results/localization_error_analysis/`, `results/localization_error_sweep/`, `results/safety_fixed_*`, and `results/safety_adaptive_*`.

A subtle implementation detail: the first map-aware clean run produced three false SLOW samples because it paired the latest odom pose with a slightly older scan. Matching scan and odom by header timestamp removed the false positives. This is recorded here because the exact comparison matters for map-residual safety.

### What the safety layer does not prove

- It does not prove collision avoidance under sensor noise, latency, localization error, or moving obstacles.
- The map filter assumes an accurate prior map and accurate localization. The baseline uses simulator odometry; the localization test is a controlled pose bias, not AMCL.
- An obstacle already present in the prior map is treated as known geometry; lane semantics is future work.
- The moving-opponent test is cooperative; the braking test is non-cooperative; the cut-in opponent enters laterally but still follows a scripted path.
- The ego still follows a precomputed raceline. The controllers (Pure Pursuit, Stanley, and MPPI) track that path; none of them plans a new path, passes the opponent, or optimizes lap time online.
- The speed profile is fixed, not optimized during the lap.
- It uses a simple kinematic stopping-distance model and TTC, not a formal safety case.
- A path-aware corridor was prototyped but not shipped because walls close to the raceline contaminated the corridor; the map prior proved more reliable.

### Localization-error sensitivity

The map-prior filter compares the live scan with a scan predicted at the safety node's pose. To test that assumption, the controller keeps the true odometry while the safety node receives a copy with a controlled body-frame pose bias.

The offline sweep used 35 lateral/yaw combinations and 1183 sampled scans from a full clean lap. The nominal 0/0 case had zero interventions. The worst case had 44/1183 false SLOW frames (3.7%) and zero STOP frames. No false STOP appeared at the maximum tested error of 0.3 m lateral and 0.1 rad yaw.

A full ROS lap with 0.2 m lateral error produced 187 false SLOW samples (3.2%), zero false STOP samples, no collision, and a 116.88 s lap. The minimum unknown clearance was 1.14 m and the minimum speed limit was 3.00 m/s.

This is a controlled pose-bias test, not an AMCL or SLAM evaluation. It shows the map prior is robust enough to avoid false stops under moderate bias but is sensitive to false slowdowns. Localization-error behavior remains a limitation.

Safety outputs are in `results/localization_error_sweep/` and `results/localization_error_analysis/`.

### Controller comparison

The same raceline, fixed speed profile, map-aware safety layer, and start pose were used for all three controllers.

| Controller | Lap time | Max cross-track | Mean cross-track | Collision | Safety interventions |
|---|---:|---:|---:|---:|---:|
| Pure Pursuit | 116.5 s | 0.135 m | 0.056 m | no | 0 |
| Stanley | 117.8 s | 0.341 m | 0.109 m | no | 0 |
| MPPI (96 samples, 10 steps, Pure Pursuit prior) | 116.5 s | 0.111 m | 0.050 m | no | 0 |

MPPI matched Pure Pursuit on lap time and had lower cross-track error. Stanley was slower and less accurate on this track. The MPPI implementation is a sampling path tracker with a fixed speed profile; it is not a minimum-lap-time racing planner.

These runs used the map-aware safety layer; all had zero safety interventions and no collision. The speed profile was fixed, so the comparison measures path tracking rather than lap-time optimization.

Controller outputs are in `results/controller_stanley_analysis/`, `results/controller_mppi_analysis/`, and `results/controller_comparison.png`.

## Current test status

```bash
cd sim_ws
source ../env.sh
colcon test --packages-select my_racing_controller
colcon test-result --verbose
```

The package test suite reports **18 passed, 1 skipped**. The skipped test is the default `ament_copyright` template test, which is skipped because the package does not yet have per-file copyright headers. The implemented tests cover:

- raceline shape and length;
- map/free-space consistency for all raceline points;
- steering direction for straight, left, and right targets;
- front-sector selection, stopping distance, TTC mapping, and map-residual obstacle filtering;
- flake8 lint;
- PEP 257 docstring checks.

## Remaining risks

- The bridge emits FastRTPS shared-memory warnings in this sandbox (`/dev/shm` access is restricted) and falls back to UDP. The run still functions; this is an environment limitation, not a control failure.
- Gym 0.26.2 and NumPy 1.26.4 are older than current releases and emit warnings. They are required by the current F1TENTH Gym version.
- `run_baseline.sh` currently assumes a prebuilt workspace. A fresh clone needs one `colcon build` first.
- The bridge's upstream parameter declarations produce deprecation warnings on ROS 2 Jazzy. This is a good future upstream cleanup.
- The custom stack under `ros2_ws` is still an architecturally inconsistent archive. Keep it out of the active path until it is rebuilt or removed.
- The map-aware safety layer assumes an accurate prior map and localization. The moving, braking, and cut-in scenarios are tested only in simulation, and there is no lane-semantics layer for obstacles already present in the prior map. The controller comparison is path tracking at fixed speed, not online racing.

## Recommended next steps

1. Build the online racing planner: optimize path and speed, handle opponents, and keep the safety layer as a constraint.
2. Publish simulated time and lap status, then compare controllers over multiple seeds with fixed metrics.
3. Add a second controller (Stanley or MPC) and compare lap time, collisions, cross-track error, and latency.
4. Add AMCL and a localization pipeline after the odometry baseline stays clean.
5. Add a short demo video and a CI workflow.
6. Propose the collision and clean-shutdown patches upstream, then open a small Nav2 or F1TENTH issue and PR.
7. Keep the repository active with issues, pull requests, and additional benchmarks.
