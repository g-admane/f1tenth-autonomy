# F1TENTH Nürburgring Autonomy

Author: [Gaurav](https://github.com/g-admane)

A ROS 2 Jazzy autonomous racing baseline that runs a compact Nürburgring map and raceline asset inside F1TENTH Gym, with an optional LiDAR safety layer. The current milestone is deliberately small: one stable closed loop, one lap, no collisions, measured performance, and an objective record of what happened.

New to ROS 2 or this project? Start with [START_HERE.md](START_HERE.md). It explains F1TENTH, ROS 2, the controller, the failures in the old version, and the exact commands to run the baseline.

The map is the Nürburgring GP/DTM circuit downscaled 1:10, with a roughly 434 m raceline. It is not the full 20.8 km Nordschleife.

![Recorded Nürburgring lap](results/baseline_analysis/trajectory.png)

## Baseline result

| Metric | Result |
|---|---:|
| Lap completed | **yes** |
| Lap time | **116.5 s** |
| Collision samples | **0** |
| Distance traveled | **434.6 m** |
| Raceline length | **433.9 m** |
| Max speed | **4.0 m/s** |
| Mean speed | **3.6 m/s** |
| Max cross-track error | **0.135 m** |
| Mean cross-track error | **0.056 m** |
| Odometry rate | **250 Hz** |

The baseline was run twice, including a repeat after the final refactor. Both runs completed with zero collision samples and lap times of 116.5 s. This run used the F1TENTH vehicle model with the Nürburgring occupancy map and raceline. It did not use AMCL or Nav2. The controller used simulation odometry, which is ground truth in this setup, so the result proves closed-loop path following and a working stop condition, not localization or perception.

The full analysis, including what was wrong with the old stack, is in [AUDIT.md](AUDIT.md).

## Live RViz view

The optional visualization starts a map server, a robot model, and RViz. In the 3D view, gray is free space, black is the track boundary, the thin green line is the raceline, the colored points are the LiDAR scan, and the small blue object is the car.

![Live RViz view](results/baseline_analysis/rviz_live_view.png)

The RViz process logs a GLSL shader warning on this machine (`active samplers with a different type refer to the same texture image unit`). The map still renders in the verified test. This is a known RViz/OpenGL issue, not a project failure.

## Map-referenced LiDAR safety layer

The optional safety node has two layers.

1. **Map-prior check.** It predicts what the LiDAR should see from the original track map and compares that with the live scan. Known track walls cancel out. A shorter measured range is an unmapped object.
2. **Adaptive stopping and TTC.** The nearest unmapped object is passed through the speed-dependent stopping-distance and time-to-collision law. The result is a speed cap.

The map filter is on by default. It uses the original `Nuerburgring_map.yaml` as its prior. The static-obstacle test loads `Nuerburgring_obstacle_map.png` in the simulator, while the safety node keeps the original track map as its prior. That models an obstacle that appears after mapping. If the obstacle were already in the prior map, the map filter would see it as known wall geometry. That is the lane-semantics gap the project does not solve yet.

The node pairs each scan with the odometry pose that has the same header timestamp. This matters: using the latest odom with a slightly older scan produced a false SLOW at a tight wall; exact timestamp pairing removed it.

| Map-filter setting | Default |
|---|---:|
| Reference map | `Nuerburgring_map.yaml` |
| Expected scan | 1080 beams, 4.7 rad |
| LiDAR offset | 0.275 m |
| Residual threshold | 0.20 m |
| Minimum adjacent beams | 3 |
| Scan/odom pairing | exact header timestamp |
| Map filter disabled with | `use_map_filter:=false` |

The node computes:

```text
stopping_distance = max(min_stop_distance,
                        v^2 / (2 * max_deceleration) + v * reaction_time + stop_margin)
TTC = clearance / max(v, 0.001)
```

It stops when the clearance is below the stopping distance or when TTC is below `ttc_stop`. It slows when the clearance is below `stopping_distance + slow_gap`, or when TTC is below `ttc_slow`.

| Adaptive-safety setting | Default |
|---|---:|
| Maximum deceleration used for stopping distance | 9.51 m/s² |
| Reaction time | 0.05 s |
| Stop margin | 0.00 m |
| Minimum stop distance | 0.60 m |
| Slow-zone gap | 0.60 m |
| TTC stop threshold | 0.15 s |
| TTC slow threshold | 0.40 s |
| Minimum speed | 0.40 m/s |
| Maximum speed | 4.00 m/s |
| Scan timeout | 0.25 s |
| Odometry timeout | 0.25 s |
| Safety message timeout in controller | 0.50 s |

The node publishes `/safety/speed_limit`, `/safety/front_clearance`, `/safety/unknown_clearance`, `/safety/stop_distance`, and `/safety/time_to_collision`. The controller caps its requested speed and stops if safety messages disappear while safety mode is active.

### Clean-lap trade-off

| Run | Lap time | Collisions | Safety interventions | Min raw front clearance | Min unknown clearance | Min TTC |
|---|---:|---:|---:|---:|---:|---:|
| Baseline, no safety | 116.5 s | 0 | 0 | n/a | n/a | n/a |
| Fixed front-cone thresholds | 117.1 s | 0 | 394 samples (6.4%) | 1.13 m | n/a | n/a |
| Adaptive front-cone stopping and TTC | 117.0 s | 0 | 216 samples (3.5%) | 1.14 m | n/a | 0.34 s |
| Map-aware adaptive stopping and TTC | 116.5 s | 0 | 0 | 1.14 m | n/a | n/a |

The map-aware clean lap cost **0.0 s** against the 116.5 s baseline because it filtered every track wall. The raw forward cone still sees those walls, which is exactly why the front-cone versions intervened. The table is an ablation: fixed thresholds, adaptive TTC, then the map prior.

The map-aware clean result is 116.50 s with zero safety interventions, zero collisions, and zero obstacle STOP commands. `stop_distance` and TTC are still published but no speed cap is needed.

### Static obstacle test

A test map adds a 0.8 m black square at the raceline point around `s = 100 m`. The simulator loads that map; the safety node's prior map is the original track. This is an unmapped obstacle, not a known wall.

Run:

```bash
bash scripts/run_safety_obstacle.sh
```

The map filter found the unmapped obstacle and the car stopped. The log was:

```text
Safety STOP: obstacle 0.58 m, raw 0.58 m, stop 0.60 m, TTC 0.42 s
```

| Obstacle test metric | Result |
|---|---:|
| First stop time | 29.4 s |
| Collision | no |
| Minimum unknown clearance | 0.48 m |
| Minimum raw front clearance | 0.48 m |
| Minimum TTC | 0.32 s |
| Minimum speed limit | 0.0 m/s |
| Stop duration recorded | 5.8 s |

![Map-aware safety stop before unmapped obstacle](results/safety_obstacle_analysis/trajectory.png)

The car did not complete the lap because the obstacle remains in the path. The map-aware obstacle run recorded 308 safety intervention samples, all caused by the actual unmapped obstacle.

### Moving obstacle test

The bridge can run a second F1TENTH agent. The opponent Pure Pursuit starts at the 40 m point, follows the same raceline at 30% speed (max 2.2 m/s), and the ego starts at the normal start. The map filter sees the opponent as an unmapped moving object. The opponent's safety subscription is deliberately pointed at an unused topic so it behaves as the obstacle, not as another safety-enabled car.

Run:

```bash
bash scripts/run_safety_moving_obstacle.sh
bash scripts/run_safety_moving_obstacle_viz.sh
```

In RViz, the opponent is the red odometry arrow. The second car does not have a full robot model loaded.

| Moving obstacle metric | Result |
|---|---:|
| Duration | 62.1 s |
| First safety intervention | 24.6 s |
| Opponent caught | 25.1 s |
| Minimum unknown clearance | 0.80 m |
| Minimum center-to-center distance | 1.09 m |
| Minimum TTC | 0.33 s |
| Minimum speed limit | 1.62 m/s |
| Collision | no |
| Lap completed | no |

The ego slowed from 4.0 m/s to about 2.2 m/s and followed the opponent. It did not STOP because the opponent kept moving; the static-obstacle test is the stop test. The moving test proves that the map filter detects a moving unmapped car and that the safety law converts that detection into a speed cap.

![Map-aware safety following a moving opponent](results/moving_obstacle_analysis/trajectory.png)

This moving-opponent test is cooperative: the opponent follows the same raceline at a lower speed. The braking test below is the non-cooperative stop test. A cut-in opponent and localization error are not tested yet.

### Braking opponent test

The non-cooperative version has the opponent drive normally and then brake and hold position. The opponent brake event is set at 18.0 s. The ego has to stop behind a moving object that becomes stationary.

Run:

```bash
bash scripts/run_safety_braking_opponent.sh
bash scripts/run_safety_braking_opponent_viz.sh
```

| Braking opponent metric | Result |
|---|---:|
| Opponent brake event | 18.0 s |
| First safety intervention | 20.8 s |
| First safety STOP | 21.1 s |
| Minimum unknown clearance | 0.49 m |
| Minimum center-to-center distance | 0.78 m |
| Minimum TTC | 0.33 s |
| Collision | no |
| Lap completed | no |

The ego stopped behind the braking opponent and remained stopped for the rest of the recording. This is the moving-object STOP proof: the ego did not treat the obstacle as a car to follow; it stopped when the opponent stopped.

![Map-aware safety stopping behind a braking opponent](results/braking_opponent_analysis/trajectory.png)

The opponent is still cooperative in the sense that it follows the planned raceline and brakes at a known time.

### Cut-in opponent test

The cut-in opponent starts 0.35 m to the right of the raceline at the 35 m point and merges onto the ego's line between 40 m and 45 m. It drives at 30% speed, capped at 1.2 m/s.

Run:

```bash
bash scripts/run_safety_cutin_opponent.sh
bash scripts/run_safety_cutin_opponent_viz.sh
```

| Cut-in opponent metric | Result |
|---|---:|
| First safety intervention | 12.8 s |
| Minimum unknown clearance | 0.65 m |
| Minimum center-to-center distance | 0.94 m |
| Minimum TTC | 0.32 s |
| Minimum speed limit | 0.69 m/s |
| Collision | no |
| Lap completed | no |

The ego slowed from 4.0 m/s to below 1.0 m/s as the opponent merged and followed it. It did not STOP because the opponent kept moving. The braking test is the moving-object stop test; the cut-in test proves that a lateral entry on an unmapped car is detected.

![Map-aware safety following a cut-in opponent](results/cutin_opponent_analysis/trajectory.png)

### Localization-error sensitivity

The map filter assumes the odometry pose is accurate. To measure that sensitivity without adding a full AMCL stack yet, the controller still uses the true odometry while the safety node receives a copy with a controlled body-frame pose bias. This isolates localization error in the safety layer.

Commands:

```bash
# Default test: 0.2 m lateral offset, 0.05 rad yaw offset
bash scripts/run_safety_localization_error.sh
bash scripts/run_safety_localization_error_viz.sh

# Offline sweep over the recorded full clean lap
python3 scripts/localization_error_sweep.py   --bag results/full_scan_bag   --map sim_ws/src/my_racing_controller/maps/Nuerburgring_map.yaml   --output results/localization_error_sweep/sweep.json
```

The sweep used 35 pose-error combinations and 1183 sampled scans from a clean lap.

| Pose-error sweep | Result |
|---|---:|
| Nominal 0 m / 0 rad | 0 false interventions |
| Worst false SLOW rate | 44 / 1183 frames, 3.7% |
| False STOP rate | 0 |
| Maximum tested error | 0.3 m lateral, 0.1 rad yaw |

A full ROS lap at 0.2 m lateral error produced:

| Validation lap | Result |
|---|---:|
| Lap time | 116.88 s |
| Safety intervention samples | 187 (3.2%) |
| False STOP samples | 0 |
| Collision | no |
| Minimum unknown clearance | 1.14 m |
| Minimum speed limit | 3.00 m/s |

The map filter is robust enough to avoid false stops under these errors, but it is sensitive to false slows. The pose-error test is a controlled bias injection, not an AMCL or SLAM evaluation. Full localization and pose-error robustness remain the next localization step.

![False SLOW frames under localization error](results/localization_error_sweep/heatmap.png)

### Ablation and commands

Run the current map-aware safety layer:

```bash
bash scripts/run_safety.sh
bash scripts/run_safety_viz.sh
```

Run the static-obstacle test:

```bash
bash scripts/run_safety_obstacle.sh
bash scripts/run_safety_obstacle_viz.sh
```

Run the moving-opponent test:

```bash
bash scripts/run_safety_moving_obstacle.sh
bash scripts/run_safety_moving_obstacle_viz.sh
```

Run the braking-opponent test:

```bash
bash scripts/run_safety_braking_opponent.sh
bash scripts/run_safety_braking_opponent_viz.sh
```

Run the cut-in opponent test:

```bash
bash scripts/run_safety_cutin_opponent.sh
bash scripts/run_safety_cutin_opponent_viz.sh
```

Run the localization-error test:

```bash
bash scripts/run_safety_localization_error.sh
bash scripts/run_safety_localization_error_viz.sh
```

Reproduce the front-cone-only ablation:

```bash
bash scripts/run_safety_front_cone.sh
bash scripts/run_safety_front_cone_viz.sh
```

This is a map-referenced safety layer, not a formal safety case. It assumes an accurate prior map and accurate localization. The current baseline uses simulator odometry, so localization error is not tested. Moving obstacles are not tested yet. An obstacle that is part of the prior map is intentionally treated as known geometry, which is why lane-aware reasoning remains future work. A path-following corridor was prototyped but not shipped because walls lie close to the raceline; the map prior proved more reliable.

## Project layout

```text
f1tenth-autonomy/
├── README.md
├── START_HERE.md
├── AUDIT.md
├── HANDOFF.md
├── LICENSE
├── requirements.txt
├── env.sh
├── scripts/
│   ├── run_baseline.sh
│   ├── run_baseline_viz.sh                 # optional RViz view
│   ├── run_safety.sh
│   ├── run_safety_viz.sh
│   ├── run_safety_front_cone.sh
│   ├── run_safety_front_cone_viz.sh
│   ├── run_safety_obstacle.sh
│   ├── run_safety_obstacle_viz.sh
│   ├── run_safety_moving_obstacle.sh
│   ├── run_safety_moving_obstacle_viz.sh
│   ├── run_safety_braking_opponent.sh
│   ├── run_safety_braking_opponent_viz.sh
│   ├── run_safety_cutin_opponent.sh
│   ├── run_safety_cutin_opponent_viz.sh
│   ├── run_safety_localization_error.sh
│   ├── run_safety_localization_error_viz.sh
│   ├── make_obstacle_map.py
│   ├── make_cutin_path.py
│   ├── analyze_bag.py
│   └── plot_trajectory.py
├── sim_ws/
│   └── src/
│       ├── f1tenth_gym/                  # upstream simulator
│       ├── f1tenth_gym_ros/              # upstream ROS 2 bridge + collision patch
│       └── my_racing_controller/         # controller, safety node, launch, tests, maps, RViz config
├── ros2_ws/
│   └── src/my_autonomous_driving/        # older custom stack, archived
├── experiments/                          # older standalone prototypes
├── patches/                              # separated upstream patches
├── third_party/UPSTREAM.md
└── results/
    ├── baseline_bag/                     # ignored large bag
    ├── baseline_analysis/
    │   ├── metrics.json
    │   ├── metrics_run1.json
    │   ├── trajectory.png
    │   ├── rviz_live_view.png
    │   └── odom.csv                      # ignored generated data
    ├── safety_fixed_clean_analysis/      # fixed-threshold safety ablation
    ├── safety_fixed_obstacle_analysis/
    ├── safety_adaptive_clean_analysis/   # adaptive front-cone ablation
    ├── safety_adaptive_obstacle_analysis/
    ├── safety_clean_analysis/            # map-aware safety clean lap
    ├── safety_obstacle_analysis/         # map-aware static obstacle test
    ├── moving_obstacle_analysis/         # cooperative moving opponent test
    ├── braking_opponent_analysis/        # non-cooperative braking opponent test
    ├── cutin_opponent_analysis/          # lateral cut-in opponent test
    ├── localization_error_analysis/      # ROS pose-error validation
    └── localization_error_sweep/         # offline pose-error sweep
```

## What changed from the original project

The original project had two different simulation worlds:

- `my_autonomous_driving` generated a synthetic oval with a chicane.
- Nav2/AMCL loaded the Nürburgring map.

AMCL was therefore matching a Nürburgring map against LiDAR from a different world. The Nürburgring raceline was also scaled by `0.02` to fit the synthetic track, and the controller expected a pose topic that was not reliably available.

The new baseline removes that inconsistency. F1TENTH Gym loads the same compact Nürburgring map that the raceline was generated for. The controller follows the raceline in map coordinates. The old `ros2_ws` stack is retained only as an archive.

More details are in [AUDIT.md](AUDIT.md).

## Architecture

```mermaid
flowchart LR
    MAP[Nürburgring map and raceline] --> SIM[F1TENTH Gym]
    SIM --> BRIDGE[f1tenth_gym_ros bridge]
    BRIDGE -->|/scan| SAFETY[LiDAR safety node]
    BRIDGE -->|/ego_racecar/odom| CTRL[Pure Pursuit controller]
    BRIDGE -->|/ego_racecar/collision| BAG[Bag recorder]
    SAFETY -->|/safety/speed_limit| CTRL
    SAFETY -->|/safety/front_clearance| BAG
    SAFETY -->|/safety/speed_limit| BAG
    SAFETY -->|/safety/unknown_clearance| BAG
    SAFETY -->|/safety/stop_distance, /safety/time_to_collision| BAG
    CTRL -->|/drive| BRIDGE
    CTRL -->|/tracked_path| RVIZ[RViz / analysis]
    BAG --> ANALYZE[analyze_bag.py]
    ANALYZE --> METRICS[metrics.json and trajectory.png]
```

The bridge advances the F1TENTH physics at 100 Hz, publishes odometry at 250 Hz, and accepts Ackermann commands on `/drive`. The controller runs at 50 Hz.

## ROS 2 interface

The upstream bridge uses a mixed namespace convention. This project follows it explicitly:

| Topic | Type | Role |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | bridge output |
| `/drive` | `ackermann_msgs/msg/AckermannDriveStamped` | bridge input |
| `/ego_racecar/odom` | `nav_msgs/msg/Odometry` | bridge output, controller input |
| `/ego_racecar/collision` | `std_msgs/msg/Bool` | bridge output, added locally |
| `/tracked_path` | `nav_msgs/msg/Path` | controller output |
| `/safety/speed_limit` | `std_msgs/msg/Float32` | safety node output, controller input |
| `/safety/front_clearance` | `std_msgs/msg/Float32` | raw forward clearance |
| `/safety/unknown_clearance` | `std_msgs/msg/Float32` | clearance after map-prior filtering |
| `/safety/stop_distance` | `std_msgs/msg/Float32` | speed-dependent stopping distance |
| `/safety/time_to_collision` | `std_msgs/msg/Float32` | current clearance divided by current speed |
| `/tf` | TF2 | `map` to `ego_racecar/base_link` and `ego_racecar/laser` |

The important detail is that `/scan` and `/drive` are global topics. Odometry and the collision flag are prefixed by `ego_namespace`.

## Quick start

ROS 2 Jazzy and Python 3.12 are required. On this machine `python3` otherwise resolves to Conda Python 3.14, so `env.sh` selects `/usr/bin/python3`, sources the ROS 2 installation, and keeps runtime state inside the project.

```bash
cd robotics/f1tenth-autonomy

# Build the copied F1TENTH workspace
source env.sh
cd sim_ws
colcon build --symlink-install
cd ..

# Run the headless baseline
bash scripts/run_baseline.sh

# Or run with a live RViz window
bash scripts/run_baseline_viz.sh

# Run with the LiDAR safety layer
bash scripts/run_safety.sh
bash scripts/run_safety_viz.sh

# Run the static-obstacle stop test
bash scripts/run_safety_obstacle.sh
```

`f1tenth_gym` is a Python simulation library, not a ROS 2 package. It has a `COLCON_IGNORE` marker so colcon does not mistake its `setup.py` for a ROS package. The two ROS packages are `f1tenth_gym_ros` and `my_racing_controller`.

`run_baseline.sh` starts the bridge and pure-pursuit controller. The controller completes one lap, logs the lap, and commands zero speed. It does not exit automatically. Stop it with `Ctrl+C`.

`run_baseline_viz.sh` starts the same baseline plus the map server, robot state publisher, and RViz. It requires a graphical desktop session. Run it from a terminal where `DISPLAY` is set.

`run_safety.sh` starts the baseline plus the LiDAR safety node. The controller receives a speed limit from the safety node and stops if safety data disappears while safety mode is active. `run_safety_viz.sh` does the same with RViz.

`run_safety_obstacle.sh` uses the test map with a static obstacle at the raceline's 100 m point. The obstacle map is generated by `scripts/make_obstacle_map.py`.

### Python dependencies

The run was verified with Python 3.12, ROS 2 Jazzy, and F1TENTH Gym. Exact compatibility pins are in [requirements.txt](requirements.txt). The upstream `f1tenth_gym` `setup.py` requests older NumPy and Gym versions that do not install cleanly on Python 3.12, so the local simulator copy should be installed with `--no-deps`.

For a fresh environment, use:

```bash
python3 -m pip install --user --break-system-packages -r requirements.txt
python3 -m pip install --user --break-system-packages --no-deps -e sim_ws/src/f1tenth_gym
```

A containerized setup is the next reproducibility step. The current `env.sh` script exists so that the verified Ubuntu 24.04 and ROS 2 Jazzy environment can be used immediately.

The packaged RViz configuration is `sim_ws/src/my_racing_controller/config/nurburgring.rviz`. It follows the car in the `map` frame with map, LiDAR, raceline path, and robot model displays. If the RViz window does not open, check `echo $DISPLAY` and make sure you are in a desktop terminal.

## Recording and analysis

Record odometry and collision state during a run:

```bash
source env.sh
ros2 bag record -o results/baseline_bag --topics /ego_racecar/odom /ego_racecar/collision
```

For a safety run, also record the safety topics:

```bash
ros2 bag record -o results/safety_bag --topics /ego_racecar/odom /ego_racecar/collision /safety/speed_limit /safety/front_clearance /safety/stop_distance /safety/time_to_collision
```

After the run, analyze the bag:

```bash
source env.sh
python3 scripts/analyze_bag.py \
  --bag results/baseline_bag \
  --raceline sim_ws/src/my_racing_controller/config/nuerburgring_raceline.csv \
  --output-dir results/baseline_analysis
```

Generate the trajectory image:

```bash
python3 scripts/plot_trajectory.py \
  --odom-csv results/baseline_analysis/odom.csv \
  --raceline sim_ws/src/my_racing_controller/config/nuerburgring_raceline.csv \
  --map-yaml sim_ws/src/my_racing_controller/maps/Nuerburgring_map.yaml \
  --map-png sim_ws/src/my_racing_controller/maps/Nuerburgring_map.png \
  --output results/baseline_analysis/trajectory.png
```

## Tests

```bash
cd sim_ws
source ../env.sh
colcon test --packages-select my_racing_controller
colcon test-result --verbose
```

The package test suite currently reports **18 passed, 1 skipped**. The skipped test is the default copyright template test. The implemented checks cover raceline length, map/raceline consistency, steering direction, front-sector selection, stopping distance, TTC mapping, map-residual filtering, lint, and docstring style.

## Autonomy scope

This baseline is a closed-loop path follower with a map-aware safety monitor, not an online autonomous racing agent.

| Capability | Current state |
|---|---|
| Localization | simulator odometry (ground truth); no AMCL or SLAM |
| Global path | precomputed raceline |
| Local planning | none; the path is fixed |
| Steering | Pure Pursuit follows the fixed path |
| Speed | fixed raceline profile scaled by 0.55; safety can only cap it |
| Perception | live LiDAR plus map-prior residual unknown-object detection |
| Decision | slow or stop for an unmapped object; no overtaking or replanning |
| Racing | no lap-time optimization and no opponent strategy |

What is autonomous: the perception and safety loop can read an unmapped obstacle, compare it with the prior map, and decide to slow or stop. The actuator loop follows the path and executes that speed cap.

What is not autonomous: the car does not choose its own path, does not steer around an obstacle, does not optimize lap time online, does not estimate its own pose from sensors, and does not race an opponent. Those are the target system, not the current baseline.

The target autonomous race car needs localization or SLAM, local planning, online steering and speed optimization (MPC/MPPI or learning), opponent strategy, and hardware validation. The current work is the safety and verification foundation for that system.

The safety and controller foundation is now complete. The next phase is the online racing planner: optimize the path and speed online, handle opponents, and add AMCL/SLAM.


## Current limitations

- Localization is not yet tested. The baseline uses simulator odometry.
- The map-aware safety layer assumes an accurate prior map and accurate localization. The baseline uses simulator odometry. An obstacle already present in the prior map is treated as known geometry. The moving, braking, and cut-in opponent scenarios are now tested in simulation.
- The controllers are path trackers with a fixed speed profile. There is no online lap-time optimization, opponent strategy, or AMCL/SLAM yet.
- There is no recorded demo video or CI workflow yet.
- The original custom stack in `ros2_ws` is an archive and should stay out of the active path.

## Next milestones

1. Build the online racing planner: optimize path and speed, handle overtaking, and keep the map-aware safety layer as a constraint.
2. Add AMCL/SLAM and test the complete stack under real localization.
3. Move the verified stack toward hardware.
4. Add a short demo video and a CI workflow.
5. Separate the collision and clean-shutdown patches into upstream-ready PRs.
6. Keep the repository active with issues, pull requests, and additional benchmarks.

## License

Copyright (c) 2026 Gaurav.

This repository is licensed under GPL-3.0 because it redistributes the GPL-3.0 Nürburgring map and raceline. Upstream F1TENTH components remain under their MIT licenses. See [LICENSE](LICENSE) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Attribution and citation

- F1TENTH Gym: https://github.com/f1tenth/f1tenth_gym (MIT)
- F1TENTH Gym ROS 2 bridge: https://github.com/f1tenth/f1tenth_gym_ros (MIT)
- Nürburgring map and raceline: https://github.com/droneslab/f1tenth_racetracks (GPL-3.0), based on the TUMFTM racetrack database and OpenStreetMap data. The upstream PNG and raceline match this repository's files byte-for-byte.

The Nürburgring track data comes from the F1TENTH racetracks collection, which asks users to cite:

Betz, J., Zheng, H., Liniger, A., Rosolia, U., Karle, P., Behl, M., Krovi, V., and Mangharam, R. (2022). *Autonomous Vehicles on the Edge: A Survey on Autonomous Vehicle Racing*. IEEE Open Journal of Intelligent Transportation Systems, 3, 458-488. https://doi.org/10.1109/OJITS.2022.3181510

See [third_party/UPSTREAM.md](third_party/UPSTREAM.md) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for revisions and ownership notes.
