# F1TENTH Nürburgring Autonomy

Author: [Gaurav](https://github.com/g-admane)

A ROS 2 Jazzy autonomous racing baseline that runs a compact Nürburgring map and raceline asset inside F1TENTH Gym. The current milestone is deliberately small: one stable closed loop, one lap, no collisions, and an objective record of what happened.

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
│   ├── analyze_bag.py
│   └── plot_trajectory.py
├── sim_ws/
│   └── src/
│       ├── f1tenth_gym/                  # upstream simulator
│       ├── f1tenth_gym_ros/              # upstream ROS 2 bridge + collision patch
│       └── my_racing_controller/         # controller, launch, tests, map, raceline, RViz config
├── ros2_ws/
│   └── src/my_autonomous_driving/        # older custom stack, archived
├── experiments/                          # older standalone prototypes
├── patches/                              # separated upstream patches
├── third_party/UPSTREAM.md
└── results/
    ├── baseline_bag/                     # ignored large bag
    └── baseline_analysis/
        ├── metrics.json
        ├── metrics_run1.json
        ├── trajectory.png
        ├── rviz_live_view.png
        └── odom.csv                      # ignored generated data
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
    BRIDGE -->|/scan| BAG[Bag recorder]
    BRIDGE -->|/ego_racecar/odom| CTRL[Pure Pursuit controller]
    BRIDGE -->|/ego_racecar/collision| BAG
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
```

`f1tenth_gym` is a Python simulation library, not a ROS 2 package. It has a `COLCON_IGNORE` marker so colcon does not mistake its `setup.py` for a ROS package. The two ROS packages are `f1tenth_gym_ros` and `my_racing_controller`.

`run_baseline.sh` starts the bridge and pure-pursuit controller. The controller completes one lap, logs the lap, and commands zero speed. It does not exit automatically. Stop it with `Ctrl+C`.

`run_baseline_viz.sh` starts the same baseline plus the map server, robot state publisher, and RViz. It requires a graphical desktop session. Run it from a terminal where `DISPLAY` is set.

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

The package test suite currently reports **5 passed, 1 skipped**. The skipped test is the default copyright template test. The implemented checks cover raceline length, map/raceline consistency, steering direction, lint, and docstring style.

## Current limitations

- Localization is not yet tested. The baseline uses simulator odometry.
- There is no LiDAR safety layer or emergency braking.
- There is one controller, one deterministic run, and no multi-seed comparison.
- There is no recorded demo video or CI workflow yet.
- The original custom stack in `ros2_ws` is an archive and should stay out of the active path.

## Next milestones

1. Add a `/scan` safety layer with a measured lap-time trade-off.
2. Publish simulated time and lap status, then benchmark Pure Pursuit vs Stanley vs an MPC/MPPI controller.
3. Add AMCL and a localization pipeline after the odometry baseline remains clean.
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
