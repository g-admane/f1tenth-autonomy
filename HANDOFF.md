# Project Handoff Brief: Autonomous Racing & Navigation Stack (ROS 2 Jazzy)

## 1. Core Vision & Project Ideation

Build a credible, modular autonomous racing and navigation project on **Ubuntu 24.04.4 LTS** with **ROS 2 Jazzy** (`~/sim_ws`) where the system goes beyond naive "train on tracks" waypoint playback.

Key architectural goals:

- **End-to-end autonomy rather than static path replay:** Combine perception (LiDAR `/scan`), localization/state estimation, planning, and control so the vehicle can make decisions from sensor/world state, reach goals, and eventually race fast.
- **Clear ownership boundary:**
  - *Reuse:* Proven low-level simulation physics/bridges (`f1tenth_gym` / `f1tenth_gym_ros`), standard ROS 2 message types (`ackermann_msgs`, `nav_msgs`, `geometry_msgs`, `sensor_msgs`), and optionally `nav2_map_server` / `nav2_amcl` for map serving and localization.
  - *Own/build from scratch:* Custom ROS 2 Python package (`my_racing_controller` or a cleaner successor), control algorithms (reactive wall-following, Pure Pursuit, curvature-aware speed control, path/marker visualization), and eventual upgrades toward **MPC / MPPI** (both reference-tracking and mapless/local-horizon decision-making).
- **Prior context to exclude from code/docs:** Previously, an older TortoiseBot/TurtleBot-based setup suffered from heavy tire slip and circular drift, which motivated moving away from brittle legacy templates toward a clean Ackermann racing stack.

## 2. Environment & Hardware Baseline

- **OS:** Ubuntu 24.04.4 LTS (Python 3.12, PEP 668 externally managed environment; `pip` packages were installed with `--break-system-packages`).
- **Middleware:** ROS 2 Jazzy (`ros-jazzy-desktop`, `python3-colcon-common-extensions`, `ros-jazzy-navigation2`, `ros-jazzy-nav2-amcl`, `ros-jazzy-teleop-twist-keyboard`).
- **Workspace:** `~/sim_ws` (`build/`, `install/`, `log/`, `src/`).

## 3. What Has Already Been Achieved

- **ROS 2 Jazzy & Workspace Setup:** Installed and verified on Ubuntu 24.04.4 LTS; `colcon build --symlink-install` works.
- **F1TENTH Gym ROS Bridge Brought Up on Jazzy + Python 3.12:**
  - Downloaded `f1tenth_gym_ros` and `f1tenth_gym` into `~/sim_ws/src`.
  - Patched `sim.yaml` map paths from `/sim_ws/src` to `/home/gaurav/sim_ws/src`.
  - Installed compatibility dependencies (`numpy==1.26.4`, `gym==0.26.2`, `transforms3d`, `numba==0.59.1`, `pyglet<1.5`, `pyopengl`, `coverage`) and installed `f1tenth_gym` editable with `--no-deps`.
  - Patched `gym_bridge.py` (`disable_env_checker=True`, `self.env_unwrapped = self.env.unwrapped`, and unwrapped `reset()` / `step()` calls) so the bridge runs and renders the `levine` map and race car in RViz.
- **Manual Driving Confirmed:** Keyboard teleop (`teleop_twist_keyboard` and arrow-key `pynput_teleop_twist_keyboard` after installing `pynput`) successfully drives the simulated car.
- **Custom Package & Controllers Started:**
  - Created `~/sim_ws/src/my_racing_controller` (`ament_python`) with `setup.py` entry points and `goal_path.csv` waypoints.
  - Prototyped reactive LiDAR wall-follower scripts (`wall_follower.py`, `wall_follower_smart.py`) subscribed to `/scan` and publishing to `/drive`.
  - Prototyped a `pure_pursuit_node.py` subscribed to `/ego_racecar/odom` (and later tested switching to `/amcl_pose`) publishing `AckermannDriveStamped` to `/drive`.
  - Prototyped standalone `simulator.py` and `controller.py` scripts using `/cmd_vel` and `/odom` (no RViz window attached).
- **Map Server & AMCL Partial Bring-up:** `nav2_map_server` reached `active [3]` and published `/map`; `nav2_amcl` configured/activated and logged `initialPoseReceived`.

## 4. Current Problems & Blockers

1. **Unreliable Autonomous Containment (Wall Collisions):** Both the basic and "smart" LiDAR wall-followers, as well as the initial Pure Pursuit run, eventually drove through track walls.
2. **Broken `nav:=true` / Nav2 Goal Flow in `f1tenth_gym_ros`:** Launching with `nav:=true` did not bring up a working `NavigateToPose` / RViz goal workflow; `/goal_pose` published messages, but no planner/controller action executed them.
3. **AMCL Pose Not Flowing to Controller:** Although `nav2_amcl` accepted initial poses (and visually shifted the estimate), `/amcl_pose` did not reliably yield usable output for `pure_pursuit_node`, forcing fallbacks to `/ego_racecar/odom`.
4. **SLAM Map Saving & Drift:** Manual teleop SLAM mapping experienced occasional violent rotation, LiDAR-to-map mismatch, and `map_saver_cli` write failures when target directories were missing.
5. **Fragile Manual Patching & Python Env Debt:** Direct edits inside `f1tenth_gym_ros` and system-wide `--break-system-packages` overrides created version conflicts (`gym`, `numpy`, `numba`, `pyglet`). Custom `simulator.py` / `controller.py` nodes also lacked a visualization/RViz pipeline.
6. **Topic/Frame Consistency:** Mixed namespaces and frames across scripts (`/drive`, `/cmd_vel`, `/odom`, `/ego_racecar/odom`, `/amcl_pose`, `ego_racecar/base_link`, `map`).

## 5. What I Want You (the Agent) to Do Next

- **Audit & stabilize the workspace first:** Verify exact topic names, TF frames, QoS settings, and isolate `f1tenth_gym_ros` patches cleanly (or document/containerize reproducible setup) before writing new features.
- **Fix the core closed-loop autonomy baseline:** Make the car localize reliably and drive from a start pose to a defined goal (or lap) without clipping/exiting walls, with proper stop conditions and RViz path/scan/pose visualization.
- **Design a clean, modular architecture inside `~/sim_ws/src`:** Separate simulation interface, localization/state estimation, local/global decision-making, and control (Python first for fast iteration, C++ only where needed).
- **Roadmap toward high-speed racing:** Once baseline goal-reaching and obstacle handling are solid, evolve the controller from Pure Pursuit + curvature speed scaling toward **MPC / MPPI** (supporting both reference-line tracking and local sensor-driven / mapless decision-making).
- **Working rules:** Build and verify one node/change at a time; never silently mutate unrelated files without reporting exact diffs and terminal verification output.

---

## Note added during workspace handoff

The Nürburgring code was found in `/home/gaurav/ros2_ws/src/my_autonomous_driving`, separate from the F1TENTH workspace described above. Both are included under this project folder. This document is preserved as the project specification, not as a record of a specific session.

The source copies were taken on 2026-12-25. Build output, install output, logs, Git metadata, bytecode caches, and `.pyc` files were excluded.


## Later cleanup note (2026-12-28)

The copied `pynput_teleop_twist_keyboard` helper was removed from the public
repository because its upstream source has no declared license. It is not
required by the autonomous baseline. The Nürburgring map and raceline were
identified as GPL-3.0 assets from `droneslab/f1tenth_racetracks`; see
`THIRD_PARTY_NOTICES.md`. The repository is now licensed GPL-3.0.
