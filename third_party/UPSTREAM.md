# Third-party components and provenance

## f1tenth_gym

- Source: https://github.com/f1tenth/f1tenth_gym
- Upstream commit in the local clone: `4fdb9c7e6fb7c701290f4dc18377d07c1681724f`
- License: MIT. Upstream license is kept at `sim_ws/src/f1tenth_gym/LICENSE`.
- Copied without `.git` metadata. The commit above identifies the exact tree at the time of copying.

## f1tenth_gym_ros

- Source: https://github.com/f1tenth/f1tenth_gym_ros
- License: MIT. Upstream license is kept in the package tree.
- Local copy has small compatibility patches for ROS 2 Jazzy, a collision topic, and clean shutdown. These are kept separately in `patches/`.
- `config/sim.yaml` still contains a machine-specific map path; the project launch file overrides it with the packaged Nürburgring map.

## Nürburgring map and raceline

- Source: https://github.com/droneslab/f1tenth_racetracks
- License: GPL-3.0.
- The map PNG and raceline CSV match the upstream files byte-for-byte. Checksums are recorded in `THIRD_PARTY_NOTICES.md`.
- The source repository is based on the TUMFTM racetrack database and OpenStreetMap, and its README requests the Betz et al. (2022) citation, also recorded in `THIRD_PARTY_NOTICES.md`.
- `Nuerburgring_obstacle_map.png` is a derived test map with an added static obstacle and is also provided under GPL-3.0.
- `Nuerburgring_cutin_raceline.csv` is a derived raceline with a lateral merge and is also provided under GPL-3.0.

## my_racing_controller

- Custom ROS 2 package. License: GPL-3.0-only.
- Contains the pure-pursuit node, launch files, RViz configuration, tests, map, and raceline.

## my_autonomous_driving

- Custom ROS 2 package from `/home/gaurav/ros2_ws`. License: GPL-3.0-only.
- Archived older Nürburgring simulator, Nav2/AMCL launch files, and Stanley controller. Not used by the F1TENTH baseline.

## Removed teleop helper

`pynput_teleop_twist_keyboard` was removed because its upstream repository has no declared license. It is not required by the baseline.

## Standalone prototypes

- `experiments/controller.py`
- `experiments/simulator.py`
- `experiments/wall_follower.py`
- `experiments/wall_follower_smart.py`

These are preserved for context and are not part of the active F1TENTH baseline.
