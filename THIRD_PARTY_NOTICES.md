# Third-party notices

The repository is distributed under GPL-3.0. Third-party components remain
under their own licenses.

## F1TENTH Gym

- Source: https://github.com/f1tenth/f1tenth_gym
- Copyright: F1TENTH authors
- License: MIT
- The copied tree is identified by commit `4fdb9c7e6fb7c701290f4dc18377d07c1681724f`.
- The upstream license is preserved at `sim_ws/src/f1tenth_gym/LICENSE`.

## F1TENTH Gym ROS 2 bridge

- Source: https://github.com/f1tenth/f1tenth_gym_ros
- Copyright: F1TENTH authors
- License: MIT
- The local copy contains small compatibility, collision-topic, and clean-shutdown patches. The upstream license is preserved in the package tree.
- Local patches are in `patches/`.

## Nürburgring map and raceline

- Source: https://github.com/droneslab/f1tenth_racetracks
- License: GPL-3.0
- Files: `Nuerburgring/Nuerburgring_map.png`, `Nuerburgring/Nuerburgring_map.yaml`, and `Nuerburgring/Nuerburgring_raceline.csv`
- The local PNG and raceline match the upstream files byte-for-byte:
  - PNG SHA-256: `6f933ceb7718bae7649ecbe6c20359c1d881ba109c2a76cf378fccb9fec2215b`
  - raceline SHA-256: `c4a60b8ab2330c063046b08a39dc8563e61bc75322af66133e829e7784a3f007`
- The upstream repository is based on the TUMFTM racetrack database and OpenStreetMap data, and was downscaled 1:10 for F1TENTH.
- The static-obstacle test map in this repository is derived from the same map and is therefore also provided under GPL-3.0.
- The cut-in raceline in this repository is derived from the same raceline and is therefore also provided under GPL-3.0.

The upstream README requests this citation:

Betz, J., Zheng, H., Liniger, A., Rosolia, U., Karle, P., Behl, M., Krovi, V., and Mangharam, R. (2022). Autonomous Vehicles on the Edge: A Survey on Autonomous Vehicle Racing. IEEE Open Journal of Intelligent Transportation Systems, 3, 458-488. https://doi.org/10.1109/OJITS.2022.3181510

## Removed component

The copied `pynput_teleop_twist_keyboard` helper was removed because its upstream
repository has no declared license. It is not required by the autonomous
baseline. The standard ROS 2 teleoperation tools can be used later if manual
driving is needed.
