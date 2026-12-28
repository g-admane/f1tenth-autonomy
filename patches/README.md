# Upstream patches

- `0001-publish-ego-collision.patch`: adds a `std_msgs/Bool` publisher on
  `/ego_racecar/collision` to the F1TENTH Gym ROS 2 bridge. The bridge already
  receives collision state from the simulator but did not expose it as a ROS
  topic. The patch is isolated so it can be proposed upstream.

- `0002-bridge-clean-shutdown.patch`: catches SIGINT during rclpy spin and
  shuts down the bridge cleanly. This prevents misleading tracebacks when the
  user stops the process with Ctrl+C.
