# START HERE: Understanding the F1TENTH Nürburgring Project

This file is the slow, beginner-friendly explanation of the project. It assumes you know almost no ROS 2. You do not need to understand everything at once. Read the sections in order once, then use the quick reference and troubleshooting sections when you run it.

The short version:

> F1TENTH is a small autonomous racing car platform. We use its simulator. A ROS 2 program reads the car's position and the track, decides how much to steer and how fast to drive, and sends those commands back to the simulator. The car drives one lap of a Nürburgring map. We measure the lap time and how far the car stayed from the ideal racing line.

We are building this as a portfolio project. The point is not only that a car moves. The point is that we can show a reproducible system, explain its architecture, diagnose why an earlier version failed, test it, and measure it.

---

## 1. What are we trying to build?

We want a small but real autonomous driving system with clear parts:

1. A simulated car and a simulated racetrack.
2. A way for the simulator to talk to separate programs.
3. A controller that steers the car around the track.
4. A way to measure whether the car did well.
5. Tests, documentation, and a Git history so another person can reproduce it.

The current milestone is intentionally conservative:

- The car follows a known raceline.
- It completes one lap.
- It does not collide.
- It stops after the lap.
- We record the result.

That is the baseline. A simple LiDAR safety layer is now added. Later we can improve it, add localization, drive faster, and add better controllers.

F1TENTH stands for Formula 1/TENTH scale. It is a 1:10 scale autonomous racing car used in research and education. It has Ackermann steering, a LiDAR scanner, a map, and a standard set of benchmarks. F1TENTH Gym is the simulator version of this platform.

---

## 2. What is F1TENTH Gym?

F1TENTH Gym is a Python simulation library. It simulates:

- a small racecar with a single-track vehicle model;
- steering and speed commands;
- an occupancy map;
- a simulated LiDAR with many beams;
- collisions;
- lap counting.

It is not a ROS 2 program by itself. It is a library that another program can call. The ROS 2 bridge is the program that connects the simulator to ROS 2 topics.

The Nürburgring map in this project is a 2000 by 2000 pixel occupancy grid. Each pixel is about 0.07542 meters. The world coordinates are roughly 150 meters wide and 150 meters tall. The raceline is a closed path of about 433.9 meters with 2170 points.

This is the Nürburgring GP/DTM circuit downscaled 1:10, not the full 20.8 km Nordschleife. That keeps the simulation fast and makes a one-lap experiment practical on a laptop. Do not describe it as the full Nürburgring circuit in a portfolio or interview.

The car starts at roughly:

```text
x = 0.5129 m
y = -0.6431 m
yaw = 3.9067 rad
```

Yaw is the heading angle. The car's coordinate system is in meters and radians. A yaw of 0 means facing along the positive x axis. A yaw of about 3.9067 radians is approximately -2.376 radians, facing roughly southwest.

---

## 3. ROS 2 in plain English

ROS 2 is middleware. It lets several programs run at the same time and exchange typed messages.

The parts you need to know for this project:

### Node

A node is one running program with one job.

In our project we run two important nodes:

- `/bridge`: talks to the simulator.
- `/pure_pursuit_node`: computes steering and speed.

You can list them with:

```bash
ros2 node list
```

### Topic

A topic is a named message stream. One node publishes messages to a topic. Another node subscribes to it.

Examples:

- `/drive` is a stream of steering and speed commands.
- `/ego_racecar/odom` is a stream of the car's pose and velocity.
- `/scan` is a stream of LiDAR ranges.

You can list topics with:

```bash
ros2 topic list
```

You can inspect one message with:

```bash
ros2 topic echo /ego_racecar/odom --once
```

### Message

A message is a typed data structure. Examples:

- `nav_msgs/msg/Odometry`: position, orientation, and velocity.
- `sensor_msgs/msg/LaserScan`: LiDAR ranges.
- `ackermann_msgs/msg/AckermannDriveStamped`: speed and steering angle.

A car does not understand a generic "dictionary". It understands a specific message type with specific fields.

### Publisher and subscriber

A publisher sends messages to a topic. A subscriber receives messages from a topic.

Our bridge is the publisher of `/scan`, `/ego_racecar/odom`, and `/ego_racecar/collision`. It is the subscriber of `/drive`.

Our controller is the subscriber of `/ego_racecar/odom`. It is the publisher of `/drive` and `/tracked_path`.

### Launch file

A launch file starts several nodes with their parameters at once.

Our launch file is:

```text
sim_ws/src/my_racing_controller/launch/nurburgring.launch.py
```

It starts the bridge and the controller together.

### Package

A ROS 2 package is a unit of software with a `package.xml` file and a build configuration.

Our relevant packages are:

- `f1tenth_gym_ros`: the bridge between the simulator and ROS 2.
- `my_racing_controller`: our controller.

`f1tenth_gym` itself is not a ROS 2 package. It is a Python library. Its Python package name is `f110_gym`, which is why the build error mentioned `f110_gym`. That distinction caused the build error you saw.

`colcon` should not build `f1tenth_gym`. The repository folder is `f1tenth_gym`, but the installable Python package inside it is `f110_gym`.

### Workspace and colcon

A ROS 2 workspace is a folder with `src/`, `build/`, `install/`, and `log/`.

`colcon` is the build tool. It reads packages in `src/` and builds them into `build/` and `install/`.

Our active workspace is:

```text
sim_ws/
```

The second workspace:

```text
ros2_ws/
```

is an older prototype and is currently an archive. Do not use it for the F1TENTH baseline.

### Parameters

Parameters are settings passed to a node.

For example, the controller receives:

- which raceline file to load;
- the lookahead distance;
- the speed scale;
- the steering limit;
- how many laps to drive.

You can inspect a parameter on a running node with:

```bash
ros2 param list /pure_pursuit_node
```

### TF

TF means "coordinate transform". It answers "where is one frame relative to another frame?"

Our important frames are:

- `map`: the world frame.
- `ego_racecar/base_link`: the car.
- `ego_racecar/laser`: the LiDAR.

The bridge publishes the transform from `map` to `ego_racecar/base_link`, and from `ego_racecar/base_link` to `ego_racecar/laser`.

In a real robot you would usually have a chain like:

```text
map -> odom -> base_link -> laser
```

Here the simulator gives us an exact pose, so the bridge publishes:

```text
map -> ego_racecar/base_link -> ego_racecar/laser
```

That is one reason this is a baseline. It avoids the localization problem for now. Later we will add AMCL or another localizer and move toward the more realistic chain.

---

## 4. The system from end to end

```text
Nürburgring map + raceline
            |
            v
   F1TENTH Gym simulator
   (physics, LiDAR, collisions)
            |
            v
  f1tenth_gym_ros bridge node
  publishes /scan
  publishes /ego_racecar/odom
  publishes /ego_racecar/collision
            |
            +----------------------> safety_node
            |                        reads /scan
            |                        publishes /safety/speed_limit
            |                                  |
            v                                  v
  pure_pursuit_node <----------------- speed limit
  reads position
  looks at raceline
  computes steering + speed
            |
            v
       /drive
            |
            v
  bridge sends commands into simulator
```

The controller is a loop. At 50 Hz:

1. Read the latest car pose from `/ego_racecar/odom`.
2. Find the closest point on the raceline.
3. Pick a point further ahead on the raceline.
4. Compute a steering angle toward that point.
5. Choose a speed from the raceline speed profile.
6. Publish a steering and speed command to `/drive`.
7. Check whether a lap is complete.

The bridge steps the physics simulation at 100 Hz and publishes odometry at 250 Hz.

A racecar using Ackermann steering cannot rotate in place. It has a steering angle and a speed. The simulator takes those and updates the car's pose.

---

## 5. What the controller is actually doing

The controller is called a pure-pursuit controller.

Imagine looking at the track from above. The car is somewhere near the ideal path. The controller chooses a point slightly ahead of the car on that path. It then computes the steering angle needed to drive toward that point.

We use a lookahead distance that grows slightly with speed:

```text
lookahead = 1.1 m + 0.12 * current_speed
```

The car looks between about 1.1 and 1.6 meters ahead.

The steering geometry is:

```text
steer = atan2(2 * wheelbase * sin(alpha), chord_length)
```

where:

- `wheelbase` is the distance between the front and rear axles, about 0.33 meters;
- `alpha` is the angle between the car's current heading and the target point;
- `chord_length` is the distance to the target point.

The steering angle is clamped to ±0.4 radians. The simulated car's physical steering limit is about ±0.4189 radians, so the clamp leaves a small margin.

Speed comes from the raceline's speed profile. We multiply it by 0.55 and cap it at 4.0 m/s. The raceline itself contains speeds from about 4.5 to 8.0 m/s. We use a low speed for the first safe baseline.

Lap detection works like this:

- The controller records the maximum raceline index it has reached.
- After it has passed at least half of the track, it arms the lap counter.
- When the car comes back within 0.5 meters of the start point, it counts a lap.
- With `stop_after_laps = 1`, it publishes zero speed and stops.

This is a geometric baseline. It is not using the LiDAR yet. It is not using AMCL yet. It is following a known path with a known pose.

---

## 6. Why the earlier project failed

The earlier version had a serious world mismatch.

The old `my_autonomous_driving` package had a simulator that generated a small synthetic oval with a chicane. That simulator did not load the Nürburgring map.

The Nav2 and AMCL part of the same package did load the Nürburgring map.

So AMCL was trying to localize on the Nürburgring map while the simulated LiDAR was seeing a completely different synthetic track. The LiDAR and map disagreed because they were two different worlds. That is why the car would drift, rotate strangely, and eventually drive through walls.

Other problems:

- The old controller scaled the Nürburgring raceline by `0.02` so it would fit the small synthetic track.
- `levine_raceline.csv` was empty.
- `goal_path.csv` was just a diagonal line, not a racing line.
- The controller expected `/amcl_pose`, which was not reliably available.
- Different scripts mixed topic conventions: `/drive`, `/cmd_vel`, `/odom`, `/ego_racecar/odom`, and `/amcl_pose`. That made the stack easy to wire incorrectly.
- There was no stop condition, no lap timing, no collision signal, and no measurement.

The new baseline uses F1TENTH Gym with the project's compact Nürburgring map and matching raceline. That gives us one consistent world.

---

## 7. What we changed

### Replaced the controller

`my_racing_controller/pure_pursuit_node.py` is new. It is parameterized, uses odometry, follows the raceline, logs a lap, and stops.

### Added the Nürburgring assets

We copied the Nürburgring map and converted the raceline into:

```text
sim_ws/src/my_racing_controller/config/nuerburgring_raceline.csv
sim_ws/src/my_racing_controller/maps/Nuerburgring_map.png
sim_ws/src/my_racing_controller/maps/Nuerburgring_map.yaml
```

The map YAML tells ROS where the image is, what resolution it has, and where the origin is.

### Added a headless launch

The default launch starts only the bridge and controller and is headless. There is no Nav2 and no AMCL in this baseline. Running the optional `run_baseline_viz.sh` adds a map server, robot state publisher, and RViz for display. The map server is now used for RViz display, but the controller still follows odometry.

### Added a LiDAR safety layer

The optional `safety_node` reads `/scan` and `/ego_racecar/odom`, checks a ±12 degree forward cone, and publishes a speed limit. It uses the current speed to compute a stopping distance and time to collision, then slows or stops based on those values. It can also predict the LiDAR scan from the original track map and ignore known walls, so only unmapped obstacles create a residual. The controller caps its requested speed with that limit.

The safety node is enabled with `use_safety:=true`. The `run_safety.sh` script turns it on. The controller is configured to require safety messages in that mode, so if the safety node disappears it commands zero speed.

### Added collision output

The upstream bridge already received collision information from the simulator but did not publish it as a ROS topic. I added a small patch that publishes `/ego_racecar/collision`.

### Added a clean shutdown patch

Pressing Ctrl+C used to produce ugly tracebacks. The bridge and controller now catch the interrupt and shut down cleanly.

### Added the environment script

`env.sh` does several things:

- puts `/usr/bin` before the Conda Python;
- sources ROS 2 Jazzy;
- sets `ROS_DOMAIN_ID=42`;
- keeps ROS logs in the project instead of `~/.ros`;
- adds the copied `f1tenth_gym` path to `PYTHONPATH`.

You need to source it in every new terminal.

### Added analysis scripts

- `scripts/analyze_bag.py` reads recorded odometry, collision, and safety topics and writes metrics.
- `scripts/plot_trajectory.py` draws the lap over the map.

### Added tests

The tests check:

- the raceline shape and length;
- that the raceline points are on free map cells;
- steering direction for straight, left, and right targets;
- the front-clearance sector and speed-limit curve;
- lint and docstring style.

### Fixed the colcon build

`f1tenth_gym` is a Python library with a `setup.py` but no `package.xml`. Colcon was treating it as a ROS package and trying to build it. Its `setup.py` expects to run from a different directory, so you got:

```text
error: error in 'egg_base' option: 'gym' does not exist or is not a directory
```

The fix is a marker file:

```text
sim_ws/src/f1tenth_gym/COLCON_IGNORE
```

Colcon now builds only the two ROS packages.

---

## 8. How to run it yourself

Open your own terminal. You will type commands there. Do not paste your password into this chat.

If the prompt shows `(base)`, that means Conda is active. You can either ignore it or run `conda deactivate` first. `env.sh` puts the system Python ahead of Conda either way.

### Step 1: go to the project root

```bash
cd "/media/gaurav/New Volume/projects/robotics/f1tenth-autonomy"
```

Do not type `cd` without a path. That sends you to your home directory.

### Step 2: load the project environment

```bash
source env.sh
```

You usually see no output. To check which Python is being used:

```bash
which python3
```

It should print:

```text
/usr/bin/python3
```

If it shows a Conda path, you did not source `env.sh` in that terminal.

### Step 3: build the ROS packages

```bash
cd sim_ws
colcon build --symlink-install
```

You should now see two packages:

```text
f1tenth_gym_ros
my_racing_controller
```

You should not see `f110_gym` anymore. The summary should say:

```text
Summary: 2 packages finished
```

If you still see `f110_gym`, check that this file exists:

```bash
ls -l src/f1tenth_gym/COLCON_IGNORE
```

### Step 4: go back to the project root

```bash
cd ..
```

You could also run the next step from the project root with an absolute path.

### Step 5: start the baseline

Headless mode:

```bash
bash scripts/run_baseline.sh
```

Live RViz mode:

```bash
bash scripts/run_baseline_viz.sh
```

Safety-enabled mode:

```bash
bash scripts/run_safety.sh
bash scripts/run_safety_viz.sh
```

Static obstacle stop test:

```bash
bash scripts/run_safety_obstacle.sh
```

The headless mode starts two processes:

- `gym_bridge`
- `pure_pursuit_node`

The RViz mode starts those two plus:

- `map_server`
- `lifecycle_manager`
- `robot_state_publisher`
- `rviz2`

Safety mode also starts `safety_node`. With the map filter on, a clean run normally prints `Safety CLEAR` and no `Safety SLOW` messages. The front-cone ablation prints `Safety SLOW` because the raw scan sees track walls.

The map filter is on by default. To see the front-cone-only ablation, run `bash scripts/run_safety_front_cone.sh`.

The controller will log:

```text
Loaded 2170 waypoints ...
```

The simulated car will start driving. Wait about two minutes. The car will complete one lap and log something like:

```text
Lap 1 complete at index 2168; odom speed 4.00 m/s; wall time 116.5 s
Stop condition reached; commanding zero speed
```

The process does not exit by itself. Press `Ctrl+C` after the stop message.

If you press `Ctrl+C` earlier, the car stops and the process ends. That is fine.

If you use RViz, a window opens. In the 3D view:

- gray is free space;
- black thick lines are track walls;
- the thin green line is the raceline;
- the colored points are the LiDAR scan;
- the small blue object is the car;
- the camera follows the car.

The RViz window might take a few seconds to load the 2000 by 2000 map and the robot model. Scroll the mouse wheel over the 3D view to zoom. The log may contain a known GLSL shader warning from RViz. The map still renders. Do not panic.

### Step 6: know what success looks like

Success means:

- both nodes start,
- the controller loads 2170 waypoints,
- the car leaves the start area,
- it returns after about 116 seconds,
- it logs a lap,
- it commands zero speed,
- the `/ego_racecar/collision` topic remains `false`,
- pressing Ctrl+C exits cleanly.

The bridge does not print a collision message to the log. You can check the collision topic directly:

```bash
ros2 topic echo /ego_racecar/collision --once
```

The final stored image from my verified run is:

```text
results/baseline_analysis/trajectory.png
```

Open it to see the raceline and the recorded path over the Nürburgring map.

---

## 9. How to watch the live data

### Option A: RViz at the same time as the baseline

`run_baseline_viz.sh` already connects the map, scan, path, and robot model. You do not need a second terminal. If you started the headless script, stop it first with `Ctrl+C`, then run:

```bash
cd "/media/gaurav/New Volume/projects/robotics/f1tenth-autonomy"
source env.sh
bash scripts/run_baseline_viz.sh
```

### Option B: raw numbers in a second terminal

While the baseline is running, open a second terminal. Go to the project root and load the same environment:

```bash
cd "/media/gaurav/New Volume/projects/robotics/f1tenth-autonomy"
source env.sh
```

Then try:

```bash
ros2 node list
```

You should see `/bridge` and `/pure_pursuit_node`.

```bash
ros2 topic list
```

You should see topics like:

```text
/drive
/ego_racecar/odom
/ego_racecar/collision
/scan
/tracked_path
```

To see the car's current position once:

```bash
ros2 topic echo /ego_racecar/odom --once --field pose.pose.position
```

To watch the speed continuously:

```bash
ros2 topic echo /ego_racecar/odom --field twist.twist.linear.x
```

To watch the steering command continuously:

```bash
ros2 topic echo /drive --field drive.steering_angle
```

To see how fast the odometry is publishing:

```bash
ros2 topic hz /ego_racecar/odom
```

Press `Ctrl+C` in those extra terminals when you are done. Use the same terminal where you sourced `env.sh`. If you open a new one, source it again.

---

## 9.1 The LiDAR safety layer

The safety layer is a separate node so the controller does not have to know how obstacle detection works.

At 50 Hz, it:

1. Reads the latest `/scan` and `/ego_racecar/odom`.
2. Pairs each scan with the odometry pose that has the same header timestamp.
3. Predicts what the LiDAR should see from the original track map.
4. Keeps beams within ±12 degrees of the car's forward direction.
5. Takes the smallest actual range that is shorter than the predicted map range by more than 0.20 m and is part of at least three adjacent beams.
6. Computes a stopping distance from the current speed and a time to collision.
7. Maps those values to a speed limit.
8. Publishes `/safety/speed_limit`, `/safety/front_clearance`, `/safety/unknown_clearance`, `/safety/stop_distance`, and `/safety/time_to_collision`.

The stopping distance is `max(min_stop, v^2 / (2 a) + v t_react + margin)`. The minimum stop distance is 0.60 m. The maximum deceleration used is 9.51 m/s², the reaction time is 0.05 s, and the stopping distance reached about 1.04 m at 4 m/s. TTC is clearance divided by current speed. The node stops if clearance is below the stopping distance or TTC is below 0.15 s. It slows if clearance is within the stop distance plus 0.60 m, or TTC is below 0.40 s.

The controller takes the minimum of its normal speed and this limit.

On a clean lap the map filter removes the known walls, so the car does not slow. The measured map-aware clean lap was 116.5 seconds with zero safety interventions, zero collisions, and zero obstacle STOP commands. The raw front cone still sees walls; the front-cone ablation used 216 interventions and cost 0.5 seconds.

The obstacle test uses a second map with a 0.8 m black square at the 100 m point on the raceline. The simulator loads the obstacle map, while the safety node keeps the original track map as its prior. That models an obstacle that appears after mapping. The car slows, logs `Safety STOP: obstacle 0.58 m, raw 0.58 m, stop 0.60 m, TTC 0.42 s`, and stops. In the recorded run it stopped at 29.4 seconds with 0.48 m minimum front clearance and no collision.

Run the safety layer yourself with:

```bash
bash scripts/run_safety.sh
```

Or watch it in RViz:

```bash
bash scripts/run_safety_viz.sh
```

Or run the obstacle test:

```bash
bash scripts/run_safety_obstacle.sh
```

This is a map-referenced safety layer. It assumes an accurate prior map and accurate localization. An obstacle that is already in the prior map is treated as known geometry, so lane semantics is still future work.

A second F1TENTH agent now tests a moving opponent. The opponent follows the same raceline at 30% speed, starting at the 40 m point. The map filter sees it as an unmapped moving object. The ego catches it at 25.1 seconds, slows from 4.0 m/s to about 2.2 m/s, and follows at a minimum center distance of 1.09 m with no collision. It does not STOP because the opponent keeps moving; the static-obstacle test is the stop test. The opponent is the red odometry arrow in RViz.

A braking-opponent test is now included. The opponent drives normally, then brakes and holds position at 18.0 seconds. The ego first intervenes at 20.8 seconds, stops at 21.1 seconds, and remains stopped. Its minimum clearance is 0.49 m and there is no collision. That is the moving-object STOP proof.

A cut-in-opponent test is also included. The opponent starts 0.35 m to the right of the raceline and merges onto the ego's line between 40 m and 45 m. The ego first intervenes at 12.8 seconds, slows below 1.0 m/s, and follows with a minimum clearance of 0.65 m. It does not STOP because the opponent keeps moving.

The localization-error test biases only the safety pose, while the controller keeps the true pose. The sweep tested 0.3 m lateral and 0.1 rad yaw errors: no false STOPs, worst false SLOW rate 3.7%. A full lap at 0.2 m lateral error had 3.2% false SLOW samples, no false STOP, no collision, and a 116.9 s lap. This is a controlled pose-bias test, not AMCL.

The controller comparison is now complete. Pure Pursuit, Stanley, and MPPI all used the same raceline, fixed speed profile, map-aware safety, and start pose. Pure Pursuit did 116.5 s with 0.135 m max cross-track; Stanley did 117.8 s with 0.341 m; MPPI did 116.5 s with 0.111 m. No controller collided or triggered safety. The MPPI is a sampling path tracker with a Pure Pursuit prior and a fixed speed profile, not a racing planner.

A path-aware corridor was prototyped but not shipped because walls close to the raceline contaminated it; the map prior proved more reliable.

---

## 10. What the numbers mean

The final verified run gave:

| Measurement | Meaning |
|---|---:|
| Lap time | 116.5 seconds for one lap |
| Collision samples | 0 samples with collision true |
| Distance traveled | 434.6 meters |
| Raceline length | 433.9 meters |
| Max speed | 4.0 m/s |
| Mean speed | 3.6 m/s |
| Max cross-track error | 0.135 meters |
| Mean cross-track error | 0.056 meters |
| Odometry rate | 250 Hz |

Cross-track error is the distance between the car and the nearest point on the raceline. A maximum of 0.135 meters means the car never got more than about 13.5 centimeters from the ideal line. The car is about 0.31 meters wide, so that is reasonable for this first baseline.

The lap time is a wall-clock measurement from the bag timestamps. The simulator runs close to real time on this machine.

The map-aware safety clean lap was 116.5 s. It had no collisions, zero safety interventions, a minimum raw front clearance of 1.14 m, and no unmapped obstacle. It did not slow or stop. The front-cone ablation used 216 interventions and cost 0.5 s; fixed thresholds used 394 interventions and cost 0.6 s.

The map-aware obstacle test stopped at 29.4 s, 0.48 m from the obstacle, with no collision. It did not finish the lap because the obstacle remains in the car's path.

The moving-opponent test ran for 62.1 s. The ego caught the opponent at 25.1 s, slowed from 4.0 to about 2.2 m/s, and kept a minimum center distance of 1.09 m and a minimum front clearance of 0.80 m. It had no collision. It did not complete a lap because it stayed behind the opponent. This is a following result, not a moving-object stop.

The braking-opponent test braked at 18.0 s. The ego stopped at 21.1 s with a minimum clearance of 0.49 m and a minimum center distance of 0.78 m. It had no collision and remained stopped. This is the moving-object stop proof.

The cut-in-opponent test started its opponent 0.35 m to the right of the raceline and merged by 45 m. The ego first intervened at 12.8 s, slowed below 1.0 m/s, and followed with a minimum clearance of 0.65 m and no collision.

---

## 11. What this baseline does not do yet

It does not:

- estimate position from LiDAR;
- use AMCL;
- use Nav2;
- use a map server for localization (the optional RViz view uses it for display only);
- plan a new path, pass the opponent, or optimize lap time online;
- drive at the raceline's full speed;
- test multiple random seeds;
- run on a physical car;
- have a video/GIF yet.

The safety layer is now map-aware and has cooperative-moving, braking, and cut-in opponent tests. It assumes an accurate prior map and accurate localization. It does not plan a new path, overtake, or optimize lap time online.

The car is autonomous in the control loop: it can perceive an unmapped object and slow or stop. It is not autonomous in the planning sense: the raceline and speed profile are precomputed, and the safety layer can only cap speed. The target race car needs localization, local planning, and online steering and speed optimization. See the autonomy scope in README.md.

The safety and controller foundation is now complete. The next phase is the online racing planner: optimize path and speed online, handle opponents, and add AMCL/SLAM.

The next technical milestones are:

1. Build the online racing planner.
2. Add AMCL/SLAM and test the complete stack under real localization.
3. Add multiple seeds and a full benchmark table.
4. Add a demo video and a CI workflow.
5. Then move to hardware.

---

## 12. What to learn next

If you want to understand this project deeply, learn these concepts in this order:

1. ROS 2 nodes, topics, messages, and publisher/subscriber relationships.
2. ROS 2 packages, launch files, parameters, and `colcon`.
3. TF and coordinate frames.
4. Odometry and the difference between ground truth and estimated pose.
5. Occupancy grids and map metadata.
6. Pure pursuit and Stanley controllers.
7. EKF, particle filters, and AMCL.
8. MPC and MPPI for racing.
9. ROS 2 bags and reproducible experiments.
10. Git and GitHub collaboration.

You already have a good start from your bachelor's. The goal here is to connect the theory to a running system.

---

## 13. Glossary

**Ackermann steering**: car steering where the wheels are angled, similar to a real car. The car cannot turn in place.

**AMCL**: Adaptive Monte Carlo Localization. A ROS package that estimates the robot's pose on a map using LiDAR and a particle filter.

**Bag**: A ROS 2 file that records messages from topics for later analysis.

**Bridge**: A node that translates between two systems. Here it translates between the simulator and ROS 2.

**colcon**: The ROS 2 workspace build tool.

**Cross-track error**: Distance from the robot to the desired path.

**DDS**: The data distribution layer underneath ROS 2. It handles discovery and transport between nodes.

**F1TENTH**: A 1:10 scale autonomous racing platform and research benchmark.

**Frame**: A coordinate system. `map`, `base_link`, and `laser` are frames.

**Gym**: The old Python library interface that F1TENTH Gym uses. The simulator is built on it.

**LiDAR**: A laser scanner. The simulator produces range measurements.

**MPC**: Model Predictive Control. A controller that optimizes a short future sequence of actions using a model.

**MPPI**: Model Predictive Path Integral control. A sampling-based MPC method popular in autonomous racing.

**Nav2**: The ROS 2 navigation stack. It provides map serving, localization, planning, and recovery behaviors.

**Node**: One running ROS 2 program.

**Occupancy grid**: A map where each cell is free, occupied, or unknown.

**Odometry**: Position and velocity estimate. In simulation it comes directly from the simulator.

**Package**: A ROS 2 software unit with a `package.xml`.

**Pure pursuit**: A controller that steers toward a point ahead of the car on a path.

**QoS**: Quality of Service. The delivery policy for a ROS 2 topic, such as reliable or best-effort delivery.

**Raceline**: The ideal path around the track, including a target speed at each point.

**ROS 2**: Robot Operating System 2. Middleware that connects robot programs.

**SLAM**: Simultaneous Localization and Mapping. Building a map and estimating position at the same time.

**Stanley**: A path-tracking controller that uses heading error and cross-track error.

**TF**: A transform between coordinate frames.

**Topic**: A named stream of messages.

**Yaw**: Heading angle around the vertical axis.

---

## 14. Troubleshooting

### Build says `f110_gym` failed with an `egg_base` error

Cause: colcon is trying to build the Python library `f1tenth_gym`.

Fix: make sure this file exists:

```bash
sim_ws/src/f1tenth_gym/COLCON_IGNORE
```

Then run `colcon build --symlink-install` from `sim_ws` again.

### `scripts/run_baseline.sh: No such file or directory`

You are in the wrong directory. You probably typed `cd` with no arguments and ended up in your home directory.

Go back:

```bash
cd "/media/gaurav/New Volume/projects/robotics/f1tenth-autonomy"
bash scripts/run_baseline.sh
```

### Python errors mentioning `rclpy` or `yaml`

Source `env.sh` in that terminal and make sure `which python3` points to `/usr/bin/python3`.

### Permission denied under `/home/gaurav/.ros`

Source `env.sh`. It sets `ROS_HOME` inside the project. If you are in another shell, source it there too.

### FastRTPS shared memory errors

You may see messages like:

```text
Failed to create segment ... Permission denied
Unable to Register SHM Transport
```

On this sandboxed machine, `/dev/shm` access is restricted. The ROS communication falls back to UDP. The run still works. The messages are noisy but not fatal.

### Gym warnings about NumPy 2.0 or an old Gym version

The F1TENTH simulator is built on Gym 0.26.2. It emits warnings about being old. That is expected for this version.

### RViz says `GLSL link result: active samplers with a different type...`

This is a known RViz/OpenGL warning. The live view was verified on this machine and the map still rendered. The message is not a controller failure.

### RViz window does not open

Run from a desktop terminal, not a remote or headless shell. Check:

```bash
echo $DISPLAY
```

If it is empty, the graphical session is not connected to that terminal.

### `Failed to open /home/gaurav/.rviz2/persistent_settings for writing`

This can happen when RViz runs inside a restricted sandbox. It only affects saving RViz UI preferences. The window and map still work.

### `A message was lost` when using `ros2 topic echo`

The topics are high rate. A lost echo message does not mean the controller is broken. The simulation and bag contain the data.

### The car does not move

Check that both nodes are running:

```bash
ros2 node list
```

Check that `/drive` has a publisher and subscriber:

```bash
ros2 topic info /drive
```

Check that the controller is subscribed to the correct odometry topic:

```bash
ros2 topic info /ego_racecar/odom
```

If both nodes are running but no data appears, confirm you sourced `env.sh` in the same terminal and that the `ROS_DOMAIN_ID` is the same.

### The car stops before a lap

You may have pressed `Ctrl+C`. That stops the run. Pressing `Ctrl+C` does not mean the project failed.

### The process stays alive after the lap

That is expected. The controller stops the car and logs a message, but ROS nodes keep running. Press `Ctrl+C`.

### The stored trajectory image does not update after my run

`run_baseline.sh` does not record a bag automatically. The image is from the last recorded and analyzed run. Recording is a separate step:

```bash
ros2 bag record -o results/my_run_bag --topics /ego_racecar/odom /ego_racecar/collision
```

Then run the analyzer. More advanced recording is a later improvement.

---

## 15. How we should work together

You asked to understand what is happening instead of watching me do everything. I will use this loop from now on:

1. I explain the concept or change in plain language.
2. I make the smallest change.
3. You run the command.
4. You paste the output or error.
5. We interpret the output together.
6. Only then do we move to the next change.

If I ever make a change without explaining why, stop me. The goal is for you to be able to explain this project in an interview, not only to have a repository with my work in it.

For now, we are intentionally slowing down. The sequence is:

1. Fix the build. Done.
2. Run the baseline yourself. Done.
3. Understand the output and the topic flow.
4. Watch it live in RViz. Done.
5. Add the safety layer. Done.
6. Upgrade the safety layer to speed-dependent braking and TTC. Done.
7. Add map-prior wall filtering and show the ablation. Done.
8. Add a cooperative moving-opponent test. Done.
9. Add a braking opponent. Done.
10. Add a cut-in opponent. Done.
11. Add localization error testing. Done.
12. Compare controllers. Done.
13. Then move to online racing and planning.
14. Then return to GitHub maintenance and profile polish.

---

## 16. Quick reference

### Start the baseline in one copy-paste block

```bash
cd "/media/gaurav/New Volume/projects/robotics/f1tenth-autonomy"
source env.sh
cd sim_ws
colcon build --symlink-install
cd ..
bash scripts/run_baseline.sh

# Optional live RViz view
bash scripts/run_baseline_viz.sh

# Safety mode (map-aware)
bash scripts/run_safety.sh
bash scripts/run_safety_viz.sh

# Front-cone ablation
bash scripts/run_safety_front_cone.sh
bash scripts/run_safety_front_cone_viz.sh

# Static obstacle test
bash scripts/run_safety_obstacle.sh

# Moving opponent test
bash scripts/run_safety_moving_obstacle.sh
bash scripts/run_safety_moving_obstacle_viz.sh

# Braking opponent test
bash scripts/run_safety_braking_opponent.sh
bash scripts/run_safety_braking_opponent_viz.sh

# Cut-in opponent test
bash scripts/run_safety_cutin_opponent.sh
bash scripts/run_safety_cutin_opponent_viz.sh

# Localization-error test
bash scripts/run_safety_localization_error.sh
bash scripts/run_safety_localization_error_viz.sh

# Controller comparison
bash scripts/run_controller_pure_pursuit.sh
bash scripts/run_controller_stanley.sh
bash scripts/run_controller_mppi.sh
```

### Stop it

Press `Ctrl+C` in the terminal running the launch.

### Run the tests

```bash
cd "/media/gaurav/New Volume/projects/robotics/f1tenth-autonomy"
source env.sh
cd sim_ws
colcon test --packages-select my_racing_controller
colcon test-result --verbose
```

### Watch topics in a second terminal

```bash
cd "/media/gaurav/New Volume/projects/robotics/f1tenth-autonomy"
source env.sh
ros2 node list
ros2 topic list
ros2 topic echo /ego_racecar/odom --once
```

### Where the important files are

```text
README.md                                      project overview
AUDIT.md                                       technical findings and results
HANDOFF.md                                     original project brief
START_HERE.md                                  this file
env.sh                                         environment setup
scripts/run_baseline.sh                        start the headless run
scripts/run_baseline_viz.sh                    start the run with live RViz
scripts/run_safety.sh                          start with map-aware LiDAR safety
scripts/run_safety_viz.sh                      start safety with live RViz
scripts/run_safety_front_cone.sh               front-cone ablation
scripts/run_safety_front_cone_viz.sh           front-cone ablation with RViz
scripts/run_safety_obstacle.sh                 static obstacle stop test
scripts/run_safety_moving_obstacle.sh           cooperative moving opponent test
scripts/run_safety_moving_obstacle_viz.sh       moving opponent test with RViz
scripts/run_safety_braking_opponent.sh          braking opponent stop test
scripts/run_safety_braking_opponent_viz.sh      braking opponent test with RViz
scripts/run_safety_cutin_opponent.sh            cut-in opponent test
scripts/run_safety_cutin_opponent_viz.sh        cut-in opponent test with RViz
scripts/run_safety_localization_error.sh       safety pose-error test
scripts/run_safety_localization_error_viz.sh   pose-error test with RViz
scripts/run_controller_pure_pursuit.sh         Pure Pursuit controller
scripts/run_controller_stanley.sh              Stanley controller
scripts/run_controller_mppi.sh                 sampling MPPI controller
scripts/analyze_bag.py                         measure a recorded run
scripts/plot_trajectory.py                     draw the path
sim_ws/src/my_racing_controller/               controller, launch, tests, map, raceline
sim_ws/src/f1tenth_gym_ros/                    simulator bridge and upstream patches
results/baseline_analysis/trajectory.png       current result image
```

### The main topic contract

| Topic | Type | Direction |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | bridge output |
| `/drive` | `ackermann_msgs/msg/AckermannDriveStamped` | bridge input |
| `/ego_racecar/odom` | `nav_msgs/msg/Odometry` | bridge output, controller input |
| `/ego_racecar/collision` | `std_msgs/msg/Bool` | bridge output |
| `/tracked_path` | `nav_msgs/msg/Path` | controller output |
| `/safety/speed_limit` | `std_msgs/msg/Float32` | safety node output, controller input |
| `/safety/front_clearance` | `std_msgs/msg/Float32` | safety node output |
| `/safety/stop_distance` | `std_msgs/msg/Float32` | speed-dependent stopping distance |
| `/safety/time_to_collision` | `std_msgs/msg/Float32` | clearance divided by current speed |

---

## 17. One last mental model

If you forget everything else, remember this:

- The simulator is the **world**.
- The bridge is the **translator**.
- The safety node is the **guardian** that watches the front cone.
- The controller is the **driver**.
- `/drive` is the **steering wheel and pedal**.
- `/scan` is the **eyes**.
- `/ego_racecar/odom` is the **sense of where the car is**.
- The bag recorder is the **dashcam**.
- The analysis script is the **scoreboard**.
- The Nürburgring map is the **road**.
- The raceline is the **ideal line around the road**.
