# RI Course Project — Collaborative SLAM

ROS 2 Jazzy package for a collaborative SLAM project with three TurtleBot3
Burger robots, each equipped with a 2D lidar. Both a Gazebo (3D) backend and a
lightweight kinematic 2D backend are provided; they expose the same ROS
interface, so drivers, SLAM nodes and visualization work unchanged.

## Prerequisites

- Ubuntu 24.04 and ROS 2 Jazzy
- Gazebo Harmonic with `ros_gz_sim`
- TurtleBot3 simulation models (`turtlebot3_gazebo`)
- `colcon` and the ROS 2 build tools
- Python packages already used by the project (`numpy`, `opencv-python`,
  `matplotlib`) for the 2D backend and geometry helpers

Install any missing ROS dependencies with `rosdep` from the workspace:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

## Build and launch

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ri_course_project --symlink-install
source install/setup.bash
ros2 launch ri_course_project simulation.launch.py
```

Three robots are spawned at the poses defined in
`launch/simulation.launch.py`. The TurtleBot3 Burger model is provided by
`turtlebot3_gazebo`.

## 2D simulation and visualization

A lightweight kinematic 2D backend is available alongside the Gazebo 3D
simulation. It reads the same generated SDF world, spawns the robots at the
same poses and exposes the exact same ROS interface (topics, message types,
TF frames and `/clock`), so drivers, SLAM nodes and RViz work unchanged:

```bash
# 2D simulation with the Matplotlib viewer
ros2 launch ri_course_project simulation.launch.py visualization:=2d

# 2D simulation accelerated 5x (simulated time)
ros2 launch ri_course_project simulation.launch.py visualization:=2d time_scale:=5.0

# 2D simulation accelerated 10x with physics substeps
ros2 launch ri_course_project simulation.launch.py \
  visualization:=2d time_scale:=10.0 substeps:=2

# 2D simulation at maximum speed (CPU-bound, ignores time_scale)
ros2 launch ri_course_project simulation.launch.py visualization:=2d max_speed:=true

# 2D simulation without the viewer window
ros2 launch ri_course_project simulation.launch.py visualization:=2d show_2d_viewer:=false

# 2D simulation without the per-robot RViz windows
ros2 launch ri_course_project simulation.launch.py visualization:=2d rviz:=false

# 2D simulation with the circle driver instead of the frontier explorers
ros2 launch ri_course_project simulation.launch.py visualization:=2d drive_in_circles:=true
```

`visualization` defaults to `3d` (Gazebo). `time_scale` (default `5.0`)
multiplies simulated time in the 2D backend, `substeps` (default `1`) adds
physics substeps per tick to keep integration stable at high `time_scale`,
`max_speed:=true` advances the 2D simulation as fast as the CPU allows, and
`show_2d_viewer` (default `true`) controls whether the Matplotlib window is
opened.

Both backends launch the same controllers behind the scenes: one
`slam_toolbox` instance per robot, one `frontier_explorer` per robot, the
`fleet_coordinator` when `reunion:=true`, and `bot_comm` for inter-robot
communication. The 2D simulator also publishes `/robot_N/world_pose` like the
Gazebo pose bridge, so the coordinator works identically in both modes.
`drive_in_circles` defaults to `false` in both modes; set
`drive_in_circles:=true` to drive the robots in circles instead of using the
frontier explorers.

After generating the world, the simulator checks each spawn against its walls
and other robots using a 0.15 m clearance radius for the Burger footprint.
Blocked poses move to a nearby free position on a 5 cm grid; launch fails if
none is found. Both backends use the same validated positions.

The per-robot RViz windows (SLAM map, scan, fleet hypotheses and rendezvous
path) are launched in both modes when `rviz:=true` (the default). Disable them
with `rviz:=false` to keep only the lightweight 2D viewer. The generated RViz
configs are saved under `~/.ros/ri_course_project/rviz/robot_N.rviz` and can be
opened manually:

```bash
rviz2 -d ~/.ros/ri_course_project/rviz/robot_1.rviz
```

The 2D viewer subscribes to `/robot_N/odom`, `/robot_N/scan`, and the fleet
communication topics (`/fleet/visibility`, `/fleet/met_pairs`,
`/fleet/meeting`), so it can also be launched on its own to display data from
the 3D Gazebo backend:

```bash
ros2 run ri_course_project planar_viewer --ros-args \
  -p world_file:=$HOME/.ros/ri_course_project/maps/collaborative_slam_seed_42.sdf
```

Omit `world_file` to display only the robots and their scans without the static
world. The 2D simulator can likewise be started standalone:

```bash
ros2 run ri_course_project planar_simulator --ros-args \
  -p world_file:=$HOME/.ros/ri_course_project/maps/collaborative_slam_seed_42.sdf
```

## Reproducible random maps

The launch file generates a bounded world with randomly placed obstacles.
Generated worlds are saved under `~/.ros/ri_course_project/maps/`. Reuse the
same seed and obstacle count to reproduce the same map:

```bash
ros2 launch ri_course_project simulation.launch.py seed:=42 obstacle_count:=18
```

Change `seed` to generate a different layout. Spawn positions are checked
against the resulting world before robots are started.
The default WFC grid is 16 × 13 cells; override it with the `grid_width`
and `grid_height` launch arguments.

## Robot movement

By default the three robots are driven by the frontier explorers in both 2D
and 3D modes. Enable the circle driver instead with
`drive_in_circles:=true`. To start the circle driver separately:

```bash
ros2 run ri_course_project circle_driver
```

The driver publishes `geometry_msgs/msg/Twist` commands to
`/robot_1/cmd_vel`, `/robot_2/cmd_vel`, and `/robot_3/cmd_vel`. Its speed
parameters can be overridden with ROS parameters:

```bash
ros2 run ri_course_project circle_driver --ros-args \
  -p linear_speed:=0.15 -p angular_speed:=0.4
```

The launch file creates a model SDF for each robot so its DiffDrive plugin
listens on a unique Gazebo topic (`/model/robot_N/cmd_vel`) instead of the
upstream model's shared `/cmd_vel`. To inspect the ROS publisher and Gazebo
subscriber:

```bash
ros2 topic info /robot_1/cmd_vel --verbose
gz topic -i -t /model/robot_1/cmd_vel
```

To publish a one-off circle command to a single robot, first disable the
automatic driver and then publish a velocity command:

```bash
ros2 launch ri_course_project simulation.launch.py drive_in_circles:=false
ros2 topic pub -r 10 /robot_1/cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.15}, angular: {z: 0.4}}"
```

## Sensor and state topics

Each robot exposes its lidar scans, IMU, odometry and ground-truth pose to ROS:

- `/robot_N/scan` (`sensor_msgs/msg/LaserScan`) — raw scan, used by the
  reactive controller (includes other robots).
- `/robot_N/scan_slam` (`sensor_msgs/msg/LaserScan`) — filtered scan,
  used by `slam_toolbox` (other robots are removed and replaced by `inf`).
- `/robot_N/imu` (`sensor_msgs/msg/Imu`).
- `/robot_N/odom` (`nav_msgs/msg/Odometry`).
- `/robot_N/world_pose` (`geometry_msgs/msg/PoseStamped`) — ground-truth pose
  in the world frame, published by both backends.
- `/tf` (`tf2_msgs/msg/TFMessage`), with robot-specific odometry frame names.
- `/clock` (`rosgraph_msgs/msg/Clock`).

Check the topics and message rates after launching:

```bash
ros2 topic list
ros2 topic hz /robot_1/scan
ros2 topic hz /robot_1/scan_slam
ros2 topic echo --once /robot_1/odom
ros2 topic echo --once /robot_1/world_pose
ros2 topic echo --once /clock
```

The launch file also publishes the fixed transforms from each robot's
`base_footprint` to its `base_scan` and `imu_link`, using the sensor poses
from the Gazebo SDF. Together with the bridged odometry transform, this
connects each scan to its robot's odometry frame.

## Collaborative mapping and inter-robot communication

Each robot runs its own `slam_toolbox` instance on `/robot_N/scan_slam`, so
the robots never map each other as walls. Collaboration is handled by three
nodes:

### `bot_comm`

- Subscribes to `/robot_N/world_pose`.
- Computes which robots can see each other (`visibility_distance`, default
  2.5 m) and which pairs have physically met (`met_distance`, default 0.9 m).
- Publishes:

  - `/fleet/visibility` (`std_msgs/String`, JSON graph).
  - `/robot_N/visible_bots` (`std_msgs/String`, JSON list).
  - `/fleet/met_pairs` (`std_msgs/String`, JSON list of met pairs).
  - `/fleet/meeting` (`std_msgs/Bool`).

`MEETING` is triggered when the graph of met pairs is connected (by default)
or when every pair has met directly if `require_all_pairs:=true`.

### `fleet_coordinator`

- Subscribes to `/fleet/visibility`, `/fleet/meeting`, `/robot_N/map` and
  `/robot_N/world_pose`.
- When two robots see each other and have not met yet, it plans an A* path in
  each robot's own map towards the other robot's estimated position (using the
  world pose + TF, no cross-map matching is needed) and publishes
  `/robot_N/reunion_path`.

- Publishes `/robot_N/reunion_wait` (`Bool`) when a robot has no path and must
  wait for its partner.
- Once the pair is closer than `met_distance`, the rendezvous is considered
  complete: paths are cleared, the pair is marked as met, and a short
  `met_cooldown` (default 5 s) disables collision arbitration for that pair so
  they can separate and resume exploration.

- If a robot has no path, the partner waits instead of both moving.
- Collision arbitration retires the robot with the smaller known map area.
  `remove_collided` is automatically disabled in 2D (no Gazebo model to
  remove).

- Stops all coordination when `MEETING` is received.

### `frontier_explorer`

- Explores the robot's own map using frontier clustering and a reactive
  potential field built from the raw scan.
- Follows `/robot_N/reunion_path` when a rendezvous is active, and stops
  while `/robot_N/reunion_wait` is true.
- Stops exploration when `/fleet/meeting` becomes true.
- Resumes exploration as soon as a rendezvous is cleared, so robots can meet
  other partners and keep mapping.

## Launch arguments for collaboration

| Argument | Default | Description |
| --- | --- | --- |
| `reunion` | `true` | Enable `fleet_coordinator`. |
| `visibility_distance` | `2.5` | Distance under which two robots see each other. |
| `met_distance` | `0.9` | Distance under which a rendezvous is considered met. |
| `met_cooldown` | `5.0` | Seconds of collision-arbitration immunity after a meeting. |
| `require_all_pairs` | `false` | Require every pair to meet directly for `MEETING`. |
| `debug_control` | `false` | Log frontier controller state once per second. |

## 2D viewer

- Dashed green lines between robots that currently see each other.
- Thick yellow lines between pairs that have already met.
- A `Met pairs: ...` banner listing pairs that have met.
- `MEETING ✔` when the meeting signal is active.

## Known limitations

- In 2D, `max_speed:=true` can make `slam_toolbox` drop scans because TF lags
  behind simulated time; prefer `time_scale:=5.0` or `10.0` with
  `substeps:=2` for stable runs.
- The 2D backend has no Gazebo model, so `remove_collided` is disabled there;
  retired robots simply stop moving.
- The `planar_viewer` Tkinter callback may print a `KeyboardInterrupt`
  traceback on Ctrl-C; this is harmless.

## LIDAR visualization

To visualize the LIDAR in RViz, run `rviz2` in a terminal.

1. Go to **Global Options → Fixed Frame** and enter `robot_N/odom`.
2. Click **Add**, select **Laser Scan**, then repeat for **Axes**.
3. Under **Topic** in **Laser Scan**, enter `/robot_N/scan` (or
   `/robot_N/scan_slam` to see the filtered scan used by SLAM).
4. Under **Reference Frame** in **Axes**, enter `/robot_N/base_scan`.

Replace `N` with the number of the robot you want to test.