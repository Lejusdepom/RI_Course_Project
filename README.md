# RI Course Project — Collaborative SLAM

ROS 2 Jazzy starter package for the collaborative SLAM project. This initial
version launches a Gazebo Sim world and three TurtleBot3 Burger robots, each
equipped with a 2D lidar.

## Prerequisites

- Ubuntu 24.04 and ROS 2 Jazzy
- Gazebo Harmonic with `ros_gz_sim`
- TurtleBot3 simulation models (`turtlebot3_gazebo`)
- `colcon` and the ROS 2 build tools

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

Three robots are spawned at the poses defined in `launch/simulation.launch.py`.
The TurtleBot3 Burger model is provided by `turtlebot3_gazebo`.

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

# 2D simulation at maximum speed (CPU-bound, ignores time_scale)
ros2 launch ri_course_project simulation.launch.py visualization:=2d max_speed:=true

# 2D simulation without the viewer window
ros2 launch ri_course_project simulation.launch.py visualization:=2d show_2d_viewer:=false

# 2D simulation without the per-robot RViz windows
ros2 launch ri_course_project simulation.launch.py visualization:=2d rviz:=false

# 2D simulation with the circle driver instead of the frontier explorers
ros2 launch ri_course_project simulation.launch.py visualization:=2d drive_in_circles:=true
```

`visualization` defaults to `3d` (Gazebo). `time_scale` (default `1.0`)
multiplies simulated time in the 2D backend, `max_speed:=true` advances the 2D
simulation as fast as the CPU allows, and `show_2d_viewer` (default `true`)
controls whether the Matplotlib window is opened.

Both backends launch the same controllers behind the scenes: one
`slam_toolbox` instance per robot, one `frontier_explorer` per robot and the
`fleet_coordinator` when `reunion:=true`. The 2D simulator also publishes
`/robot_N/world_pose` like the Gazebo pose bridge, so the coordinator works
identically in both modes. `drive_in_circles` defaults to `false` in both
modes; set `drive_in_circles:=true` to drive the robots in circles instead of
using the frontier explorers.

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

The 2D viewer only subscribes to `/robot_N/odom` and `/robot_N/scan`, so it can
also be launched on its own to display data from the 3D Gazebo backend:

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

Each robot exposes its lidar scan, IMU, and odometry to ROS:

- `/robot_N/scan` (`sensor_msgs/msg/LaserScan`)
- `/robot_N/imu` (`sensor_msgs/msg/Imu`)
- `/robot_N/odom` (`nav_msgs/msg/Odometry`)
- `/tf` (`tf2_msgs/msg/TFMessage`), with robot-specific odometry frame names
- `/clock` (`rosgraph_msgs/msg/Clock`)

Check the topics and message rates after launching:

```bash
ros2 topic list
ros2 topic hz /robot_1/scan
ros2 topic echo --once /robot_1/odom
ros2 topic echo --once /clock
```

The launch file also publishes the fixed transforms from each robot's
`base_footprint` to its `base_scan` and `imu_link`, using the sensor poses
from the Gazebo SDF. Together with the bridged odometry transform, this
connects each scan to its robot's odometry frame.


## LIDAR Visualization
- To visualize the LIDAR in RViz, use the command `rviz2` in the terminal to open the program.
- Go to global options -> Fixed Frame and write `robot_N/odom`.
- Click in the add button below and select **Laser Scan** and repeat for the **Axes**
- Go to **Topic** inside **Laser Scan** and write `/robot_N/scan` 
- Go to **Reference Frame** inside **Axes** and write `/robot_N/base_scan` 

(Replace the N with the number of the robot you want to test)

