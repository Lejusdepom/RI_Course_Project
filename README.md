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

## Reproducible random maps

The launch file generates a bounded world with randomly placed obstacles.
Generated worlds are saved under `~/.ros/ri_course_project/maps/`. Reuse the
same seed and obstacle count to reproduce the same map:

```bash
ros2 launch ri_course_project simulation.launch.py seed:=42 obstacle_count:=18
```

Change `seed` to generate a different layout. Obstacles are kept clear of the
three initial robot positions and do not overlap one another.

## Robot movement

By default, the three robots continuously drive in circles. Disable this
behavior when launching with `drive_in_circles:=false`. To start the circle
driver separately:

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

To visualize robot 1's scan in RViz, stop any temporary `lidar_view` static
transform publisher, run `rviz2 --ros-args -p use_sim_time:=true`, set
**Fixed Frame** to `robot_1/odom`, and add a **LaserScan** display with topic
`/robot_1/scan`. Other ROS nodes using simulation time should also set
`use_sim_time:=true`. This does not yet provide a robot model or a SLAM map
in RViz.

Check the full transform chain with:

```bash
ros2 run tf2_ros tf2_echo robot_1/odom robot_1/base_scan
```
