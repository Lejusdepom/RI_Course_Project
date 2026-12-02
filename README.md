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

Three robots are spawned in a basic world at the poses defined in
`launch/simulation.launch.py`. The robot model is the TurtleBot3 Burger
provided by `turtlebot3_gazebo`.
