# Start custom_robot

## 1. Build custom_robot

Run this from the project root:

```bash
source /opt/ros/jazzy/setup.bash
cmake -S custom_robot -B custom_robot/build -DCMAKE_BUILD_TYPE=Release
cmake --build custom_robot/build --parallel
```

## 2. Build the ROS package

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ri_course_project --symlink-install
source install/setup.bash
```

## 3. Start the simulation

Run this from the project root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch ri_course_project simulation_mac.launch.py
```

This starts Gazebo with the GUI and all robots, as well as the RViz SLAM windows.

If the graphics fail, run without the Gazebo window:

```bash
ros2 launch ri_course_project simulation_mac.launch.py gui:=false
```
