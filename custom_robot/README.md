# Standalone TurtleBot3 Burger-compatible robot

This model uses Gazebo Harmonic's DiffDrive, IMU and Physics systems. A C++ system
publishes the LiDAR scan from CPU collision queries. The test world contains two
independently controlled robots, a floor, two walls and a spherical obstacle.

## Build and run

Use Ubuntu 24.04 ARM64 with ROS 2 Jazzy, a C++17 compiler, CMake and Gazebo
Harmonic. The build needs the CMake and header packages for Gazebo Sim 8.15 or
newer in the Harmonic series, Plugin 2, Transport 13 and Messages 10. The
Jazzy Gazebo vendor packages supply those dependencies on the tested VM.
The server uses the DART implementation from Gazebo Physics 7 with its ODE
collision detector. ROS checks need Python 3, `rclpy`, `ros_gz_bridge`,
`launch_ros`, `tf2_ros`, and the corresponding ROS interface packages.

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash
cmake -S custom_robot -B custom_robot/build -DCMAKE_BUILD_TYPE=Release
cmake --build custom_robot/build --parallel
```

Open three terminals in the repository root. In each:

```bash
source /opt/ros/jazzy/setup.bash
export GZ_PARTITION=custom_robot_test ROS_DOMAIN_ID=71
```

Terminal 1, from the VM desktop so that OGRE 1 can access its X11 or XWayland
display:

```bash
custom_robot/scripts/run.sh -v 3
```

If Qt selects Wayland on an XWayland-enabled desktop, use
`QT_QPA_PLATFORM=xcb custom_robot/scripts/run.sh -v 3`. The command also
accepts `-s` for a server-only test. In either mode the LiDAR uses the
same physics system.

Terminal 2:

```bash
ros2 launch custom_robot/scripts/standalone.launch.py
```

Terminal 3, starting with a fresh world and before sending manual commands:

```bash
python3 custom_robot/tests/verify.py
```

Restart Gazebo before repeating the numerical test because it drives both
robots away from their initial positions. For manual checks:

```bash
ros2 topic pub --once /robot_1/cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.15}}'
ros2 topic echo --once /robot_1/odom
ros2 topic echo --once /robot_1/scan
ros2 topic echo --once /robot_2/imu
ros2 topic pub --once /robot_1/cmd_vel geometry_msgs/msg/Twist '{}'
```

Set `linear.x` to a negative value for reverse and `angular.z` to a nonzero
value for a turn. DiffDrive retains the last commanded velocity, so send the
zero Twist to stop.

## Model and interfaces

- The physical SDF comes from the installed Burger model. It retains the
  0.14 m chassis collision, mass and inertias, wheels with 0.033 m radius
  and 0.160 m separation, caster, friction, joints and sensor geometry.
  The original collision shapes also serve as the new visuals. The wheel
  geometry places the chassis bottom about 0.010 m above level ground.
- DiffDrive publishes odometry and dynamic TF at 30 Hz and retains the
  Burger SDF's 1 m/s² forward acceleration limit. The installed model has
  no explicit linear or angular speed cap. This variant explicitly caps
  commands at ±0.22 m/s and ±2.84 rad/s and caps linear deceleration
  at 1 m/s². Commands within those limits use the original wheel kinematics.
- The Gazebo topic prefix is `/model/robot_N/`. The bridge maps
  `cmd_vel`, `scan`, `odom` and `imu` to the corresponding `/robot_N/`
  ROS topics as Twist, LaserScan, Odometry and Imu. It bridges `/clock` and
  `/tf` as in the main project. Static TF supplies
  `robot_N/base_footprint → robot_N/base_scan` and
  `robot_N/base_footprint → robot_N/imu_link`. DiffDrive supplies
  `robot_N/odom → robot_N/base_footprint`.
- The LiDAR frame is at `(-0.032, 0, 0.171)` m relative to the footprint
  with zero rotation. The IMU retains its SDF pose, 200 Hz update setting,
  orientation, acceleration and angular velocity, including the Burger's
  noise parameters. In a future integrated launch, SLAM Toolbox still
  supplies `robot_N/map → robot_N/odom`.

## CPU LiDAR

On each sample tick, the plugin passes 360 rays to Gazebo Sim's
`RaycastData` component on the custom sensor entity. Gazebo Physics
transforms the rays from the moving sensor frame and finds the closest
intersections against the live collision world. The plugin reads those
results after the physics step, applies the Burger's 0.01 m Gaussian noise
to finite hits and publishes Gazebo `LaserScan` with that step's simulation
timestamp. It preserves the original 0–6.28 rad angles, 5 Hz frequency and
0.12–3.5 m range. Misses are `+inf` and hits below the minimum range are
`-inf`. Each robot has its own sensor, ray results and publisher.

The physics API returns the closest intersection without a collision entity
ID. Each ray starts at 0.07 m, beyond the LiDAR housing's 0.0628 m envelope in
the scan plane and inside the 0.12 m blind zone. The range is still measured
from the actual sensor origin. Adding bodywork in that plane would require
checking that clearance again.

Collision geometry determines what the LiDAR can see. Visual-only surfaces
are invisible to it, and geometry coverage follows the selected detector.
DART with ODE is the tested configuration. A detector such as FCL that lacks
raycast support can return misses for the entire scan. The numerical fixture
catches this by requiring finite returns at known distances. The plugin
publishes zero intensity because the physics query has no reflectivity data.
The model carries the original 0.015 m range-resolution field for reference.
The plugin reports continuous physics distances with noise, without quantizing
them. The standard bridge carries the scan timestamp and angles. Scan timing
can be measured from consecutive timestamps.

Gazebo API references: [Sim 8.15 physics ray queries](https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/src/systems/physics/Physics.cc#L4079-L4157)
and [Physics 7.9 DART ray implementation](https://github.com/gazebosim/gz-physics/blob/gz-physics7_7.9.0/dartsim/src/SimulationFeatures.cc#L182-L217).

## Files

```text
custom_robot/
├── .gitignore                    Ignores generated build and Python cache files
├── CMakeLists.txt                Builds libcustom_cpu_lidar.so
├── LICENSE                       Apache 2.0 license for the adapted Burger SDF
├── README.md                     Build, usage, validation and compatibility
├── model.config                  Gazebo model metadata
├── model.sdf                     Robot geometry, physics, sensors and systems
├── prompt.txt                    Original task
├── scripts/
│   ├── prepare_world.py          Expands model includes with unique topics and frames
│   ├── run.sh                    Prepares the fixture and starts Gazebo with OGRE 1
│   └── standalone.launch.py      ROS bridges and static TF for both robots
├── src/
│   └── cpu_lidar.cpp              Physics raycast and LaserScan publisher
├── tests/
│   └── verify.py                 Numerical ROS integration test
└── worlds/
    └── test_world.sdf             Standalone fixture with known collision geometry
```

## Validation

The test checks both robots' scan metadata and simulated timestamps, IMU,
odometry, static and dynamic TF, and stationary stability. It compares scan
readings with distances to two walls, a sphere and the second robot. It
also verifies open space, a moving target, independent robot commands,
forward and reverse motion, in-place turns and combined motion.

The numerical test passed with Gazebo Sim 8.15.0 on the Ubuntu ARM64 VM,
both server-only and with the OGRE 1 GUI active. The GUI log reported VirGL
on the Apple M3 Pro with OpenGL 2.1 and Mesa 25.2.8. The GUI run measured:

| Target | Expected | Measured |
| --- | ---: | ---: |
| East wall | 1.932 m | 1.920 m |
| North wall | 1.900 m | 1.912 m |
| West sphere | 1.369 m | 1.362 m |
| Robot 2 before driving | 0.951 m | 0.962 m |
| Open direction | +∞ | +∞ |

The scan also tracked robot 2 during its drive and after it stopped. Robot 1
odometry reported x = 0.305 m after advancing, x = 0.049 m after reversing,
and yaw = 0.879 rad after turning in place. The existing model configurator
was checked directly for three robot names, including sensor frames and
placement, with matching collision and inertial elements.

## Future integration

Point the existing robot model loader at this `model.sdf` and expose the
plugin library via `GZ_SIM_SYSTEM_PLUGIN_PATH`. The existing
`configure_robot_model` function can rewrite the DiffDrive and sensor
settings for each instance, and `sensor_frame_poses` reads the retained
sensor elements for static TF. Select a ray-capable DART detector in the
generated world and remove the server rendering-sensor system if the
world has no other rendering sensors. Run the GUI with `render_engine:=ogre`.
The existing ROS bridge and SLAM frame configuration already match.
