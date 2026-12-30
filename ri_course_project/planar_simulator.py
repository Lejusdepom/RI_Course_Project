"""Fast 2D kinematic simulator exposing the same ROS interface as Gazebo."""

import math
import time

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from ri_course_project.planar_robot import PlanarRobot
from ri_course_project.planar_world import find_spawn_positions, load_world_file
from ri_course_project.random_map import SPAWN_POSES
from ri_course_project.robot_interface import (
    LIDAR_SPEC,
    ROBOT_NAMES,
    SENSOR_FRAME_POSES,
    base_frame,
    cmd_vel_topic,
    imu_frame,
    imu_topic,
    odom_frame,
    odom_topic,
    robot_frame,
    robot_topic,
    scan_frame,
    scan_topic,
)


def time_message(seconds: float) -> Time:
    seconds = max(0.0, float(seconds))
    sec = int(math.floor(seconds))
    nanosec = int(round((seconds - sec) * 1_000_000_000))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return Time(sec=sec, nanosec=nanosec)


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    half_yaw = yaw / 2.0
    return 0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)


def static_transforms_for(robot_names: list[str], stamp: Time) -> list[TransformStamped]:
    transforms = []
    for frame_suffix in SENSOR_FRAME_POSES:
        pose = SENSOR_FRAME_POSES[frame_suffix]
        qx, qy, qz, qw = quaternion_from_yaw(pose[5])
        for robot_name in robot_names:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = base_frame(robot_name)
            transform.child_frame_id = robot_frame(robot_name, frame_suffix)
            transform.transform.translation.x = pose[0]
            transform.transform.translation.y = pose[1]
            transform.transform.translation.z = pose[2]
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            transforms.append(transform)
    return transforms


def _covariance(diagonal_value: float) -> list[float]:
    covariance = [0.0] * 36
    for index in range(6):
        covariance[index * 6 + index] = diagonal_value
    return covariance


POSE_COVARIANCE = _covariance(1e-4)
TWIST_COVARIANCE = _covariance(1e-4)


class PlanarSimulator(Node):
    def __init__(self) -> None:
        super().__init__('planar_simulator')

        self.robot_names = self._read_robot_names()
        self.world_file = str(self.declare_parameter('world_file', '').value)
        if not self.world_file:
            raise ValueError(
                'world_file parameter is required (generated SDF world path)'
            )
        self.world = load_world_file(self.world_file)

        self.step_size = self._positive_float('step_size', 0.01)
        self.tick_rate = self._positive_float('tick_rate', 100.0)
        self.time_scale = self._positive_float('time_scale', 1.0)
        self.scan_rate = self._positive_float('scan_rate', LIDAR_SPEC.update_rate)
        self.odom_rate = self._positive_float('odom_rate', 30.0)
        self.imu_rate = self._positive_float('imu_rate', 100.0)
        self.max_speed = bool(self.declare_parameter('max_speed', False).value)
        self.substeps = int(self.declare_parameter('substeps', 1).value)

        if len(self.robot_names) > len(SPAWN_POSES):
            raise ValueError(
                f'At most {len(SPAWN_POSES)} robots are supported by the default '
                'spawn poses'
            )

        default_spawns = [
            coordinate for pose in SPAWN_POSES for coordinate in pose
        ]
        spawn_values = self.declare_parameter('spawn_positions', default_spawns).value
        if len(spawn_values) % 2 or len(spawn_values) < 2 * len(self.robot_names):
            raise ValueError('spawn_positions must contain an x and y for each robot')
        proposed_spawns = [
            (float(spawn_values[index]), float(spawn_values[index + 1]))
            for index in range(0, 2 * len(self.robot_names), 2)
        ]
        spawn_poses = find_spawn_positions(self.world, proposed_spawns)
        for name, proposed, actual in zip(
            self.robot_names, proposed_spawns, spawn_poses, strict=True
        ):
            if proposed != actual:
                self.get_logger().warning(
                    f'{name} spawn {proposed} is blocked; using {actual}'
                )

        scan_pose = SENSOR_FRAME_POSES['base_scan']
        self.robots = [
            PlanarRobot(
                name,
                x=x,
                y=y,
                lidar_offset=(scan_pose[0], scan_pose[1]),
            )
            for name, (x, y) in zip(
                self.robot_names,
                spawn_poses,
                strict=True,
            )
        ]

        self._command_subscriptions = []
        self._scan_publishers = {}
        self._scan_slam_publishers = {}
        self._odom_publishers = {}
        self._imu_publishers = {}
        self._world_pose_publishers = {}
        for robot in self.robots:
            self._scan_publishers[robot.name] = self.create_publisher(
                LaserScan, scan_topic(robot.name), 10
            )
            self._scan_slam_publishers[robot.name] = self.create_publisher(
                LaserScan, robot_topic(robot.name, 'scan_slam'), 10
            )
            self._odom_publishers[robot.name] = self.create_publisher(
                Odometry, odom_topic(robot.name), 10
            )
            self._imu_publishers[robot.name] = self.create_publisher(
                Imu, imu_topic(robot.name), 10
            )
            self._world_pose_publishers[robot.name] = self.create_publisher(
                PoseStamped, robot_topic(robot.name, 'world_pose'), 10
            )
            self._command_subscriptions.append(
                self.create_subscription(
                    Twist,
                    cmd_vel_topic(robot.name),
                    lambda message, target=robot: self._on_command(message, target),
                    10,
                )
            )

        self._clock_publisher = self.create_publisher(Clock, '/clock', 10)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._static_broadcaster = StaticTransformBroadcaster(self)
        self._static_broadcaster.sendTransform(
            static_transforms_for(self.robot_names, time_message(0.0))
        )

        self._sim_time = 0.0
        self._next_scan_time = 0.0
        self._next_odom_time = 0.0
        self._next_imu_time = 0.0
        self._timer = self.create_timer(1.0 / self.tick_rate, self._tick)

        self.get_logger().info(
            'Planar simulator ready for '
            f'{", ".join(self.robot_names)} in {self.world_file} '
            f'({len(self.world.boxes)} static boxes, '
            f'time_scale={self.time_scale}, max_speed={self.max_speed}, '
            f'substeps={self.substeps})'
        )

    def _read_robot_names(self) -> list[str]:
        value = self.declare_parameter(
            'robot_names', list(ROBOT_NAMES)
        ).value
        names = [str(name) for name in value]
        if not names or any(not name for name in names):
            raise ValueError('robot_names must contain at least one non-empty name')
        if len(set(names)) != len(names):
            raise ValueError('robot_names must be unique')
        return names

    def _positive_float(self, name: str, default: float) -> float:
        value = float(self.declare_parameter(name, float(default)).value)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be a positive finite number')
        return value

    def _on_command(self, message: Twist, robot: PlanarRobot) -> None:
        linear = float(message.linear.x)
        angular = float(message.angular.z)
        if not math.isfinite(linear) or not math.isfinite(angular):
            self.get_logger().warning(
                f'Ignoring non-finite velocity command for {robot.name}'
            )
            return
        robot.set_velocity(linear, angular)

    def _tick(self) -> None:
        if self.max_speed:
            self._advance_max_speed()
        else:
            self._advance(self.time_scale * self.substeps / self.tick_rate)

        stamp = time_message(self._sim_time)
        self._publish_clock(stamp)

        if self._sim_time + 1e-9 >= self._next_scan_time:
            self._publish_scans(stamp)
            self._next_scan_time = self._next_due(
                self._next_scan_time, 1.0 / self.scan_rate
            )
        if self._sim_time + 1e-9 >= self._next_odom_time:
            self._publish_odometry(stamp)
            self._next_odom_time = self._next_due(
                self._next_odom_time, 1.0 / self.odom_rate
            )
        if self._sim_time + 1e-9 >= self._next_imu_time:
            self._publish_imu(stamp)
            self._next_imu_time = self._next_due(
                self._next_imu_time, 1.0 / self.imu_rate
            )

    def _advance(self, duration: float) -> None:
        remaining = duration
        while remaining > 1e-12:
            dt = min(self.step_size, remaining)
            self._step_robots(dt)
            remaining -= dt

    def _advance_max_speed(self) -> None:
        deadline = time.monotonic() + 1.0 / self.tick_rate
        while True:
            for _ in range(self.substeps):
                self._step_robots(self.step_size)
            if time.monotonic() >= deadline:
                break

    def _step_robots(self, dt: float) -> None:
        for robot in self.robots:
            robot.step(dt)
        self._sim_time += dt

    def _next_due(self, current_due: float, period: float) -> float:
        if current_due > self._sim_time + 1e-9:
            return current_due
        missed = math.floor((self._sim_time - current_due) / period) + 1
        return current_due + missed * period

    def _publish_clock(self, stamp: Time) -> None:
        message = Clock()
        message.clock = stamp
        self._clock_publisher.publish(message)

    def _publish_scans(self, stamp: Time) -> None:
        positions = [(robot.x, robot.y) for robot in self.robots]
        for index, robot in enumerate(self.robots):
            others = [
                positions[other_index]
                for other_index in range(len(positions))
                if other_index != index
            ]

            raw = LaserScan()
            raw.header.stamp = stamp
            raw.header.frame_id = scan_frame(robot.name)
            raw.angle_min = LIDAR_SPEC.angle_min
            raw.angle_max = LIDAR_SPEC.angle_max
            raw.angle_increment = LIDAR_SPEC.angle_increment
            raw.time_increment = 1.0 / LIDAR_SPEC.update_rate / LIDAR_SPEC.samples
            raw.scan_time = 1.0 / LIDAR_SPEC.update_rate
            raw.range_min = LIDAR_SPEC.range_min
            raw.range_max = LIDAR_SPEC.range_max
            raw.ranges = [
                float(distance)
                for distance in robot.laser_ranges(self.world, LIDAR_SPEC)
            ]
            self._scan_publishers[robot.name].publish(raw)

            filtered = LaserScan()
            filtered.header = raw.header
            filtered.angle_min = raw.angle_min
            filtered.angle_max = raw.angle_max
            filtered.angle_increment = raw.angle_increment
            filtered.time_increment = raw.time_increment
            filtered.scan_time = raw.scan_time
            filtered.range_min = raw.range_min
            filtered.range_max = raw.range_max
            filtered.ranges = [
                float(distance)
                for distance in robot.laser_ranges_filtered(
                    self.world, others, LIDAR_SPEC
                )
            ]
            self._scan_slam_publishers[robot.name].publish(filtered)

    def _publish_odometry(self, stamp: Time) -> None:
        transforms = []
        for robot in self.robots:
            state = robot.state()
            qx, qy, qz, qw = quaternion_from_yaw(state.yaw)

            message = Odometry()
            message.header.stamp = stamp
            message.header.frame_id = odom_frame(robot.name)
            message.child_frame_id = base_frame(robot.name)
            message.pose.pose.position.x = state.x
            message.pose.pose.position.y = state.y
            message.pose.pose.position.z = 0.0
            message.pose.pose.orientation.x = qx
            message.pose.pose.orientation.y = qy
            message.pose.pose.orientation.z = qz
            message.pose.pose.orientation.w = qw
            message.pose.covariance = list(POSE_COVARIANCE)
            message.twist.twist.linear.x = state.linear_velocity
            message.twist.twist.angular.z = state.angular_velocity
            message.twist.covariance = list(TWIST_COVARIANCE)
            self._odom_publishers[robot.name].publish(message)

            world_pose = PoseStamped()
            world_pose.header.stamp = stamp
            world_pose.header.frame_id = 'world'
            world_pose.pose.position.x = state.x
            world_pose.pose.position.y = state.y
            world_pose.pose.position.z = 0.0
            world_pose.pose.orientation.x = qx
            world_pose.pose.orientation.y = qy
            world_pose.pose.orientation.z = qz
            world_pose.pose.orientation.w = qw
            self._world_pose_publishers[robot.name].publish(world_pose)

            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = odom_frame(robot.name)
            transform.child_frame_id = base_frame(robot.name)
            transform.transform.translation.x = state.x
            transform.transform.translation.y = state.y
            transform.transform.translation.z = 0.0
            transform.transform.rotation.x = qx
            transform.transform.rotation.y = qy
            transform.transform.rotation.z = qz
            transform.transform.rotation.w = qw
            transforms.append(transform)

        self._tf_broadcaster.sendTransform(transforms)

    def _publish_imu(self, stamp: Time) -> None:
        for robot in self.robots:
            state = robot.state()
            qx, qy, qz, qw = quaternion_from_yaw(state.yaw)
            message = Imu()
            message.header.stamp = stamp
            message.header.frame_id = imu_frame(robot.name)
            message.orientation.x = qx
            message.orientation.y = qy
            message.orientation.z = qz
            message.orientation.w = qw
            message.angular_velocity.z = state.angular_velocity
            message.linear_acceleration.x = 0.0
            message.linear_acceleration.y = state.linear_velocity * state.angular_velocity
            message.linear_acceleration.z = 0.0
            self._imu_publishers[robot.name].publish(message)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PlanarSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()