"""Numerical ROS integration test. Start with a fresh standalone world."""
import math
from statistics import median
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage


ROBOTS = ('robot_1', 'robot_2')


def stamp(message):
    return message.sec + message.nanosec * 1e-9


def yaw(orientation):
    q = orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def beam(scan, angle):
    angle %= 2 * math.pi
    index = min(round((angle - scan.angle_min) / scan.angle_increment), len(scan.ranges) - 1)
    return scan.ranges[index]


def near(value, expected, tolerance, label):
    assert abs(value - expected) <= tolerance, f'{label}: got {value}, expected {expected}'


class Test:
    def __init__(self):
        self.node = rclpy.create_node('standalone_robot_validation')
        self.clock = 0.0
        self.scans = {name: [] for name in ROBOTS}
        self.odom = {}
        self.imu = {}
        self.dynamic = {}
        self.static = {}
        self.publishers = {}
        for name in ROBOTS:
            self.publishers[name] = self.node.create_publisher(Twist, f'/{name}/cmd_vel', 10)
            self.node.create_subscription(
                LaserScan, f'/{name}/scan', self.scans[name].append, qos_profile_sensor_data
            )
            self.node.create_subscription(
                Odometry, f'/{name}/odom', lambda msg, n=name: self.odom.update({n: msg}),
                qos_profile_sensor_data,
            )
            self.node.create_subscription(
                Imu, f'/{name}/imu', lambda msg, n=name: self.imu.update({n: msg}),
                qos_profile_sensor_data,
            )
        self.node.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.node.create_subscription(
            TFMessage, '/tf', lambda msg: self.on_tf(msg, self.dynamic), qos_profile_sensor_data
        )
        self.node.create_subscription(
            TFMessage, '/tf_static', lambda msg: self.on_tf(msg, self.static),
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def on_clock(self, msg):
        self.clock = stamp(msg.clock)

    @staticmethod
    def on_tf(msg, transforms):
        transforms.update((tf.child_frame_id, tf) for tf in msg.transforms)

    def spin_until(self, condition, action=lambda: None, timeout=30):
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, 'Timed out waiting for standalone simulation'
            action()
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def command(self, name, linear=0.0, angular=0.0):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        self.publishers[name].publish(msg)

    def advance(self, seconds, name='robot_1', linear=0.0, angular=0.0):
        end = self.clock + seconds
        last_command = -math.inf

        def publish():
            nonlocal last_command
            if self.clock - last_command >= 0.05:
                self.command(name, linear, angular)
                last_command = self.clock

        self.spin_until(lambda: self.clock >= end, publish)

    def measure(self, angles, name='robot_1'):
        return [median(beam(scan, angle) for scan in self.scans[name][-3:]) for angle in angles]

    def position(self, name='robot_1'):
        return self.odom[name].pose.pose.position

    def validate(self):
        self.spin_until(lambda: (
            self.clock > 0 and all(len(scans) >= 5 for scans in self.scans.values())
            and len(self.odom) == len(self.imu) == len(self.dynamic) == len(ROBOTS)
            and len(self.static) == 2 * len(ROBOTS)
        ))
        for name in ROBOTS:
            scan = self.scans[name][-1]
            assert scan.header.frame_id == f'{name}/base_scan', scan.header.frame_id
            assert len(scan.ranges) == len(scan.intensities) == 360
            near(scan.angle_min, 0, 1e-6, 'min angle')
            near(scan.angle_max, 6.28, 1e-5, 'max angle')
            near(scan.angle_increment, 6.28 / 359, 1e-6, 'angle increment')
            near(scan.range_min, 0.12, 1e-5, 'min range')
            near(scan.range_max, 3.5, 1e-5, 'max range')
            assert 0 < stamp(scan.header.stamp) <= self.clock + 0.05
            near(stamp(scan.header.stamp) - stamp(self.scans[name][-5].header.stamp),
                 0.8, 0.01, 'four scan intervals')
            assert self.odom[name].header.frame_id == f'{name}/odom'
            assert self.odom[name].child_frame_id == f'{name}/base_footprint'
            assert self.dynamic[f'{name}/base_footprint'].header.frame_id == f'{name}/odom'
            assert self.imu[name].header.frame_id == f'{name}/imu_link'
            for topic in (self.odom[name], self.imu[name]):
                assert 0 < stamp(topic.header.stamp) <= self.clock + 0.05
            imu = self.imu[name]
            near(imu.linear_acceleration.z, 9.81, 0.35, 'stationary IMU z acceleration')
            near(abs(imu.orientation.w), 1.0, 0.02, 'stationary IMU orientation')
            near(imu.angular_velocity.z, 0, 0.03, 'stationary IMU angular velocity')
            for frame in ('base_scan', 'imu_link'):
                tf = self.static[f'{name}/{frame}']
                assert tf.header.frame_id == f'{name}/base_footprint'
                near(tf.transform.translation.x, -0.032 if frame == 'base_scan' else 0,
                     1e-6, f'{frame} static x')
                near(tf.transform.translation.z, 0.171 if frame == 'base_scan' else 0,
                     1e-6, f'{frame} static z')
            near(self.position(name).x, 0, 0.03, f'{name} stationary odometry')

        east, north, west, south, empty = self.measure(
            (0, math.pi / 2, math.pi, 3 * math.pi / 2, 5 * math.pi / 4)
        )
        for result, expected, label in [
            (east, 1.932, 'east wall'), (north, 1.9, 'north wall'),
            (west, 1.369, 'west sphere'), (south, 0.951, 'robot_2 housing'),
        ]:
            near(result, expected, 0.05, label)
        assert empty == math.inf, f'open direction returned {empty}'
        print(f'Stationary ranges [m]: east={east:.3f}, north={north:.3f}, '
              f'west={west:.3f}, robot_2={south:.3f}, open={empty}')

        self.advance(1.7, name='robot_2', linear=0.18)
        in_motion_x = self.position('robot_2').x
        assert self.odom['robot_2'].twist.twist.linear.x > 0.10
        in_motion_angle = math.atan2(-1, in_motion_x + 0.012)
        in_motion_range = beam(self.scans['robot_1'][-1], in_motion_angle)
        near(in_motion_range, math.hypot(1, in_motion_x + 0.012) - 0.0508,
             0.09, 'moving robot_2')
        self.advance(0.7, name='robot_2')
        assert self.position('robot_2').x > 0.20, 'robot_2 did not move forward'
        near(self.position().x, 0, 0.025, 'robot_1 independence')
        assert self.measure((3 * math.pi / 2,))[0] == math.inf
        direction = math.atan2(-1.0, self.position('robot_2').x + 0.012)
        moving_target = self.measure((direction,))[0]
        near(moving_target, math.hypot(1, self.position('robot_2').x + 0.012) - 0.0508,
             0.09, 'relocated robot_2')
        print(f'Robot_2 range [m]: moving={in_motion_range:.3f}, stopped={moving_target:.3f}')

        self.advance(1.7, linear=0.18)
        self.advance(0.7)
        forward_x = self.position().x
        assert forward_x > 0.20, f'forward odometry {forward_x}'
        forward_range = self.measure((0,))[0]
        near(forward_range, east - forward_x, 0.07, 'east wall after moving forward')

        self.advance(1.6, linear=-0.16)
        self.advance(0.7)
        backward_x = self.position().x
        assert forward_x - backward_x > 0.17, f'reverse odometry {backward_x}'
        near(self.measure((0,))[0], east - backward_x, 0.07, 'east wall after reversing')

        self.advance(1.1, angular=0.8)
        self.advance(0.7)
        heading = yaw(self.odom['robot_1'].pose.pose.orientation)
        near(heading, 0.88, 0.13, 'in-place rotation')
        near(self.position().x, backward_x, 0.03, 'rotation displacement')
        near(self.measure((-heading,))[0], 1.9 - backward_x + 0.032 * math.cos(heading),
             0.09, 'east wall after rotation')

        self.advance(1.2, linear=0.12, angular=-0.4)
        self.advance(0.7)
        combined_heading = yaw(self.odom['robot_1'].pose.pose.orientation)
        near(combined_heading, heading - 0.48, 0.12, 'combined-motion heading')
        assert self.position().x - backward_x > 0.07, 'combined-motion displacement'
        near(self.position('robot_2').x, 0.30, 0.06, 'robot_2 stationary after robot_1 commands')
        print(f'Odometry [m, rad]: forward x={forward_x:.3f}, reverse x={backward_x:.3f}, '
              f'rotation={heading:.3f}, combined heading={combined_heading:.3f}')
        print('PASS: standalone motion, LiDAR geometry, IMU, odometry, TF and simulation clock')


def main():
    rclpy.init()
    test = Test()
    try:
        test.validate()
    finally:
        for name in ROBOTS:
            test.command(name)
        test.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
