"""Shared ROS interface contract for every robot backend.

Both the Gazebo (3D) robots and the planar (2D) robots expose the exact same
topics, frames, message types and sensor characteristics.  Keeping the names
in one module guarantees that drivers and SLAM nodes are agnostic to the
simulation backend that produces the data.
"""

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass


ROBOT_NAMES = ('robot_1', 'robot_2', 'robot_3')

# Encloses the Burger's offset base and wheels, with a small safety margin.
SPAWN_CLEARANCE_RADIUS = 0.15

SCAN_SENSOR_NAME = 'hls_lfcd_lds'
IMU_SENSOR_NAME = 'tb3_imu'

# (SDF sensor name, ROS topic suffix, tf frame suffix)
SENSORS = (
    (SCAN_SENSOR_NAME, 'scan', 'base_scan'),
    (IMU_SENSOR_NAME, 'imu', 'imu_link'),
)

# Sensor poses relative to base_footprint (x, y, z, roll, pitch, yaw).
# These match the TurtleBot3 Burger model used by the 3D backend.
SENSOR_FRAME_POSES = {
    'base_scan': (-0.032, 0.0, 0.171, 0.0, 0.0, 0.0),
    'imu_link': (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
}


def robot_topic(robot_name: str, endpoint: str) -> str:
    return f'/{robot_name}/{endpoint}'


def gazebo_topic(robot_name: str, endpoint: str) -> str:
    return f'/model/{robot_name}/{endpoint}'


def cmd_vel_topic(robot_name: str) -> str:
    return robot_topic(robot_name, 'cmd_vel')


def scan_topic(robot_name: str) -> str:
    return robot_topic(robot_name, 'scan')


def imu_topic(robot_name: str) -> str:
    return robot_topic(robot_name, 'imu')


def odom_topic(robot_name: str) -> str:
    return robot_topic(robot_name, 'odom')


def robot_frame(robot_name: str, frame_suffix: str) -> str:
    return f'{robot_name}/{frame_suffix}'


def odom_frame(robot_name: str) -> str:
    return robot_frame(robot_name, 'odom')


def base_frame(robot_name: str) -> str:
    return robot_frame(robot_name, 'base_footprint')


def scan_frame(robot_name: str) -> str:
    return robot_frame(robot_name, 'base_scan')


def imu_frame(robot_name: str) -> str:
    return robot_frame(robot_name, 'imu_link')


def sensor_xy_offset(frame_suffix: str) -> tuple[float, float]:
    pose = SENSOR_FRAME_POSES[frame_suffix]
    return pose[0], pose[1]


@dataclass(frozen=True)
class LidarSpec:
    samples: int = 360
    angle_min: float = -math.pi
    angle_increment: float = 2.0 * math.pi / 360.0
    range_min: float = 0.12
    range_max: float = 3.5
    update_rate: float = 5.0

    def __post_init__(self) -> None:
        if self.samples <= 0:
            raise ValueError('samples must be positive')
        for name in (
            'angle_min',
            'angle_increment',
            'range_min',
            'range_max',
            'update_rate',
        ):
            value = getattr(self, name)
            if not math.isfinite(value):
                raise ValueError(f'{name} must be finite')
        if self.angle_increment == 0.0:
            raise ValueError('angle_increment must be non-zero')
        if self.range_min < 0.0:
            raise ValueError('range_min must be non-negative')
        if self.range_max <= self.range_min:
            raise ValueError('range_max must be greater than range_min')
        if self.update_rate <= 0.0:
            raise ValueError('update_rate must be positive')

    @property
    def angle_max(self) -> float:
        return self.angle_min + self.angle_increment * (self.samples - 1)

    def angles(self) -> list[float]:
        return [
            self.angle_min + index * self.angle_increment
            for index in range(self.samples)
        ]


LIDAR_SPEC = LidarSpec()


@dataclass
class RobotState:
    x: float
    y: float
    yaw: float
    linear_velocity: float
    angular_velocity: float


class RobotInterface(ABC):
    """Backend-independent kinematic interface for a simulated robot."""

    name: str

    @abstractmethod
    def set_velocity(self, linear: float, angular: float) -> None:
        """Apply a body-frame velocity command (m/s, rad/s)."""

    @abstractmethod
    def step(self, dt: float) -> None:
        """Advance the robot state by ``dt`` simulated seconds."""

    @abstractmethod
    def state(self) -> RobotState:
        """Return the current planar pose and velocities."""

    @abstractmethod
    def laser_ranges(self, world, lidar: LidarSpec = LIDAR_SPEC) -> list[float]:
        """Return one range measurement per laser beam."""
