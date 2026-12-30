"""Kinematic unicycle robot with a 2D ray-cast lidar."""

import math

from ri_course_project.robot_interface import (
    LIDAR_SPEC,
    LidarSpec,
    RobotInterface,
    RobotState,
    SENSOR_FRAME_POSES,
)


class PlanarRobot(RobotInterface):
    def __init__(
        self,
        name: str,
        x: float = 0.0,
        y: float = 0.0,
        yaw: float = 0.0,
        lidar_offset: tuple[float, float] | None = None,
        max_linear_speed: float | None = None,
        max_angular_speed: float | None = None,
    ) -> None:
        if not name:
            raise ValueError('Robot name cannot be empty')
        for value in (x, y, yaw):
            if not math.isfinite(value):
                raise ValueError('Robot pose values must be finite')
        if max_linear_speed is not None and (
            not math.isfinite(max_linear_speed) or max_linear_speed <= 0.0
        ):
            raise ValueError('max_linear_speed must be a positive finite number')
        if max_angular_speed is not None and (
            not math.isfinite(max_angular_speed) or max_angular_speed <= 0.0
        ):
            raise ValueError('max_angular_speed must be a positive finite number')

        if lidar_offset is None:
            pose = SENSOR_FRAME_POSES['base_scan']
            lidar_offset = (pose[0], pose[1])
        if len(lidar_offset) != 2 or not all(
            math.isfinite(value) for value in lidar_offset
        ):
            raise ValueError('lidar_offset must contain two finite values')

        self.name = name
        self.x = float(x)
        self.y = float(y)
        self.yaw = _normalize_angle(float(yaw))
        self.lidar_offset = (float(lidar_offset[0]), float(lidar_offset[1]))
        self.max_linear_speed = max_linear_speed
        self.max_angular_speed = max_angular_speed
        self._linear_velocity = 0.0
        self._angular_velocity = 0.0

    def set_velocity(self, linear: float, angular: float) -> None:
        linear = float(linear)
        angular = float(angular)
        if not math.isfinite(linear) or not math.isfinite(angular):
            raise ValueError('Velocity commands must be finite')
        if self.max_linear_speed is not None:
            linear = max(-self.max_linear_speed, min(self.max_linear_speed, linear))
        if self.max_angular_speed is not None:
            angular = max(
                -self.max_angular_speed,
                min(self.max_angular_speed, angular),
            )
        self._linear_velocity = linear
        self._angular_velocity = angular

    def step(self, dt: float) -> None:
        dt = float(dt)
        if not math.isfinite(dt) or dt < 0.0:
            raise ValueError('dt must be a non-negative finite number')
        if dt == 0.0:
            return

        velocity = self._linear_velocity
        angular_velocity = self._angular_velocity
        yaw_start = self.yaw
        yaw_end = yaw_start + angular_velocity * dt

        if abs(angular_velocity) < 1e-12:
            self.x += velocity * math.cos(yaw_start) * dt
            self.y += velocity * math.sin(yaw_start) * dt
        else:
            radius = velocity / angular_velocity
            self.x += radius * (math.sin(yaw_end) - math.sin(yaw_start))
            self.y -= radius * (math.cos(yaw_end) - math.cos(yaw_start))

        self.yaw = _normalize_angle(yaw_end)

    def state(self) -> RobotState:
        return RobotState(
            x=self.x,
            y=self.y,
            yaw=self.yaw,
            linear_velocity=self._linear_velocity,
            angular_velocity=self._angular_velocity,
        )

    def sensor_origin(self) -> tuple[float, float]:
        offset_x, offset_y = self.lidar_offset
        cosine = math.cos(self.yaw)
        sine = math.sin(self.yaw)
        return (
            self.x + cosine * offset_x - sine * offset_y,
            self.y + sine * offset_x + cosine * offset_y,
        )

    def laser_ranges(self, world, lidar: LidarSpec = LIDAR_SPEC) -> list[float]:
        origin_x, origin_y = self.sensor_origin()
        return world.raycast_many(
            origin_x,
            origin_y,
            [self.yaw + angle for angle in lidar.angles()],
            lidar.range_max,
            lidar.range_min,
        )

    def laser_ranges_filtered(
        self,
        world,
        other_robots: list[tuple[float, float]],
        lidar: LidarSpec = LIDAR_SPEC,
        bot_radius: float = 0.18,
        margin: float = 0.05,
    ) -> list[float]:
        """Comme laser_ranges, mais ignore les autres robots (pour SLAM).

        Un rayon qui touche un disque de rayon ``bot_radius + margin`` autour
        d'un autre bot est remplacé par ``inf``.
        """
        ranges = self.laser_ranges(world, lidar)
        if not other_robots:
            return ranges

        origin_x, origin_y = self.sensor_origin()
        angles = [self.yaw + angle for angle in lidar.angles()]
        effective_radius = bot_radius + margin

        for index, angle in enumerate(angles):
            if not math.isfinite(ranges[index]):
                continue
            dx = math.cos(angle)
            dy = math.sin(angle)
            for bx, by in other_robots:
                rel_x = bx - origin_x
                rel_y = by - origin_y
                proj = rel_x * dx + rel_y * dy
                if proj < 0.0 or proj > ranges[index]:
                    continue
                perp = abs(rel_x * dy - rel_y * dx)
                if perp <= effective_radius:
                    ranges[index] = math.inf
                    break
        return ranges


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))