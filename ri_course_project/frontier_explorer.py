"""Autonomous frontier-exploration driver for one robot.

Each instance works on its own ``slam_toolbox`` occupancy grid: it detects
frontiers (known free cells bordering unknown space), clusters them, picks the
most promising one and drives the robot towards it using a reactive potential
field built from the laser scan.  No global planner is required, so it runs on
top of the already installed ``slam_toolbox`` only.
"""

import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


FREE_THRESHOLD = 40
MIN_FRONTIER_CELLS = 12


def frontier_clusters(
    grid: OccupancyGrid,
    min_size: int = MIN_FRONTIER_CELLS,
) -> list[np.ndarray]:
    """Return frontier clusters as arrays of ``(map_x, map_y)`` points."""
    width = grid.info.width
    height = grid.info.height
    if width == 0 or height == 0 or len(grid.data) != width * height:
        return []

    data = np.asarray(grid.data, dtype=np.int8).reshape(height, width)
    unknown = data < 0
    free = (data >= 0) & (data <= FREE_THRESHOLD)

    unknown = np.pad(unknown, 1, constant_values=False)
    touches_unknown = (
        unknown[:-2, 1:-1] | unknown[2:, 1:-1]
        | unknown[1:-1, :-2] | unknown[1:-1, 2:]
    )
    frontier = free & touches_unknown

    frontier_cells = set(map(tuple, np.argwhere(frontier)))
    resolution = grid.info.resolution
    origin = grid.info.origin.position

    clusters = []
    visited = set()
    for cell in frontier_cells:
        if cell in visited:
            continue
        queue = deque([cell])
        visited.add(cell)
        cluster = []
        while queue:
            row, col = queue.popleft()
            cluster.append((row, col))
            for d_row in (-1, 0, 1):
                for d_col in (-1, 0, 1):
                    neighbour = (row + d_row, col + d_col)
                    if neighbour in frontier_cells and neighbour not in visited:
                        visited.add(neighbour)
                        queue.append(neighbour)

        if len(cluster) < min_size:
            continue

        points = np.asarray(cluster, dtype=float)
        xs = origin.x + (points[:, 1] + 0.5) * resolution
        ys = origin.y + (points[:, 0] + 0.5) * resolution
        clusters.append(np.column_stack((xs, ys)))

    return clusters


def choose_frontier(
    clusters: list[np.ndarray],
    robot_x: float,
    robot_y: float,
    forbidden: tuple[np.ndarray, ...] = (),
    min_distance: float = 0.0,
) -> tuple[np.ndarray, float] | None:
    """Pick the frontier cell with the best size/distance trade-off."""
    best = None
    best_score = -math.inf
    for points in clusters:
        distances_to_robot = np.hypot(
            points[:, 0] - robot_x, points[:, 1] - robot_y
        )
        eligible = points[distances_to_robot >= min_distance]
        if eligible.size == 0:
            # Tiny mapped bubble: still push towards its far edge instead of
            # declaring the exploration finished.
            goal = points[int(np.argmax(distances_to_robot))]
        else:
            centroid = eligible.mean(axis=0)
            offsets = eligible - centroid
            goal_index = int(np.argmin(np.hypot(offsets[:, 0], offsets[:, 1])))
            goal = eligible[goal_index]
        if any(
            math.hypot(goal[0] - other[0], goal[1] - other[1]) < 0.35
            for other in forbidden
        ):
            continue
        distance = math.hypot(goal[0] - robot_x, goal[1] - robot_y)
        # Favour large frontiers, but avoid travelling across the whole map.
        score = len(points) / (1.0 + 0.3 * distance)
        if score > best_score:
            best_score = score
            best = (goal, distance)
    return best


class FrontierExplorer(Node):
    def __init__(self) -> None:
        super().__init__('frontier_explorer')

        robot_name = str(self.declare_parameter('robot_name', 'robot_1').value)
        if not robot_name:
            raise ValueError('robot_name must not be empty')
        self._max_linear = float(
            self.declare_parameter('linear_speed', 0.18).value
        )
        self._max_angular = float(
            self.declare_parameter('angular_speed', 0.9).value
        )
        self._goal_tolerance = float(
            self.declare_parameter('goal_tolerance', 0.35).value
        )
        self._goal_timeout = float(
            self.declare_parameter('goal_timeout', 45.0).value
        )
        map_topic = str(self.declare_parameter('map_topic', 'map').value)
        scan_topic = str(self.declare_parameter('scan_topic', 'scan').value)
        cmd_topic = str(self.declare_parameter('cmd_vel_topic', 'cmd_vel').value)

        self._map_frame = f'{robot_name}/map'
        self._base_frame = f'{robot_name}/base_footprint'

        self._grid: OccupancyGrid | None = None
        self._scan: LaserScan | None = None
        self._goal: np.ndarray | None = None
        self._goal_since: float | None = None
        self._recent_goals: list[tuple[float, np.ndarray]] = []
        self._last_motion: list[tuple[float, float, float]] = []
        self._moving = False
        self._complete = False
        self._recover_until = 0.0

        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, map_topic, self._on_map, map_qos)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)
        self._cmd_pub = self.create_publisher(Twist, cmd_topic, 10)

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_timer(0.1, self._control)
        self.create_timer(1.0, self._update_goal)
        self.create_timer(1.0, self._watchdog)

        self.get_logger().info(
            f'Frontier exploration for {robot_name} '
            f'(map={self._map_frame}, base={self._base_frame})'
        )

    # ---------------------------------------------------------------- callbacks
    def _on_map(self, msg: OccupancyGrid) -> None:
        self._grid = msg

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan = msg

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _robot_pose(self) -> tuple[float, float, float] | None:
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
        except TransformException:
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return translation.x, translation.y, yaw

    # ------------------------------------------------------------ goal planning
    def _update_goal(self) -> None:
        if self._grid is None:
            return
        now = self._now()
        self._recent_goals = [
            entry for entry in self._recent_goals if now - entry[0] <= 5.0
        ]
        if self._goal is not None:
            if self._goal_since is None:
                self._goal_since = now
            elif now - self._goal_since > self._goal_timeout:
                self.get_logger().warning('Frontier goal timed out, re-planning')
                self._remember_goal()
                self._clear_goal()
            return

        pose = self._robot_pose()
        if pose is None:
            return

        clusters = frontier_clusters(self._grid)
        forbidden = tuple(goal for _, goal in self._recent_goals)
        min_distance = max(1.0, self._goal_tolerance + 0.25)
        choice = choose_frontier(
            clusters, pose[0], pose[1],
            forbidden=forbidden,
            min_distance=min_distance,
        )
        if choice is None:
            # Retry ignoring the blacklist before declaring victory: otherwise
            # one temporarily forbidden frontier freezes the whole exploration.
            choice = choose_frontier(
                clusters, pose[0], pose[1],
                min_distance=min_distance,
            )
        if choice is None:
            if not self._complete:
                self._complete = True
                self.get_logger().info(
                    'No frontier left, exploration of this robot is complete'
                )
            self._stop()
            return

        goal, distance = choice
        self._complete = False
        self._goal = goal
        self._goal_since = now
        self._last_motion = [(now, pose[0], pose[1])]
        self._recover_until = 0.0
        self.get_logger().info(
            f'New frontier goal ({goal[0]:.2f}, {goal[1]:.2f}) '
            f'at {distance:.2f} m'
        )

    def _remember_goal(self) -> None:
        if self._goal is not None:
            self._recent_goals.append((self._now(), self._goal.copy()))

    def _clear_goal(self) -> None:
        self._goal = None
        self._goal_since = None
        self._last_motion = []

    # ------------------------------------------------------------------ control
    def _angle_clearance(self, low: float, high: float) -> float:
        """Smallest range within a [low, high] radian sector, inf if empty."""
        if self._scan is None or not self._scan.ranges:
            return math.inf
        ranges = np.asarray(self._scan.ranges, dtype=float)
        angles = (
            np.arange(ranges.size, dtype=float) * self._scan.angle_increment
            + self._scan.angle_min
        )
        in_sector = (angles >= low) & (angles <= high)
        valid = np.isfinite(ranges) & (ranges > 0.05) & in_sector
        if not np.any(valid):
            return math.inf
        return float(np.min(ranges[valid]))

    def _control(self) -> None:
        now = self._now()
        if now < self._recover_until:
            # Short recovery manoeuvre: back off while turning.
            command = Twist()
            command.linear.x = -0.08
            command.angular.z = self._max_angular
            self._cmd_pub.publish(command)
            self._moving = True
            return

        if self._goal is None:
            self._stop()
            return

        pose = self._robot_pose()
        if pose is None:
            self._stop()
            return

        robot_x, robot_y, robot_yaw = pose
        dx = float(self._goal[0]) - robot_x
        dy = float(self._goal[1]) - robot_y
        distance = math.hypot(dx, dy)
        if distance < self._goal_tolerance:
            self.get_logger().info('Frontier reached, looking for the next one')
            self._remember_goal()
            self._clear_goal()
            self._stop()
            return

        bearing_error = math.atan2(dy, dx) - robot_yaw
        bearing_error = math.atan2(math.sin(bearing_error), math.cos(bearing_error))

        front = self._angle_clearance(-0.6, 0.6)
        left = self._angle_clearance(0.5, 1.3)
        right = self._angle_clearance(-1.3, -0.5)

        command = Twist()
        if front < 0.45:
            # Obstacle in front: rotate towards the more open side only.
            command.angular.z = (
                self._max_angular if left >= right else -self._max_angular
            )
            command.linear.x = 0.0
        elif abs(bearing_error) > 0.6:
            # Face the goal first, then drive. No translation while turning.
            command.angular.z = max(
                -self._max_angular,
                min(self._max_angular, 1.5 * bearing_error),
            )
            command.linear.x = 0.0
        else:
            command.angular.z = max(
                -self._max_angular,
                min(self._max_angular, 1.5 * bearing_error),
            )
            speed = min(self._max_linear, 0.45 * distance + 0.05)
            command.linear.x = float(
                speed * max(0.35, 1.0 - abs(bearing_error))
            )

        self._cmd_pub.publish(command)
        self._moving = command.linear.x != 0.0 or command.angular.z != 0.0

    def _front_clearance(self) -> float:
        return self._angle_clearance(-0.6, 0.6)

    def _stop(self) -> None:
        if not self._moving:
            return
        self._cmd_pub.publish(Twist())
        self._moving = False

    # ----------------------------------------------------------------- watchdog
    def _watchdog(self) -> None:
        if self._goal is None:
            return
        pose = self._robot_pose()
        if pose is None:
            return

        now = self._now()
        self._last_motion.append((now, pose[0], pose[1]))
        self._last_motion = [
            sample for sample in self._last_motion if now - sample[0] <= 10.0
        ]
        if len(self._last_motion) < 8:
            return

        first = self._last_motion[0]
        displacement = math.hypot(pose[0] - first[1], pose[1] - first[2])
        if displacement < 0.12:
            if now >= self._recover_until:
                # First try a short reverse + turn instead of giving up.
                self.get_logger().warning(
                    'Robot is stuck, trying a recovery manoeuvre'
                )
                self._recover_until = now + 1.5
                self._last_motion = [(now, pose[0], pose[1])]
            else:
                self.get_logger().warning(
                    'Robot is still stuck, dropping the current frontier goal'
                )
                self._remember_goal()
                self._clear_goal()
                self._stop()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FrontierExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
