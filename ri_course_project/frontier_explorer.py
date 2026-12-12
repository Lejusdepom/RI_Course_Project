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
from nav_msgs.msg import OccupancyGrid, Path as PathMessage
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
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
        self._robot_name = robot_name
        self._debug_control = bool(
            self.declare_parameter('debug_control', False).value
        )
        self._last_debug = 0.0
        self._max_linear = float(
            self.declare_parameter('linear_speed', 0.18).value
        )
        self._max_angular = float(
            self.declare_parameter('angular_speed', 0.5).value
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
        self._active = True
        self._reunion_active = False
        self._reunion_poses: list = []
        self._reunion_index = 0
        self._last_turn_direction = 0.0
        self._last_angular = 0.0
        self._avoid_until = 0.0
        self._avoid_direction = 1.0

        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, map_topic, self._on_map, map_qos)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)
        active_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(Bool, 'active', self._on_active, active_qos)
        self.create_subscription(
            PathMessage, 'reunion_path', self._on_reunion_path, 10
        )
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

    def _on_active(self, msg: Bool) -> None:
        self._active = bool(msg.data)
        if not self._active:
            self._reunion_active = False
            self._reunion_poses = []
            self._reunion_index = 0
            self._goal = None
            self._goal_since = None
            self._stop()
            self.get_logger().warning(
                'Robot deactivated (collision arbitration); stopping'
            )

    def _on_reunion_path(self, msg: PathMessage) -> None:
        poses = list(msg.poses)
        if not poses or not self._active:
            if self._reunion_active:
                self.get_logger().info('Rendezvous path cleared')
            self._reunion_active = False
            self._reunion_poses = []
            self._reunion_index = 0
            self._goal = None
            self._goal_since = None
            self._stop()
            return

        self._reunion_poses = poses
        self._reunion_active = True
        self._goal = None
        self._goal_since = None

        # The coordinator republishes the same path regularly.  Do not restart
        # from waypoint 0 each time: resume at the closest waypoint instead.
        pose = self._robot_pose()
        if pose is None:
            self._reunion_index = 0
        else:
            distances = [
                math.hypot(
                    waypoint.pose.position.x - pose[0],
                    waypoint.pose.position.y - pose[1],
                )
                for waypoint in poses
            ]
            self._reunion_index = int(np.argmin(distances))

        self.get_logger().info(
            f'Rendezvous path received ({len(poses)} waypoints, '
            f'resuming at {self._reunion_index})'
        )

    def _advance_reunion(self, pose: tuple[float, float, float]) -> None:
        """Move the current goal to the next rendezvous waypoint."""
        while self._reunion_index < len(self._reunion_poses):
            waypoint = self._reunion_poses[self._reunion_index].pose.position
            if math.hypot(waypoint.x - pose[0], waypoint.y - pose[1]) >= self._goal_tolerance:
                break
            self._reunion_index += 1

        if self._reunion_index >= len(self._reunion_poses):
            self._reunion_active = False
            self._reunion_poses = []
            self._reunion_index = 0
            self._goal = None
            self._goal_since = None
            self._stop()
            self.get_logger().info('Rendezvous path completed')
            return

        waypoint = self._reunion_poses[self._reunion_index].pose.position
        self._goal = np.array([waypoint.x, waypoint.y])
        self._goal_since = self._now()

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
        if self._grid is None or not self._active:
            return
        if self._reunion_active:
            pose = self._robot_pose()
            if pose is not None:
                self._advance_reunion(pose)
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
        # Some TurtleBot3 laser drivers report [0, 2*pi) instead of
        # [-pi, pi). Normalise so sectors on both sides are evaluated; with
        # the raw angles the right-hand sector was always empty (inf).
        angles = (angles + math.pi) % (2.0 * math.pi) - math.pi
        in_sector = (angles >= low) & (angles <= high)
        valid = np.isfinite(ranges) & (ranges > 0.05) & in_sector
        if not np.any(valid):
            return math.inf
        return float(np.min(ranges[valid]))

    def _control(self) -> None:
        if not self._active:
            self._stop()
            return
        if self._reunion_active:
            pose = self._robot_pose()
            if pose is not None:
                self._advance_reunion(pose)
                if not self._reunion_active:
                    return
        now = self._now()
        if now < self._recover_until:
            # Short recovery manoeuvre: back off while turning.
            command = Twist()
            command.linear.x = -0.08
            command.angular.z = self._max_angular
            self._cmd_pub.publish(command)
            self._last_angular = command.angular.z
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
            if not self._reunion_active:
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
        # Committed avoidance: once an obstacle is close in front, keep
        # steering towards the open side for a short while instead of
        # flip-flopping between "avoid" and "seek goal" every control cycle.
        avoiding = now < self._avoid_until
        if front < 0.45:
            if (
                abs(left - right) < 0.25
                and self._last_turn_direction != 0.0
            ):
                direction = self._last_turn_direction
            else:
                direction = 1.0 if left >= right else -1.0
            self._last_turn_direction = direction
            self._avoid_direction = direction
            self._avoid_until = now + 1.5
            avoiding = True
        elif avoiding and front > 0.80 and now > self._avoid_until - 0.6:
            self._avoid_until = 0.0
            avoiding = False

        if avoiding:
            command.angular.z = self._avoid_direction * self._max_angular
            # Creep forward along the gap so the robot actually goes around
            # the obstacle instead of spinning on the spot.  If it is boxed
            # in (front and both sides blocked) back out instead, otherwise it
            # would rotate forever in the pocket.
            if front < 0.35 and left < 0.55 and right < 0.55:
                command.linear.x = -0.08
            elif front > 0.40:
                command.linear.x = 0.10
            else:
                command.linear.x = 0.0
        else:
            # Always arc forward while steering.  Turning in place whenever
            # the goal is behind used to leave the robot stuck in place.
            self._last_turn_direction = 0.0
            command.angular.z = max(
                -self._max_angular,
                min(self._max_angular, 1.4 * bearing_error),
            )
            speed = min(self._max_linear, 0.45 * distance + 0.06)
            command.linear.x = float(
                speed * max(0.30, 1.0 - 0.55 * abs(bearing_error) / math.pi)
            )

        self._cmd_pub.publish(command)
        self._last_angular = command.angular.z
        self._moving = command.linear.x != 0.0 or command.angular.z != 0.0
        if self._debug_control and now - self._last_debug >= 1.0:
            self._last_debug = now
            self.get_logger().info(
                f'CTRL {self._robot_name}: goal=({self._goal[0]:+.2f},'
                f'{self._goal[1]:+.2f}) e={bearing_error:+.2f} '
                f'front={front:.2f} L={left:.2f} R={right:.2f} '
                f'cmd=({command.linear.x:+.2f},{command.angular.z:+.2f}) '
                f'pose=({robot_x:+.2f},{robot_y:+.2f},{robot_yaw:+.2f})'
            )

    def _front_clearance(self) -> float:
        return self._angle_clearance(-0.6, 0.6)

    def _stop(self) -> None:
        self._last_angular = 0.0
        if not self._moving:
            return
        self._cmd_pub.publish(Twist())
        self._moving = False

    # ----------------------------------------------------------------- watchdog
    def _watchdog(self) -> None:
        if not self._active or self._reunion_active:
            return
        if self._goal is None:
            return
        pose = self._robot_pose()
        if pose is None:
            return

        now = self._now()
        # Actively rotating towards a goal is progress too, even though the
        # position barely changes; do not call that "stuck".
        if abs(self._last_angular) > 0.10:
            self._last_motion = [(now, pose[0], pose[1])]
            return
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
