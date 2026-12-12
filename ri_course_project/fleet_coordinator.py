"""Cross-robot map matching, rendezvous planning and collision arbitration.

The node is deliberately self-contained:

* it reads each robot's independent ``slam_toolbox`` occupancy grid;
* extracts wall segments and matches their relative geometry across robots;
* draws the resulting alignment hypothesis as RViz markers;
* after the hypothesis is confirmed on several consecutive map updates, plans
  an A* path in each map and hands it to that robot's frontier explorer;
* detects physical robot-robot collision using Gazebo world poses and retires
  the losing robot.

No global planner or additional SLAM package is used.
"""

from __future__ import annotations

import math
import subprocess
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool, ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from ri_course_project.fleet_geometry import (
    MatchResult,
    Transform2D,
    align_maps,
    alignment_score,
    extract_segments,
    occupied_points,
    plan_path,
    pose_transform,
    wrap_pi,
)


class FleetCoordinator(Node):
    def __init__(self) -> None:
        super().__init__('fleet_coordinator')

        self._robot_names = [
            str(name) for name in self.declare_parameter(
                'robot_names', ['robot_1', 'robot_2', 'robot_3']
            ).value
        ]
        self._process_period = float(
            self.declare_parameter('process_period', 3.0).value
        )
        self._min_matches = int(
            self.declare_parameter('min_matches', 3).value
        )
        self._min_matched_length = float(
            self.declare_parameter('min_matched_length', 1.0).value
        )
        self._min_coverage = float(
            self.declare_parameter('min_coverage', 0.25).value
        )
        self._min_overlap = float(
            self.declare_parameter('min_overlap', 0.60).value
        )
        self._min_overlap_cells = int(
            self.declare_parameter('min_overlap_cells', 80).value
        )
        self._min_containment = float(
            self.declare_parameter('min_containment', 0.45).value
        )
        self._min_overlap_hits = int(
            self.declare_parameter('min_overlap_hits', 70).value
        )
        self._reunion_timeout = float(
            self.declare_parameter('reunion_timeout', 90.0).value
        )
        self._distance_tolerance = float(
            self.declare_parameter('distance_tolerance', 0.35).value
        )
        self._angle_tolerance = float(
            self.declare_parameter('angle_tolerance', 0.20).value
        )
        self._length_tolerance = float(
            self.declare_parameter('length_tolerance', 0.45).value
        )
        self._confirmation_cycles = int(
            self.declare_parameter('confirmation_cycles', 2).value
        )
        self._collision_distance = float(
            self.declare_parameter('collision_distance', 0.42).value
        )
        self._collision_ticks = int(
            self.declare_parameter('collision_ticks', 3).value
        )
        self._remove_collided = bool(
            self.declare_parameter('remove_collided', True).value
        )
        self._world_name = str(
            self.declare_parameter('world_name', 'collaborative_slam').value
        )

        self._maps: dict[str, OccupancyGrid] = {}
        self._segments: dict[str, list] = {name: [] for name in self._robot_names}
        self._world_pose: dict[str, tuple[float, float]] = {}
        self._active: dict[str, bool] = {name: True for name in self._robot_names}
        self._collision_counts: dict[tuple[str, str], int] = {}
        self._streaks: dict[tuple[str, str], int] = {}
        self._hypotheses: dict[tuple[str, str], MatchResult] = {}
        self._failures: dict[tuple[str, str], int] = {}
        self._reunion_paths: dict[
            tuple[str, str], tuple[list, list, float]
        ] = {}
        self._reunion_deadlines: dict[tuple[str, str], float] = {}
        self._reunion_transforms: dict[tuple[str, str], Transform2D] = {}
        self._analysis_segments: dict[str, list] = {}
        self._retired: dict[str, str] = {}

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        pose_qos = QoSProfile(
            depth=5,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        active_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._marker_publishers = {}
        self._path_publishers = {}
        self._active_publishers = {}
        self._stop_publishers = {}
        for name in self._robot_names:
            self.create_subscription(
                OccupancyGrid,
                f'/{name}/map',
                lambda msg, name=name: self._on_map(name, msg),
                map_qos,
            )
            self.create_subscription(
                PoseStamped,
                f'/{name}/world_pose',
                lambda msg, name=name: self._on_world_pose(name, msg),
                pose_qos,
            )
            self._marker_publishers[name] = self.create_publisher(
                MarkerArray, f'/{name}/fleet_markers', 10
            )
            self._path_publishers[name] = self.create_publisher(
                Path, f'/{name}/reunion_path', 10
            )
            self._active_publishers[name] = self.create_publisher(
                Bool, f'/{name}/active', active_qos
            )
            self._stop_publishers[name] = self.create_publisher(
                Twist, f'/{name}/cmd_vel', 10
            )

        self.create_timer(self._process_period, self._analyze)
        self.create_timer(0.5, self._arbitrate)

        self.get_logger().info(
            'Fleet coordinator started for ' + ', '.join(self._robot_names)
        )

    # ------------------------------------------------------------- callbacks
    def _on_map(self, name: str, msg: OccupancyGrid) -> None:
        self._maps[name] = msg

    def _on_world_pose(self, name: str, msg: PoseStamped) -> None:
        rotation = msg.pose.orientation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        self._world_pose[name] = (
            float(msg.pose.position.x),
            float(msg.pose.position.y),
            yaw,
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _robot_pose(self, name: str) -> tuple[float, float, float] | None:
        try:
            transform = self._tf_buffer.lookup_transform(
                f'{name}/map',
                f'{name}/base_footprint',
                rclpy.time.Time(),
                timeout=Duration(seconds=0.15),
            )
        except TransformException:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return float(translation.x), float(translation.y), yaw

    def _world_map_transform(self, name: str) -> Transform2D | None:
        """Diagnostic only: world -> map using Gazebo ground truth."""
        world = self._world_pose.get(name)
        pose = self._robot_pose(name)
        if world is None or pose is None:
            return None
        world_base = pose_transform(*world)
        map_base = pose_transform(*pose)
        return world_base.compose(map_base.inverse())

    def _log_transform_error(
        self,
        first: str,
        second: str,
        result: MatchResult,
    ) -> None:
        """Log how far the map-based hypothesis is from ground truth.

        This is purely diagnostic; no decision uses the ground-truth pose.
        """
        world_map_first = self._world_map_transform(first)
        world_map_second = self._world_map_transform(second)
        pose_second = self._robot_pose(second)
        if (
            world_map_first is None
            or world_map_second is None
            or pose_second is None
        ):
            return
        truth = world_map_first.inverse().compose(world_map_second)
        estimate = result.transform
        angle_error = abs(wrap_pi(estimate.angle - truth.angle))
        translation_error = math.hypot(
            estimate.tx - truth.tx, estimate.ty - truth.ty
        )
        true_position = truth.apply(np.array(pose_second[:2]))
        estimated_position = estimate.apply(np.array(pose_second[:2]))
        position_error = math.hypot(
            float(true_position[0] - estimated_position[0]),
            float(true_position[1] - estimated_position[1]),
        )
        self.get_logger().info(
            f'  hypothesis error vs world: angle={angle_error:.2f} rad '
            f'translation={translation_error:.2f} m '
            f'target={position_error:.2f} m'
        )

    # --------------------------------------------------------------- analysis
    def _analyze(self) -> None:
        active = [name for name in self._robot_names if self._active[name]]
        self._analysis_segments = {}
        for name in active:
            grid = self._maps.get(name)
            if grid is not None:
                self._analysis_segments[name] = extract_segments(grid)
                self._segments[name] = self._analysis_segments[name]
        for index, first in enumerate(active):
            for second in active[index + 1:]:
                self._analyze_pair(first, second)

        # Republish rendezvous paths periodically so an explorer that started
        # after the first publication still receives them.
        now = self._now()
        for (first, second), (path_first, path_second, stamp) in list(
            self._reunion_paths.items()
        ):
            deadline = self._reunion_deadlines.get((first, second), now)
            if now > deadline:
                self.get_logger().warning(
                    f'Rendezvous {first}<->{second} timed out; '
                    'resuming exploration'
                )
                self._reunion_paths.pop((first, second), None)
                self._reunion_deadlines.pop((first, second), None)
                self._reunion_transforms.pop((first, second), None)
                self._publish_path(first, [])
                self._publish_path(second, [])
                continue
            if now - stamp < 4.0:
                continue
            if not (self._active[first] and self._active[second]):
                continue
            self._refresh_reunion(first, second)

    def _analyze_pair(self, first: str, second: str) -> None:
        key = (first, second)
        # Once a rendezvous is under way keep the transform and the path
        # stable instead of chasing a slightly different match every cycle.
        if key in self._reunion_paths:
            return
        map_first = self._maps.get(first)
        map_second = self._maps.get(second)
        if map_first is None or map_second is None:
            return

        segments_first = self._analysis_segments.get(first)
        segments_second = self._analysis_segments.get(second)
        if segments_first is None or segments_second is None:
            return
        if len(segments_first) < 2 or len(segments_second) < 2:
            return

        result = align_maps(
            map_first,
            map_second,
            segments_first,
            segments_second,
            distance_tolerance=self._distance_tolerance,
            angle_tolerance=self._angle_tolerance,
            length_tolerance=self._length_tolerance,
        )
        key = (first, second)
        if result is None:
            self._on_failed_hypothesis(key)
            return

        total_first = sum(segment.length for segment in segments_first)
        total_second = sum(segment.length for segment in segments_second)
        coverage = result.matched_length / max(
            1e-6, min(total_first, total_second)
        )
        points_second = occupied_points(map_second, max_points=1200)
        transformed_second = result.transform.apply(points_second)
        overlap, overlap_cells = alignment_score(map_first, transformed_second)
        # ``overlap`` is precision (fraction of evaluated points that hit a
        # wall) and can look perfect when only a handful of points overlap.
        # Require that a real fraction of the other map is covered as well.
        containment = overlap_cells / max(1, len(points_second))
        hits = int(round(overlap * overlap_cells))
        accepted = (
            result.matches >= self._min_matches
            and result.matched_length >= self._min_matched_length
            and coverage >= self._min_coverage
            and overlap >= self._min_overlap
            and overlap_cells >= self._min_overlap_cells
            and containment >= self._min_containment
            and hits >= self._min_overlap_hits
        )
        self.get_logger().info(
            f'{first}<->{second}: matches={result.matches} '
            f'length={result.matched_length:.2f} coverage={coverage:.2f} '
            f'overlap={overlap:.2f}/{overlap_cells} hits={hits} '
            f'contain={containment:.2f} accepted={accepted}'
        )
        if accepted:
            self._log_transform_error(first, second, result)
        if not accepted:
            self._on_failed_hypothesis(key)
            return

        self._failures[key] = 0
        self._streaks[key] = self._streaks.get(key, 0) + 1
        self._hypotheses[key] = result
        self._publish_hypothesis(
            first, second, result.transform,
            [j for _i, j in result.correspondences],
        )
        self._publish_hypothesis(
            second, first, result.transform.inverse(),
            [i for i, _j in result.correspondences],
        )

        if self._streaks[key] == self._confirmation_cycles:
            self.get_logger().info(
                f'Hypothesis {first}<->{second} confirmed after '
                f'{self._confirmation_cycles} map updates'
            )
        if self._streaks[key] >= self._confirmation_cycles:
            if key not in self._reunion_paths:
                busy = [
                    name for name in (first, second)
                    if any(name in pair for pair in self._reunion_paths)
                ]
                if busy:
                    self.get_logger().info(
                        f'Not starting {first}<->{second}: '
                        f'{", ".join(busy)} already in a rendezvous'
                    )
                else:
                    self._start_reunion(first, second, result)

    def _on_failed_hypothesis(self, key: tuple[str, str]) -> None:
        self._streaks[key] = 0
        self._failures[key] = self._failures.get(key, 0) + 1
        if self._failures[key] < 2 or key not in self._hypotheses:
            return
        self._hypotheses.pop(key, None)
        # A confirmed rendezvous is not cancelled by one noisy map update;
        # only clear the transient hypothesis before it was confirmed.
        if key in self._reunion_paths:
            return
        first, second = key
        self._clear_markers(first)
        self._clear_markers(second)

    # --------------------------------------------------------------- reunion
    def _start_reunion(
        self,
        first: str,
        second: str,
        result: MatchResult,
    ) -> None:
        pose_first = self._robot_pose(first)
        pose_second = self._robot_pose(second)
        if pose_first is None or pose_second is None:
            return

        second_in_first = result.transform.apply(np.array(pose_second[:2]))
        first_in_second = result.transform.inverse().apply(
            np.array(pose_first[:2])
        )

        path_first = plan_path(
            self._maps[first],
            pose_first[:2],
            (float(second_in_first[0]), float(second_in_first[1])),
            allow_unknown=True,
        )
        if not path_first:
            path_first = plan_path(
                self._maps[first],
                pose_first[:2],
                (float(second_in_first[0]), float(second_in_first[1])),
            )
        path_second = plan_path(
            self._maps[second],
            pose_second[:2],
            (float(first_in_second[0]), float(first_in_second[1])),
            allow_unknown=True,
        )
        if not path_second:
            path_second = plan_path(
                self._maps[second],
                pose_second[:2],
                (float(first_in_second[0]), float(first_in_second[1])),
            )

        if not path_first and not path_second:
            self.get_logger().warning(
                f'Confirmed {first}<->{second} but no rendezvous path yet'
            )
            return

        self._reunion_paths[(first, second)] = (
            path_first, path_second, self._now()
        )
        self._reunion_deadlines[(first, second)] = (
            self._now() + self._reunion_timeout
        )
        self._reunion_transforms[(first, second)] = result.transform
        self._publish_path(first, path_first)
        self._publish_path(second, path_second)
        self.get_logger().info(
            f'Rendezvous started between {first} and {second}: '
            f'{len(path_first)}/{len(path_second)} waypoints'
        )

    def _republish_reunion(self, first: str, second: str) -> None:
        paths = self._reunion_paths.get((first, second))
        if paths is None:
            return
        self._publish_path(first, paths[0])
        self._publish_path(second, paths[1])
        self._reunion_paths[(first, second)] = (paths[0], paths[1], self._now())

    def _refresh_reunion(self, first: str, second: str) -> None:
        """Re-plan towards the other robot's *current* estimated position.

        The map-to-map transform stays fixed (so the hypothesis is stable),
        but the robots keep moving, so their rendezvous targets are refreshed
        rather than replaying a stale path.
        """
        transform = self._reunion_transforms.get((first, second))
        pose_first = self._robot_pose(first)
        pose_second = self._robot_pose(second)
        if transform is None or pose_first is None or pose_second is None:
            self._republish_reunion(first, second)
            return

        second_in_first = transform.apply(np.array(pose_second[:2]))
        first_in_second = transform.inverse().apply(np.array(pose_first[:2]))
        path_first = plan_path(
            self._maps[first],
            pose_first[:2],
            (float(second_in_first[0]), float(second_in_first[1])),
            allow_unknown=True,
        )
        path_second = plan_path(
            self._maps[second],
            pose_second[:2],
            (float(first_in_second[0]), float(first_in_second[1])),
            allow_unknown=True,
        )
        old_first, old_second, _stamp = self._reunion_paths[(first, second)]
        path_first = path_first or old_first
        path_second = path_second or old_second
        self._reunion_paths[(first, second)] = (
            path_first, path_second, self._now()
        )
        self._publish_path(first, path_first)
        self._publish_path(second, path_second)

        first_world = self._world_pose.get(first)
        second_world = self._world_pose.get(second)
        if first_world is not None and second_world is not None:
            distance = math.hypot(
                first_world[0] - second_world[0],
                first_world[1] - second_world[1],
            )
            self.get_logger().info(
                f'Rendezvous {first}<->{second}: world distance '
                f'{distance:.2f} m, paths {len(path_first)}/{len(path_second)}'
            )

    def _publish_path(self, name: str, points: list[tuple[float, float]]) -> None:
        message = Path()
        message.header.frame_id = f'{name}/map'
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self._path_publishers[name].publish(message)

    # -------------------------------------------------------------- markers
    def _marker(self, frame: str, marker_id: int, marker_type: int) -> Marker:
        marker = Marker()
        marker.header.frame_id = frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'fleet_hypothesis'
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _publish_hypothesis(
        self,
        frame_robot: str,
        other_robot: str,
        transform: Transform2D,
        other_segment_indices: list[int],
    ) -> None:
        frame = f'{frame_robot}/map'
        markers: list[Marker] = []
        delete = Marker()
        delete.header.frame_id = frame
        delete.header.stamp = self.get_clock().now().to_msg()
        delete.action = Marker.DELETEALL
        markers.append(delete)

        other_map = self._maps.get(other_robot)
        if other_map is not None:
            points = occupied_points(other_map, max_points=1500)
            if len(points):
                transformed = transform.apply(points)
                ghost = self._marker(frame, 1, Marker.POINTS)
                ghost.points = [
                    _point(x, y, 0.02) for x, y in transformed
                ]
                ghost.scale.x = 0.05
                ghost.scale.y = 0.05
                ghost.color = ColorRGBA(r=0.20, g=0.45, b=1.0, a=0.45)
                markers.append(ghost)

        # Matched wall segments of the other map, drawn in this map's frame.
        other_segments = self._segments.get(other_robot, [])
        lines = self._marker(frame, 2, Marker.LINE_LIST)
        for j in other_segment_indices:
            if j >= len(other_segments):
                continue
            segment = other_segments[j]
            start, end = segment.endpoints()
            start = transform.apply(start)
            end = transform.apply(end)
            lines.points.extend([
                _point(float(start[0]), float(start[1]), 0.05),
                _point(float(end[0]), float(end[1]), 0.05),
            ])
        if lines.points:
            lines.scale.x = 0.035
            lines.color = ColorRGBA(r=0.0, g=1.0, b=1.0, a=1.0)
            markers.append(lines)

        other_pose = self._robot_pose(other_robot)
        if other_pose is not None:
            position = transform.apply(np.array(other_pose[:2]))
            sphere = self._marker(frame, 3, Marker.SPHERE)
            sphere.pose.position.x = float(position[0])
            sphere.pose.position.y = float(position[1])
            sphere.pose.position.z = 0.15
            sphere.scale.x = 0.32
            sphere.scale.y = 0.32
            sphere.scale.z = 0.32
            sphere.color = ColorRGBA(r=0.0, g=1.0, b=0.4, a=0.85)
            markers.append(sphere)

            text = self._marker(frame, 4, Marker.TEXT_VIEW_FACING)
            text.pose.position.x = float(position[0])
            text.pose.position.y = float(position[1])
            text.pose.position.z = 0.7
            text.scale.z = 0.35
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            score = sum(
                other_segments[j].length
                for j in other_segment_indices
                if j < len(other_segments)
            )
            text.text = f'{other_robot} hypothesis ({score:.1f} m)'
            markers.append(text)

        self._marker_publishers[frame_robot].publish(
            MarkerArray(markers=markers)
        )

    def _clear_markers(self, name: str) -> None:
        marker = Marker()
        marker.header.frame_id = f'{name}/map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.action = Marker.DELETEALL
        self._marker_publishers[name].publish(MarkerArray(markers=[marker]))

    # ------------------------------------------------------------ collisions
    def _arbitrate(self) -> None:
        active = [name for name in self._robot_names if self._active[name]]
        for index, first in enumerate(active):
            for second in active[index + 1:]:
                first_pose = self._world_pose.get(first)
                second_pose = self._world_pose.get(second)
                if first_pose is None or second_pose is None:
                    continue
                distance = math.hypot(
                    first_pose[0] - second_pose[0],
                    first_pose[1] - second_pose[1],
                )
                key = (first, second)
                if distance > self._collision_distance:
                    self._collision_counts[key] = 0
                    continue
                count = self._collision_counts.get(key, 0) + 1
                self._collision_counts[key] = count
                if count >= self._collision_ticks:
                    self._on_collision(first, second, distance)

    def _on_collision(self, first: str, second: str, distance: float) -> None:
        if not (self._active[first] and self._active[second]):
            return
        survivor = self._choose_survivor(first, second)
        loser = second if survivor == first else first

        self._active[loser] = False
        self._retired[loser] = survivor
        self._active_publishers[loser].publish(Bool(data=False))
        for _ in range(5):
            self._stop_publishers[loser].publish(Twist())
        self._active_publishers[survivor].publish(Bool(data=True))

        for pair in list(self._reunion_paths):
            if loser in pair:
                self._reunion_paths.pop(pair, None)
                self._reunion_deadlines.pop(pair, None)
                self._reunion_transforms.pop(pair, None)
        self._publish_path(loser, [])
        self._publish_path(survivor, [])
        self._clear_markers(loser)
        self._clear_markers(survivor)
        self.get_logger().warning(
            f'Collision between {first} and {second} at {distance:.2f} m: '
            f'{loser} retired, {survivor} remains'
        )

        if self._remove_collided:
            thread = threading.Thread(
                target=self._remove_model,
                args=(loser,),
                daemon=True,
            )
            thread.start()

    def _choose_survivor(self, first: str, second: str) -> str:
        def known_cells(name: str) -> int:
            grid = self._maps.get(name)
            if grid is None:
                return 0
            return sum(1 for value in grid.data if value >= 0)

        if known_cells(second) > known_cells(first):
            return second
        return first

    def _remove_model(self, name: str) -> None:
        try:
            completed = subprocess.run(
                ['ros2', 'run', 'ros_gz_sim', 'remove', name],
                capture_output=True,
                text=True,
                timeout=20,
            )
            if completed.returncode != 0:
                self.get_logger().warning(
                    f'Could not remove {name} from Gazebo: '
                    f'{completed.stderr.strip()}'
                )
            else:
                self.get_logger().info(f'Removed {name} from Gazebo')
        except Exception as exc:  # noqa: BLE001 - best effort only
            self.get_logger().warning(
                f'Could not remove {name} from Gazebo: {exc}'
            )


def _point(x: float, y: float, z: float):
    from geometry_msgs.msg import Point

    return Point(x=float(x), y=float(y), z=float(z))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FleetCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
