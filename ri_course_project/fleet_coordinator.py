"""Cross-robot coordination: visibility-based rendezvous and collision arbitration."""

from __future__ import annotations

import json
import math
import subprocess
import threading
import time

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
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from ri_course_project.fleet_geometry import (
    Transform2D,
    plan_path,
    pose_transform,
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
            self.declare_parameter('process_period', 1.0).value
        )
        self._reunion_timeout = float(
            self.declare_parameter('reunion_timeout', 90.0).value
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
        self._met_distance = float(
            self.declare_parameter('met_distance', 0.9).value
        )
        self._met_cooldown = float(
            self.declare_parameter('met_cooldown', 5.0).value
        )

        self._maps: dict[str, OccupancyGrid] = {}
        self._world_pose: dict[str, tuple[float, float, float]] = {}
        self._active: dict[str, bool] = {name: True for name in self._robot_names}
        self._collision_counts: dict[tuple[str, str], int] = {}
        self._reunion_paths: dict[
            tuple[str, str], tuple[list, list, float]
        ] = {}
        self._reunion_deadlines: dict[tuple[str, str], float] = {}
        self._visible: dict[str, set[str]] = {
            name: set() for name in self._robot_names
        }
        self._completed_pairs: set[tuple[str, str]] = set()
        self._met_cooldown_until: dict[tuple[str, str], float] = {}
        self._retired: dict[str, str] = {}
        self._last_analyze = 0.0
        self._meeting = False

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
        self._path_publishers = {}
        self._active_publishers = {}
        self._stop_publishers = {}
        self._wait_publishers = {}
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
            self._path_publishers[name] = self.create_publisher(
                Path, f'/{name}/reunion_path', 10
            )
            self._active_publishers[name] = self.create_publisher(
                Bool, f'/{name}/active', active_qos
            )
            self._stop_publishers[name] = self.create_publisher(
                Twist, f'/{name}/cmd_vel', 10
            )
            self._wait_publishers[name] = self.create_publisher(
                Bool, f'/{name}/reunion_wait', 10
            )

        self.create_subscription(
            String, '/fleet/visibility', self._on_visibility, 10
        )
        self.create_subscription(
            Bool, '/fleet/meeting', self._on_meeting, 10
        )

        self.create_timer(0.5, self._arbitrate)
        self.create_timer(0.5, self._analyze_tick)

        self.get_logger().info(
            'Fleet coordinator started for ' + ', '.join(self._robot_names)
        )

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

    def _on_visibility(self, msg: String) -> None:
        try:
            graph = json.loads(msg.data)
        except Exception:
            return
        self._visible = {
            name: set(graph.get(name, [])) for name in self._robot_names
        }

    def _on_meeting(self, msg: Bool) -> None:
        self._meeting = bool(msg.data)
        if self._meeting:
            for (first, second) in list(self._reunion_paths):
                self._reunion_paths.pop((first, second), None)
                self._reunion_deadlines.pop((first, second), None)
                self._publish_path(first, [], clear=True)
                self._publish_path(second, [], clear=True)
                self._wait_publishers[first].publish(Bool(data=False))
                self._wait_publishers[second].publish(Bool(data=False))
            self.get_logger().info(
                'MEETING: arrêt des rendez-vous et de la coordination'
            )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _wall_now(self) -> float:
        return time.monotonic()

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

    def _pair_key(self, first: str, second: str) -> tuple[str, str]:
        return (first, second) if first < second else (second, first)

    def _analyze_tick(self) -> None:
        if self._meeting:
            return
        now = self._wall_now()
        if now - self._last_analyze < self._process_period:
            return
        self._last_analyze = now
        self._analyze()

    def _check_met(self) -> None:
        for (first, second) in list(self._reunion_paths):
            first_pose = self._world_pose.get(first)
            second_pose = self._world_pose.get(second)
            if first_pose is None or second_pose is None:
                continue
            distance = math.hypot(
                first_pose[0] - second_pose[0],
                first_pose[1] - second_pose[1],
            )
            if distance <= self._met_distance:
                pair = self._pair_key(first, second)
                if pair not in self._completed_pairs:
                    self._completed_pairs.add(pair)
                    self.get_logger().info(
                        f'Rencontre terminée : {first}<->{second} '
                        f'à {distance:.2f} m, séparation et reprise '
                        'de l\'exploration'
                    )
                self._reunion_paths.pop((first, second), None)
                self._reunion_deadlines.pop((first, second), None)
                self._publish_path(first, [], clear=True)
                self._publish_path(second, [], clear=True)
                self._wait_publishers[first].publish(Bool(data=False))
                self._wait_publishers[second].publish(Bool(data=False))
                self._collision_counts[(first, second)] = 0
                self._met_cooldown_until[pair] = (
                    self._wall_now() + self._met_cooldown
                )

    def _analyze(self) -> None:
        self._check_met()
        active = [name for name in self._robot_names if self._active[name]]
        for index, first in enumerate(active):
            for second in active[index + 1:]:
                self._analyze_pair(first, second)

        now = self._wall_now()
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
                self._publish_path(first, [], clear=True)
                self._publish_path(second, [], clear=True)
                self._wait_publishers[first].publish(Bool(data=False))
                self._wait_publishers[second].publish(Bool(data=False))
                continue
            if now - stamp < 4.0:
                continue
            if not (self._active[first] and self._active[second]):
                continue
            self._refresh_reunion(first, second)

    def _analyze_pair(self, first: str, second: str) -> None:
        key = (first, second)
        if key in self._reunion_paths:
            return
        if self._pair_key(first, second) in self._completed_pairs:
            return
        if second not in self._visible.get(first, set()):
            return

        pose_first = self._robot_pose(first)
        pose_second = self._robot_pose(second)
        world_first = self._world_pose.get(first)
        world_second = self._world_pose.get(second)
        if (
            pose_first is None or pose_second is None
            or world_first is None or world_second is None
        ):
            return

        world_map_first = pose_transform(*world_first).compose(
            pose_transform(*pose_first).inverse()
        )
        second_in_first = world_map_first.apply(
            np.array([world_second[0], world_second[1]])
        )
        path_first = plan_path(
            self._maps.get(first),
            pose_first[:2],
            (float(second_in_first[0]), float(second_in_first[1])),
            allow_unknown=True,
        ) if first in self._maps else []
        if not path_first and first in self._maps:
            path_first = plan_path(
                self._maps[first],
                pose_first[:2],
                (float(second_in_first[0]), float(second_in_first[1])),
            )

        world_map_second = pose_transform(*world_second).compose(
            pose_transform(*pose_second).inverse()
        )
        first_in_second = world_map_second.apply(
            np.array([world_first[0], world_first[1]])
        )
        path_second = plan_path(
            self._maps.get(second),
            pose_second[:2],
            (float(first_in_second[0]), float(first_in_second[1])),
            allow_unknown=True,
        ) if second in self._maps else []
        if not path_second and second in self._maps:
            path_second = plan_path(
                self._maps[second],
                pose_second[:2],
                (float(first_in_second[0]), float(first_in_second[1])),
            )

        if not path_first and not path_second:
            self.get_logger().warning(
                f'{first}<->{second} visibles mais aucun chemin'
            )
            return

        self._reunion_paths[key] = (path_first, path_second, self._now())
        self._reunion_deadlines[key] = self._wall_now() + self._reunion_timeout
        self._publish_path(first, path_first)
        self._publish_path(second, path_second)
        self._wait_publishers[first].publish(Bool(data=not path_first))
        self._wait_publishers[second].publish(Bool(data=not path_second))
        self.get_logger().info(
            f'Ralliement direct {first}<->{second} : '
            f'{len(path_first)}/{len(path_second)} waypoints'
        )

    def _refresh_reunion(self, first: str, second: str) -> None:
        pose_first = self._robot_pose(first)
        pose_second = self._robot_pose(second)
        world_first = self._world_pose.get(first)
        world_second = self._world_pose.get(second)
        if (
            pose_first is None or pose_second is None
            or world_first is None or world_second is None
        ):
            return

        world_map_first = pose_transform(*world_first).compose(
            pose_transform(*pose_first).inverse()
        )
        second_in_first = world_map_first.apply(
            np.array([world_second[0], world_second[1]])
        )
        path_first = plan_path(
            self._maps.get(first),
            pose_first[:2],
            (float(second_in_first[0]), float(second_in_first[1])),
            allow_unknown=True,
        ) if first in self._maps else []

        world_map_second = pose_transform(*world_second).compose(
            pose_transform(*pose_second).inverse()
        )
        first_in_second = world_map_second.apply(
            np.array([world_first[0], world_first[1]])
        )
        path_second = plan_path(
            self._maps.get(second),
            pose_second[:2],
            (float(first_in_second[0]), float(first_in_second[1])),
            allow_unknown=True,
        ) if second in self._maps else []

        old_first, old_second, _ = self._reunion_paths[(first, second)]
        path_first = path_first or old_first
        path_second = path_second or old_second
        self._reunion_paths[(first, second)] = (
            path_first, path_second, self._now()
        )
        self._publish_path(first, path_first)
        self._publish_path(second, path_second)
        self._wait_publishers[first].publish(Bool(data=not path_first))
        self._wait_publishers[second].publish(Bool(data=not path_second))

    def _publish_path(
        self,
        name: str,
        points: list[tuple[float, float]],
        clear: bool = False,
    ) -> None:
        if not points and not clear:
            return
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

    def _arbitrate(self) -> None:
        if self._meeting:
            return
        now = self._wall_now()
        active = [name for name in self._robot_names if self._active[name]]
        for index, first in enumerate(active):
            for second in active[index + 1:]:
                key = (first, second)
                if key in self._reunion_paths:
                    continue
                pair = self._pair_key(first, second)
                if now < self._met_cooldown_until.get(pair, 0.0):
                    continue
                first_pose = self._world_pose.get(first)
                second_pose = self._world_pose.get(second)
                if first_pose is None or second_pose is None:
                    continue
                distance = math.hypot(
                    first_pose[0] - second_pose[0],
                    first_pose[1] - second_pose[1],
                )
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
        self._publish_path(loser, [], clear=True)
        self._publish_path(survivor, [], clear=True)
        self._wait_publishers[loser].publish(Bool(data=False))
        self._wait_publishers[survivor].publish(Bool(data=False))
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
        except Exception as exc:
            self.get_logger().warning(
                f'Could not remove {name} from Gazebo: {exc}'
            )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = FleetCoordinator()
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