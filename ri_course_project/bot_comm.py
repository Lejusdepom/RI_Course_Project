"""Communication inter-bots : visibilité mutuelle, rencontres et signal de meeting."""

import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String

from ri_course_project.robot_interface import ROBOT_NAMES, robot_topic


class BotComm(Node):
    def __init__(self) -> None:
        super().__init__('bot_comm')

        self._robot_names = [
            str(name) for name in self.declare_parameter(
                'robot_names', list(ROBOT_NAMES)
            ).value
        ]
        self._visibility_distance = float(
            self.declare_parameter('visibility_distance', 2.5).value
        )
        self._met_distance = float(
            self.declare_parameter('met_distance', 0.9).value
        )
        self._require_all_pairs = bool(
            self.declare_parameter('require_all_pairs', False).value
        )

        self._poses: dict[str, tuple[float, float, float]] = {}
        self._visible: dict[str, set[str]] = {
            name: set() for name in self._robot_names
        }
        self._met_pairs: set[tuple[str, str]] = set()
        self._meeting_published = False

        for name in self._robot_names:
            self.create_subscription(
                PoseStamped,
                robot_topic(name, 'world_pose'),
                lambda msg, robot=name: self._on_pose(robot, msg),
                10,
            )

        self._visibility_pub = self.create_publisher(
            String, '/fleet/visibility', 10
        )
        self._meeting_pub = self.create_publisher(Bool, '/fleet/meeting', 10)
        self._met_pairs_pub = self.create_publisher(
            String, '/fleet/met_pairs', 10
        )
        self._per_robot_pubs = {
            name: self.create_publisher(
                String, robot_topic(name, 'visible_bots'), 10
            )
            for name in self._robot_names
        }

        self.create_timer(0.5, self._update_visibility)

        self.get_logger().info(
            'bot_comm started for ' + ', '.join(self._robot_names)
        )

    def _on_pose(self, name: str, msg: PoseStamped) -> None:
        q = msg.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self._poses[name] = (
            float(msg.pose.position.x),
            float(msg.pose.position.y),
            yaw,
        )

    def _pair_key(self, first: str, second: str) -> tuple[str, str]:
        return (first, second) if first < second else (second, first)

    def _is_connected(self) -> bool:
        if len(self._robot_names) <= 1:
            return True
        adjacency = {name: set() for name in self._robot_names}
        for first, second in self._met_pairs:
            adjacency[first].add(second)
            adjacency[second].add(first)
        visited = set()
        stack = [self._robot_names[0]]
        while stack:
            node = stack.pop()
            if node in visited:
                continue
            visited.add(node)
            stack.extend(adjacency[node] - visited)
        return len(visited) == len(self._robot_names)

    def _update_visibility(self) -> None:
        if len(self._poses) < len(self._robot_names):
            return

        names = self._robot_names
        new_visible = {name: set() for name in names}
        new_met: set[tuple[str, str]] = set()
        for i, first in enumerate(names):
            for second in names[i + 1:]:
                x1, y1, _ = self._poses[first]
                x2, y2, _ = self._poses[second]
                distance = math.hypot(x2 - x1, y2 - y1)
                if distance <= self._visibility_distance:
                    new_visible[first].add(second)
                    new_visible[second].add(first)
                if distance <= self._met_distance:
                    new_met.add(self._pair_key(first, second))

        for pair in new_met:
            if pair not in self._met_pairs:
                self.get_logger().info(
                    f'Rencontre physique : {pair[0]}<->{pair[1]}'
                )
                self._met_pairs.add(pair)

        for name in names:
            if new_visible[name] != self._visible[name]:
                self.get_logger().info(
                    f'{name} voit : {sorted(new_visible[name]) or "personne"}'
                )
        self._visible = new_visible

        graph = {name: sorted(peers) for name, peers in new_visible.items()}
        self._visibility_pub.publish(String(data=json.dumps(graph)))
        for name in names:
            self._per_robot_pubs[name].publish(
                String(data=json.dumps(graph[name]))
            )
        self._met_pairs_pub.publish(
            String(data=json.dumps(sorted(
                f'{a}<->{b}' for a, b in self._met_pairs
            )))
        )

        all_pairs = len(names) * (len(names) - 1) // 2
        if self._require_all_pairs:
            meeting = len(self._met_pairs) >= all_pairs
        else:
            meeting = self._is_connected()
        if meeting and not self._meeting_published:
            self.get_logger().info(
                f'MEETING déclenché : graphe connexe '
                f'({len(self._met_pairs)} paires rencontrées)'
            )
            self._meeting_published = True
        elif not meeting and self._meeting_published:
            self.get_logger().info('MEETING annulé')
            self._meeting_published = False
        self._meeting_pub.publish(Bool(data=meeting))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = BotComm()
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