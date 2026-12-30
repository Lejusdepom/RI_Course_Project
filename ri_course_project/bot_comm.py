"""Communication inter-bots : visibilité mutuelle et signal de meeting."""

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
            self.declare_parameter('visibility_distance', 3.0).value
        )
        self._meeting_min_pairs = int(
            self.declare_parameter('meeting_min_pairs', 0).value
        )

        self._poses: dict[str, tuple[float, float, float]] = {}
        self._visible: dict[str, set[str]] = {
            name: set() for name in self._robot_names
        }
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

    def _update_visibility(self) -> None:
        if len(self._poses) < len(self._robot_names):
            return

        names = self._robot_names
        new_visible = {name: set() for name in names}
        for i, first in enumerate(names):
            for second in names[i + 1:]:
                x1, y1, _ = self._poses[first]
                x2, y2, _ = self._poses[second]
                distance = math.hypot(x2 - x1, y2 - y1)
                if distance <= self._visibility_distance:
                    new_visible[first].add(second)
                    new_visible[second].add(first)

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

        all_pairs = len(names) * (len(names) - 1) // 2
        seen_pairs = sum(len(peers) for peers in new_visible.values()) // 2
        meeting = seen_pairs >= (self._meeting_min_pairs or all_pairs)
        if meeting and not self._meeting_published:
            self.get_logger().info(
                f'MEETING déclenché : {seen_pairs}/{all_pairs} paires vues'
            )
            self._meeting_published = True
        elif not meeting and self._meeting_published:
            self.get_logger().info('MEETING annulé (visibilité perdue)')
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