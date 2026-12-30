"""Lightweight 2D visualization of the planar simulation."""

import json
import math
import time

import matplotlib.pyplot as plt
import rclpy
from matplotlib.patches import Polygon
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from ri_course_project.planar_world import PlanarWorld, load_world_file
from ri_course_project.robot_interface import (
    ROBOT_NAMES,
    odom_topic,
    scan_topic,
    sensor_xy_offset,
)


class PlanarViewer(Node):
    def __init__(self) -> None:
        super().__init__('planar_viewer')

        self.robot_names = self._read_robot_names()
        world_file = str(self.declare_parameter('world_file', '').value)
        self.displays_per_second = self._positive_float('display_rate', 20.0)
        self._world = (
            load_world_file(world_file) if world_file else PlanarWorld()
        )

        self._odom_states: dict[str, tuple[float, float, float] | None] = {
            name: None for name in self.robot_names
        }
        self._scan_data: dict[str, tuple[list[float], float, float] | None] = {
            name: None for name in self.robot_names
        }
        self._scan_offsets = {
            name: sensor_xy_offset('base_scan') for name in self.robot_names
        }
        self._visible: dict[str, set[str]] = {
            name: set() for name in self.robot_names
        }
        self._met_pairs: set[str] = set()
        self._meeting = False

        scan_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._subscriptions = []
        for name in self.robot_names:
            self._subscriptions.append(
                self.create_subscription(
                    Odometry,
                    odom_topic(name),
                    lambda message, robot=name: self._on_odom(message, robot),
                    10,
                )
            )
            self._subscriptions.append(
                self.create_subscription(
                    LaserScan,
                    scan_topic(name),
                    lambda message, robot=name: self._on_scan(message, robot),
                    scan_qos,
                )
            )
        self.create_subscription(
            String, '/fleet/visibility', self._on_visibility, 10
        )
        self.create_subscription(
            String, '/fleet/met_pairs', self._on_met_pairs, 10
        )
        self.create_subscription(Bool, '/fleet/meeting', self._on_meeting, 10)

        self._setup_figure()
        self._last_render = 0.0

    def _read_robot_names(self) -> list[str]:
        value = self.declare_parameter('robot_names', list(ROBOT_NAMES)).value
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

    def _on_odom(self, message: Odometry, robot_name: str) -> None:
        pose = message.pose.pose
        orientation = pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z
                   + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y
                         + orientation.z * orientation.z),
        )
        self._odom_states[robot_name] = (
            pose.position.x,
            pose.position.y,
            yaw,
        )

    def _on_scan(self, message: LaserScan, robot_name: str) -> None:
        self._scan_data[robot_name] = (
            list(message.ranges),
            float(message.angle_min),
            float(message.angle_increment),
        )

    def _on_visibility(self, msg: String) -> None:
        try:
            graph = json.loads(msg.data)
        except Exception:
            return
        self._visible = {
            name: set(graph.get(name, [])) for name in self.robot_names
        }

    def _on_met_pairs(self, msg: String) -> None:
        try:
            pairs = json.loads(msg.data)
        except Exception:
            return
        self._met_pairs = set(pairs)

    def _on_meeting(self, msg: Bool) -> None:
        self._meeting = bool(msg.data)

    def _setup_figure(self) -> None:
        plt.ion()
        self._figure, self._axes = plt.subplots(figsize=(10, 8))
        self._figure.patch.set_facecolor('#20242b')
        self._axes.set_facecolor('#15181d')
        self._axes.set_aspect('equal')
        self._axes.set_title('2D simulation', color='white')
        self._axes.tick_params(colors='#a0a8b4')
        for spine in self._axes.spines.values():
            spine.set_color('#444c5a')

        if self._world.boxes:
            for box in self._world.boxes:
                self._axes.add_patch(
                    Polygon(
                        box.corners(),
                        closed=True,
                        facecolor='#5c6675',
                        edgecolor='#8993a3',
                        zorder=1,
                    )
                )
            min_x, max_x, min_y, max_y = self._world.bounds()
            padding = 0.5
            self._axes.set_xlim(min_x - padding, max_x + padding)
            self._axes.set_ylim(min_y - padding, max_y + padding)
        else:
            self._axes.set_xlim(-6.0, 6.0)
            self._axes.set_ylim(-5.0, 5.0)

        self._meeting_text = self._axes.text(
            0.02, 0.98, '', transform=self._axes.transAxes,
            color='#ffcc00', fontsize=11, va='top', zorder=10,
        )
        self._met_text = self._axes.text(
            0.02, 0.93, '', transform=self._axes.transAxes,
            color='#66ff99', fontsize=9, va='top', zorder=10,
        )

        colormap = plt.get_cmap('tab10')
        self._scan_lines = {}
        self._robot_markers = {}
        self._heading_lines = {}
        self._labels = {}
        self._visibility_lines = {}
        self._met_lines = {}
        for index, name in enumerate(self.robot_names):
            color = colormap(index % 10)
            self._scan_lines[name], = self._axes.plot(
                [], [],
                linestyle='None',
                marker='.',
                markersize=2.5,
                color=color,
                alpha=0.8,
                zorder=2,
            )
            self._robot_markers[name], = self._axes.plot(
                [], [],
                linestyle='None',
                marker='o',
                markersize=8,
                color=color,
                markeredgecolor='white',
                zorder=4,
                label=name,
            )
            self._heading_lines[name], = self._axes.plot(
                [], [],
                linewidth=2.0,
                color=color,
                zorder=3,
            )
            self._labels[name] = self._axes.text(
                0.0, 0.0, name, color=color, fontsize=9, zorder=5
            )

        for i, first in enumerate(self.robot_names):
            for second in self.robot_names[i + 1:]:
                line, = self._axes.plot(
                    [], [], linestyle='--', linewidth=1.2,
                    color='#66ff99', alpha=0.7, zorder=2,
                )
                self._visibility_lines[(first, second)] = line
                met_line, = self._axes.plot(
                    [], [], linestyle='-', linewidth=2.5,
                    color='#ffcc00', alpha=0.9, zorder=2,
                )
                self._met_lines[(first, second)] = met_line

        self._axes.legend(
            loc='upper right',
            facecolor='#20242b',
            edgecolor='#444c5a',
            labelcolor='white',
        )
        self._figure.tight_layout()
        plt.show(block=False)

    def render(self) -> None:
        now = time.monotonic()
        if now - self._last_render < 1.0 / self.displays_per_second:
            return
        self._last_render = now

        for name in self.robot_names:
            odom_state = self._odom_states.get(name)
            if odom_state is None:
                continue
            x, y, yaw = odom_state
            self._robot_markers[name].set_data([x], [y])
            heading_length = 0.3
            self._heading_lines[name].set_data(
                [x, x + heading_length * math.cos(yaw)],
                [y, y + heading_length * math.sin(yaw)],
            )
            self._labels[name].set_position((x + 0.12, y + 0.12))

            scan_data = self._scan_data.get(name)
            if scan_data is None:
                self._scan_lines[name].set_data([], [])
                continue
            ranges, angle_min, angle_increment = scan_data
            offset_x, offset_y = self._scan_offsets[name]
            cosine = math.cos(yaw)
            sine = math.sin(yaw)
            sensor_x = x + cosine * offset_x - sine * offset_y
            sensor_y = y + sine * offset_x + cosine * offset_y
            points_x = []
            points_y = []
            for index, distance in enumerate(ranges):
                if not math.isfinite(distance) or distance <= 0.0:
                    continue
                angle = yaw + angle_min + index * angle_increment
                points_x.append(sensor_x + distance * math.cos(angle))
                points_y.append(sensor_y + distance * math.sin(angle))
            self._scan_lines[name].set_data(points_x, points_y)

        for (first, second), line in self._visibility_lines.items():
            p1 = self._odom_states.get(first)
            p2 = self._odom_states.get(second)
            if p1 is None or p2 is None:
                line.set_data([], [])
                continue
            if second in self._visible.get(first, set()):
                line.set_data([p1[0], p2[0]], [p1[1], p2[1]])
            else:
                line.set_data([], [])

        for (first, second), line in self._met_lines.items():
            p1 = self._odom_states.get(first)
            p2 = self._odom_states.get(second)
            pair_label = f'{min(first, second)}<->{max(first, second)}'
            if p1 is None or p2 is None or pair_label not in self._met_pairs:
                line.set_data([], [])
                continue
            line.set_data([p1[0], p2[0]], [p1[1], p2[1]])

        self._meeting_text.set_text('MEETING ✔' if self._meeting else '')
        self._met_text.set_text(
            'Rencontrés: ' + ', '.join(sorted(self._met_pairs))
            if self._met_pairs else ''
        )

        try:
            self._figure.canvas.draw_idle()
            self._figure.canvas.flush_events()
        except KeyboardInterrupt:
            raise
        except Exception:
            pass

    def is_open(self) -> bool:
        return plt.fignum_exists(self._figure.number)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PlanarViewer()
    try:
        while rclpy.ok() and node.is_open():
            rclpy.spin_once(node, timeout_sec=0.02)
            node.render()
    except KeyboardInterrupt:
        pass
    finally:
        plt.close('all')
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()