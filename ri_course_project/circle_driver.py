import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from ri_course_project.robot_interface import ROBOT_NAMES, cmd_vel_topic


class CircleDriver(Node):
    def __init__(self) -> None:
        super().__init__('circle_driver')
        robot_names = list(
            self.declare_parameter(
                'robot_names', list(ROBOT_NAMES)
            ).value
        )
        self.linear_speed = float(
            self.declare_parameter('linear_speed', 0.15).value
        )
        self.angular_speed = float(
            self.declare_parameter('angular_speed', 0.4).value
        )
        publish_rate = float(self.declare_parameter('publish_rate', 10.0).value)

        if not robot_names or any(not name for name in robot_names):
            raise ValueError('robot_names must contain at least one non-empty name')
        if not math.isfinite(self.linear_speed) or self.linear_speed <= 0:
            raise ValueError('linear_speed must be a positive finite number')
        if not math.isfinite(self.angular_speed) or self.angular_speed <= 0:
            raise ValueError('angular_speed must be a positive finite number')
        if not math.isfinite(publish_rate) or publish_rate <= 0:
            raise ValueError('publish_rate must be a positive finite number')

        self._cmd_publishers = [
            self.create_publisher(Twist, cmd_vel_topic(name), 10)
            for name in robot_names
        ]
        self.timer = self.create_timer(1.0 / publish_rate, self.publish_commands)
        self.get_logger().info(
            f'Driving {", ".join(robot_names)} in circles '
            f'(linear={self.linear_speed} m/s, angular={self.angular_speed} rad/s)'
        )

    def publish_commands(self) -> None:
        command = Twist()
        command.linear.x = self.linear_speed
        command.angular.z = self.angular_speed
        for publisher in self._cmd_publishers:
            publisher.publish(command)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = CircleDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
