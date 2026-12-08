import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class OdomToTF(Node):
    def __init__(self) -> None:
        super().__init__('odom_to_tf')
        robot_names = list(
            self.declare_parameter(
                'robot_names', ['robot_1', 'robot_2', 'robot_3']
            ).value
        )
        self._broadcasters = {
            name: TransformBroadcaster(self) for name in robot_names
        }
        self._subscriptions = [
            self.create_subscription(
                Odometry,
                f'/{name}/odom',
                lambda msg, robot=name: self._publish(msg, robot),
                10,
            )
            for name in robot_names
        ]
        self.get_logger().info(
            f'Publishing odom->base_footprint TF for {", ".join(robot_names)}'
        )

    def _publish(self, msg: Odometry, robot_name: str) -> None:
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = f'{robot_name}/odom'
        t.child_frame_id = f'{robot_name}/base_footprint'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.rotation
        self._broadcasters[robot_name].sendTransform(t)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()