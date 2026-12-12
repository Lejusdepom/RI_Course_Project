"""Bridge the test world and publish its fixed sensor transforms."""
from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch_ros.actions import Node


ROOT = Path(__file__).resolve().parents[1]
ROBOTS = ('robot_1', 'robot_2')
SENSORS = {'base_scan': 'hls_lfcd_lds', 'imu_link': 'tb3_imu'}


def generate_launch_description():
    nodes = [
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='custom_robot_clock_tf_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            ],
        ),
    ]
    model = ET.parse(ROOT / 'model.sdf').getroot().find('model')
    for name in ROBOTS:
        interfaces = {
            'cmd_vel': 'geometry_msgs/msg/Twist]gz.msgs.Twist',
            'scan': 'sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            'odom': 'nav_msgs/msg/Odometry[gz.msgs.Odometry',
            'imu': 'sensor_msgs/msg/Imu[gz.msgs.IMU',
        }
        nodes.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name=f'{name}_bridge',
            arguments=[
                f'/model/{name}/{topic}@{types}' for topic, types in interfaces.items()
            ],
            remappings=[
                (f'/model/{name}/{topic}', f'/{name}/{topic}') for topic in interfaces
            ],
        ))
        for frame, sensor in SENSORS.items():
            pose = model.findtext(
                f"link[@name='{frame}']/sensor[@name='{sensor}']/pose", '0 0 0 0 0 0'
            ).split()
            pose_args = [
                argument
                for flag, value in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), pose)
                for argument in (f'--{flag}', value)
            ]
            nodes.append(Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name=f'{name}_{frame}_transform',
                parameters=[{'use_sim_time': True}],
                arguments=[
                    *pose_args,
                    '--frame-id', f'{name}/base_footprint',
                    '--child-frame-id', f'{name}/{frame}',
                ],
            ))
    return LaunchDescription(nodes)
