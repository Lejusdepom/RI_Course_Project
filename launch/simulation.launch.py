import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('ri_course_project')
    turtlebot_share = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_share = get_package_share_directory('ros_gz_sim')

    world = os.path.join(bringup_share, 'worlds', 'collaborative_slam.sdf')
    models = os.path.join(turtlebot_share, 'models')
    robot_model = os.path.join(
        models, 'turtlebot3_burger', 'model.sdf'
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r -v 3 {world}'}.items(),
    )

    robots = [
        Node(
            package='ros_gz_sim',
            executable='create',
            name=f'spawn_{name}',
            arguments=[
                '-name', name,
                '-file', robot_model,
                '-x', str(x),
                '-y', str(y),
                '-z', '0.01',
            ],
            output='screen',
        )
        for name, x, y in (
            ('robot_1', -2.0, -1.0),
            ('robot_2', 0.0, 1.0),
            ('robot_3', 2.0, -1.0),
        )
    ]

    return LaunchDescription([
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.pathsep.join([
                models,
                os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
            ]).rstrip(os.pathsep),
        ),
        gazebo,
        *robots,
    ])
