import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

from ri_course_project.random_map import SPAWN_POSES, generate_world
from ri_course_project.robot_model import set_robot_cmd_vel_topic


def launch_setup(context, *args, **kwargs):
    seed = int(LaunchConfiguration('seed').perform(context))
    obstacle_count = int(LaunchConfiguration('obstacle_count').perform(context))
    bringup_share = get_package_share_directory('ri_course_project')
    turtlebot_share = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_share = get_package_share_directory('ros_gz_sim')

    map_directory = Path.home() / '.ros' / 'ri_course_project' / 'maps'
    map_directory.mkdir(parents=True, exist_ok=True)
    world = map_directory / f'collaborative_slam_seed_{seed}.sdf'
    world.write_text(generate_world(seed, obstacle_count), encoding='utf-8')

    models = os.path.join(turtlebot_share, 'models')
    source_robot_model = Path(
        models, 'turtlebot3_burger', 'model.sdf'
    )
    robot_models_directory = Path.home() / '.ros' / 'ri_course_project' / 'models'
    robot_models_directory.mkdir(parents=True, exist_ok=True)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r -v 3 {world}'}.items(),
    )

    robots = []
    bridges = []
    for name, (x, y) in zip(
        ('robot_1', 'robot_2', 'robot_3'),
        SPAWN_POSES,
        strict=True,
    ):
        robot_model = robot_models_directory / f'{name}.sdf'
        robot_model.write_text(
            set_robot_cmd_vel_topic(
                source_robot_model.read_text(encoding='utf-8'),
                name,
            ),
            encoding='utf-8',
        )
        robots.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                name=f'spawn_{name}',
                arguments=[
                    '-name', name,
                    '-file', str(robot_model),
                    '-x', str(x),
                    '-y', str(y),
                    '-z', '0.01',
                ],
                output='screen',
            )
        )
        bridges.append(
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name=f'{name}_cmd_vel_bridge',
                arguments=[
                    f'/model/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
                ],
                remappings=[
                    (f'/model/{name}/cmd_vel', f'/{name}/cmd_vel')
                ],
                output='screen',
            )
        )

    circle_driver = Node(
        package='ri_course_project',
        executable='circle_driver',
        name='circle_driver',
        condition=IfCondition(LaunchConfiguration('drive_in_circles')),
        output='screen',
    )

    return [
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.pathsep.join([
                models,
                os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
            ]).rstrip(os.pathsep),
        ),
        gazebo,
        *robots,
        *bridges,
        circle_driver,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'seed',
            default_value='42',
            description='Random map seed; use the same value to reproduce a map',
        ),
        DeclareLaunchArgument(
            'obstacle_count',
            default_value='18',
            description='Number of randomly placed obstacles',
        ),
        DeclareLaunchArgument(
            'drive_in_circles',
            default_value='true',
            description='Automatically drive all robots in circles',
        ),
        OpaqueFunction(function=launch_setup),
    ])
