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

from ri_course_project.random_map import SPAWN_POSES
from ri_course_project.map_generator.creat_map import generate_world
from ri_course_project.robot_model import configure_robot_model, sensor_frame_poses


def launch_setup(context, *args, **kwargs):
    seed = int(LaunchConfiguration('seed').perform(context))
    obstacle_count = int(LaunchConfiguration('obstacle_count').perform(context))
    bringup_share = get_package_share_directory('ri_course_project')
    turtlebot_share = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_share = get_package_share_directory('ros_gz_sim')

    map_directory = Path.home() / '.ros' / 'ri_course_project' / 'maps'
    map_directory.mkdir(parents=True, exist_ok=True)
    world = map_directory / f'collaborative_slam_seed_{seed}.sdf'
    world.write_text(generate_world("test", seed=seed), encoding='utf-8') #dd

    models = os.path.join(turtlebot_share, 'models')
    source_robot_model = Path(
        models, 'turtlebot3_burger', 'model.sdf'
    )
    model_sdf = source_robot_model.read_text(encoding='utf-8')
    sensor_poses = sensor_frame_poses(model_sdf)
    robot_models_directory = Path.home() / '.ros' / 'ri_course_project' / 'models'
    robot_models_directory.mkdir(parents=True, exist_ok=True)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r -v 3 {world}'}.items(),
        #launch_arguments={'gz_args': f'-r -v 3 --render-engine ogre {world}'}.items(), #mac
    )

    robots = []
    bridges = []
    static_transforms = []
    for name, (x, y) in zip(
        ('robot_1', 'robot_2', 'robot_3'),
        SPAWN_POSES,
        strict=True,
    ):
        robot_model = robot_models_directory / f'{name}.sdf'
        robot_model.write_text(
            configure_robot_model(
                model_sdf,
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
                name=f'{name}_bridge',
                arguments=[
                    f'/model/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                    f'/model/{name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                    f'/model/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                    f'/model/{name}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                ],
                remappings=[
                    (f'/model/{name}/cmd_vel', f'/{name}/cmd_vel'),
                    (f'/model/{name}/scan', f'/{name}/scan'),
                    (f'/model/{name}/odom', f'/{name}/odom'),
                    (f'/model/{name}/imu', f'/{name}/imu'),
                ],
                output='screen',
            )
        )
        for frame_name, pose in sensor_poses.items():
            x_sensor, y_sensor, z_sensor, roll, pitch, yaw = pose
            static_transforms.append(
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name=f'{name}_{frame_name}_transform',
                    arguments=[
                        '--x', str(x_sensor), '--y', str(y_sensor),
                        '--z', str(z_sensor), '--roll', str(roll),
                        '--pitch', str(pitch), '--yaw', str(yaw),
                        '--frame-id', f'{name}/base_footprint',
                        '--child-frame-id', f'{name}/{frame_name}',
                    ],
                    output='screen',
                )
            )

    tf_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='tf_bridge',
        arguments=['/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
        output='screen',
    )
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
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
        *static_transforms,
        tf_bridge,
        clock_bridge,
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
