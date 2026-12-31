import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

from ri_course_project.map_generator.creat_map import (
    GRID_HEIGHT,
    GRID_WIDTH,
    SPAWN_POSES,
    WFC_DIR,
    generate_world,
)
from ri_course_project.planar_world import find_spawn_positions, load_world_file
from ri_course_project.robot_interface import (
    ROBOT_NAMES,
    base_frame,
    cmd_vel_topic,
    gazebo_topic,
    imu_topic,
    odom_topic,
    robot_frame,
    scan_topic,
)
from ri_course_project.robot_model import configure_robot_model, sensor_frame_poses


def _write_world(
    seed: int,
    *,
    map_input: str = 'maze',
    world_width: float = 12.0,
    world_height: float = 10.0,
    grid_width: int = GRID_WIDTH,
    grid_height: int = GRID_HEIGHT,
    real_time_factor: float = 1.0,
) -> Path:
    """Generate the shared SDF world file used by both 3D and 2D backends."""
    map_input = map_input.strip().removesuffix('.png')
    input_dir = WFC_DIR / 'input'
    if not map_input or Path(map_input).name != map_input or not (
        input_dir / f'{map_input}.png'
    ).is_file():
        available = ', '.join(sorted(p.stem for p in input_dir.glob('*.png')))
        raise ValueError(f'Invalid map_input {map_input!r}. Available maps: {available}')

    world_xml = generate_world(
        map_input,
        seed=seed,
        out_width=grid_width,
        out_height=grid_height,
        world_width=world_width,
        world_height=world_height,
    )
    if real_time_factor != 1.0:
        world_xml = world_xml.replace(
            '<real_time_factor>1.0</real_time_factor>',
            f'<real_time_factor>{real_time_factor}</real_time_factor>',
        )
    map_directory = Path.home() / '.ros' / 'ri_course_project' / 'maps'
    map_directory.mkdir(parents=True, exist_ok=True)
    world = map_directory / f'collaborative_slam_seed_{seed}.sdf'
    world.write_text(world_xml, encoding='utf-8')
    return world


def _load_rviz_template() -> str:
    share = get_package_share_directory('ri_course_project')
    return Path(share, 'config', 'slam_robot.rviz').read_text(encoding='utf-8')


def _slam_node(name: str, params_file: str) -> LifecycleNode:
    """One independent slam_toolbox instance, namespaced per robot."""
    return LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace=name,
        parameters=[
            params_file,
            {
                'use_sim_time': True,
                'odom_frame': f'{name}/odom',
                'base_frame': f'{name}/base_footprint',
                'map_frame': f'{name}/map',
                'scan_topic': f'/{name}/scan',
                'map_update_interval': 1.0,
            },
        ],
        remappings=[
            ('/map', 'map'),
            ('/map_metadata', 'map_metadata'),
        ],
        output='screen',
    )


def _lifecycle_events(node: LifecycleNode) -> list:
    """slam_toolbox is a lifecycle node: it must be configured then activated."""
    return [
        EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=node,
            start_state='configuring',
            goal_state='inactive',
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=Transition.TRANSITION_ACTIVATE,
            ))],
        )),
    ]


def launch_setup(context, *args, **kwargs):
    seed = int(LaunchConfiguration('seed').perform(context))
    obstacle_count = int(LaunchConfiguration('obstacle_count').perform(context))
    visualization = (
        LaunchConfiguration('visualization').perform(context).strip().lower()
    )
    if visualization not in ('3d', '2d'):
        raise ValueError(
            f"visualization must be '3d' or '2d', got '{visualization}'"
        )

    print('Building world...')
    world_width = float(LaunchConfiguration('world_width').perform(context))
    world_height = float(LaunchConfiguration('world_height').perform(context))
    grid_width = int(LaunchConfiguration('grid_width').perform(context))
    grid_height = int(LaunchConfiguration('grid_height').perform(context))
    real_time_factor = float(
        LaunchConfiguration('real_time_factor').perform(context)
    )
    world = _write_world(
        seed,
        map_input=LaunchConfiguration('map_input').perform(context),
        world_width=world_width,
        world_height=world_height,
        grid_width=grid_width,
        grid_height=grid_height,
        real_time_factor=real_time_factor,
    )
    spawn_scale = min(world_width / 12.0, world_height / 10.0)
    proposed_spawns = [(x * spawn_scale, y * spawn_scale) for x, y in SPAWN_POSES]
    spawn_poses = find_spawn_positions(load_world_file(world), proposed_spawns)
    for name, proposed, actual in zip(
        ROBOT_NAMES, proposed_spawns, spawn_poses, strict=True
    ):
        if proposed != actual:
            get_logger('simulation.launch').warning(
                f'{name} spawn {proposed} is blocked; using {actual}'
            )

    drive_in_circles_arg = (
        LaunchConfiguration('drive_in_circles').perform(context).strip().lower()
    )
    if drive_in_circles_arg in ('', 'auto'):
        # Both backends use the frontier explorers by default.
        drive_in_circles = False
    elif drive_in_circles_arg in ('true', '1', 'yes'):
        drive_in_circles = True
    elif drive_in_circles_arg in ('false', '0', 'no'):
        drive_in_circles = False
    else:
        raise ValueError(
            'drive_in_circles must be true or false, '
            f"got '{drive_in_circles_arg}'"
        )

    with_exploration = (
        LaunchConfiguration('exploration').perform(context).lower() == 'true'
    )
    with_reunion = (
        LaunchConfiguration('reunion').perform(context).lower() == 'true'
    )
    with_debug_control = (
        LaunchConfiguration('debug_control').perform(context).lower() == 'true'
    )
    with_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    slam_params_file = os.path.join(
        get_package_share_directory('ri_course_project'),
        'config',
        'slam_params.yaml',
    )
    robot_names = ROBOT_NAMES

    def circle_driver_node(use_sim_time: bool) -> Node:
        return Node(
            package='ri_course_project',
            executable='circle_driver',
            name='circle_driver',
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        )

    # Controllers shared by both backends: identical nodes, topics and frames.
    slam_nodes = []
    explorers = []
    for name in robot_names:
        slam_nodes.append(_slam_node(name, slam_params_file))
        if with_exploration:
            explorers.append(
                Node(
                    package='ri_course_project',
                    executable='frontier_explorer',
                    name='frontier_explorer',
                    namespace=name,
                    parameters=[{
                        'use_sim_time': True,
                        'robot_name': name,
                        'debug_control': with_debug_control,
                    }],
                    output='screen',
                )
            )

    coordinator = Node(
        package='ri_course_project',
        executable='fleet_coordinator',
        name='fleet_coordinator',
        parameters=[{
            'use_sim_time': True,
            'robot_names': list(robot_names),
            'world_name': 'collaborative_slam',
            'remove_collided': True,
        }],
        output='screen',
    )

    controller_actions = [
        *[action for node in slam_nodes for action in (node, *_lifecycle_events(node))],
        *explorers,
        *([coordinator] if with_reunion else []),
    ]

    # Per-robot RViz windows (map, scan, fleet markers, rendezvous path).
    rviz_directory = Path.home() / '.ros' / 'ri_course_project' / 'rviz'
    rviz_directory.mkdir(parents=True, exist_ok=True)
    rviz_template = _load_rviz_template()
    rviz_nodes = []
    if with_rviz:
        for name in robot_names:
            rviz_config = rviz_directory / f'{name}.rviz'
            rviz_config.write_text(
                rviz_template.replace('__ROBOT__', name),
                encoding='utf-8',
            )
            rviz_nodes.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name=f'{name}_rviz',
                    arguments=['-d', str(rviz_config)],
                    parameters=[{'use_sim_time': True}],
                    output='screen',
                )
            )

    if visualization == '2d':
        time_scale = float(LaunchConfiguration('time_scale').perform(context))
        if not math.isfinite(time_scale) or time_scale <= 0.0:
            raise ValueError('time_scale must be a positive finite number')
        max_speed = (
            LaunchConfiguration('max_speed').perform(context).strip().lower()
            in ('true', '1', 'yes')
        )

        planar_simulator = Node(
            package='ri_course_project',
            executable='planar_simulator',
            name='planar_simulator',
            parameters=[{
                'world_file': str(world),
                'time_scale': time_scale,
                'max_speed': max_speed,
                'spawn_positions': [
                    coordinate for pose in spawn_poses for coordinate in pose
                ],
            }],
            output='screen',
        )
        planar_viewer = Node(
            package='ri_course_project',
            executable='planar_viewer',
            name='planar_viewer',
            parameters=[{'world_file': str(world)}],
            condition=IfCondition(LaunchConfiguration('show_2d_viewer')),
            output='screen',
        )
        return [
            planar_simulator,
            planar_viewer,
            *([circle_driver_node(True)] if drive_in_circles else []),
            *controller_actions,
            *rviz_nodes,
        ]

    is_wsl = bool(os.environ.get('WSL_DISTRO_NAME'))
    render_engine = LaunchConfiguration('render_engine').perform(context).strip()
    with_headless = (
        LaunchConfiguration('headless').perform(context).lower() == 'true'
    )
    if is_wsl and render_engine.lower() == 'ogre':
        # WSLg's OpenGL/D3D12 stack segfaults in glXChooseFBConfig with the
        # legacy OGRE renderer; keep the default (ogre2) on WSL.
        get_logger('simulation.launch').warning(
            'render_engine:=ogre crashes on WSLg; ignoring it and using the default'
        )
        render_engine = ''
    ros_gz_share = get_package_share_directory('ros_gz_sim')
    custom_path = LaunchConfiguration('custom_robot_path').perform(context)
    plugin_actions = []
    if custom_path:
        directory = Path(custom_path).expanduser().resolve()
        models = str(directory)
        source_robot_model = directory / 'model.sdf'
        plugin = directory / 'build' / 'libcustom_cpu_lidar.so'
        if not plugin.is_file():
            raise FileNotFoundError(f'Build custom_robot first. Missing {plugin}')
        # Gazebo requires the literal gz prefix for the custom LiDAR.
        ET.register_namespace('gz', 'http://gazebosim.org/schemas')
        plugin_actions.append(SetEnvironmentVariable(
            name='GZ_SIM_SYSTEM_PLUGIN_PATH',
            value=os.pathsep.join([
                str(plugin.parent),
                os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''),
            ]).rstrip(os.pathsep),
        ))
    else:
        turtlebot_share = get_package_share_directory('turtlebot3_gazebo')
        models = os.path.join(turtlebot_share, 'models')
        source_robot_model = Path(models, 'turtlebot3_burger', 'model.sdf')
    model_sdf = source_robot_model.read_text(encoding='utf-8')
    sensor_poses = sensor_frame_poses(model_sdf)
    robot_models_directory = Path.home() / '.ros' / 'ri_course_project' / 'models'
    robot_models_directory.mkdir(parents=True, exist_ok=True)

    gz_args = ''
    if with_headless:
        gz_args += '-s '
    gz_args += '-r -v 3 '
    if render_engine:
        gz_args += f'--render-engine {render_engine} '
    gz_args += str(world)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    robots = []
    bridges = []
    static_transforms = []

    for name, (x, y) in zip(
        robot_names,
        spawn_poses,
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
                    f'{gazebo_topic(name, "cmd_vel")}@geometry_msgs/msg/Twist]gz.msgs.Twist',
                    f'{gazebo_topic(name, "scan")}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                    f'{gazebo_topic(name, "odom")}@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                    f'{gazebo_topic(name, "imu")}@sensor_msgs/msg/Imu[gz.msgs.IMU',
                    f'{gazebo_topic(name, "pose")}@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
                ],
                remappings=[
                    (gazebo_topic(name, 'cmd_vel'), cmd_vel_topic(name)),
                    (gazebo_topic(name, 'scan'), scan_topic(name)),
                    (gazebo_topic(name, 'odom'), odom_topic(name)),
                    (gazebo_topic(name, 'imu'), imu_topic(name)),
                    (gazebo_topic(name, 'pose'), f'/{name}/world_pose'),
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
                        '--frame-id', base_frame(name),
                        '--child-frame-id', robot_frame(name, frame_name),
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

    return [
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.pathsep.join([
                models,
                os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
            ]).rstrip(os.pathsep),
        ),
        *plugin_actions,
        gazebo,
        *robots,
        *bridges,
        *static_transforms,
        tf_bridge,
        clock_bridge,
        *([circle_driver_node(True)] if drive_in_circles else []),
        *controller_actions,
        *rviz_nodes,
    ]


def generate_launch_description():
    mac = LaunchConfiguration('mac')
    return LaunchDescription([
        DeclareLaunchArgument(
            'mac', default_value='false', choices=['true', 'false'],
            description='Use the custom CPU LiDAR robot and Ogre in Gazebo',
        ),
        DeclareLaunchArgument(
            'custom_robot_path',
            default_value=IfElseSubstitution(
                mac, str(Path(__file__).resolve().parents[1] / 'custom_robot'), ''
            ),
            description='Custom robot directory for Gazebo (empty uses TurtleBot3)',
        ),
        DeclareLaunchArgument(
            'map_input',
            default_value='maze',
            description='Pattern in WaveFunctionCollapse/input, with or without .png',
        ),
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
            'world_width',
            default_value='12.0',
            description='Gazebo world width in metres',
        ),
        DeclareLaunchArgument(
            'world_height',
            default_value='10.0',
            description='Gazebo world height (depth) in metres',
        ),
        DeclareLaunchArgument(
            'grid_width',
            default_value=str(GRID_WIDTH),
            description=(
                'WFC grid width in cells; obstacle size is '
                'world_width / grid_width'
            ),
        ),
        DeclareLaunchArgument(
            'grid_height',
            default_value=str(GRID_HEIGHT),
            description=(
                'WFC grid height in cells; obstacle size is '
                'world_height / grid_height'
            ),
        ),
        DeclareLaunchArgument(
            'real_time_factor',
            default_value='1.0',
            description=(
                'Gazebo real-time factor; 2 runs ~2x wall-clock speed, '
                '4 ~4x. SLAM/ROS follow because everything uses sim time. '
                'Requires the CPU to keep up.'
            ),
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description=(
                'Run Gazebo server-only (-s, no Gazebo GUI); combine with '
                'rviz:=false for maximum speed / less rendering.'
            ),
        ),
        DeclareLaunchArgument(
            'drive_in_circles',
            default_value='false',
            description=(
                'Automatically drive all robots in circles instead of using '
                'the frontier explorers'
            ),
        ),
        DeclareLaunchArgument(
            'exploration',
            default_value='true',
            description='Run one autonomous frontier explorer per robot',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Open one independent RViz window per robot',
        ),
        DeclareLaunchArgument(
            'reunion',
            default_value='true',
            description='Match maps across robots, plan rendezvous and arbitrate collisions',
        ),
        DeclareLaunchArgument(
            'debug_control',
            default_value='false',
            description='Log frontier controller state once per second',
        ),
        DeclareLaunchArgument(
            'render_engine',
            default_value=IfElseSubstitution(mac, 'ogre', ''),
            description='Gazebo render engine, e.g. ogre on macOS (empty uses the default)',
        ),
        DeclareLaunchArgument(
            'visualization',
            default_value='3d',
            description='Simulation backend/visualization: 3d (Gazebo) or 2d',
        ),
        DeclareLaunchArgument(
            'time_scale',
            default_value='1.0',
            description='Simulation speed multiplier for the 2D backend',
        ),
        DeclareLaunchArgument(
            'show_2d_viewer',
            default_value='true',
            description='Show the matplotlib 2D viewer window',
        ),
        DeclareLaunchArgument(
            'max_speed',
            default_value='false',
            description=(
                'Run the 2D simulation as fast as the CPU allows '
                '(ignores time_scale)'
            ),
        ),
        OpaqueFunction(function=launch_setup),
    ])
