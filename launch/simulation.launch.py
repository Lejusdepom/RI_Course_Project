import os
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

from ri_course_project.random_map import SPAWN_POSES
from ri_course_project.map_generator.creat_map import generate_world
from ri_course_project.robot_model import configure_robot_model, sensor_frame_poses


def _load_rviz_template() -> str:
    share = get_package_share_directory('ri_course_project')
    return Path(share, 'config', 'slam_robot.rviz').read_text(encoding='utf-8')


def _gazebo_gui_config(
    destination: Path,
    window: tuple[int, int, int, int],
) -> Path | None:
    """Copy the default Gazebo GUI config and set its window geometry."""
    sources = sorted((Path.home() / '.gz' / 'sim').glob('*/gui.config'))
    if not sources:
        return None

    text = sources[-1].read_text(encoding='utf-8')
    text = re.sub(r'^\s*<\?xml.*?\?>\s*', '', text, flags=re.S)
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.fromstring(f'<root>{text}</root>', parser=parser)
    window_element = root.find('window')
    if window_element is None:
        window_element = ET.SubElement(root, 'window')

    width, height, x, y = window
    for tag, value in (
        ('width', width),
        ('height', height),
        ('position_x', x),
        ('position_y', y),
    ):
        element = window_element.find(tag)
        if element is None:
            element = ET.SubElement(window_element, tag)
        element.text = str(value)

    destination.parent.mkdir(parents=True, exist_ok=True)
    serialized = ET.tostring(root, encoding='unicode')
    serialized = serialized.removeprefix('<root>').removesuffix('</root>')
    destination.write_text(serialized, encoding='utf-8')
    return destination


def _window_tiler() -> ExecuteProcess | None:
    """Tile the WSLg windows on the Windows side, when interop is available."""
    if os.environ.get('WSL_DISTRO_NAME') is None:
        return None
    if shutil.which('powershell.exe') is None:
        return None

    script = Path(
        get_package_share_directory('ri_course_project'),
        'scripts',
        'tile_windows.ps1',
    )
    if not script.is_file():
        return None

    # Windows powershell.exe cannot read WSL paths; convert to \\wsl.localhost.
    try:
        windows_path = subprocess.check_output(
            ['wslpath', '-w', str(script)],
            text=True,
        ).strip()
    except (OSError, subprocess.CalledProcessError):
        distro = os.environ.get('WSL_DISTRO_NAME', '')
        windows_path = (
            '\\\\wsl.localhost\\' + distro + str(script).replace('/', '\\')
        )

    return ExecuteProcess(
        cmd=[
            'powershell.exe',
            '-NoProfile',
            '-ExecutionPolicy', 'Bypass',
            '-File', windows_path,
        ],
        output='screen',
    )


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
                'minimum_time_interval': 0.25,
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
    with_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    with_exploration = (
        LaunchConfiguration('exploration').perform(context).lower() == 'true'
    )
    screen_width = int(LaunchConfiguration('screen_width').perform(context))
    screen_height = int(LaunchConfiguration('screen_height').perform(context))
    with_tiler = LaunchConfiguration('tile_windows').perform(context).lower() == 'true'
    turtlebot_share = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_share = get_package_share_directory('ros_gz_sim')
    slam_params_file = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'config',
        'mapper_params_online_async.yaml',
    )

    # Screen is split in four quadrants: three RViz windows plus Gazebo.
    half_width = max(0, screen_width // 2)
    half_height = max(0, screen_height // 2)
    # Leave room for window decorations.
    tile_width = half_width
    tile_height = max(200, half_height - 30) if half_height else 0
    rviz_positions = {
        'robot_1': (0, 0),
        'robot_2': (0, half_height),
        'robot_3': (half_width, 0),
    }

    map_directory = Path.home() / '.ros' / 'ri_course_project' / 'maps'
    map_directory.mkdir(parents=True, exist_ok=True)
    world = map_directory / f'collaborative_slam_seed_{seed}.sdf'
    world.write_text(generate_world("test", seed=seed), encoding='utf-8')

    models = os.path.join(turtlebot_share, 'models')
    source_robot_model = Path(
        models, 'turtlebot3_burger', 'model.sdf'
    )
    model_sdf = source_robot_model.read_text(encoding='utf-8')
    sensor_poses = sensor_frame_poses(model_sdf)
    robot_models_directory = Path.home() / '.ros' / 'ri_course_project' / 'models'
    robot_models_directory.mkdir(parents=True, exist_ok=True)
    rviz_directory = Path.home() / '.ros' / 'ri_course_project' / 'rviz'
    rviz_directory.mkdir(parents=True, exist_ok=True)
    rviz_template = _load_rviz_template()

    # Place the Gazebo window in the bottom-right quadrant.
    gazebo_gui_config = None
    if tile_width and tile_height:
        gazebo_gui_config = _gazebo_gui_config(
            Path.home() / '.ros' / 'ri_course_project' / 'gazebo_gui.config',
            (tile_width, tile_height, half_width, half_height),
        )

    gz_args = '-r -v 3 '
    if gazebo_gui_config is not None:
        gz_args += f'--gui-config {gazebo_gui_config} '
    gz_args += str(world)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
        #launch_arguments={'gz_args': f'-r -v 3 --render-engine ogre {world}'}.items(), #mac
    )

    robots = []
    bridges = []
    static_transforms = []
    slam_nodes = []
    rviz_nodes = []
    explorers = []
    robot_names = ('robot_1', 'robot_2', 'robot_3')

    for name, (x, y) in zip(
        robot_names,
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
                    }],
                    output='screen',
                )
            )

        if with_rviz:
            rviz_config = rviz_directory / f'{name}.rviz'
            rviz_config.write_text(
                rviz_template.replace('__ROBOT__', name),
                encoding='utf-8',
            )
            rviz_arguments = ['-d', str(rviz_config)]
            px, py = rviz_positions.get(name, (0, 0))
            if tile_width and tile_height:
                rviz_arguments += [
                    '-geometry',
                    f'{tile_width}x{tile_height}+{px}+{py}',
                ]
            rviz_nodes.append(
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name=f'{name}_rviz',
                    arguments=rviz_arguments,
                    parameters=[{'use_sim_time': True}],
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
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    tiler = _window_tiler() if with_tiler else None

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
        *[action for node in slam_nodes for action in (node, *_lifecycle_events(node))],
        *explorers,
        *rviz_nodes,
        *([tiler] if tiler is not None else []),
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
            default_value='false',
            description='Automatically drive all robots in circles',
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
            'screen_width',
            default_value='1920',
            description='Screen width used to tile the three RViz and Gazebo windows',
        ),
        DeclareLaunchArgument(
            'screen_height',
            default_value='1080',
            description='Screen height used to tile the three RViz and Gazebo windows',
        ),
        DeclareLaunchArgument(
            'tile_windows',
            default_value='true',
            description='Tile RViz/Gazebo windows from Windows via powershell.exe (WSLg)',
        ),
        OpaqueFunction(function=launch_setup),
    ])
