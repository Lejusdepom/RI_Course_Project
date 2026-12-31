"""Run the shared simulation with the CPU LiDAR and Mac graphics defaults."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('mac', default_value='true'),
        DeclareLaunchArgument('render_engine', default_value='ogre'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).with_name('simulation.launch.py'))),
            launch_arguments={
                'headless': IfElseSubstitution(gui, 'false', 'true'),
                'render_engine': IfElseSubstitution(gui, LaunchConfiguration('render_engine'), ''),
            }.items(),
        ),
    ])
