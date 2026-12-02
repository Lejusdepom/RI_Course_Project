import xml.etree.ElementTree as ET

import pytest

from ri_course_project.random_map import (
    SPAWN_POSES,
    WORLD_HEIGHT,
    WORLD_WIDTH,
    generate_obstacles,
    generate_world,
)
from ri_course_project.robot_model import set_robot_cmd_vel_topic


def test_same_seed_generates_identical_worlds():
    assert generate_world(seed=17) == generate_world(seed=17)


def test_different_seeds_generate_different_obstacle_layouts():
    assert generate_obstacles(seed=17) != generate_obstacles(seed=18)


def test_obstacles_are_inside_world_and_clear_of_robot_spawns():
    obstacles = generate_obstacles(seed=42)

    for obstacle in obstacles:
        assert abs(obstacle.x) + obstacle.width / 2 < WORLD_WIDTH / 2
        assert abs(obstacle.y) + obstacle.depth / 2 < WORLD_HEIGHT / 2
        for spawn_x, spawn_y in SPAWN_POSES:
            nearest_x = max(abs(obstacle.x - spawn_x) - obstacle.width / 2, 0)
            nearest_y = max(abs(obstacle.y - spawn_y) - obstacle.depth / 2, 0)
            assert nearest_x**2 + nearest_y**2 >= 1.0**2


def test_obstacles_do_not_overlap():
    obstacles = generate_obstacles(seed=42)

    for index, first in enumerate(obstacles):
        for second in obstacles[index + 1:]:
            separated_x = abs(first.x - second.x) >= (
                first.width + second.width
            ) / 2 + 0.25
            separated_y = abs(first.y - second.y) >= (
                first.depth + second.depth
            ) / 2 + 0.25
            assert separated_x or separated_y


def test_generated_world_is_valid_sdf_with_requested_obstacle_count():
    world = ET.fromstring(generate_world(seed=3, obstacle_count=7))
    obstacles = [
        model for model in world.findall('.//model')
        if model.get('name', '').startswith('obstacle_')
    ]

    assert world.tag == 'sdf'
    assert len(obstacles) == 7


def test_negative_obstacle_count_is_rejected():
    with pytest.raises(ValueError, match='cannot be negative'):
        generate_obstacles(seed=1, count=-1)


def test_robot_model_gets_its_own_diff_drive_command_topic():
    source = (
        '<sdf><model name="turtlebot3_burger">'
        '<plugin name="gz::sim::systems::DiffDrive" '
        'filename="gz-sim-diff-drive-system">'
        '<topic>cmd_vel</topic></plugin></model></sdf>'
    )

    model = ET.fromstring(set_robot_cmd_vel_topic(source, 'robot_2'))

    assert model.find('.//plugin/topic').text == '/model/robot_2/cmd_vel'


def test_missing_diff_drive_plugin_is_rejected():
    with pytest.raises(ValueError, match='exactly one'):
        set_robot_cmd_vel_topic('<sdf><model name="robot"/></sdf>', 'robot_1')
