import xml.etree.ElementTree as ET

import pytest

from ri_course_project.random_map import (
    SPAWN_POSES,
    WORLD_HEIGHT,
    WORLD_WIDTH,
    generate_obstacles,
    generate_world,
)
from ri_course_project.robot_model import configure_robot_model, sensor_frame_poses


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
    sensor_plugin = world.find(
        ".//plugin[@name='gz::sim::systems::Sensors']"
    )
    imu_plugin = world.find(".//plugin[@name='gz::sim::systems::Imu']")

    assert world.tag == 'sdf'
    assert len(obstacles) == 7
    assert sensor_plugin.find('render_engine').text == 'ogre2'
    assert imu_plugin is not None


def test_negative_obstacle_count_is_rejected():
    with pytest.raises(ValueError, match='cannot be negative'):
        generate_obstacles(seed=1, count=-1)


def test_robot_model_gets_robot_specific_topics_and_frames():
    source = (
        '<sdf><model name="turtlebot3_burger">'
        '<plugin name="gz::sim::systems::DiffDrive" '
        'filename="gz-sim-diff-drive-system">'
        '<topic>cmd_vel</topic><odom_topic>odom</odom_topic>'
        '<frame_id>odom</frame_id><child_frame_id>base_footprint</child_frame_id>'
        '</plugin>'
        '<link><sensor name="hls_lfcd_lds"><topic>scan</topic></sensor></link>'
        '<link><sensor name="tb3_imu"><topic>imu</topic></sensor></link>'
        '</model></sdf>'
    )

    model = ET.fromstring(configure_robot_model(source, 'robot_2'))

    diff_drive = model.find('.//plugin')
    assert diff_drive.find('topic').text == '/model/robot_2/cmd_vel'
    assert diff_drive.find('odom_topic').text == '/model/robot_2/odom'
    assert diff_drive.find('frame_id').text == 'robot_2/odom'
    assert diff_drive.find('child_frame_id').text == 'robot_2/base_footprint'
    assert model.find(".//sensor[@name='hls_lfcd_lds']/topic").text == (
        '/model/robot_2/scan'
    )
    assert model.find(".//sensor[@name='hls_lfcd_lds']/gz_frame_id").text == (
        'robot_2/base_scan'
    )
    assert model.find(".//sensor[@name='tb3_imu']/topic").text == (
        '/model/robot_2/imu'
    )
    assert model.find(".//sensor[@name='tb3_imu']/gz_frame_id").text == (
        'robot_2/imu_link'
    )


def test_missing_diff_drive_plugin_is_rejected():
    with pytest.raises(ValueError, match='exactly one'):
        configure_robot_model('<sdf><model name="robot"/></sdf>', 'robot_1')


def test_sensor_frame_poses_follow_model_sensor_offsets():
    source = (
        '<sdf><model name="robot"><link name="base_footprint"/>'
        '<link name="base_scan"><sensor name="hls_lfcd_lds">'
        '<pose>-0.032 0 0.171 0 0 0</pose></sensor></link>'
        '<link name="imu_link"><sensor name="tb3_imu"/></link>'
        '</model></sdf>'
    )

    poses = sensor_frame_poses(source)

    assert poses['base_scan'] == (-0.032, 0, 0.171, 0, 0, 0)
    assert poses['imu_link'] == (0, 0, 0, 0, 0, 0)


def test_sensor_frame_pose_rejects_unhandled_relative_frame():
    source = (
        '<sdf><model name="robot"><link name="base_footprint"/>'
        '<link name="base_scan"><sensor name="hls_lfcd_lds">'
        '<pose relative_to="another_frame">0 0 0 0 0 0</pose>'
        '</sensor></link></model></sdf>'
    )

    with pytest.raises(ValueError, match='Unsupported pose format'):
        sensor_frame_poses(source)
