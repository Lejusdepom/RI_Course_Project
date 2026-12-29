import math

import pytest

from ri_course_project.planar_robot import PlanarRobot
from ri_course_project.planar_world import Box, PlanarWorld, find_spawn_positions
from ri_course_project.map_generator.creat_map import (
    SPAWN_POSES,
    generate_world as generate_wfc_world,
)
from ri_course_project.random_map import generate_world
from ri_course_project.robot_interface import (
    LIDAR_SPEC,
    LidarSpec,
    base_frame,
    cmd_vel_topic,
    gazebo_topic,
    imu_frame,
    imu_topic,
    odom_frame,
    odom_topic,
    robot_frame,
    scan_frame,
    scan_topic,
    sensor_xy_offset,
    SPAWN_CLEARANCE_RADIUS,
)


SINGLE_BOX_SDF = """
<sdf version="1.9">
  <world name="test">
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane><normal>0 0 1</normal><size>100 100</size></plane>
          </geometry>
        </collision>
      </link>
    </model>
    <model name="box">
      <static>true</static>
      <pose>2 0 0 0 0 0</pose>
      <link name="link">
        <pose>0 0 0.5 0 0 0</pose>
        <collision name="collision">
          <geometry>
            <box><size>1 2 1</size></box>
          </geometry>
        </collision>
      </link>
    </model>
  </world>
</sdf>
"""


def test_world_parses_only_box_obstacles_from_sdf():
    world = PlanarWorld.from_sdf(SINGLE_BOX_SDF)

    assert len(world.boxes) == 1
    box = world.boxes[0]
    assert box.center_x == pytest.approx(2.0)
    assert box.center_y == pytest.approx(0.0)
    assert box.width == pytest.approx(1.0)
    assert box.depth == pytest.approx(2.0)
    assert box.yaw == pytest.approx(0.0)


def test_world_parses_generated_random_it_map():
    world = PlanarWorld.from_sdf(generate_world(seed=3, obstacle_count=2))

    # Four boundary walls plus two obstacles; the ground plane is ignored.
    assert len(world.boxes) == 6
    min_x, max_x, min_y, max_y = world.bounds()
    assert min_x == pytest.approx(-6.0)
    assert max_x == pytest.approx(6.0)
    assert min_y == pytest.approx(-5.0)
    assert max_y == pytest.approx(5.0)


def test_raycast_hits_nearest_box_and_respects_range():
    world = PlanarWorld.from_sdf(SINGLE_BOX_SDF)

    assert world.raycast(0.0, 0.0, 0.0, 10.0) == pytest.approx(1.5)
    assert math.isinf(world.raycast(0.0, 0.0, math.pi, 10.0))
    assert math.isinf(world.raycast(0.0, 0.0, math.pi / 2.0, 10.0))
    assert math.isinf(world.raycast(0.0, 0.0, 0.0, 1.0))
    assert world.raycast(0.0, 0.0, 0.0, 10.0, min_range=2.0) == pytest.approx(2.0)


def test_vectorized_raycast_matches_scalar_raycast():
    world = PlanarWorld.from_sdf(SINGLE_BOX_SDF)
    angles = [math.pi / 2.0, 0.0, -math.pi / 4.0, math.pi]

    vectorized = world.raycast_many(0.0, 0.0, angles, 10.0, min_range=0.12)
    scalar = [
        world.raycast(0.0, 0.0, angle, 10.0, min_range=0.12)
        for angle in angles
    ]

    assert vectorized == pytest.approx(scalar)


def test_raycast_handles_rotated_boxes():
    world = PlanarWorld((Box(2.0, 0.0, 1.0, 2.0, yaw=math.pi / 2.0),))

    assert world.raycast(0.0, 0.0, 0.0, 10.0) == pytest.approx(1.0)
    assert math.isinf(world.raycast(0.0, 0.0, math.pi / 2.0, 10.0))


def test_spawn_positions_preserve_safe_positions_and_relocate_blocked_robots():
    world = PlanarWorld((
        Box(0.0, 2.0, 4.0, 0.1),
        Box(0.0, -2.0, 4.0, 0.1),
        Box(2.0, 0.0, 0.1, 4.0),
        Box(-2.0, 0.0, 0.1, 4.0),
        Box(0.0, 0.0, 1.0, 1.0, yaw=math.pi / 4.0),
    ))
    proposed = [(-1.0, -1.0), (0.0, 0.0), (0.0, 0.0), (1.84, 0.0)]

    positions = find_spawn_positions(world, proposed)

    assert positions[0] == proposed[0]
    assert positions[3] != proposed[3]
    for index, (x, y) in enumerate(positions):
        assert -2.0 + SPAWN_CLEARANCE_RADIUS < x < 2.0 - SPAWN_CLEARANCE_RADIUS
        assert -2.0 + SPAWN_CLEARANCE_RADIUS < y < 2.0 - SPAWN_CLEARANCE_RADIUS
        assert all(
            math.hypot(x - other_x, y - other_y) >= 2 * SPAWN_CLEARANCE_RADIUS
            for other_x, other_y in positions[:index]
        )
        for box in world.boxes:
            dx, dy = x - box.center_x, y - box.center_y
            local_x = math.cos(box.yaw) * dx + math.sin(box.yaw) * dy
            local_y = -math.sin(box.yaw) * dx + math.cos(box.yaw) * dy
            nearest_x = max(abs(local_x) - box.width / 2, 0.0)
            nearest_y = max(abs(local_y) - box.depth / 2, 0.0)
            assert math.hypot(nearest_x, nearest_y) >= SPAWN_CLEARANCE_RADIUS


def test_spawn_positions_reject_world_without_enough_free_space():
    world = PlanarWorld((Box(0.0, 0.0, 1.0, 1.0),))

    with pytest.raises(ValueError, match='free spawn'):
        find_spawn_positions(world, [(0.0, 0.0)])


@pytest.mark.parametrize(
    ('width', 'height', 'grid_width', 'grid_height'),
    [(12.0, 10.0, 16, 13), (6.0, 5.0, 24, 20)],
)
def test_spawn_positions_clear_wfc_world_after_scaling(
    width, height, grid_width, grid_height
):
    world = PlanarWorld.from_sdf(generate_wfc_world(
        'test', seed=42, world_width=width, world_height=height,
        out_width=grid_width, out_height=grid_height,
    ))
    scale = min(width / 12.0, height / 10.0)
    proposed = [(x * scale, y * scale) for x, y in SPAWN_POSES]

    positions = find_spawn_positions(world, proposed)

    assert len(positions) == len(proposed)
    for index, (x, y) in enumerate(positions):
        assert all(
            math.hypot(x - other_x, y - other_y) >= 2 * SPAWN_CLEARANCE_RADIUS
            for other_x, other_y in positions[:index]
        )
        for box in world.boxes:
            dx = max(abs(x - box.center_x) - box.width / 2, 0.0)
            dy = max(abs(y - box.center_y) - box.depth / 2, 0.0)
            assert math.hypot(dx, dy) >= SPAWN_CLEARANCE_RADIUS - 1e-10


def test_planar_robot_integrates_straight_motion():
    robot = PlanarRobot('robot_1')
    robot.set_velocity(0.5, 0.0)
    robot.step(2.0)

    state = robot.state()
    assert state.x == pytest.approx(1.0)
    assert state.y == pytest.approx(0.0)
    assert state.yaw == pytest.approx(0.0)
    assert state.linear_velocity == pytest.approx(0.5)


def test_planar_robot_integrates_circular_motion():
    linear_speed = 0.15
    angular_speed = 0.4
    robot = PlanarRobot('robot_1')
    robot.set_velocity(linear_speed, angular_speed)

    half_turn_time = math.pi / angular_speed
    robot.step(half_turn_time)
    state = robot.state()
    expected_diameter = 2.0 * linear_speed / angular_speed
    assert state.x == pytest.approx(0.0, abs=1e-9)
    assert state.y == pytest.approx(expected_diameter, abs=1e-9)
    assert state.yaw == pytest.approx(math.pi, abs=1e-9)

    robot.step(half_turn_time)
    state = robot.state()
    assert state.x == pytest.approx(0.0, abs=1e-9)
    assert state.y == pytest.approx(0.0, abs=1e-9)
    assert state.yaw == pytest.approx(0.0, abs=1e-9)


def test_robot_laser_ranges_use_sensor_offset_and_lidar_spec():
    world = PlanarWorld.from_sdf(SINGLE_BOX_SDF)
    robot = PlanarRobot('robot_1', lidar_offset=(0.5, 0.0))
    lidar = LidarSpec(
        samples=1,
        angle_min=0.0,
        angle_increment=1.0,
        range_min=0.12,
        range_max=10.0,
        update_rate=5.0,
    )

    assert robot.laser_ranges(world, lidar) == pytest.approx([1.0])


def test_lidar_spec_default_matches_shared_robot_contract():
    assert LIDAR_SPEC.samples == 360
    assert LIDAR_SPEC.range_min == pytest.approx(0.12)
    assert LIDAR_SPEC.range_max == pytest.approx(3.5)
    assert LIDAR_SPEC.update_rate == pytest.approx(5.0)
    angles = LIDAR_SPEC.angles()
    assert len(angles) == LIDAR_SPEC.samples
    assert angles[0] == pytest.approx(LIDAR_SPEC.angle_min)
    assert angles[-1] == pytest.approx(LIDAR_SPEC.angle_max)


def test_robot_interface_topics_and_frames_are_shared():
    assert cmd_vel_topic('robot_1') == '/robot_1/cmd_vel'
    assert scan_topic('robot_2') == '/robot_2/scan'
    assert imu_topic('robot_3') == '/robot_3/imu'
    assert odom_topic('robot_1') == '/robot_1/odom'
    assert gazebo_topic('robot_1', 'cmd_vel') == '/model/robot_1/cmd_vel'

    assert odom_frame('robot_1') == 'robot_1/odom'
    assert base_frame('robot_1') == 'robot_1/base_footprint'
    assert scan_frame('robot_1') == 'robot_1/base_scan'
    assert imu_frame('robot_1') == 'robot_1/imu_link'
    assert robot_frame('robot_2', 'base_scan') == 'robot_2/base_scan'
    assert sensor_xy_offset('base_scan') == pytest.approx((-0.032, 0.0))
