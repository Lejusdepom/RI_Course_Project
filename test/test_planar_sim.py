import math

import pytest

from ri_course_project.planar_robot import PlanarRobot
from ri_course_project.planar_world import Box, PlanarWorld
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
