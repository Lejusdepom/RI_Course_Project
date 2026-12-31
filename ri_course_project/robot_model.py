import math
import xml.etree.ElementTree as ET

from ri_course_project.robot_interface import (
    SENSORS,
    base_frame,
    gazebo_topic,
    odom_frame,
    robot_frame,
)


def sensor_frame_poses(model_sdf: str) -> dict[str, tuple[float, ...]]:
    root = ET.fromstring(model_sdf)
    model = root.find('model')
    if model is None:
        raise ValueError('The SDF has no robot model')

    links = {link.get('name'): link for link in model.findall('link')}
    footprint = links.get('base_footprint')
    if footprint is None or footprint.find('pose') is not None:
        raise ValueError('Expected base_footprint at the model origin')

    poses = {}
    for sensor_name, _, frame_name in SENSORS:
        link = links.get(frame_name)
        if link is None or link.find('pose') is not None:
            raise ValueError(f'Expected {frame_name} at the model origin')
        sensor = link.find(f"sensor[@name='{sensor_name}']")
        if sensor is None:
            raise ValueError(f'Expected {sensor_name} in {frame_name}')
        pose = sensor.find('pose')
        if pose is None:
            poses[frame_name] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            continue
        if pose.attrib or not pose.text:
            raise ValueError(f'Unsupported pose format for {sensor_name}')
        values = tuple(float(value) for value in pose.text.split())
        if len(values) != 6 or not all(math.isfinite(value) for value in values):
            raise ValueError(f'Invalid pose for {sensor_name}')
        poses[frame_name] = values
    return poses


def configure_robot_model(model_sdf: str, robot_name: str) -> str:
    root = ET.fromstring(model_sdf)
    diff_drive_plugins = [
        plugin
        for plugin in root.iter('plugin')
        if plugin.get('name') == 'gz::sim::systems::DiffDrive'
    ]
    if len(diff_drive_plugins) != 1:
        raise ValueError(
            'Expected exactly one Gazebo Sim DiffDrive plugin in the robot model'
        )

    diff_drive = diff_drive_plugins[0]
    for element_name, value in (
        ('topic', gazebo_topic(robot_name, 'cmd_vel')),
        ('odom_topic', gazebo_topic(robot_name, 'odom')),
        ('frame_id', odom_frame(robot_name)),
        ('child_frame_id', base_frame(robot_name)),
    ):
        element = diff_drive.find(element_name)
        if element is None:
            raise ValueError(
                f'The Gazebo Sim DiffDrive plugin has no {element_name}'
            )
        element.text = value

    for sensor_name, topic_name, frame_name in SENSORS:
        sensors = [
            sensor for sensor in root.iter('sensor')
            if sensor.get('name') == sensor_name
        ]
        if len(sensors) != 1:
            raise ValueError(
                f'Expected exactly one {sensor_name} sensor in the robot model'
            )

        sensor = sensors[0]
        topic = sensor.find('topic')
        if topic is None:
            raise ValueError(f'The {sensor_name} sensor has no topic')
        topic.text = gazebo_topic(robot_name, topic_name)

        frame_id = sensor.find('gz_frame_id')
        if frame_id is None:
            frame_id = ET.SubElement(sensor, 'gz_frame_id')
        frame_id.text = robot_frame(robot_name, frame_name)

        # Keep the CPU LiDAR rate configured in custom_robot/model.sdf.
        gz_type = sensor.get('{http://gazebosim.org/schemas}type')
        if sensor_name == 'hls_lfcd_lds' and gz_type != 'cpu_lidar':
            # The stock model scans at 5 Hz. When a robot turns at up to
            # 0.5 rad/s that leaves ~0.1 rad between scans, which is enough
            # for slam_toolbox to smear/duplicate walls. 10 Hz halves the
            # gap without a large CPU cost for three robots.
            update_rate = sensor.find('update_rate')
            if update_rate is None:
                update_rate = ET.SubElement(sensor, 'update_rate')
            update_rate.text = '10'

    # Publish each robot's pose in the Gazebo world.  The fleet coordinator
    # uses it for collision arbitration (the per-robot odometry frames are
    # independent, so they cannot be compared directly).
    model_element = root.find('model')
    if model_element is None:
        raise ValueError('The SDF has no robot model')
    pose_publisher = ET.SubElement(model_element, 'plugin', {
        'filename': 'gz-sim-pose-publisher-system',
        'name': 'gz::sim::systems::PosePublisher',
    })
    for element_name, value in (
        ('publish_link_pose', 'false'),
        ('publish_visual_pose', 'false'),
        ('publish_collision_pose', 'false'),
        ('publish_sensor_pose', 'false'),
        ('publish_model_pose', 'true'),
        ('topic', gazebo_topic(robot_name, 'pose')),
        ('update_frequency', '10'),
    ):
        ET.SubElement(pose_publisher, element_name).text = value

    return ET.tostring(root, encoding='unicode')
