"""Expand the test fixture's model includes with instance-specific Gazebo settings."""
from copy import deepcopy
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def main(destination):
    root = Path(__file__).resolve().parents[1]
    model = ET.parse(root / 'model.sdf').getroot().find('model')
    fixture = ET.parse(root / 'worlds/test_world.sdf')
    world = fixture.getroot().find('world')

    for include in world.findall('include'):
        if include.findtext('uri') != 'model://custom_robot':
            continue
        instance = deepcopy(model)
        name = include.findtext('name')
        instance.set('name', name)
        instance.find('pose').text = include.findtext('pose')
        prefix = f'/model/{name}'
        drive = instance.find("plugin[@name='gz::sim::systems::DiffDrive']")
        for key, value in {
            'topic': f'{prefix}/cmd_vel',
            'odom_topic': f'{prefix}/odom',
            'frame_id': f'{name}/odom',
            'child_frame_id': f'{name}/base_footprint',
        }.items():
            drive.find(key).text = value
        joint_states = instance.find("plugin[@name='gz::sim::systems::JointStatePublisher']")
        joint_states.find('topic').text = f'{prefix}/joint_states'
        for link, sensor, topic in (
            ('base_scan', 'hls_lfcd_lds', 'scan'),
            ('imu_link', 'tb3_imu', 'imu'),
        ):
            element = instance.find(f"link[@name='{link}']/sensor[@name='{sensor}']")
            element.find('topic').text = f'{prefix}/{topic}'
            element.find('gz_frame_id').text = f'{name}/{link}'
        world.remove(include)
        world.append(instance)

    ET.register_namespace('gz', 'http://gazebosim.org/schemas')
    ET.indent(fixture, space='  ')
    fixture.write(destination, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    main(sys.argv[1])
